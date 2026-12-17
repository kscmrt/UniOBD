/*
 * CAN side of the ELM327 interpreter: protocol search, request transmission,
 * ISO 15765-2 (ISO-TP) segmentation and flow control, response formatting.
 */
#include <string.h>

#include "elm_internal.h"

#define PENDING_MAX 8          /* ECUs sending multi-frame answers at once */
#define RESPONSE_PENDING_MS 5000 /* P2* after a 7F xx 78 negative response */
#define SEARCH_LISTEN_MS 150

typedef struct {
    uint32_t id;
    int remaining;
    uint8_t next_seq;
    uint8_t seg_buf[256];
    int seg_len;
} pending_t;

/* ---------- helpers ---------- */

static uint32_t header_id(uint32_t h, bool ext, uint8_t prio, bool *out_ext)
{
    if (h & 0x80000000u) { /* full 29-bit ID from an 8-digit ATSH */
        *out_ext = true;
        return h & 0x1FFFFFFF;
    }
    *out_ext = ext;
    if (!ext) return h & 0x7FF;
    return ((uint32_t)(prio & 0x1F) << 24) | (h & 0xFFFFFF);
}

static uint32_t tx_id(const elm_t *e, const elm_proto_t *p, bool *ext)
{
    if (e->header == ELM_HEADER_DEFAULT) {
        *ext = p->ext;
        return p->ext ? 0x18DB33F1u : 0x7DFu;
    }
    return header_id(e->header, p->ext, e->can_priority, ext);
}

static bool accept(const elm_t *e, const elm_proto_t *p, const elm_frame_t *f)
{
    if (e->stn_filt_n > 0) {
        for (uint8_t i = 0; i < e->stn_filt_n; i++) {
            if (f->ext == e->stn_filts[i].ext &&
                ((f->id ^ e->stn_filts[i].id) & e->stn_filts[i].mask) == 0)
                return true;
        }
        return false;
    }
    if (e->filt_set) return f->ext == e->filt_ext && ((f->id ^ e->filt_id) & e->filt_mask) == 0;
    if (p->obd_std) {
        if (e->header != ELM_HEADER_DEFAULT) {
            bool tx_ext = false;
            uint32_t tx = tx_id(e, p, &tx_ext);
            if (!tx_ext && !f->ext)
                return f->id == tx + 8 || (f->id >= 0x7E8 && f->id <= 0x7EF);
            if (tx_ext && f->ext && ((tx >> 16) & 0xFFu) == 0xDAu) {
                uint32_t swapped = (tx & 0xFF000000u) | 0x00DA0000u |
                                   ((tx & 0xFFu) << 8) | ((tx >> 8) & 0xFFu);
                return f->id == swapped || (f->id & 0x1FFFFF00u) == 0x18DAF100u;
            }
        }
        if (!f->ext) return f->id >= 0x7E8 && f->id <= 0x7EF;
        return (f->id & 0x1FFFFF00u) == 0x18DAF100u;
    }
    if (!p->rx_both && f->ext != p->ext) return false;
    return true;
}

static int ensure_open(elm_t *e, const elm_proto_t *p, bool listen)
{
    elm_can_cfg_t cfg = {
        .bus = e->bus_override != ELM_BUS_AUTO ? e->bus_override : elm_bus_for_bitrate(p->bitrate),
        .bitrate = p->bitrate,
        .listen_only = listen,
    };
    if (e->can_is_open && e->can_cfg.bus == cfg.bus && e->can_cfg.bitrate == cfg.bitrate &&
        e->can_cfg.listen_only == cfg.listen_only)
        return 0;
    elm_can_close(e);
    if (e->io->can_open(e->io->ctx, &cfg) != 0) return -1;
    e->can_cfg = cfg;
    e->can_is_open = true;
    return 0;
}

void elm_can_close(elm_t *e)
{
    if (e->can_is_open && e->io->can_close) e->io->can_close(e->io->ctx);
    e->can_is_open = false;
}

static int send(elm_t *e, const elm_proto_t *p, elm_frame_t *f)
{
    if (p->fixed_dlc && !e->var_dlc) {
        for (int i = f->dlc; i < 8; i++) f->data[i] = 0x00;
        f->dlc = 8;
    }
    return e->io->can_send(e->io->ctx, f);
}

/* Wait for one frame, polling for host interrupts. 1 frame, 0 timeout, -1 bus error, -2 interrupted. */
static int recv_until(elm_t *e, elm_frame_t *f, uint32_t deadline)
{
    for (;;) {
        if (elm_host_interrupt(e)) return -2;
        uint32_t now = e->io->millis(e->io->ctx);
        if (!elm_time_before(now, deadline)) return 0;
        uint32_t left = deadline - now;
        int r = e->io->can_recv(e->io->ctx, f, left < ELM_POLL_SLICE_MS ? left : ELM_POLL_SLICE_MS);
        if (r > 0) return 1;
        if (r < 0) {
            /* Bus off or driver stopped: mark it closed so the next ensure_open reopens it. */
            elm_can_close(e);
            return -1;
        }
    }
}

static void print_header(elm_t *e, const elm_frame_t *f)
{
    if (!e->headers) return;
    if (f->ext) {
        for (int s = 24; s >= 0; s -= 8) elm_byte(e, (uint8_t)(f->id >> s));
    } else {
        elm_hex(e, f->id, 3);
        if (e->spaces) elm_out(e, " ");
    }
    if (e->show_dlc) {
        elm_hex(e, f->dlc, 1);
        if (e->spaces) elm_out(e, " ");
    }
}

static void print_bytes(elm_t *e, const uint8_t *d, int n)
{
    for (int i = 0; i < n; i++) elm_byte(e, d[i]);
}

static void print_raw(elm_t *e, const elm_frame_t *f)
{
    print_header(e, f);
    print_bytes(e, f->data, f->dlc);
    elm_eol(e);
}

static void send_flow_control(elm_t *e, const elm_proto_t *p, const elm_frame_t *rx)
{
    elm_frame_t fc = {0};
    if (e->fc_mode == 1 && e->fc_header_set) {
        fc.id = header_id(e->fc_header, rx->ext, e->can_priority, &fc.ext);
    } else if (!rx->ext) {
        fc.ext = false;
        if (rx->id >= 0x7E8 && rx->id <= 0x7EF) fc.id = rx->id - 8;
        else fc.id = tx_id(e, p, &fc.ext);
    } else {
        /* 18 DA tt ss -> 18 DA ss tt */
        fc.ext = true;
        fc.id = (rx->id & 0x1FFF0000u) | ((rx->id & 0xFF) << 8) | ((rx->id >> 8) & 0xFF);
    }
    if (e->fc_mode != 0 && e->fc_data_len) {
        if (e->cea_en) {
            uint8_t copy = e->fc_data_len > 7 ? 7 : e->fc_data_len;
            fc.data[0] = e->cea_addr;
            memcpy(fc.data + 1, e->fc_data, copy);
            fc.dlc = (uint8_t)(copy + 1);
        } else {
            memcpy(fc.data, e->fc_data, e->fc_data_len);
            fc.dlc = e->fc_data_len;
        }
    } else if (e->cea_en) {
        fc.data[0] = e->cea_addr;
        fc.data[1] = 0x30;
        fc.dlc = 4;
    } else {
        fc.data[0] = 0x30; /* clear to send, no block limit, no separation time */
        fc.dlc = 3;
    }
    send(e, p, &fc);
}

static pending_t *pending_find(pending_t *pend, uint32_t id)
{
    for (int i = 0; i < PENDING_MAX; i++)
        if (pend[i].remaining > 0 && pend[i].id == id) return &pend[i];
    return NULL;
}

static pending_t *pending_add(pending_t *pend, uint32_t id, int remaining)
{
    pending_t *slot = pending_find(pend, id);
    for (int i = 0; !slot && i < PENDING_MAX; i++)
        if (pend[i].remaining <= 0) slot = &pend[i];
    if (slot) {
        slot->id = id;
        slot->remaining = remaining;
        slot->next_seq = 1;
        slot->seg_len = 0;
    }
    return slot;
}

static bool pending_any(const pending_t *pend)
{
    for (int i = 0; i < PENDING_MAX; i++)
        if (pend[i].remaining > 0) return true;
    return false;
}

/* ---------- transmit ---------- */

/* Send a request; for >7 bytes (or >6 with ATCEA) run ISO-TP multi-frame with flow control. */
static int transmit(elm_t *e, const elm_proto_t *p, bool iso, const uint8_t *d, size_t n)
{
    elm_frame_t f = {0};
    f.id = tx_id(e, p, &f.ext);

    if (!iso) {
        memcpy(f.data, d, n);
        f.dlc = (uint8_t)n;
        return send(e, p, &f);
    }
    size_t xoff = e->cea_en ? 1 : 0;
    size_t sf_max = 7 - xoff;
    size_t ff_data = 6 - xoff;
    size_t cf_max = 7 - xoff;
    if (n <= sf_max) {
        if (e->cea_en) f.data[0] = e->cea_addr;
        f.data[xoff] = (uint8_t)n;
        memcpy(f.data + xoff + 1, d, n);
        f.dlc = (uint8_t)(n + 1 + xoff);
        return send(e, p, &f);
    }

    if (e->cea_en) f.data[0] = e->cea_addr;
    f.data[xoff] = (uint8_t)(0x10 | (n >> 8));
    f.data[xoff + 1] = (uint8_t)n;
    memcpy(f.data + xoff + 2, d, ff_data);
    f.dlc = 8;
    if (send(e, p, &f)) return -1;
    size_t off = ff_data;
    uint8_t seq = 1;

    uint32_t fc_wait = elm_timeout_ms(e);
    if (fc_wait < 1000u) fc_wait = 1000u;

    while (off < n) {
        /* wait for flow control */
        elm_frame_t fc = {0};
        uint8_t bs = 0, st = 0;
        uint32_t deadline = e->io->millis(e->io->ctx) + fc_wait;
        for (;;) {
            int r = recv_until(e, &fc, deadline);
            if (r <= 0) return r == -2 ? -2 : -3;
            if (!accept(e, p, &fc) || fc.dlc < 3 + xoff) continue;
            if (e->cea_en && fc.data[0] != e->cea_addr) continue;
            if ((fc.data[xoff] >> 4) != 3) continue;
            uint8_t fs = fc.data[xoff] & 0x0F;
            if (fs == 1) { /* wait */
                deadline = e->io->millis(e->io->ctx) + fc_wait;
                continue;
            }
            if (fs != 0) return -3; /* overflow / abort */
            bs = fc.data[xoff + 1];
            st = fc.data[xoff + 2];
            break;
        }
        uint32_t gap = (st <= 0x7F) ? st : (st >= 0xF1 && st <= 0xF9) ? 1 : 127;
        for (int sent = 0; off < n && (bs == 0 || sent < bs); sent++) {
            if (gap && e->io->delay_ms) e->io->delay_ms(e->io->ctx, gap);
            elm_frame_t cf = {.id = f.id, .ext = f.ext};
            if (e->cea_en) cf.data[0] = e->cea_addr;
            size_t chunk = (n - off > cf_max) ? cf_max : n - off;
            cf.data[xoff] = (uint8_t)(0x20 | (seq++ & 0x0F));
            memcpy(cf.data + xoff + 1, d + off, chunk);
            cf.dlc = (uint8_t)(chunk + 1 + xoff);
            if (send(e, p, &cf)) return -1;
            off += chunk;
        }
    }
    return 0;
}

/* ---------- receive ---------- */

/* Print one received frame. Returns 1 when it completes a message. */
static int handle_iso_frame(elm_t *e, const elm_proto_t *p, const elm_frame_t *f, pending_t *pend,
                            bool *response_pending)
{
    uint8_t xoff = e->cea_en ? 1 : 0;
    *response_pending = false;
    if (f->dlc <= xoff) return 0;
    uint8_t type = f->data[xoff] >> 4;

    if (type == 0) { /* single frame */
        int len = f->data[xoff] & 0x0F;
        if (len > f->dlc - 1 - xoff) len = f->dlc - 1 - xoff;
        if (len < 0) len = 0;
        if (e->headers) {
            print_header(e, f);
            print_bytes(e, f->data + xoff, len + 1);
        } else {
            print_bytes(e, f->data + xoff + 1, len);
        }
        elm_eol(e);
        if (len >= 3 && f->data[xoff + 1] == 0x7F && f->data[xoff + 3] == 0x78) {
            *response_pending = true;
            return 0;
        }
        return 1;
    }
    if (type == 1) { /* first frame */
        if (f->dlc < 2 + xoff) return 0;
        int total = ((f->data[xoff] & 0x0F) << 8) | f->data[xoff + 1];
        int first_bytes = f->dlc - 2 - xoff;
        if (first_bytes < 0) first_bytes = 0;
        if (e->flow_ctl) send_flow_control(e, p, f);
        pending_t *pm = pending_add(pend, f->id, total - first_bytes);
        if (e->stn_seg_rx && !e->headers && pm) {
            int copy = first_bytes > (int)sizeof(pm->seg_buf) ? (int)sizeof(pm->seg_buf) : first_bytes;
            memcpy(pm->seg_buf, f->data + xoff + 2, (size_t)copy);
            pm->seg_len = copy;
        } else if (e->headers) {
            print_raw(e, f);
        } else {
            elm_hex(e, (uint32_t)total, 3);
            elm_eol(e);
            elm_out(e, e->spaces ? "0: " : "0:");
            print_bytes(e, f->data + xoff + 2, first_bytes);
            elm_eol(e);
        }
        return 0;
    }
    if (type == 2) { /* consecutive frame */
        pending_t *pm = pending_find(pend, f->id);
        uint8_t seq = f->data[xoff] & 0x0F;
        if (pm && seq != (pm->next_seq & 0x0F)) return 0;
        if (pm) pm->next_seq++;
        int chunk = f->dlc - 1 - xoff;
        if (chunk < 0) chunk = 0;
        if (e->stn_seg_rx && !e->headers && pm) {
            int take = chunk;
            if (take > pm->remaining) take = pm->remaining;
            int room = (int)sizeof(pm->seg_buf) - pm->seg_len;
            if (take > room) take = room;
            if (take > 0) {
                memcpy(pm->seg_buf + pm->seg_len, f->data + xoff + 1, (size_t)take);
                pm->seg_len += take;
            }
        } else if (e->headers) {
            print_raw(e, f);
        } else {
            elm_hex(e, seq, 1);
            elm_out(e, e->spaces ? ": " : ":");
            print_bytes(e, f->data + xoff + 1, chunk);
            elm_eol(e);
        }
        if (pm) {
            pm->remaining -= (7 - xoff);
            if (pm->remaining <= 0) {
                if (e->stn_seg_rx && !e->headers) {
                    print_bytes(e, pm->seg_buf, pm->seg_len);
                    elm_eol(e);
                }
                return 1;
            }
        }
        return 0;
    }
    return 0; /* stray flow control */
}

/* Collect and print responses. Returns number of frames printed, or -1 bus error, -2 interrupted. */
static int receive(elm_t *e, const elm_proto_t *p, bool iso, int max_resp)
{
    if (max_resp < 0) return 0;
    pending_t pend[PENDING_MAX] = {0};
    int printed = 0, completed = 0;
    uint32_t deadline = e->io->millis(e->io->ctx) + elm_timeout_ms(e);

    for (;;) {
        elm_frame_t f;
        int r = recv_until(e, &f, deadline);
        if (r == 0) break;
        if (r < 0) {
            if (r == -1) elm_can_close(e);
            return (r == -1 && printed) ? printed : r;
        }
        if (!accept(e, p, &f)) continue;

        bool resp_pending = false;
        if (iso) {
            completed += handle_iso_frame(e, p, &f, pend, &resp_pending);
        } else {
            print_raw(e, &f);
            if (f.dlc >= 4 && (f.data[0] & 0xF0) == 0 && f.data[1] == 0x7F && f.data[3] == 0x78)
                resp_pending = true;
            else
                completed++;
        }
        printed++;
        uint32_t next_dl = e->io->millis(e->io->ctx) + (resp_pending ? RESPONSE_PENDING_MS : elm_timeout_ms(e));
        if (resp_pending || !pending_any(pend) || elm_time_before(deadline, next_dl))
            deadline = next_dl;
        if (max_resp > 0 && completed >= max_resp && !pending_any(pend)) break;
    }
    return printed;
}

/* ---------- protocol search ---------- */

static bool probe(elm_t *e, uint8_t proto)
{
    elm_proto_t p;
    elm_proto_params(e, proto, &p);
    if (ensure_open(e, &p, false)) return false;
    static const uint8_t req[] = {0x01, 0x00};
    elm_frame_t f = {0};
    f.id = p.ext ? 0x18DB33F1u : 0x7DFu;
    f.ext = p.ext;
    f.data[0] = 2;
    memcpy(f.data + 1, req, 2);
    f.dlc = 3;
    if (send(e, &p, &f)) return false;
    uint32_t deadline = e->io->millis(e->io->ctx) + elm_timeout_ms(e);
    elm_frame_t rx;
    while (recv_until(e, &rx, deadline) == 1) {
        if (accept(e, &p, &rx)) return true;
    }
    return false;
}

/* Bus has traffic at this bitrate (listen only, no transmission). */
static bool bus_alive(elm_t *e, uint8_t proto)
{
    elm_proto_t p;
    elm_proto_params(e, proto, &p);
    if (ensure_open(e, &p, true)) return false;
    uint32_t deadline = e->io->millis(e->io->ctx) + SEARCH_LISTEN_MS;
    elm_frame_t rx;
    return recv_until(e, &rx, deadline) == 1;
}

/* Find a CAN protocol that answers 0100. Caller prints SEARCHING... */
bool elm_can_search(elm_t *e)
{
    uint8_t order[5];
    int n = 0;
    static const uint8_t std[] = {6, 8, 7, 9};

    /* Listen first: a live bus tells the bitrate without disturbing it. Never
     * transmit at the other bitrate, not even for an ATSP Ax preference. */
    bool alive500 = bus_alive(e, 6);
    bool alive250 = !alive500 && bus_alive(e, 8);
    uint8_t pref = (e->protocol >= 6 && e->protocol <= 9) ? e->protocol : 0; /* ATSP Ax */
    for (int i = -1; i < 4; i++) {
        uint8_t pr = i < 0 ? pref : std[i];
        if (pr == 0 || (i >= 0 && pr == pref)) continue;
        bool is500 = (pr == 6 || pr == 7);
        if ((alive500 && !is500) || (alive250 && is500)) continue;
        order[n++] = pr;
    }
    for (int i = 0; i < n; i++) {
        if (elm_host_interrupt(e)) return false;
        if (probe(e, order[i])) {
            e->protocol = order[i];
            e->proto_found = true;
            return true;
        }
    }
    elm_can_close(e);
    return false;
}

/* ---------- public ---------- */

void elm_can_request(elm_t *e, const uint8_t *d, size_t n, int max_resp)
{
    elm_proto_t p;
    if (!elm_proto_params(e, e->protocol, &p)) {
        elm_line(e, "UNABLE TO CONNECT");
        return;
    }
    bool iso = p.iso && e->auto_format;
    if (n > (iso ? 4095u : 8u)) {
        elm_line(e, "?");
        return;
    }
    if (ensure_open(e, &p, false)) {
        elm_line(e, "CAN ERROR");
        return;
    }
    /* Flush any stale broadcast frames from RX FIFO before sending our request */
    elm_frame_t stale;
    while (e->io->can_recv(e->io->ctx, &stale, 0) == 1) {}

    int r = transmit(e, &p, iso, d, n);
    if (r == -1) {
        elm_can_close(e); /* reopen (and recover the controller) on the next request */
        elm_line(e, "CAN ERROR");
        return;
    }
    if (r == -3) {
        elm_line(e, "NO DATA"); /* no flow control from the ECU */
        return;
    }
    if (r == 0 && !e->responses) return;
    if (r == 0 && max_resp < 0) { elm_line(e, "OK"); return; }
    if (r == 0) r = receive(e, &p, iso, max_resp);

    if (r == -2) {
        e->discard_next = true;
        elm_line(e, "STOPPED");
    } else if (r == -1) {
        elm_can_close(e);
        elm_line(e, "CAN ERROR");
    } else if (r == 0) {
        elm_line(e, "NO DATA");
    }
}

void elm_can_monitor(elm_t *e)
{
    elm_proto_t p;
    if (!elm_proto_params(e, e->protocol, &p) || ensure_open(e, &p, true)) {
        elm_line(e, "CAN ERROR");
        return;
    }
    for (;;) {
        elm_frame_t f;
        int r = recv_until(e, &f, e->io->millis(e->io->ctx) + 1000);
        if (r == -2) {
            e->discard_next = true;
            return;
        }
        if (r == 1 && (!e->filt_set || accept(e, &p, &f))) print_raw(e, &f);
        if (r == -1) { /* bus off: wait, then reopen the listener */
            if (e->io->delay_ms) e->io->delay_ms(e->io->ctx, 100);
            ensure_open(e, &p, true);
        }
    }
}
