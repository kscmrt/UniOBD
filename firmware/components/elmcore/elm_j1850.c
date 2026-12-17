/*
 * SAE J1850 side of the ELM327 interpreter: PWM 41.6 kbps (protocol 1, Ford,
 * pins 2/10) and VPW 10.4 kbps (protocol 2, GM, pin 2).
 *
 * The driver (elm_io_t j1850_*) works with whole frames: it adds SOF/EOD,
 * does the bit timing and, on PWM, sends the in-frame response (IFR) byte
 * itself, because that must start within microseconds of the frame's end.
 * This layer builds frames (3 header bytes, up to 7 data bytes, CRC-8) and
 * formats the answers like an ELM327.
 */
#include <string.h>

#include "elm_internal.h"

#define J_DATA_MAX 8
#define J_FRAME_MAX 12          /* SAE J1850: header + data + CRC */
#define J_SEARCH_TIMEOUT_MS 300 /* answer to 01 00 during the protocol search */
#define J_RESPONSE_PENDING_MS 5000

static bool available(const elm_t *e)
{
    const elm_io_t *io = e->io;
    return io->j1850_open && io->j1850_send && io->j1850_recv;
}

static uint32_t now_ms(elm_t *e) { return e->io->millis(e->io->ctx); }

/* SAE J1850 CRC-8: polynomial 0x1D, initial 0xFF, result inverted. */
uint8_t elm_j1850_crc(const uint8_t *d, size_t n)
{
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x1D : crc << 1);
    }
    return (uint8_t)~crc;
}

static int open_bus(elm_t *e, uint8_t proto)
{
    if (e->j_is_open && e->j_mode == proto) return 0;
    elm_j1850_close(e);
    if (e->io->j1850_open(e->io->ctx, proto, e->j_node, e->j_ifr) != 0) return -1;
    e->j_is_open = true;
    e->j_mode = proto;
    return 0;
}

void elm_j1850_close(elm_t *e)
{
    if (e->j_is_open && e->io->j1850_close) e->io->j1850_close(e->io->ctx);
    e->j_is_open = false;
}

static size_t build_frame(const elm_t *e, uint8_t proto, const uint8_t *d, size_t n, uint8_t *out)
{
    if (e->header == ELM_HEADER_DEFAULT) {
        out[0] = proto == 1 ? 0x61 : 0x68; /* priority 3, functional, PWM: IFR / VPW: none */
        out[1] = 0x6A;                     /* functional target: legislated OBD request */
        out[2] = e->j_node;
    } else {
        out[0] = (uint8_t)(e->header >> 16);
        out[1] = (uint8_t)(e->header >> 8);
        out[2] = (uint8_t)e->header;
    }
    memcpy(out + 3, d, n);
    out[3 + n] = elm_j1850_crc(out, 3 + n);
    return 4 + n;
}

/* One frame within ms. Length, 0 on timeout, -2 if the host interrupted. */
static int read_frame(elm_t *e, uint8_t *f, uint32_t ms)
{
    uint32_t deadline = now_ms(e) + ms;
    for (;;) {
        if (elm_host_interrupt(e)) return -2;
        uint32_t now = now_ms(e);
        if (!elm_time_before(now, deadline)) return 0;
        uint32_t left = deadline - now;
        int r = e->io->j1850_recv(e->io->ctx, f, J_FRAME_MAX, left < ELM_POLL_SLICE_MS ? left : ELM_POLL_SLICE_MS);
        if (r > 0) return r;
    }
}

static void print_frame(elm_t *e, const uint8_t *f, int n)
{
    bool ok = n >= 2 && elm_j1850_crc(f, (size_t)n - 1) == f[n - 1];
    int from = 0, to = n;
    if (!e->headers) {
        from = n > 3 ? 3 : n; /* header and CRC shown only with headers on */
        to = n - 1;
        if (from > to) from = to;
    }
    for (int i = from; i < to; i++) elm_byte(e, f[i]);
    if (!ok) elm_out(e, "<DATA ERROR");
    elm_eol(e);
}

static bool response_pending(const uint8_t *f, int n) { return n >= 7 && f[3] == 0x7F && f[5] == 0x78; }

/* Send a request and print the answers. Returns the number of answers, -1 if already reported. */
static int exchange(elm_t *e, uint8_t proto, const uint8_t *d, size_t n, int max_resp, uint32_t first_ms, bool quiet)
{
    uint8_t f[J_FRAME_MAX];
    size_t len = build_frame(e, proto, d, n, f);
    if (e->io->j1850_send(e->io->ctx, f, len) != 0) {
        if (!quiet) elm_line(e, "BUS ERROR");
        return -1;
    }
    if (!e->responses) return 0;
    int count = 0;
    uint32_t wait = first_ms;
    for (;;) {
        uint8_t m[J_FRAME_MAX];
        int r = read_frame(e, m, wait);
        if (r == -2) {
            if (!quiet) {
                e->discard_next = true;
                elm_line(e, "STOPPED");
            }
            return -1;
        }
        if (r == 0) break;
        if (quiet) {
            if (r >= 6 && elm_j1850_crc(m, (size_t)r - 1) == m[r - 1] &&
                m[3] == 0x41 && m[4] == 0x00) count++;
            continue;
        }
        print_frame(e, m, r);
        bool pending = response_pending(m, r);
        if (!pending) count++;
        wait = pending ? J_RESPONSE_PENDING_MS : elm_timeout_ms(e);
        if (max_resp > 0 && count >= max_resp && !pending) break;
    }
    return count;
}

bool elm_j1850_search(elm_t *e)
{
    if (!available(e)) return false;
    static const uint8_t pids[2] = {0x01, 0x00};
    uint8_t first = (e->protocol == 2) ? 2 : 1; /* ATSP A2 tries VPW first */
    for (int i = 0; i < 2; i++) {
        uint8_t p = i == 0 ? first : (uint8_t)(3 - first);
        if (elm_host_interrupt(e)) break;
        if (open_bus(e, p) != 0) continue;
        if (exchange(e, p, pids, sizeof(pids), 0, J_SEARCH_TIMEOUT_MS, true) > 0) {
            e->protocol = p;
            e->proto_found = true;
            return true;
        }
        elm_j1850_close(e);
    }
    return false;
}

void elm_j1850_request(elm_t *e, const uint8_t *d, size_t n, int max_resp)
{
    if (!available(e)) {
        elm_line(e, "UNABLE TO CONNECT");
        return;
    }
    if (n == 0 || n > J_DATA_MAX) {
        elm_line(e, "?");
        return;
    }
    if (open_bus(e, e->protocol) != 0) {
        elm_line(e, "BUS ERROR");
        return;
    }
    int r = exchange(e, e->protocol, d, n, max_resp, elm_timeout_ms(e), false);
    if (r == 0 && e->responses) elm_line(e, "NO DATA");
}

void elm_j1850_monitor(elm_t *e)
{
    if (!available(e) || open_bus(e, e->protocol) != 0) {
        elm_line(e, "BUS ERROR");
        return;
    }
    for (;;) {
        uint8_t m[J_FRAME_MAX];
        int r = read_frame(e, m, 1000);
        if (r == -2) {
            e->discard_next = true;
            return;
        }
        if (r > 0) print_frame(e, m, r);
    }
}
