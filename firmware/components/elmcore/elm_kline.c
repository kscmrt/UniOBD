/*
 * K-line side of the ELM327 interpreter: ISO 9141-2 (protocol 3) and
 * ISO 14230-4 KWP2000 with 5-baud (4) or fast (5) initialisation.
 *
 * Message format on the wire: 3 header bytes, up to 7 data bytes, checksum
 * (sum of all bytes mod 256). For KWP the low 6 bits of the first header byte
 * carry the data length; 0 there means a separate length byte follows the
 * header. The line is single wire, so every byte we send comes back to our
 * receiver and is checked (a mismatch means a collision: BUS ERROR).
 *
 * Timing values follow ISO 9141-2 / ISO 14230-2; names match the standards.
 */
#include <string.h>

#include "elm_internal.h"

#define K_BAUD_DEFAULT 10400u
#define K_W5_MS 300          /* bus idle before an init */
#define K_5BAUD_BIT_MS 200   /* one bit of the address byte at 5 baud */
#define K_W1_MS 300          /* end of address byte -> sync byte 0x55 */
#define K_W2W3_MS 100        /* sync -> key bytes (standard: 20 ms, kept lenient) */
#define K_W4_MS 30           /* key byte 2 -> its inverse from the tester (25..50) */
#define K_W4_ACK_MS 100      /* inverse key byte 2 -> inverted address from the ECU */
#define K_TINIL_MS 25        /* fast init: low time */
#define K_TWUP_MS 50         /* fast init: whole wake-up pattern */
#define K_P1_GAP_MS 25       /* longer silence than this ends an ECU message */
#define K_P3_MIN_MS 55       /* end of response -> next request */
#define K_P3_MAX_MS 5000     /* silence after which the ECU drops the session */
#define K_P4_MS 5            /* tester inter-byte time */
#define K_ECHO_MS 20         /* our byte must be back on the receiver within this */
#define K_RESPONSE_PENDING_MS 5000
#define K_DATA_MAX 7
#define K_KWP_DATA_MAX 255
#define K_MSG_MAX 260

static bool available(const elm_t *e)
{
    const elm_io_t *io = e->io;
    return io->kline_open && io->kline_level && io->kline_send && io->kline_recv;
}

static bool is_kwp(uint8_t proto) { return proto == 4 || proto == 5; }

static uint32_t now_ms(elm_t *e) { return e->io->millis(e->io->ctx); }

static void delay(elm_t *e, uint32_t ms)
{
    if (e->io->delay_ms) e->io->delay_ms(e->io->ctx, ms);
}

static uint8_t checksum(const uint8_t *d, size_t n)
{
    uint8_t s = 0;
    for (size_t i = 0; i < n; i++) s = (uint8_t)(s + d[i]);
    return s;
}

static int open_line(elm_t *e)
{
    if (e->io->kline_open(e->io->ctx, e->k_baud ? e->k_baud : K_BAUD_DEFAULT) != 0) return -1;
    e->k_is_open = true;
    return 0;
}

void elm_kline_close(elm_t *e)
{
    if (e->k_is_open && e->io->kline_close) e->io->kline_close(e->io->ctx);
    e->k_is_open = false;
    e->k_session = false;
    e->kw_session = false;
}

static int read_byte(elm_t *e, uint8_t *b, uint32_t ms)
{
    return e->io->kline_recv(e->io->ctx, b, ms) == 1 ? 1 : 0;
}

int elm_kline_rx(elm_t *e, uint8_t *b, uint32_t ms) { return read_byte(e, b, ms); }

int elm_kline_tx(elm_t *e, uint8_t b)
{
    uint8_t echo;
    if (e->io->kline_send(e->io->ctx, b) != 0) return -1;
    if (!read_byte(e, &echo, K_ECHO_MS) || echo != b) return -1;
    e->k_last_ms = now_ms(e);
    return 0;
}

/* Send bytes P4 apart; each must come back unchanged. 0 = ok, -1 = bus error. */
static int write_bytes(elm_t *e, const uint8_t *d, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (i) delay(e, K_P4_MS);
        if (elm_kline_tx(e, d[i])) return -1;
    }
    return 0;
}

/* Header length of a received message (KWP format byte decides). */
static int header_len(uint8_t proto, const uint8_t *m, int n)
{
    if (!is_kwp(proto)) return 3;
    int h = 1 + ((m[0] & 0xC0) ? 2 : 0);
    if ((m[0] & 0x3F) == 0) h++; /* separate length byte */
    return h < n ? h : n;
}

/* Expected total length of a KWP message, or -1 while not yet known. */
static int kwp_total_len(const uint8_t *m, int n)
{
    int h = 1 + ((m[0] & 0xC0) ? 2 : 0);
    int len = m[0] & 0x3F;
    if (len == 0) {
        if (n <= h) return -1;
        len = m[h];
        h++;
    }
    return h + len + 1;
}

/*
 * One ECU message: the first byte within first_ms, then bytes until the KWP
 * length is complete or the line goes quiet. Returns the length, 0 on timeout,
 * -2 if the host interrupted.
 */
static int read_msg(elm_t *e, uint8_t proto, uint8_t *m, uint32_t first_ms)
{
    uint32_t deadline = now_ms(e) + first_ms;
    for (;;) {
        if (elm_host_interrupt(e)) return -2;
        uint32_t now = now_ms(e);
        if (!elm_time_before(now, deadline)) return 0;
        uint32_t left = deadline - now;
        if (read_byte(e, &m[0], left < ELM_POLL_SLICE_MS ? left : ELM_POLL_SLICE_MS)) break;
    }
    int n = 1;
    while (n < K_MSG_MAX) {
        if (is_kwp(proto)) {
            int want = kwp_total_len(m, n);
            if (want > 0 && n >= want) break;
        }
        if (!read_byte(e, &m[n], K_P1_GAP_MS)) break;
        n++;
    }
    e->k_last_ms = now_ms(e);
    return n;
}

/* Request message: header (ATSH or protocol default), data, checksum. */
static size_t build_msg(const elm_t *e, uint8_t proto, const uint8_t *d, size_t n, uint8_t *out)
{
    if (e->header == ELM_HEADER_DEFAULT) {
        static const uint8_t iso[3] = {0x68, 0x6A, 0xF1};
        static const uint8_t kwp[3] = {0xC1, 0x33, 0xF1};
        memcpy(out, is_kwp(proto) ? kwp : iso, 3);
    } else {
        out[0] = (uint8_t)(e->header >> 16);
        out[1] = (uint8_t)(e->header >> 8);
        out[2] = (uint8_t)e->header;
    }
    if (is_kwp(proto)) {
        if (n <= 63) {
            out[0] = (uint8_t)((out[0] & 0xC0) | (n & 0x3F));
            memcpy(out + 3, d, n);
            out[3 + n] = checksum(out, 3 + n);
            return 4 + n;
        }
        out[0] = (uint8_t)(out[0] & 0xC0); /* 0 length bits -> separate length byte */
        out[3] = (uint8_t)n;
        memcpy(out + 4, d, n);
        out[4 + n] = checksum(out, 4 + n);
        return 5 + n;
    }
    memcpy(out + 3, d, n);
    out[3 + n] = checksum(out, 3 + n);
    return 4 + n;
}

static void wait_p3(elm_t *e)
{
    uint32_t since = now_ms(e) - e->k_last_ms;
    if (since < K_P3_MIN_MS) delay(e, K_P3_MIN_MS - since);
}

/* ---------- initialisation ---------- */

/*
 * ISO 9141 / KWP 5-baud init. want: 3, 4, or 0 for either (search).
 * Returns the protocol found (3 or 4), or 0.
 */
int elm_kline_5baud(elm_t *e, uint8_t addr, uint32_t baud, uint8_t kb[2])
{
    const elm_io_t *io = e->io;
    e->k_session = false;
    e->kw_session = false;
    if (io->kline_open(io->ctx, baud) != 0) return -1;
    e->k_is_open = true;
    delay(e, K_W5_MS);

    io->kline_level(io->ctx, true); /* start bit */
    delay(e, K_5BAUD_BIT_MS);
    for (int i = 0; i < 8; i++) {
        io->kline_level(io->ctx, !((addr >> i) & 1));
        delay(e, K_5BAUD_BIT_MS);
    }
    io->kline_level(io->ctx, false); /* stop bit; the ECU answers at its own baud */
    if (io->kline_open(io->ctx, baud) != 0) return -1;

    uint8_t sync;
    if (!read_byte(e, &sync, K_5BAUD_BIT_MS + K_W1_MS + 100) || sync != 0x55) return -1;
    if (!read_byte(e, &kb[0], K_W2W3_MS) || !read_byte(e, &kb[1], K_W2W3_MS)) return -1;
    delay(e, K_W4_MS);
    return 0;
}

static uint8_t init_5baud(elm_t *e, uint8_t want)
{
    uint8_t addr = e->k_iia, kb[2], ack;
    if (elm_kline_5baud(e, addr, e->k_baud ? e->k_baud : K_BAUD_DEFAULT, kb)) return 0;
    uint8_t kb1 = kb[0], kb2 = kb[1];
    uint8_t inv = (uint8_t)~kb2;
    if (write_bytes(e, &inv, 1)) return 0;
    if (!read_byte(e, &ack, K_W4_ACK_MS) || ack != (uint8_t)~addr) return 0;

    e->k_kb[0] = kb1;
    e->k_kb[1] = kb2;
    uint8_t got = (kb2 == 0x8F) ? 4 : 3; /* KWP2000 key byte 2 */
    if (e->k_kw_check) {
        if (got == 3 && !(kb1 == kb2 && (kb1 == 0x08 || kb1 == 0x94))) return 0;
        if (want && want != got) return 0;
    } else if (want) {
        got = want;
    }
    e->k_last_ms = now_ms(e);
    e->k_session = true;
    return got;
}

/* KWP fast init: 25 ms low, 25 ms high, StartCommunication with the current header. */
static bool init_fast(elm_t *e)
{
    const elm_io_t *io = e->io;
    e->kw_session = false;
    if (open_line(e)) return false;
    delay(e, K_W5_MS);
    uint32_t t0 = now_ms(e);
    io->kline_level(io->ctx, true);
    delay(e, K_TINIL_MS);
    io->kline_level(io->ctx, false);
    if (open_line(e)) return false;
    uint32_t elapsed = now_ms(e) - t0;
    if (elapsed < K_TWUP_MS) delay(e, K_TWUP_MS - elapsed);

    static const uint8_t start_comm = 0x81;
    uint8_t msg[3 + K_DATA_MAX + 1];
    size_t n = build_msg(e, 5, &start_comm, 1, msg);
    if (write_bytes(e, msg, n)) return false;

    uint8_t m[K_MSG_MAX];
    int len = read_msg(e, 5, m, elm_timeout_ms(e));
    if (len < 2 || checksum(m, (size_t)len - 1) != m[len - 1]) return false;
    int h = header_len(5, m, len);
    if (h + 3 > len || m[h] != 0xC1) return false; /* positive StartCommunication response */
    e->k_kb[0] = m[h + 1];
    e->k_kb[1] = m[h + 2];
    e->k_session = true;
    return true;
}

static bool init_proto(elm_t *e, uint8_t proto)
{
    e->k_session = false;
    if (proto == 5) return init_fast(e);
    return init_5baud(e, proto) != 0;
}

/* Init with BUS INIT progress text, as the ELM327 does for a fixed protocol. */
static bool init_announced(elm_t *e)
{
    elm_out(e, "BUS INIT: ");
    bool ok = init_proto(e, e->protocol);
    elm_line(e, ok ? "...OK" : "...ERROR");
    return ok;
}

bool elm_kline_init(elm_t *e)
{
    if (!available(e) || e->protocol < 3 || e->protocol > 5) {
        elm_line(e, "?");
        return false;
    }
    return init_announced(e);
}

bool elm_kline_search(elm_t *e)
{
    if (!available(e)) return false;
    uint8_t p = init_5baud(e, 0);
    if (!p && !elm_host_interrupt(e) && init_fast(e)) p = 5;
    if (!p) {
        elm_kline_close(e);
        return false;
    }
    e->protocol = p;
    e->proto_found = true;
    return true;
}

/* ---------- requests ---------- */

static void print_msg(elm_t *e, uint8_t proto, const uint8_t *m, int n)
{
    bool ok = n >= 2 && checksum(m, (size_t)n - 1) == m[n - 1];
    int from = 0, to = n;
    if (!e->headers) {
        from = header_len(proto, m, n);
        to = n - 1; /* checksum shown only with headers on */
        if (from > to) from = to;
    }
    for (int i = from; i < to; i++) elm_byte(e, m[i]);
    if (!ok) elm_out(e, "<DATA ERROR");
    elm_eol(e);
}

static bool response_pending(uint8_t proto, const uint8_t *m, int n)
{
    int h = header_len(proto, m, n);
    return n >= h + 4 && m[h] == 0x7F && m[h + 2] == 0x78;
}

/* Session up and fresh, or re-initialised. False (message printed) if not. */
static bool session_ready(elm_t *e)
{
    if (e->k_session && e->k_is_open && elm_time_before(now_ms(e) - e->k_last_ms, K_P3_MAX_MS))
        return true;
    return init_announced(e);
}

void elm_kline_request(elm_t *e, const uint8_t *d, size_t n, int max_resp)
{
    uint8_t proto = e->protocol;
    if (!available(e)) {
        elm_line(e, "UNABLE TO CONNECT");
        return;
    }
    size_t max_d = is_kwp(proto) ? K_KWP_DATA_MAX : K_DATA_MAX;
    if (n > max_d) {
        elm_line(e, "?");
        return;
    }
    if (!session_ready(e)) return;

    uint8_t msg[4 + K_KWP_DATA_MAX + 1];
    size_t len = build_msg(e, proto, d, n, msg);
    wait_p3(e);
    if (write_bytes(e, msg, len)) {
        e->k_session = false;
        elm_line(e, "BUS ERROR");
        return;
    }
    if (!e->responses) return;

    int count = 0;
    uint32_t wait = elm_timeout_ms(e);
    for (;;) {
        uint8_t m[K_MSG_MAX];
        int r = read_msg(e, proto, m, wait);
        if (r == -2) {
            e->discard_next = true;
            elm_line(e, "STOPPED");
            return;
        }
        if (r == 0) break;
        print_msg(e, proto, m, r);
        bool pending = response_pending(proto, m, r);
        if (!pending) count++;
        wait = pending ? K_RESPONSE_PENDING_MS : elm_timeout_ms(e);
        if (max_resp > 0 && count >= max_resp && !pending) break;
    }
    if (count == 0) elm_line(e, "NO DATA");
}

void elm_kline_monitor(elm_t *e)
{
    if (!available(e) || (!e->k_is_open && open_line(e))) {
        elm_line(e, "BUS ERROR");
        return;
    }
    for (;;) {
        uint8_t m[K_MSG_MAX];
        int r = read_msg(e, e->protocol, m, 1000);
        if (r == -2) {
            e->discard_next = true;
            return;
        }
        if (r > 0) print_msg(e, e->protocol, m, r);
    }
}

/* Keep-alive: the ECU drops the session after P3max of silence. */
void elm_kline_poll(elm_t *e)
{
    if (!e->k_session || !e->k_is_open || e->k_sw == 0) return;
    uint32_t idle = now_ms(e) - e->k_last_ms;
    if (idle < (uint32_t)e->k_sw * 20u) return;
    if (idle >= K_P3_MAX_MS) { /* too late: next request re-initialises */
        e->k_session = false;
        return;
    }

    uint8_t wm[6];
    size_t wn;
    if (e->k_wm_len) {
        memcpy(wm, e->k_wm, e->k_wm_len);
        wn = e->k_wm_len;
    } else if (is_kwp(e->protocol)) {
        static const uint8_t def[] = {0xC1, 0x33, 0xF1, 0x3E}; /* TesterPresent */
        memcpy(wm, def, sizeof(def));
        wn = sizeof(def);
    } else {
        static const uint8_t def[] = {0x68, 0x6A, 0xF1, 0x01, 0x00};
        memcpy(wm, def, sizeof(def));
        wn = sizeof(def);
    }
    uint8_t msg[7];
    memcpy(msg, wm, wn);
    msg[wn] = checksum(wm, wn);
    if (write_bytes(e, msg, wn + 1)) {
        e->k_session = false;
        return;
    }
    uint8_t m[K_MSG_MAX];
    while (read_msg(e, e->protocol, m, elm_timeout_ms(e)) > 0) {
        /* answers to the keep-alive are not shown */
    }
}
