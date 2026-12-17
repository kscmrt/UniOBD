/*
 * Host tests for elmcore with a simulated vehicle.
 * Build and run: see test/host/run.sh
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "elm.h"
#include "elm_internal.h" /* elm_j1850_crc */
#include "kwecu.h"

/* ---------- simulated vehicle ---------- */

#define QMAX 64
static elm_frame_t rxq[QMAX];
static int rx_head, rx_tail;
static elm_frame_t sent[QMAX];
static int sent_n;
static uint32_t now_ms;
static elm_can_cfg_t open_cfg;
static int open_count;
static bool is_open;
static char out[8192];
static size_t out_len;
static bool interrupt_host;

/* vehicle setup */
static uint32_t ecu_bitrate = 500000;
static bool ecu_ext = false;
static bool ecu_present = true;
static bool ecu_long_tx_seen;
static int ecu_pending_78; /* how many 7F xx 78 to send before answering */

static void push(uint32_t id, bool ext, const uint8_t *d, int n)
{
    elm_frame_t f = {.id = id, .ext = ext, .dlc = 8};
    memset(f.data, 0xAA, 8);
    memcpy(f.data, d, n);
    rxq[rx_tail++ % QMAX] = f;
}

static void ecu_on_frame(const elm_frame_t *f)
{
    if (!ecu_present || open_cfg.listen_only || open_cfg.bitrate != ecu_bitrate) return;
    if (f->ext != ecu_ext) return;
    uint32_t resp = ecu_ext ? 0x18DAF110 : 0x7E8;
    bool to_ecu = ecu_ext ? (f->id == 0x18DB33F1 || f->id == 0x18DA10F1) : (f->id == 0x7DF || f->id == 0x7E0);
    if (!to_ecu) return;

    const uint8_t *d = f->data;
    if (d[0] == 0x02 && d[1] == 0x01 && d[2] == 0x00) {
        uint8_t r[] = {0x06, 0x41, 0x00, 0xBE, 0x3F, 0xA8, 0x13};
        push(resp, ecu_ext, r, sizeof(r));
    } else if (d[0] == 0x02 && d[1] == 0x09 && d[2] == 0x02) {
        uint8_t r[] = {0x10, 0x14, 0x49, 0x02, 0x01, 0x31, 0x44, 0x34};
        push(resp, ecu_ext, r, 8);
    } else if (d[0] == 0x30) { /* flow control from tester: send rest of VIN */
        uint8_t c1[] = {0x21, 0x47, 0x50, 0x30, 0x30, 0x52, 0x35, 0x35};
        uint8_t c2[] = {0x22, 0x42, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36};
        push(resp, ecu_ext, c1, 8);
        push(resp, ecu_ext, c2, 8);
    } else if (d[0] == 0x10) { /* long request first frame */
        ecu_long_tx_seen = false;
        uint8_t fc[] = {0x30, 0x00, 0x00};
        push(resp, ecu_ext, fc, 3);
    } else if (d[0] == 0x21) {
        ecu_long_tx_seen = true;
        uint8_t r[] = {0x02, 0x6E, 0xF1};
        push(resp, ecu_ext, r, 3);
    } else if (d[0] == 0x02 && d[1] == 0x14) {
        for (int i = 0; i < ecu_pending_78; i++) {
            uint8_t np[] = {0x03, 0x7F, 0x14, 0x78};
            push(resp, ecu_ext, np, 4);
        }
        uint8_t r[] = {0x01, 0x54};
        push(resp, ecu_ext, r, 2);
    }
}


/* ---------- simulated K-line ECU ---------- */

typedef struct {
    uint8_t b;
    uint32_t at; /* time the byte reaches our receiver */
} kbyte_t;

static kbyte_t kq[256];
static int kq_head, kq_tail;
static int k_proto;           /* 0 = no K-line ECU, 3 = ISO 9141-2, 4 = KWP */
static bool k_fast_ok;        /* KWP ECU also accepts fast init */
static uint8_t k_addr = 0x33; /* 5-baud address the ECU listens to */
static int k_state;           /* 0 idle, 1 waiting for ~KB2, 2 session, 3 waiting StartComm */
static uint8_t k_rx[64];      /* bytes from the tester since the last ECU answer */
static int k_rx_n;
static uint8_t k_last_req[16]; /* last complete request frame from the tester */
static int k_last_req_n;
static int k_keepalives, k_inits, k_pending_78;
static uint32_t k_edge_t[16];
static bool k_edge_low[16];
static int k_edges;
static bool k_is_open_sim;

/* VAG KW1281 module (1998 Passat engine: address 01, 9600 baud) */
static kwecu_t kw;
static bool kw_present;
static void kw_push(void *c, uint8_t b, uint32_t at);

static uint8_t sum8(const uint8_t *d, int n)
{
    uint8_t s = 0;
    for (int i = 0; i < n; i++) s = (uint8_t)(s + d[i]);
    return s;
}

static void k_push(uint8_t b, uint32_t at) { kq[kq_tail++ % 256] = (kbyte_t){b, at}; }

/* ECU message: header, data, checksum; bytes 1 ms apart starting at 'at'. */
static uint32_t k_reply(const uint8_t *hdr, int hn, const uint8_t *d, int dn, uint32_t at)
{
    uint8_t m[64];
    memcpy(m, hdr, hn);
    memcpy(m + hn, d, dn);
    m[hn + dn] = sum8(m, hn + dn);
    for (int i = 0; i <= hn + dn; i++) k_push(m[i], at + i);
    return at + hn + dn + 1;
}

static uint32_t k_answer(const uint8_t *d, int dn, uint32_t at)
{
    if (k_proto == 3) {
        static const uint8_t h[] = {0x48, 0x6B, 0x10};
        return k_reply(h, 3, d, dn, at);
    }
    if (dn > 63) return at;
    uint8_t h[] = {(uint8_t)(0x80 | dn), 0xF1, 0x10};
    return k_reply(h, 3, d, dn, at);
}

/* A complete request frame from the tester. */
static void k_ecu_frame(void)
{
    const uint8_t *m = k_rx;
    int n = k_rx_n;
    memcpy(k_last_req, m, n);
    k_last_req_n = n;
    if (n < 4 || sum8(m, n - 1) != m[n - 1]) return;
    const uint8_t *d = m + 3;
    int dn = n - 4;
    uint32_t t = now_ms + 25; /* P2 */
    if (k_state == 3) {
        if (dn == 1 && d[0] == 0x81) {
            static const uint8_t r[] = {0xC1, 0xEF, 0x8F};
            k_answer(r, 3, t);
            k_state = 2;
            k_inits++;
        }
        return;
    }
    if (k_state != 2) return;
    if (dn == 2 && d[0] == 0x01 && d[1] == 0x00) {
        static const uint8_t r[] = {0x41, 0x00, 0xBE, 0x3F, 0xB8, 0x13};
        k_answer(r, 6, t);
    } else if (dn == 1 && d[0] == 0x3E) {
        static const uint8_t r[] = {0x7E};
        k_answer(r, 1, t);
        k_keepalives++;
    } else if (dn == 2 && d[0] == 0x09 && d[1] == 0x02) { /* VIN as several messages */
        static const uint8_t r1[] = {0x49, 0x02, 0x01, 0x00, 0x00, 0x00, 0x31};
        static const uint8_t r2[] = {0x49, 0x02, 0x02, 0x44, 0x34, 0x47, 0x50};
        t = k_answer(r1, 7, t);
        k_answer(r2, 7, t + 30);
    } else if (dn == 2 && d[0] == 0x21 && d[1] == 0x01) { /* KWP long answer, length byte */
        uint8_t m2[64] = {0x80, 0xF1, 0x10, 0x0A, 0x61, 0x01};
        for (int i = 0; i < 8; i++) m2[6 + i] = (uint8_t)(0x10 + i);
        m2[14] = sum8(m2, 14);
        for (int i = 0; i < 15; i++) k_push(m2[i], t + i);
    } else if (dn == 2 && d[0] == 0x14) {
        for (int i = 0; i < k_pending_78; i++) {
            static const uint8_t np[] = {0x7F, 0x14, 0x78};
            t = k_answer(np, 3, t) + 1000;
        }
        static const uint8_t r[] = {0x54};
        k_answer(r, 1, t);
    } else if (dn == 2 && d[0] == 0x01 && d[1] == 0x0D) { /* corrupt checksum */
        uint8_t r[] = {0x48, 0x6B, 0x10, 0x41, 0x0D, 0x00, 0x00};
        for (int i = 0; i < 7; i++) k_push(r[i], t + i);
    }
}

/* Level at time t from the recorded edges (high before the first edge). */
static bool k_low_at(uint32_t t)
{
    bool low = false;
    for (int i = 0; i < k_edges; i++)
        if (k_edge_t[i] <= t) low = k_edge_low[i];
    return low;
}

static int io_k_open(void *c, uint32_t baud)
{
    (void)c;
    kq_head = kq_tail = 0;
    k_is_open_sim = true;
    if (k_edges >= 2 && k_edge_low[0]) {
        uint32_t t0 = k_edge_t[0];
        uint32_t lowlen = k_edge_t[1] - t0;
        if (lowlen >= 20 && lowlen <= 30 && k_edges == 2) { /* fast init wake-up */
            if (k_proto == 4 && k_fast_ok) k_state = 3;
        } else { /* 5-baud address: sample the middle of each bit */
            uint8_t a = 0;
            for (int i = 0; i < 8; i++)
                if (!k_low_at(t0 + 200 * (i + 1) + 100)) a |= (uint8_t)(1 << i);
            if (kw_present && a == kw.addr) {
                if (baud == kw.baud) kwecu_wake(&kw, now_ms);
                else k_push(0x00, now_ms + 260); /* sync byte at another baud: garbage */
            } else if (k_proto && a == k_addr && baud == 10400) {
                uint32_t t = now_ms + 200 + 100; /* stop bit, W1 */
                k_push(0x55, t);
                k_push(k_proto == 4 ? 0xEF : 0x08, t + 10);
                k_push(k_proto == 4 ? 0x8F : 0x08, t + 20);
                k_state = 1;
            }
        }
    }
    k_edges = 0;
    k_rx_n = 0;
    return 0;
}

static void io_k_close(void *c) { (void)c; k_is_open_sim = false; k_state = 0; }

static void io_k_level(void *c, bool low)
{
    (void)c;
    if (k_edges < 16) {
        k_edge_t[k_edges] = now_ms;
        k_edge_low[k_edges++] = low;
    }
}

static void kw_push(void *c, uint8_t b, uint32_t at) { (void)c; k_push(b, at); }

static int io_k_send(void *c, uint8_t b)
{
    (void)c;
    k_push(b, now_ms + 1); /* echo */
    if (kw_present && kw.state) {
        kwecu_byte(&kw, b, now_ms);
        return 0;
    }
    if (k_state == 1) {
        uint8_t kb2 = k_proto == 4 ? 0x8F : 0x08;
        if (b == (uint8_t)~kb2) {
            k_push((uint8_t)~k_addr, now_ms + 30);
            k_state = 2;
            k_inits++;
        }
        return 0;
    }
    if (k_rx_n < 64) k_rx[k_rx_n++] = b;
    return 0;
}

static int io_k_recv(void *c, uint8_t *b, uint32_t t)
{
    (void)c;
    if (kq_head == kq_tail && k_rx_n) { /* tester went quiet: request complete */
        k_ecu_frame();
        k_rx_n = 0;
    }
    if (kq_head != kq_tail && kq[kq_head % 256].at <= now_ms + t) {
        kbyte_t k = kq[kq_head++ % 256];
        if (k.at > now_ms) now_ms = k.at;
        *b = k.b;
        return 1;
    }
    now_ms += t;
    return 0;
}

/* ---------- io callbacks ---------- */

/* ---------- simulated J1850 bus (frame level) ---------- */

static int j_ecu_mode;          /* 0 none, 1 PWM ECU, 2 VPW ECU */
static int j_open_mode;         /* what the driver was opened for */
static uint8_t j_open_node, j_open_ifr;
static uint8_t j_last[16];      /* last frame sent by the tester */
static int j_last_n, j_sent;
static uint8_t j_q[4][16];
static int j_q_len[4], j_q_n, j_q_head;
static int j_pending_78;

static void j_answer(const uint8_t *d, int n)
{
    uint8_t *f = j_q[j_q_n % 4];
    f[0] = j_ecu_mode == 1 ? 0x41 : 0x48;
    f[1] = 0x6B;
    f[2] = 0x10;
    memcpy(f + 3, d, n);
    f[3 + n] = elm_j1850_crc(f, 3 + n);
    j_q_len[j_q_n++ % 4] = 4 + n;
}

static int io_j_open(void *c, uint8_t mode, uint8_t node, uint8_t ifr)
{
    (void)c;
    j_open_mode = mode;
    j_open_node = node;
    j_open_ifr = ifr;
    j_q_n = j_q_head = 0;
    return 0;
}

static void io_j_close(void *c) { (void)c; j_open_mode = 0; }

static int io_j_send(void *c, const uint8_t *f, size_t n)
{
    (void)c;
    memcpy(j_last, f, n);
    j_last_n = (int)n;
    j_sent++;
    if (j_ecu_mode == 0 || j_ecu_mode != j_open_mode || elm_j1850_crc(f, n - 1) != f[n - 1]) return 0;
    const uint8_t *d = f + 3;
    if (d[0] == 0x01 && d[1] == 0x00) {
        const uint8_t a[6] = {0x41, 0x00, 0xBE, 0x1F, 0xB8, 0x10};
        j_answer(a, 6);
    } else if (d[0] == 0x01 && d[1] == 0x0C) {
        const uint8_t a[4] = {0x41, 0x0C, 0x1A, 0xF8};
        j_answer(a, 4);
    } else if (d[0] == 0x03) {
        if (j_pending_78-- > 0) {
            const uint8_t p[3] = {0x7F, 0x03, 0x78};
            j_answer(p, 3);
        }
        const uint8_t a[7] = {0x43, 0x01, 0x71, 0x04, 0x20, 0x00, 0x00};
        j_answer(a, 7);
    }
    return 0;
}

static int io_j_recv(void *c, uint8_t *f, size_t max, uint32_t t)
{
    (void)c;
    if (j_q_head < j_q_n) {
        int n = j_q_len[j_q_head % 4];
        memcpy(f, j_q[j_q_head++ % 4], n < (int)max ? n : max);
        now_ms += 5;
        return n;
    }
    now_ms += t;
    return 0;
}

static void io_write(void *c, const char *s, size_t n)
{
    (void)c;
    memcpy(out + out_len, s, n);
    out_len += n;
    out[out_len] = 0;
}
static bool io_host_pending(void *c) { (void)c; return interrupt_host; }
static int io_can_open(void *c, const elm_can_cfg_t *cfg)
{
    (void)c;
    open_cfg = *cfg;
    open_count++;
    is_open = true;
    rx_head = rx_tail = 0;
    return 0;
}
static void io_can_close(void *c) { (void)c; is_open = false; }
static int io_can_send(void *c, const elm_frame_t *f)
{
    (void)c;
    if (!is_open) return -1;
    sent[sent_n++ % QMAX] = *f;
    ecu_on_frame(f);
    return 0;
}
static int io_can_recv(void *c, elm_frame_t *f, uint32_t t)
{
    (void)c;
    if (rx_head != rx_tail) {
        *f = rxq[rx_head++ % QMAX];
        now_ms += 1;
        return 1;
    }
    now_ms += t;
    return 0;
}
static uint32_t io_millis(void *c) { (void)c; return now_ms; }
static void io_delay(void *c, uint32_t ms) { (void)c; now_ms += ms; }
static uint16_t io_batt(void *c) { (void)c; return 12460; }

static const elm_io_t io = {
    .write = io_write, .host_pending = io_host_pending, .can_open = io_can_open,
    .can_close = io_can_close, .can_send = io_can_send, .can_recv = io_can_recv,
    .millis = io_millis, .delay_ms = io_delay, .battery_mv = io_batt,
    .kline_open = io_k_open, .kline_close = io_k_close, .kline_level = io_k_level,
    .kline_send = io_k_send, .kline_recv = io_k_recv,
    .j1850_open = io_j_open, .j1850_close = io_j_close, .j1850_send = io_j_send, .j1850_recv = io_j_recv,
};

/* ---------- test helpers ---------- */

static elm_t elm;
static int failures, checks;

static void reset_vehicle(void)
{
    ecu_bitrate = 500000;
    ecu_ext = false;
    ecu_present = true;
    ecu_pending_78 = 0;
    interrupt_host = false;
    sent_n = 0;
    open_count = 0;
    k_proto = 0;
    k_fast_ok = false;
    k_addr = 0x33;
    k_state = 0;
    k_rx_n = k_last_req_n = 0;
    k_keepalives = k_inits = k_pending_78 = 0;
    k_edges = 0;
    kq_head = kq_tail = 0;
    kw_present = false;
    memset(&kw, 0, sizeof(kw));
    j_ecu_mode = j_open_mode = 0;
    j_last_n = j_sent = j_q_n = j_q_head = j_pending_78 = 0;
}

static const char *cmd(const char *s)
{
    out_len = 0;
    out[0] = 0;
    elm_input(&elm, (const uint8_t *)s, strlen(s));
    return out;
}

static void show(const char *s)
{
    for (; *s; s++) {
        if (*s == '\r') fputs("\\r", stderr);
        else if (*s == '\n') fputs("\\n", stderr);
        else fputc(*s, stderr);
    }
}

#define EXPECT_EQ(got, want)                                                  \
    do {                                                                      \
        checks++;                                                             \
        const char *g_ = (got), *w_ = (want);                                 \
        if (strcmp(g_, w_) != 0) {                                            \
            failures++;                                                       \
            fprintf(stderr, "FAIL %s:%d\n  got:  ", __FILE__, __LINE__);      \
            show(g_);                                                         \
            fprintf(stderr, "\n  want: ");                                    \
            show(w_);                                                         \
            fprintf(stderr, "\n");                                            \
        }                                                                     \
    } while (0)

#define EXPECT(cond)                                                          \
    do {                                                                      \
        checks++;                                                             \
        if (!(cond)) {                                                        \
            failures++;                                                       \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
        }                                                                     \
    } while (0)

static void fresh(void)
{
    reset_vehicle();
    elm_init(&elm, &io);
    cmd("ATE0\r");
}

/* ---------- tests ---------- */

static void test_identity(void)
{
    reset_vehicle();
    elm_init(&elm, &io);
    EXPECT_EQ(cmd("ATZ\r"), "ATZ\r\r\rELM327 v1.5\r\r>");
    EXPECT_EQ(cmd("ATE0\r"), "ATE0\rOK\r\r>");
    EXPECT_EQ(cmd("ATI\r"), "ELM327 v1.5\r\r>");
    EXPECT_EQ(cmd("at rv\r"), "12.5V\r\r>");
    EXPECT_EQ(cmd("ATL1\r"), "OK\r\n\r\n>");
    EXPECT_EQ(cmd("ATL0\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATXYZ\r"), "?\r\r>");
    EXPECT_EQ(cmd("ATDP\r"), "AUTO\r\r>");
}

static void test_search_and_pid(void)
{
    fresh();
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 3F A8 13 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A6\r\r>");
    EXPECT_EQ(cmd("ATDP\r"), "AUTO, ISO 15765-4 (CAN 11/500)\r\r>");
    EXPECT(open_cfg.bus == ELM_BUS_HS);
    EXPECT_EQ(cmd("ATH1\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "7E8 06 41 00 BE 3F A8 13 \r\r>");
    EXPECT_EQ(cmd("ATS0\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "7E8064100BE3FA813\r\r>");
    /* empty line repeats last command */
    EXPECT_EQ(cmd("\r"), "7E8064100BE3FA813\r\r>");
}

static void test_search_29bit_250k(void)
{
    fresh();
    ecu_bitrate = 250000;
    ecu_ext = true;
    EXPECT_EQ(cmd("ATH1\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r18 DA F1 10 06 41 00 BE 3F A8 13 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A9\r\r>");
}

static void test_no_data(void)
{
    fresh();
    EXPECT_EQ(cmd("ATSP6\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0105\r"), "NO DATA\r\r>");
    fresh();
    ecu_present = false;
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\rUNABLE TO CONNECT\r\r>");
}

static void test_multiframe_rx(void)
{
    fresh();
    cmd("ATSP6\r");
    EXPECT_EQ(cmd("0902\r"),
              "014\r0: 49 02 01 31 44 34 \r1: 47 50 30 30 52 35 35 \r2: 42 31 32 33 34 35 36 \r\r>");
    /* flow control went to 7E0 */
    EXPECT(sent[1].id == 0x7E0 && sent[1].data[0] == 0x30 && sent[1].dlc == 8);
    cmd("ATH1\r");
    EXPECT_EQ(cmd("0902\r"),
              "7E8 10 14 49 02 01 31 44 34 \r7E8 21 47 50 30 30 52 35 35 \r7E8 22 42 31 32 33 34 35 36 \r\r>");
}

static void test_multiframe_tx(void)
{
    fresh();
    cmd("ATSP6\r");
    cmd("ATSH7E0\r");
    /* 9-byte WriteDataByIdentifier: needs FF + CF */
    EXPECT_EQ(cmd("2EF19001020304050607\r"), "6E F1 \r\r>");
    EXPECT(sent[0].data[0] == 0x10 && sent[0].data[1] == 0x0A && sent[0].id == 0x7E0);
    EXPECT(sent[1].data[0] == 0x21 && sent[1].data[1] == 0x04);
    EXPECT(ecu_long_tx_seen);
}

static void test_response_count(void)
{
    fresh();
    cmd("ATSP6\r");
    uint32_t t0 = now_ms;
    EXPECT_EQ(cmd("01001\r"), "41 00 BE 3F A8 13 \r\r>");
    EXPECT(now_ms - t0 < 50); /* returned without waiting the full timeout */
}

static void test_response_pending(void)
{
    fresh();
    cmd("ATSP6\r");
    cmd("ATST19\r"); /* 100 ms; pending answers arrive after */
    ecu_pending_78 = 2;
    EXPECT_EQ(cmd("14FF\r"), "7F 14 78 \r7F 14 78 \r54 \r\r>");
}

static void test_bus_routing(void)
{
    fresh();
    cmd("ATSP6\r");
    cmd("0100\r");
    EXPECT(open_cfg.bus == ELM_BUS_HS && open_cfg.bitrate == 500000);

    /* Fiat B-CAN: USER2, 50 kbps -> pins 1/9 */
    cmd("ATSPC\r");
    cmd("0100\r");
    EXPECT(open_cfg.bus == ELM_BUS_FT && open_cfg.bitrate == 50000);

    /* Ford MS-CAN via ATPB: 11-bit, variable DLC, ISO 15765, 125 kbps -> pins 3/11 */
    EXPECT_EQ(cmd("ATPBC104\r"), "OK\r\r>");
    cmd("ATSPB\r");
    cmd("0100\r");
    EXPECT(open_cfg.bus == ELM_BUS_MS && open_cfg.bitrate == 125000);

    /* manual override */
    EXPECT_EQ(cmd("ATBUS1\r"), "OK\r\r>");
    cmd("0100\r");
    EXPECT(open_cfg.bus == ELM_BUS_HS && open_cfg.bitrate == 125000);
    EXPECT_EQ(cmd("ATBUS4\r"), "?\r\r>");
}

static void test_user_protocol_raw(void)
{
    fresh();
    ecu_bitrate = 125000;
    cmd("ATPBC104\r");
    cmd("ATSPB\r");
    cmd("ATSH7E0\r");
    cmd("ATCRA7E8\r");
    cmd("ATCAF0\r");
    /* raw mode: bytes go out as typed, PCI included by the app */
    EXPECT_EQ(cmd("020100\r"), "06 41 00 BE 3F A8 13 AA \r\r>");
    EXPECT(sent[0].dlc == 3); /* variable DLC: no padding */
}

static void test_filters(void)
{
    fresh();
    cmd("ATSP6\r");
    cmd("ATCRA7EX\r");
    EXPECT_EQ(cmd("0100\r"), "41 00 BE 3F A8 13 \r\r>");
    cmd("ATCRA7E9\r");
    EXPECT_EQ(cmd("0100\r"), "NO DATA\r\r>");
    cmd("ATAR\r");
    EXPECT_EQ(cmd("0100\r"), "41 00 BE 3F A8 13 \r\r>");
}

static void test_interrupt(void)
{
    fresh();
    cmd("ATSP6\r");
    interrupt_host = true;
    EXPECT_EQ(cmd("0105\r"), "STOPPED\r\r>");
    interrupt_host = false;
    /* the interrupting byte is swallowed, next command works */
    EXPECT_EQ(cmd("\rATI\r"), "ELM327 v1.5\r\r>");
}

static void test_flow_control_user(void)
{
    fresh();
    cmd("ATSP6\r");
    cmd("ATFCSH7E0\r");
    cmd("ATFCSD300008\r");
    EXPECT_EQ(cmd("ATFCSM1\r"), "OK\r\r>");
    cmd("0902\r");
    EXPECT(sent[1].id == 0x7E0 && sent[1].data[0] == 0x30 && sent[1].data[2] == 0x08);
}


/* ---------- K-line ---------- */

static void k_only_vehicle(int proto)
{
    fresh();
    ecu_present = false; /* no CAN */
    k_proto = proto;
}

static bool last_req_is(const uint8_t *want, int n)
{
    return k_last_req_n == n && memcmp(k_last_req, want, n) == 0;
}

static void test_kline_iso9141(void)
{
    k_only_vehicle(3);
    EXPECT_EQ(cmd("ATSP3\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "BUS INIT: ...OK\r41 00 BE 3F B8 13 \r\r>");
    static const uint8_t req[] = {0x68, 0x6A, 0xF1, 0x01, 0x00, 0xC4};
    EXPECT(last_req_is(req, 6));
    EXPECT(k_inits == 1);
    /* session kept: no second init */
    EXPECT_EQ(cmd("0100\r"), "41 00 BE 3F B8 13 \r\r>");
    EXPECT(k_inits == 1);
    EXPECT_EQ(cmd("ATH1\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "48 6B 10 41 00 BE 3F B8 13 CC \r\r>");
    EXPECT_EQ(cmd("ATKW\r"), "1:08 2:08\r\r>");
    cmd("ATH0\r");
    /* several messages for one request */
    EXPECT_EQ(cmd("0902\r"), "49 02 01 00 00 00 31 \r49 02 02 44 34 47 50 \r\r>");
    /* bad checksum is shown, flagged */
    EXPECT_EQ(cmd("010D\r"), "41 0D 00 <DATA ERROR\r\r>");
}

static void test_kline_search(void)
{
    k_only_vehicle(3);
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 3F B8 13 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A3\r\r>");
    EXPECT_EQ(cmd("ATDP\r"), "AUTO, ISO 9141-2\r\r>");

    k_only_vehicle(4);
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 3F B8 13 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A4\r\r>");

    k_only_vehicle(4);
    k_addr = 0x10; /* ignores 5-baud at 33: found by fast init */
    k_fast_ok = true;
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 3F B8 13 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A5\r\r>");

    k_only_vehicle(0);
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\rUNABLE TO CONNECT\r\r>");
}

static void test_kline_kwp_fast(void)
{
    k_only_vehicle(4);
    k_fast_ok = true;
    cmd("ATSP5\r");
    EXPECT_EQ(cmd("0100\r"), "BUS INIT: ...OK\r41 00 BE 3F B8 13 \r\r>");
    static const uint8_t req[] = {0xC2, 0x33, 0xF1, 0x01, 0x00, 0xE7}; /* length in format byte */
    EXPECT(last_req_is(req, 6));
    EXPECT_EQ(cmd("ATKW\r"), "1:EF 2:8F\r\r>");
    cmd("ATH1\r");
    EXPECT_EQ(cmd("0100\r"), "86 F1 10 41 00 BE 3F B8 13 90 \r\r>");
    cmd("ATH0\r");
    /* separate length byte */
    EXPECT_EQ(cmd("2101\r"), "61 01 10 11 12 13 14 15 16 17 \r\r>");
    /* user header */
    cmd("ATSH8110F1\r");
    cmd("0100\r");
    static const uint8_t req2[] = {0x82, 0x10, 0xF1, 0x01, 0x00, 0x84};
    EXPECT(last_req_is(req2, 6));
}

static void test_kline_keepalive(void)
{
    k_only_vehicle(4);
    k_fast_ok = true;
    cmd("ATSP5\r");
    cmd("0100\r");
    now_ms += 3000;
    elm_poll(&elm);
    EXPECT(k_keepalives == 1);
    EXPECT_EQ(cmd("0100\r"), "41 00 BE 3F B8 13 \r\r>"); /* no re-init */
    EXPECT(k_inits == 1);
    /* keep-alive off: session expires, next request re-initialises */
    cmd("ATSW00\r");
    now_ms += 6000;
    elm_poll(&elm);
    EXPECT(k_keepalives == 1);
    EXPECT_EQ(cmd("0100\r"), "BUS INIT: ...OK\r41 00 BE 3F B8 13 \r\r>");
    EXPECT(k_inits == 2);
}

static void test_kline_misc(void)
{
    k_only_vehicle(3);
    cmd("ATSP3\r");
    EXPECT_EQ(cmd("ATIIA10\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "BUS INIT: ...ERROR\r\r>");
    cmd("ATIIA33\r");
    EXPECT_EQ(cmd("ATSI\r"), "BUS INIT: ...OK\r\r>");
    EXPECT_EQ(cmd("ATFI\r"), "?\r\r>");
    EXPECT_EQ(cmd("0100000000000000\r"), "?\r\r>"); /* more than 7 data bytes */
    k_pending_78 = 2;
    EXPECT_EQ(cmd("14FF\r"), "7F 14 78 \r7F 14 78 \r54 \r\r>");
    EXPECT_EQ(cmd("ATIB96\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATIB11\r"), "?\r\r>");
    EXPECT_EQ(cmd("ATWM686AF10100\r"), "OK\r\r>");
}


/* ---------- VAG KW1281 ---------- */

static void kw_vehicle(void)
{
    fresh();
    ecu_present = false;
    kw_present = true;
    kw.addr = 0x01;
    kw.baud = 9600;
    kw.ident[0] = "3B0907551AA 1.8L R4/5VT";
    kw.ident[1] = " G   0001";
    kw.ident_n = 2;
    kw.dtc[0] = 0x0203; /* 00515 camshaft sensor */
    kw.dtc_el[0] = 0x23;
    kw.dtc[1] = 0x4073; /* 16499 */
    kw.dtc_el[1] = 0x24;
    kw.dtc_n = 2;
    kw.push = kw_push;
}

static void test_kw1281(void)
{
    kw_vehicle();
    EXPECT_EQ(cmd("VWD\r"), "NOT CONNECTED\r\r>");
    /* 10400 first, garbage sync; then 9600 works */
    EXPECT_EQ(cmd("VWC01\r"), "KW1281 9600\rID 3B0907551AA 1.8L R4/5VT\rID  G   0001\r\r>");
    EXPECT_EQ(cmd("VWD\r"), "DTC 0203 23\rDTC 4073 24\r\r>");
    const char *g = cmd("VWG01\r");
    EXPECT(strncmp(g, "GRP 01 01 C8 ", 13) == 0);
    EXPECT(kw.groups_read == 1);
    EXPECT_EQ(cmd("VWG3F\r"), "NO DATA\r\r>");
    g = cmd("VWB29 04\r"); /* raw block; byte 3 is live rpm */
    EXPECT(strncmp(g, "BLK E7 01 C8 ", 13) == 0 && strcmp(g + 15, " 06 64 8C 05 0A B7 05 0A 7A\r\r>") == 0);
    /* idle: ACK ping-pong keeps the session */
    int pings = kw.pings;
    now_ms += 300;
    elm_poll(&elm);
    EXPECT(kw.pings == pings + 1);
    EXPECT_EQ(cmd("VWX\r"), "OK\r\r>");
    EXPECT(kw.clears == 1);
    EXPECT_EQ(cmd("VWD\r"), "NO DTC\r\r>");
    /* login, recode, adaptation */
    EXPECT_EQ(cmd("VWL 1122\r"), "OK\r\r>");
    EXPECT_EQ(cmd("VWL 9999\r"), "NAK\r\r>");
    EXPECT_EQ(cmd("VWR 0042\r"), "ID CODE\rOK\r\r>");
    EXPECT_EQ(cmd("VWAR 01\r"), "ADP 01 000A\r\r>");
    EXPECT_EQ(cmd("VWAT 01 0014\r"), "ADP 01 0014\r\r>");
    EXPECT_EQ(cmd("VWAS 01 0014\r"), "ADP 01 0014\r\r>");
    EXPECT_EQ(cmd("VWE\r"), "OK\r\r>");
    EXPECT(kw.state == 0);
    EXPECT_EQ(cmd("VWD\r"), "NOT CONNECTED\r\r>");
    /* nobody at address 03 */
    EXPECT_EQ(cmd("VWC03\r"), "NO RESPONSE\r\r>");
    EXPECT_EQ(cmd("VWC\r"), "?\r\r>");
    EXPECT_EQ(cmd("VWA\r"), "?\r\r>");
    EXPECT_EQ(cmd("VWQ\r"), "?\r\r>");
}

/* ---------- SAE J1850 ---------- */

static void j_vehicle(int mode)
{
    fresh();
    ecu_present = false;
    j_ecu_mode = mode;
}

static void test_j1850_crc(void)
{
    const uint8_t check[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT(elm_j1850_crc(check, 9) == 0x4B); /* CRC-8/SAE-J1850 check value */
}

static void test_j1850_pwm(void)
{
    j_vehicle(1);
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 1F B8 10 \r\r>");
    EXPECT_EQ(cmd("ATDPN\r"), "A1\r\r>");
    EXPECT_EQ(cmd("ATDP\r"), "AUTO, SAE J1850 PWM\r\r>");
    EXPECT(j_open_mode == 1 && j_open_node == 0xF1 && j_open_ifr == 1);
    EXPECT(j_last_n == 6 && j_last[0] == 0x61 && j_last[1] == 0x6A && j_last[2] == 0xF1);
    EXPECT(elm_j1850_crc(j_last, 5) == j_last[5]);
    EXPECT_EQ(cmd("ATH1\r"), "OK\r\r>");
    const char *r = cmd("010C\r");
    EXPECT(strncmp(r, "41 6B 10 41 0C 1A F8 ", 21) == 0 && strlen(r) == 21 + 3 + 3);
    EXPECT_EQ(cmd("ATH0\r"), "OK\r\r>");
    EXPECT_EQ(cmd("03\r"), "43 01 71 04 20 00 00 \r\r>");
    j_pending_78 = 1;
    EXPECT_EQ(cmd("03\r"), "7F 03 78 \r43 01 71 04 20 00 00 \r\r>");
    EXPECT_EQ(cmd("0105\r"), "NO DATA\r\r>");
    /* own header, tester address, IFR setting */
    EXPECT_EQ(cmd("ATSHC410F5\r"), "OK\r\r>");
    cmd("0100\r");
    EXPECT(j_last[0] == 0xC4 && j_last[1] == 0x10 && j_last[2] == 0xF5);
    EXPECT_EQ(cmd("ATD\r"), "OK\r\r>");
    cmd("ATE0\r"); /* ATD turns echo back on */
    EXPECT_EQ(cmd("ATTAF2\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATIFR2\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATIFRH\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATIFR3\r"), "?\r\r>");
    EXPECT_EQ(cmd("ATSP1\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "41 00 BE 1F B8 10 \r\r>");
    EXPECT(j_last[2] == 0xF2 && j_open_node == 0xF2 && j_open_ifr == 2);
    EXPECT_EQ(cmd("01020304050607\r"), "NO DATA\r\r>");
    EXPECT_EQ(cmd("010203040506070809\r"), "?\r\r>");
}

static void test_j1850_vpw(void)
{
    j_vehicle(2);
    EXPECT_EQ(cmd("ATH1\r"), "OK\r\r>");
    const char *r = cmd("0100\r");
    EXPECT(strncmp(r, "SEARCHING...\r48 6B 10 41 00 BE 1F B8 10 ", 39) == 0);
    EXPECT_EQ(cmd("ATDPN\r"), "A2\r\r>");
    EXPECT(j_last[0] == 0x68 && j_last[1] == 0x6A && j_last[2] == 0xF1);
    /* ATSP A2: VPW tried first, PWM not opened */
    j_vehicle(2);
    EXPECT_EQ(cmd("ATSPA2\r"), "OK\r\r>");
    int sent = j_sent;
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 1F B8 10 \r\r>");
    EXPECT(j_sent == sent + 2);
    /* a PWM-only car does not answer on VPW */
    j_vehicle(1);
    EXPECT_EQ(cmd("ATSP2\r"), "OK\r\r>");
    EXPECT_EQ(cmd("0100\r"), "NO DATA\r\r>");
    /* CAN car: J1850 is not tried */
    fresh();
    sent = j_sent;
    EXPECT_EQ(cmd("0100\r"), "SEARCHING...\r41 00 BE 3F A8 13 \r\r>");
    EXPECT(j_sent == sent);
}

static void test_stn(void)
{
    fresh();
    EXPECT_EQ(cmd("STI\r"), "STN1170 v4.2.0\r\r>");
    EXPECT_EQ(cmd("STDI\r"), "UniOBD Rev A (ESP32)\r\r>");
    EXPECT_EQ(cmd("STP 33\r"), "OK\r\r>");
    EXPECT_EQ(cmd("STPR\r"), "33\r\r>");
    EXPECT_EQ(cmd("STP 53\r"), "OK\r\r>");
    EXPECT(elm.bus_override == ELM_BUS_MS && elm_bus_for_bitrate(125000) == ELM_BUS_MS);
    EXPECT_EQ(cmd("STPR\r"), "53\r\r>");
    EXPECT_EQ(cmd("STP 63\r"), "OK\r\r>");
    EXPECT_EQ(cmd("STPR\r"), "63\r\r>");
    EXPECT_EQ(cmd("STFAP 7E8,7FF\r"), "OK\r\r>");
    EXPECT(elm.stn_filt_n == 1 && elm.stn_filts[0].id == 0x7E8 && elm.stn_filts[0].mask == 0x7FF);
    EXPECT_EQ(cmd("STFCP\r"), "OK\r\r>");
    EXPECT(elm.stn_filt_n == 0);
    fresh();
    EXPECT_EQ(cmd("STP 33\r"), "OK\r\r>");
    EXPECT_EQ(cmd("STPX h:7DF, d:0100, r:1\r"), "41 00 BE 3F A8 13 \r\r>");
    /* STN new hardening checks */
    EXPECT_EQ(cmd("STPTO 5000\r"), "OK\r\r>");
    EXPECT(elm_timeout_ms(&elm) == 5000);
    EXPECT_EQ(cmd("ATPP\r"), "?\r\r>");
    EXPECT_EQ(cmd("ATPPS\r"), "2C:E0 N  2D:04 N  2E:80 N  2F:0A N\r\r>");
    EXPECT_EQ(cmd("STBR 115200\r"), "?\r\r>");
    EXPECT_EQ(cmd("STPX h:7DF, d:0100, r:0\r"), "OK\r\r>");
    EXPECT_EQ(cmd("ATSP6\r"), "OK\r\r>");
    EXPECT(elm.bus_override == ELM_BUS_AUTO && elm.stn_proto == 0);
    EXPECT_EQ(cmd("ATCEA F1\r"), "OK\r\r>");
    EXPECT(elm.cea_en && elm.cea_addr == 0xF1);
    EXPECT_EQ(cmd("ATCEA\r"), "OK\r\r>");
    EXPECT(!elm.cea_en);
    EXPECT_EQ(cmd("STCSEGR 1\r"), "OK\r\r>");
    EXPECT(elm.stn_seg_rx);
    EXPECT_EQ(cmd("STFAP 7E8,7FF\r"), "OK\r\r>");
    EXPECT_EQ(cmd("STFAP 7E9,7FF\r"), "OK\r\r>");
    EXPECT(elm.stn_filt_n == 2);
    EXPECT_EQ(cmd("STFCP\r"), "OK\r\r>");
    EXPECT(elm.stn_filt_n == 0);
}

int main(void)
{
    test_identity();
    test_search_and_pid();
    test_search_29bit_250k();
    test_no_data();
    test_multiframe_rx();
    test_multiframe_tx();
    test_response_count();
    test_response_pending();
    test_bus_routing();
    test_user_protocol_raw();
    test_filters();
    test_interrupt();
    test_flow_control_user();
    test_kline_iso9141();
    test_kline_search();
    test_kline_kwp_fast();
    test_kline_keepalive();
    test_kline_misc();
    test_kw1281();
    test_stn();
    test_j1850_crc();
    test_j1850_pwm();
    test_j1850_vpw();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
