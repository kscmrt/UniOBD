/*
 * VAG KW1281 over the K-line: pre-2004 VW / Audi / Seat / Skoda modules.
 *
 * Not part of the ELM327 command set (ELM327 apps cannot use it); our own
 * app drives it with these commands:
 *   VWC hh        connect to module address hh (01 engine, 03 ABS, 15 airbag, 17 cluster ...)
 *                 -> "KW1281 <baud>", "ID <text>" lines | "NO RESPONSE"
 *   VWD           read fault codes -> "DTC hhhh ee" lines | "NO DTC"
 *   VWX           clear fault codes -> "OK"
 *   VWG hh        measuring group hh -> "GRP hh" + 4 x (formula a b) | "NO DATA"
 *   VWB tt[dd..]  raw block, title tt -> "BLK tt dd.." for every answer block
 *   VWE           end session -> "OK"
 *
 * Block on the wire: length, counter, title, data, 0x03. Length counts the
 * bytes after itself. The receiver answers every byte except the final 0x03
 * with its complement, and the sender waits for it. Tester and module take
 * turns block by block; an idle turn is an ACK block (title 09), so the
 * session needs a ping-pong every few hundred ms (elm_kw_poll).
 */
#include <string.h>

#include "elm_internal.h"

#define KW_KB1 0x01
#define KW_KB2 0x8A
#define KW_BYTE_MS 60     /* next byte or complement */
#define KW_BLOCK_MS 1000  /* first byte of the module's block */
#define KW_COMPL_DELAY 1  /* before answering a byte */
#define KW_PING_MS 250    /* idle ACK exchange */
#define KW_BLOCK_MAX 64

#define T_ACK 0x09
#define T_NAK 0x0A
#define T_RECODE 0x10
#define T_ADAPT_READ 0x21
#define T_ADAPT_TEST 0x22
#define T_ADAPT_SAVE 0x2A
#define T_LOGIN 0x2B
#define T_ADAPT_RESP 0xE6
#define T_ASCII 0xF6
#define T_DTC 0xFC
#define T_GROUP 0xE7
#define T_READ_DTC 0x07
#define T_CLEAR_DTC 0x05
#define T_END 0x06
#define T_GROUP_REQ 0x29

typedef struct {
    uint8_t title;
    uint8_t data[KW_BLOCK_MAX];
    int n;
} kw_block_t;

static uint32_t now_ms(elm_t *e) { return e->io->millis(e->io->ctx); }

static void delay(elm_t *e, uint32_t ms)
{
    if (e->io->delay_ms) e->io->delay_ms(e->io->ctx, ms);
}

/* One byte to the module, wait for its complement. */
static int tx_acked(elm_t *e, uint8_t b)
{
    uint8_t c;
    if (elm_kline_tx(e, b)) return -1;
    if (!elm_kline_rx(e, &c, KW_BYTE_MS) || c != (uint8_t)~b) return -1;
    return 0;
}

/* One byte from the module, answered with its complement. */
static int rx_acked(elm_t *e, uint8_t *b, uint32_t ms)
{
    if (!elm_kline_rx(e, b, ms)) return -1;
    delay(e, KW_COMPL_DELAY);
    return elm_kline_tx(e, (uint8_t)~*b);
}

static int send_block(elm_t *e, uint8_t title, const uint8_t *d, int n)
{
    uint8_t hdr[3] = {(uint8_t)(n + 3), e->kw_counter++, title};
    for (int i = 0; i < 3; i++)
        if (tx_acked(e, hdr[i])) return -1;
    for (int i = 0; i < n; i++)
        if (tx_acked(e, d[i])) return -1;
    if (elm_kline_tx(e, 0x03)) return -1; /* block end: not acknowledged */
    return 0;
}

static int recv_block(elm_t *e, kw_block_t *b)
{
    uint8_t len, cnt, end;
    if (rx_acked(e, &len, KW_BLOCK_MS) || len < 3 || len - 3 > KW_BLOCK_MAX) return -1;
    if (rx_acked(e, &cnt, KW_BYTE_MS) || rx_acked(e, &b->title, KW_BYTE_MS)) return -1;
    b->n = len - 3;
    for (int i = 0; i < b->n; i++)
        if (rx_acked(e, &b->data[i], KW_BYTE_MS)) return -1;
    if (!elm_kline_rx(e, &end, KW_BYTE_MS) || end != 0x03) return -1;
    e->kw_counter = (uint8_t)(cnt + 1);
    return 0;
}

static void lost(elm_t *e)
{
    e->kw_session = false;
}

/*
 * Our block, then the module's answer blocks until it hands the turn back
 * with an ACK. 'each' sees every non-ACK block. Returns the number of answer
 * blocks, or -1 if the session broke.
 */
static int exchange(elm_t *e, uint8_t title, const uint8_t *d, int n,
                    void (*each)(elm_t *, const kw_block_t *))
{
    if (send_block(e, title, d, n)) goto fail;
    int count = 0;
    for (;;) {
        kw_block_t b;
        if (recv_block(e, &b)) goto fail;
        if (b.title == T_ACK) return count;
        count++;
        if (each) each(e, &b);
        if (send_block(e, T_ACK, NULL, 0)) goto fail;
    }
fail:
    lost(e);
    return -1;
}

/* ---------- output ---------- */

static void print_ascii(elm_t *e, const kw_block_t *b)
{
    if (b->title != T_ASCII) return;
    char s[KW_BLOCK_MAX + 1];
    int n = 0;
    for (int i = 0; i < b->n; i++) {
        uint8_t ch = b->data[i] & 0x7F; /* bit 7 marks "more ident follows" on some modules */
        s[n++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : ' ';
    }
    while (n && s[n - 1] == ' ') n--;
    s[n] = 0;
    elm_out(e, "ID ");
    elm_line(e, s);
}

static int shown; /* lines printed by the current command */
static bool got_nak;

static void track_nak(elm_t *e, const kw_block_t *b)
{
    (void)e;
    if (b->title == T_NAK) got_nak = true;
}

static void print_recode(elm_t *e, const kw_block_t *b)
{
    if (b->title == T_NAK) { got_nak = true; return; }
    print_ascii(e, b);
}

static void print_adapt(elm_t *e, const kw_block_t *b)
{
    if (b->title == T_NAK) { got_nak = true; return; }
    if (b->title != T_ADAPT_RESP || b->n < 3) return;
    elm_out(e, "ADP ");
    elm_hex(e, b->data[0], 2);
    elm_out(e, " ");
    elm_hex(e, b->data[1], 2);
    elm_hex(e, b->data[2], 2);
    elm_eol(e);
    shown++;
}

static void print_dtcs(elm_t *e, const kw_block_t *b)
{
    if (b->title != T_DTC) return;
    for (int i = 0; i + 2 < b->n; i += 3) {
        if (b->data[i] == 0xFF && b->data[i + 1] == 0xFF) continue; /* "no fault" marker */
        elm_out(e, "DTC ");
        elm_hex(e, b->data[i], 2);
        elm_hex(e, b->data[i + 1], 2);
        elm_out(e, " ");
        elm_hex(e, b->data[i + 2], 2);
        elm_eol(e);
        shown++;
    }
}

static void print_raw(elm_t *e, const kw_block_t *b)
{
    elm_out(e, "BLK ");
    elm_hex(e, b->title, 2);
    for (int i = 0; i < b->n; i++) {
        elm_out(e, " ");
        elm_hex(e, b->data[i], 2);
    }
    elm_eol(e);
    shown++;
}

/* Measuring group: "GRP gg" then formula, a, b for each of the 4 values. */
static uint8_t group_no;

static void print_group(elm_t *e, const kw_block_t *b)
{
    if (b->title != T_GROUP) return; /* NAK: group not available */
    elm_out(e, "GRP ");
    elm_hex(e, group_no, 2);
    for (int i = 0; i < b->n; i++) {
        elm_out(e, " ");
        elm_hex(e, b->data[i], 2);
    }
    elm_eol(e);
    shown++;
}

/* ---------- commands ---------- */

static bool connect(elm_t *e, uint8_t addr)
{
    static const uint32_t bauds[] = {10400, 9600, 4800};
    for (size_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
        if (elm_host_interrupt(e)) return false;
        uint8_t kb[2];
        if (elm_kline_5baud(e, addr, bauds[i], kb)) continue;
        if (kb[0] != KW_KB1 || kb[1] != KW_KB2) continue; /* not KW1281 */
        if (elm_kline_tx(e, (uint8_t)~kb[1])) continue;
        e->kw_session = true;
        e->kw_addr = addr;
        e->kw_baud = bauds[i];
        elm_line(e, bauds[i] == 10400 ? "KW1281 10400" : bauds[i] == 9600 ? "KW1281 9600" : "KW1281 4800");
        /* the module starts: identification blocks, then ACK */
        for (;;) {
            kw_block_t b;
            if (recv_block(e, &b)) {
                lost(e);
                return false;
            }
            if (b.title == T_ACK) return true;
            print_ascii(e, &b);
            if (send_block(e, T_ACK, NULL, 0)) {
                lost(e);
                return false;
            }
        }
    }
    return false;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Hex bytes from s (even count). Returns count or -1. */
static int parse_bytes(const char *s, uint8_t *out, int max)
{
    int n = 0;
    while (s[0]) {
        int h = hexval(s[0]), l = s[1] ? hexval(s[1]) : -1;
        if (h < 0 || l < 0 || n >= max) return -1;
        out[n++] = (uint8_t)(h << 4 | l);
        s += 2;
    }
    return n;
}

void elm_kw_command(elm_t *e, const char *c)
{
    uint8_t arg[KW_BLOCK_MAX];
    char op = c[0];
    char sub = (op == 'A' && c[1]) ? c[1] : 0;
    const char *hex_part = op ? (sub ? c + 2 : c + 1) : c;
    int n = parse_bytes(hex_part, arg, sizeof(arg));
    if (!op || !strchr("CDXGBELRA", op) || (op == 'A' && (!sub || !strchr("RTS", sub))) ||
        n < 0 || !e->io->kline_open) {
        elm_line(e, "?");
        return;
    }

    if (op == 'C') {
        if (n != 1) { elm_line(e, "?"); return; }
        elm_close_buses(e);
        if (!connect(e, arg[0])) {
            elm_kline_close(e);
            if (elm_host_interrupt(e)) {
                e->discard_next = true;
                elm_line(e, "STOPPED");
            } else {
                elm_line(e, "NO RESPONSE");
            }
        }
        return;
    }
    if (!e->kw_session) {
        elm_line(e, "NOT CONNECTED");
        return;
    }

    int r;
    shown = 0;
    got_nak = false;
    switch (op) {
    case 'D':
        r = exchange(e, T_READ_DTC, NULL, 0, print_dtcs);
        if (r >= 0 && shown == 0) elm_line(e, "NO DTC");
        break;
    case 'X':
        r = exchange(e, T_CLEAR_DTC, NULL, 0, NULL);
        if (r >= 0) elm_line(e, "OK");
        break;
    case 'G':
        if (n != 1) { elm_line(e, "?"); return; }
        group_no = arg[0];
        r = exchange(e, T_GROUP_REQ, arg, 1, print_group);
        if (r >= 0 && shown == 0) elm_line(e, "NO DATA");
        break;
    case 'L': {
        if (n != 2 && n != 4) { elm_line(e, "?"); return; }
        uint8_t p[4] = {arg[0], arg[1], n == 4 ? arg[2] : 0, n == 4 ? arg[3] : 0};
        r = exchange(e, T_LOGIN, p, 4, track_nak);
        if (r >= 0) elm_line(e, got_nak ? "NAK" : "OK");
        break;
    }
    case 'R': {
        if (n != 2 && n != 4) { elm_line(e, "?"); return; }
        uint16_t coding = (uint16_t)(((uint16_t)arg[0] << 8) | arg[1]);
        uint16_t shifted = (uint16_t)(coding << 1);
        uint8_t p[4] = {(uint8_t)(shifted >> 8), (uint8_t)shifted,
                        n == 4 ? arg[2] : 0, n == 4 ? arg[3] : 0};
        r = exchange(e, T_RECODE, p, 4, print_recode);
        if (r >= 0) elm_line(e, got_nak ? "NAK" : "OK");
        break;
    }
    case 'A': {
        if (sub == 'R') {
            if (n != 1) { elm_line(e, "?"); return; }
            r = exchange(e, T_ADAPT_READ, arg, 1, print_adapt);
        } else if (sub == 'T') {
            if (n != 3) { elm_line(e, "?"); return; }
            r = exchange(e, T_ADAPT_TEST, arg, 3, print_adapt);
        } else {
            if (n != 3 && n != 5) { elm_line(e, "?"); return; }
            uint8_t p[5] = {arg[0], arg[1], arg[2], n == 5 ? arg[3] : 0, n == 5 ? arg[4] : 0};
            r = exchange(e, T_ADAPT_SAVE, p, 5, print_adapt);
        }
        if (r >= 0 && got_nak) elm_line(e, "NAK");
        else if (r >= 0 && shown == 0) elm_line(e, "OK");
        break;
    }
    case 'B':
        if (n < 1) { elm_line(e, "?"); return; }
        r = exchange(e, arg[0], arg + 1, n - 1, print_raw);
        if (r == 0) elm_line(e, "OK");
        break;
    case 'E':
        r = send_block(e, T_END, NULL, 0);
        elm_kline_close(e);
        elm_line(e, "OK");
        return;
    default:
        elm_line(e, "?");
        return;
    }
    if (r < 0) {
        elm_kline_close(e);
        elm_line(e, "CONNECTION LOST");
    }
}

/* Idle turn: ACK ping-pong keeps the module in the session. */
void elm_kw_poll(elm_t *e)
{
    if (!e->kw_session || now_ms(e) - e->k_last_ms < KW_PING_MS) return;
    if (exchange(e, T_ACK, NULL, 0, NULL) < 0) elm_kline_close(e);
}
