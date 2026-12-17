/*
 * ELM327 command line handling and AT commands.
 * Bus traffic lives in elm_can.c (protocols 6..C), elm_kline.c (3..5) and
 * elm_j1850.c (1, 2).
 */
#include <ctype.h>
#include <string.h>

#include "elm_internal.h"

static const char *const proto_names[] = {
    "AUTO",
    "SAE J1850 PWM",
    "SAE J1850 VPW",
    "ISO 9141-2",
    "ISO 14230-4 (KWP 5BAUD)",
    "ISO 14230-4 (KWP FAST)",
    "ISO 15765-4 (CAN 11/500)",
    "ISO 15765-4 (CAN 29/500)",
    "ISO 15765-4 (CAN 11/250)",
    "ISO 15765-4 (CAN 29/250)",
    "SAE J1939 (CAN 29/250)",
    "USER1 CAN (11* /125)",
    "USER2 CAN (11* /50)",
};

/* ---------- output ---------- */

void elm_out(elm_t *e, const char *s) { e->io->write(e->io->ctx, s, strlen(s)); }

void elm_eol(elm_t *e) { elm_out(e, e->linefeed ? "\r\n" : "\r"); }

void elm_line(elm_t *e, const char *s)
{
    elm_out(e, s);
    elm_eol(e);
}

void elm_hex(elm_t *e, uint32_t v, int digits)
{
    static const char hx[] = "0123456789ABCDEF";
    char buf[9];
    for (int i = digits - 1; i >= 0; i--) {
        buf[i] = hx[v & 0xF];
        v >>= 4;
    }
    buf[digits] = 0;
    elm_out(e, buf);
}

void elm_byte(elm_t *e, uint8_t b)
{
    elm_hex(e, b, 2);
    if (e->spaces) elm_out(e, " ");
}

bool elm_host_interrupt(elm_t *e)
{
    if (e->in_remaining > 0) return true;
    return e->io->host_pending && e->io->host_pending(e->io->ctx);
}

/* ---------- protocols ---------- */

static uint32_t user_bitrate(uint8_t opts, uint8_t div)
{
    if (div == 0) div = 1;
    uint32_t rate = 500000u / div;
    if (opts & 0x10) rate = rate * 8u / 7u;
    return rate;
}

bool elm_proto_params(const elm_t *e, uint8_t proto, elm_proto_t *p)
{
    memset(p, 0, sizeof(*p));
    switch (proto) {
    case 6: case 7: case 8: case 9:
        p->bitrate = (proto <= 7) ? 500000u : 250000u;
        p->ext = (proto == 7 || proto == 9);
        p->iso = true;
        p->fixed_dlc = true;
        p->obd_std = true;
        return true;
    case 0xA: /* J1939: raw 29-bit frames */
        p->bitrate = 250000u;
        p->ext = true;
        p->fixed_dlc = true;
        return true;
    case 0xB:
    case 0xC: {
        uint8_t opts = (proto == 0xB) ? e->user1_opts : e->user2_opts;
        uint8_t div = (proto == 0xB) ? e->user1_div : e->user2_div;
        p->bitrate = user_bitrate(opts, div);
        p->ext = !(opts & 0x80);
        p->fixed_dlc = !(opts & 0x40);
        p->rx_both = (opts & 0x20) != 0;
        p->iso = (opts & 0x07) == 0x01;
        return true;
    }
    default:
        return false; /* not CAN: K-line (elm_kline.c) or J1850 (elm_j1850.c) */
    }
}

static bool is_kline(uint8_t proto) { return proto >= 3 && proto <= 5; }

static bool is_j1850(uint8_t proto) { return proto == 1 || proto == 2; }

void elm_close_buses(elm_t *e)
{
    elm_can_close(e);
    elm_kline_close(e);
    elm_j1850_close(e);
}

elm_bus_t elm_bus_for_bitrate(uint32_t bitrate)
{
    if (bitrate >= 250000u) return ELM_BUS_HS;
    if (bitrate >= 95000u) return ELM_BUS_MS;
    return ELM_BUS_FT;
}

/* ---------- settings ---------- */

static void set_defaults(elm_t *e)
{
    e->echo = true;
    e->linefeed = false;
    e->spaces = true;
    e->headers = false;
    e->show_dlc = false;
    e->responses = true;
    e->auto_format = true;
    e->flow_ctl = true;
    e->timeout = 0x32;
    e->header = ELM_HEADER_DEFAULT;
    e->can_priority = 0x18;
    e->filt_set = false;
    e->filt_ext = false;
    e->stn_filt_n = 0;
    e->timeout_ms_override = 0;
    e->cea_en = false;
    e->cea_addr = 0;
    e->stn_seg_rx = false;
    e->stn_seg_tx = false;
    e->var_dlc = false;
    e->fc_mode = 0;
    e->fc_header_set = false;
    e->fc_data_len = 0;
    e->user1_opts = 0xE0;
    e->user1_div = 0x04;
    e->user2_opts = 0x80;
    e->user2_div = 0x0A;
    e->k_baud = 10400;
    e->k_iia = 0x33;
    e->k_sw = 0x92;
    e->k_wm_len = 0;
    e->k_kw_check = true;
    e->j_node = 0xF1;
    e->j_ifr = 1;
    e->stn_proto = 0;
    if (e->proto_auto) e->proto_found = false;
    elm_close_buses(e);
}

void elm_init(elm_t *e, const elm_io_t *io)
{
    memset(e, 0, sizeof(*e));
    e->io = io;
    e->protocol = 0;
    e->proto_auto = true;
    e->bus_override = ELM_BUS_AUTO;
    set_defaults(e);
}

/* ---------- parsing helpers ---------- */

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Parse exactly n hex digits. */
static bool parse_hex(const char *s, size_t n, uint32_t *out)
{
    if (strlen(s) != n) return false;
    uint32_t v = 0;
    for (size_t i = 0; i < n; i++) {
        int h = hexval(s[i]);
        if (h < 0) return false;
        v = (v << 4) | (uint32_t)h;
    }
    *out = v;
    return true;
}

/* Parse hex digits where 'X' means "don't care": builds id and mask. */
static bool parse_hex_mask(const char *s, uint32_t *id, uint32_t *mask)
{
    size_t n = strlen(s);
    if (n != 3 && n != 8) return false;
    uint32_t v = 0, m = 0;
    for (size_t i = 0; i < n; i++) {
        v <<= 4;
        m <<= 4;
        if (s[i] == 'X') continue;
        int h = hexval(s[i]);
        if (h < 0) return false;
        v |= (uint32_t)h;
        m |= 0xF;
    }
    *id = v;
    *mask = (n == 3) ? (m & 0x7FF) : (m & 0x1FFFFFFF);
    return true;
}

static bool starts(const char *s, const char *prefix, const char **rest)
{
    size_t n = strlen(prefix);
    if (strncmp(s, prefix, n) != 0) return false;
    *rest = s + n;
    return true;
}

/* "0"/"1" argument. */
static bool bool_arg(const char *a, bool *out)
{
    if (strcmp(a, "0") == 0) { *out = false; return true; }
    if (strcmp(a, "1") == 0) { *out = true; return true; }
    return false;
}

/* ---------- protocol dispatch ---------- */

/* In automatic mode, find a protocol first. Prints the failure message. */
static bool ensure_protocol(elm_t *e)
{
    if (!e->proto_auto || e->proto_found) return true;
    elm_line(e, "SEARCHING...");
    /* CAN, J1850, K-line (slowest init last); ATSP A1..A5 tries that family first */
    bool (*order[3])(elm_t *) = {elm_can_search, elm_j1850_search, elm_kline_search};
    if (is_j1850(e->protocol)) {
        order[0] = elm_j1850_search;
        order[1] = elm_can_search;
    } else if (is_kline(e->protocol)) {
        order[0] = elm_kline_search;
        order[2] = elm_can_search;
    }
    for (int i = 0; i < 3; i++) {
        if (i && elm_host_interrupt(e)) break;
        if (order[i](e)) return true;
    }
    if (elm_host_interrupt(e)) {
        e->discard_next = true;
        elm_line(e, "STOPPED");
    } else {
        elm_line(e, "UNABLE TO CONNECT");
    }
    return false;
}

static void request(elm_t *e, const uint8_t *d, size_t n, int max_resp)
{
    if (!ensure_protocol(e)) return;
    if (is_kline(e->protocol)) elm_kline_request(e, d, n, max_resp);
    else if (is_j1850(e->protocol)) elm_j1850_request(e, d, n, max_resp);
    else elm_can_request(e, d, n, max_resp);
}

static void monitor(elm_t *e)
{
    if (!ensure_protocol(e)) return;
    if (is_kline(e->protocol)) elm_kline_monitor(e);
    else if (is_j1850(e->protocol)) elm_j1850_monitor(e);
    else elm_can_monitor(e);
}

void elm_poll(elm_t *e)
{
    elm_kline_poll(e);
    elm_kw_poll(e);
}

/* ---------- AT commands ---------- */

static void print_id(elm_t *e)
{
    elm_line(e, ELM_ID_STRING);
}

static void cmd_describe_protocol(elm_t *e, bool number)
{
    bool show_auto = e->proto_auto;
    uint8_t p = e->protocol;
    if (number) {
        if (show_auto && p != 0) elm_out(e, "A");
        elm_hex(e, p, 1);
        elm_eol(e);
        return;
    }
    if (show_auto && p != 0 && e->proto_found) elm_out(e, "AUTO, ");
    elm_line(e, proto_names[(p <= 0xC) ? p : 0]);
}

static void cmd_set_protocol(elm_t *e, const char *a)
{
    bool aut = false;
    if (a[0] == 'A') {
        aut = true;
        a++;
    }
    uint32_t p;
    if (!parse_hex(a, 1, &p) || p > 0xC) {
        elm_line(e, "?");
        return;
    }
    elm_close_buses(e);
    e->protocol = (uint8_t)p;
    e->proto_auto = aut || p == 0;
    e->proto_found = !e->proto_auto;
    e->bus_override = ELM_BUS_AUTO;
    e->stn_proto = 0;
    elm_line(e, "OK");
}

static void cmd_set_header(elm_t *e, const char *a)
{
    uint32_t v;
    size_t n = strlen(a);
    if ((n == 3 || n == 6 || n == 8) && parse_hex(a, n, &v)) {
        /* 8 digits: complete 29-bit ID (top bits beyond 29 ignored). */
        e->header = (n == 8) ? (v & 0x1FFFFFFF) | 0x80000000u : v;
        elm_line(e, "OK");
    } else {
        elm_line(e, "?");
    }
}

static void cmd_pp(elm_t *e, const char *a)
{
    /* PPS | PP xx SV yy | PP xx ON | PP xx OFF | PP FF ON/OFF */
    if (strcmp(a, "S") == 0) {
        elm_line(e, "2C:E0 N  2D:04 N  2E:80 N  2F:0A N");
        return;
    }
    if (strlen(a) < 4) {
        elm_line(e, "?");
        return;
    }
    uint32_t pp, val;
    char reg[3] = {a[0], a[1], 0};
    if (!parse_hex(reg, 2, &pp)) {
        elm_line(e, "?");
        return;
    }
    const char *rest = a + 2;
    if (strcmp(rest, "ON") == 0 || strcmp(rest, "OFF") == 0) {
        elm_line(e, "OK");
        return;
    }
    if (strncmp(rest, "SV", 2) == 0 && parse_hex(rest + 2, 2, &val)) {
        switch (pp) {
        case 0x2C: e->user1_opts = (uint8_t)val; break;
        case 0x2D: e->user1_div = (uint8_t)val; break;
        case 0x2E: e->user2_opts = (uint8_t)val; break;
        case 0x2F: e->user2_div = (uint8_t)val; break;
        default: break; /* accepted, not used */
        }
        elm_can_close(e);
        elm_line(e, "OK");
        return;
    }
    elm_line(e, "?");
}

static void cmd_fc(elm_t *e, const char *a)
{
    const char *r;
    uint32_t v;
    if (starts(a, "SM", &r)) {
        if (parse_hex(r, 1, &v) && v <= 2) {
            e->fc_mode = (uint8_t)v;
            elm_line(e, "OK");
            return;
        }
    } else if (starts(a, "SH", &r)) {
        size_t n = strlen(r);
        if ((n == 3 || n == 6 || n == 8) && parse_hex(r, n, &v)) {
            e->fc_header = (n == 8) ? (v & 0x1FFFFFFF) | 0x80000000u : v;
            e->fc_header_set = true;
            elm_line(e, "OK");
            return;
        }
    } else if (starts(a, "SD", &r)) {
        size_t n = strlen(r);
        if (n >= 2 && n <= 10 && n % 2 == 0) {
            for (size_t i = 0; i < n / 2; i++) {
                char b[3] = {r[2 * i], r[2 * i + 1], 0};
                if (!parse_hex(b, 2, &v)) goto bad;
                e->fc_data[i] = (uint8_t)v;
            }
            e->fc_data_len = (uint8_t)(n / 2);
            elm_line(e, "OK");
            return;
        }
    }
bad:
    elm_line(e, "?");
}

static void cmd_receive_address(elm_t *e, const char *a)
{
    if (a[0] == 0) {
        e->filt_set = false;
        elm_line(e, "OK");
        return;
    }
    uint32_t id, mask;
    if (!parse_hex_mask(a, &id, &mask)) {
        elm_line(e, "?");
        return;
    }
    e->filt_id = id;
    e->filt_mask = mask;
    e->filt_ext = (strlen(a) == 8);
    e->filt_set = true;
    elm_line(e, "OK");
}

static void cmd_rv(elm_t *e)
{
    uint32_t mv = e->io->battery_mv ? e->io->battery_mv(e->io->ctx) : 0;
    uint32_t dv = (mv + 50) / 100; /* decivolts */
    char buf[12];
    int i = 0;
    char tmp[8];
    int t = 0;
    uint32_t whole = dv / 10;
    do {
        tmp[t++] = (char)('0' + whole % 10);
        whole /= 10;
    } while (whole && t < 6);
    while (t) buf[i++] = tmp[--t];
    buf[i++] = '.';
    buf[i++] = (char)('0' + dv % 10);
    buf[i++] = 'V';
    buf[i] = 0;
    elm_line(e, buf);
}

static void exec_at(elm_t *e, const char *c)
{
    const char *a;
    bool b;
    uint32_t v;

    if (strcmp(c, "Z") == 0 || strcmp(c, "WS") == 0) {
        e->protocol = 0;
        e->proto_auto = true;
        e->proto_found = false;
        e->bus_override = ELM_BUS_AUTO;
        set_defaults(e);
        elm_eol(e);
        elm_eol(e);
        print_id(e);
        return;
    }
    if (strcmp(c, "D") == 0) { set_defaults(e); elm_line(e, "OK"); return; }
    if (strcmp(c, "I") == 0) { print_id(e); return; }
    if (strcmp(c, "@1") == 0) { elm_line(e, ELM_DESC_STRING); return; }
    if (strcmp(c, "RV") == 0) { cmd_rv(e); return; }
    if (strcmp(c, "DPN") == 0) { cmd_describe_protocol(e, true); return; }
    if (strcmp(c, "DP") == 0) { cmd_describe_protocol(e, false); return; }
    if (strcmp(c, "PC") == 0) {
        elm_close_buses(e);
        if (e->proto_auto) e->proto_found = false;
        elm_line(e, "OK");
        return;
    }
    if (strcmp(c, "MA") == 0) { monitor(e); return; }
    if (strcmp(c, "SI") == 0) { if (e->protocol == 3 || e->protocol == 4) elm_kline_init(e); else elm_line(e, "?"); return; }
    if (strcmp(c, "FI") == 0) { if (e->protocol == 5) elm_kline_init(e); else elm_line(e, "?"); return; }
    if (strcmp(c, "KW") == 0) {
        elm_out(e, "1:");
        elm_hex(e, e->k_kb[0], 2);
        elm_out(e, " 2:");
        elm_hex(e, e->k_kb[1], 2);
        elm_eol(e);
        return;
    }
    if (strcmp(c, "AR") == 0) { e->filt_set = false; elm_line(e, "OK"); return; }

    if (starts(c, "BUS", &a)) {
        if (parse_hex(a, 1, &v) && v <= 3) {
            e->bus_override = (elm_bus_t)v;
            elm_can_close(e);
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "CAF", &a) && bool_arg(a, &b)) { e->auto_format = b; elm_line(e, "OK"); return; }
    if (starts(c, "CFC", &a) && bool_arg(a, &b)) { e->flow_ctl = b; elm_line(e, "OK"); return; }
    if (starts(c, "CRA", &a)) { cmd_receive_address(e, a); return; }
    if (starts(c, "CSM", &a) && bool_arg(a, &b)) { elm_line(e, "OK"); return; }
    if (starts(c, "CEA", &a)) {
        if (a[0] == 0) {
            e->cea_en = false;
            elm_line(e, "OK");
        } else if (parse_hex(a, 2, &v)) {
            e->cea_en = true;
            e->cea_addr = (uint8_t)v;
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "CF", &a)) {
        size_t n = strlen(a);
        if ((n == 3 || n == 8) && parse_hex(a, n, &v)) {
            bool ext = (n == 8);
            if (!e->filt_set || e->filt_ext != ext) e->filt_mask = ext ? 0x1FFFFFFFu : 0x7FFu;
            e->filt_id = v;
            e->filt_ext = ext;
            e->filt_set = true;
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "CM", &a)) {
        size_t n = strlen(a);
        if ((n == 3 || n == 8) && parse_hex(a, n, &v)) {
            e->filt_mask = v;
            e->filt_ext = (n == 8);
            e->filt_set = true;
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "CP", &a)) {
        if (parse_hex(a, 2, &v)) { e->can_priority = (uint8_t)(v & 0x1F); elm_line(e, "OK"); }
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "FC", &a)) { cmd_fc(e, a); return; }
    if (starts(c, "PB", &a)) {
        if (parse_hex(a, 4, &v)) {
            e->user1_opts = (uint8_t)(v >> 8);
            e->user1_div = (uint8_t)v;
            elm_can_close(e);
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "PP", &a)) { cmd_pp(e, a); return; }
    if (starts(c, "RA", &a)) { cmd_receive_address(e, a); return; }
    if (starts(c, "SH", &a)) { cmd_set_header(e, a); return; }
    if (starts(c, "SP", &a) || starts(c, "TP", &a)) { cmd_set_protocol(e, a); return; }
    if (starts(c, "ST", &a)) {
        if (parse_hex(a, 2, &v)) { e->timeout = (uint8_t)v; elm_line(e, "OK"); }
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "AT", &a)) {
        if (parse_hex(a, 1, &v) && v <= 2) elm_line(e, "OK");
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "IIA", &a)) {
        if (parse_hex(a, 2, &v)) { e->k_iia = (uint8_t)v; elm_kline_close(e); elm_line(e, "OK"); }
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "IB", &a)) {
        uint32_t baud = strcmp(a, "10") == 0 ? 10400 : strcmp(a, "48") == 0 ? 4800 : strcmp(a, "96") == 0 ? 9600 : 0;
        if (baud) { e->k_baud = baud; elm_kline_close(e); elm_line(e, "OK"); }
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "SW", &a)) {
        if (parse_hex(a, 2, &v)) { e->k_sw = (uint8_t)v; elm_line(e, "OK"); }
        else elm_line(e, "?");
        return;
    }
    if (starts(c, "WM", &a)) {
        size_t n = strlen(a);
        if (n >= 2 && n <= 12 && n % 2 == 0) {
            for (size_t i = 0; i < n / 2; i++) {
                char h[3] = {a[2 * i], a[2 * i + 1], 0};
                if (!parse_hex(h, 2, &v)) { elm_line(e, "?"); return; }
                e->k_wm[i] = (uint8_t)v;
            }
            e->k_wm_len = (uint8_t)(n / 2);
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "KW", &a) && bool_arg(a, &b)) { e->k_kw_check = b; elm_line(e, "OK"); return; }
    if (starts(c, "TA", &a)) {
        if (parse_hex(a, 2, &v)) {
            e->j_node = (uint8_t)v;
            elm_j1850_close(e); /* driver takes the new IFR address at the next open */
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (starts(c, "IFR", &a)) {
        if (strcmp(a, "H") == 0 || strcmp(a, "S") == 0) { elm_line(e, "OK"); return; }
        if (parse_hex(a, 1, &v) && v <= 2) {
            e->j_ifr = (uint8_t)v;
            elm_j1850_close(e);
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }
    if (strcmp(c, "V0") == 0 || strcmp(c, "V1") == 0) {
        e->var_dlc = (c[1] == '1');
        elm_line(e, "OK");
        return;
    }
    /* Accepted for compatibility; no effect on this hardware. */
    if (strcmp(c, "LP") == 0 || strcmp(c, "BI") == 0 || strcmp(c, "FE") == 0 ||
        strcmp(c, "AL") == 0 || strcmp(c, "NL") == 0 || strcmp(c, "M0") == 0 ||
        strcmp(c, "M1") == 0 || strcmp(c, "SS") == 0) {
        elm_line(e, "OK");
        return;
    }

    /* single letter + 0/1 switches */
    if (strlen(c) == 2 && bool_arg(c + 1, &b)) {
        switch (c[0]) {
        case 'E': e->echo = b; elm_line(e, "OK"); return;
        case 'L': e->linefeed = b; elm_line(e, "OK"); return;
        case 'S': e->spaces = b; elm_line(e, "OK"); return;
        case 'H': e->headers = b; elm_line(e, "OK"); return;
        case 'D': e->show_dlc = b; elm_line(e, "OK"); return;
        case 'R': e->responses = b; elm_line(e, "OK"); return;
        default: break;
        }
    }
    elm_line(e, "?");
}

/* ---------- OBD data lines ---------- */

void elm_exec_data_bytes(elm_t *e, const uint8_t *data, size_t n, int max_resp)
{
    request(e, data, n, max_resp);
}

static void exec_data(elm_t *e, const char *c)
{
    size_t n = strlen(c);
    for (size_t i = 0; i < n; i++) {
        if (hexval(c[i]) < 0) {
            elm_line(e, "?");
            return;
        }
    }
    int max_resp = 0;
    if (n % 2 == 1) { /* trailing digit = expected response count */
        max_resp = hexval(c[n - 1]);
        n--;
    }
    if (n == 0) {
        elm_line(e, "?");
        return;
    }
    uint8_t data[ELM_LINE_MAX / 2];
    for (size_t i = 0; i < n / 2; i++)
        data[i] = (uint8_t)(hexval(c[2 * i]) << 4 | hexval(c[2 * i + 1]));
    request(e, data, n / 2, max_resp);
}

/* ---------- line assembly ---------- */

static void execute(elm_t *e, const char *raw)
{
    /* Normalize: drop spaces and control chars, upper-case. */
    char c[ELM_LINE_MAX];
    size_t n = 0;
    for (size_t i = 0; raw[i] && n < sizeof(c) - 1; i++) {
        unsigned char ch = (unsigned char)raw[i];
        if (ch <= ' ') continue;
        c[n++] = (char)toupper(ch);
    }
    c[n] = 0;

    if (n == 0) return;
    if (n >= 2 && c[0] == 'A' && c[1] == 'T') exec_at(e, c + 2);
    else if (n >= 3 && c[0] == 'S' && c[1] == 'T') elm_stn_command(e, c + 2); /* STN1170 */
    else if (n >= 3 && c[0] == 'V' && c[1] == 'W') elm_kw_command(e, c + 2); /* VAG KW1281 */
    else exec_data(e, c);
}

static void end_line(elm_t *e)
{
    e->line[e->line_len] = 0;
    if (e->echo) {
        elm_out(e, e->line);
        elm_out(e, "\r");
    }
    if (e->line_overflow) {
        elm_line(e, "?");
    } else if (e->line_len == 0) {
        execute(e, e->last); /* empty line repeats the previous command */
    } else {
        strcpy(e->last, e->line);
        execute(e, e->line);
    }
    e->line_len = 0;
    e->line_overflow = false;
    elm_eol(e);
    elm_out(e, ">");
}

void elm_input(elm_t *e, const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint8_t ch = data[i];
        e->in_remaining = n - i - 1;
        if (e->discard_next) {
            e->discard_next = false;
            continue;
        }
        if (ch == '\r') {
            end_line(e);
        } else if (ch == '\n' || ch == 0) {
            continue;
        } else if (e->line_len < ELM_LINE_MAX - 1) {
            e->line[e->line_len++] = (char)ch;
        } else {
            e->line_overflow = true;
        }
    }
    e->in_remaining = 0;
}
