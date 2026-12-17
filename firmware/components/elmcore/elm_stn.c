/*
 * STN1170 / OBDLink command compatibility layer.
 *
 * Allows FORScan, AlfaOBD, Carista, BimmerCode, Car Scanner and similar tools
 * to query the adapter (STI, STDI, STSN, STMFR), switch buses automatically
 * (STP 33/53/63), use multi-filter pass lists (STFAP/STFCP), segmentation
 * (STCSEGR/STCSEGT), decimal timeouts (STPTO), and single-shot STPX frames.
 */
#include <string.h>

#include "elm_internal.h"

static int hexval(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

static bool parse_hex_u32(const char *s, size_t n, uint32_t *out)
{
    if (n == 0) return false;
    uint32_t v = 0;
    for (size_t i = 0; i < n; i++) {
        int h = hexval(s[i]);
        if (h < 0) return false;
        v = (v << 4) | (uint32_t)h;
    }
    *out = v;
    return true;
}

static bool parse_dec_u32(const char *s, size_t n, uint32_t *out)
{
    if (n == 0) return false;
    uint32_t v = 0;
    for (size_t i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        v = v * 10u + (uint32_t)(s[i] - '0');
    }
    *out = v;
    return true;
}

static uint8_t current_stn_code(const elm_t *e)
{
    if (e->stn_proto) return e->stn_proto;
    switch (e->protocol) {
    case 1: return 0x11;
    case 2: return 0x12;
    case 3: return 0x21;
    case 4: return 0x22;
    case 5: return 0x23;
    case 6: return 0x33;
    case 7: return 0x34;
    case 8: return 0x35;
    case 9: return 0x36;
    case 0xB: return (e->user1_opts & 0x80) ? 0x53 : 0x54;
    case 0xC: return (e->user2_opts & 0x80) ? 0x63 : 0x64;
    default: return 0x33;
    }
}

static const char *stn_proto_name(uint8_t code)
{
    switch (code) {
    case 0x11: return "SAE J1850 PWM";
    case 0x12: return "SAE J1850 VPW";
    case 0x21: return "ISO 9141-2";
    case 0x22: return "ISO 14230-4 (KWP 5BAUD)";
    case 0x23: return "ISO 14230-4 (KWP FAST)";
    case 0x31:
    case 0x33: return "ISO 15765-4 (CAN 11/500)";
    case 0x32:
    case 0x34: return "ISO 15765-4 (CAN 29/500)";
    case 0x35: return "ISO 15765-4 (CAN 11/250)";
    case 0x36: return "ISO 15765-4 (CAN 29/250)";
    case 0x51:
    case 0x53: return "MS-CAN (11/125)";
    case 0x52:
    case 0x54: return "MS-CAN (29/125)";
    case 0x61:
    case 0x63: return "FT-CAN (11/50)";
    case 0x62:
    case 0x64: return "FT-CAN (29/50)";
    default: return "AUTO";
    }
}

static bool set_stn_protocol(elm_t *e, uint8_t code)
{
    uint8_t proto;
    elm_bus_t bus = ELM_BUS_AUTO;
    switch (code) {
    case 0x11: proto = 1; break;
    case 0x12: proto = 2; break;
    case 0x21: proto = 3; break;
    case 0x22: proto = 4; break;
    case 0x23: proto = 5; break;
    case 0x31:
    case 0x33: proto = 6; bus = ELM_BUS_HS; break;
    case 0x32:
    case 0x34: proto = 7; bus = ELM_BUS_HS; break;
    case 0x35: proto = 8; bus = ELM_BUS_HS; break;
    case 0x36: proto = 9; bus = ELM_BUS_HS; break;
    case 0x51:
    case 0x53:
        proto = 0xB;
        e->user1_opts = 0x81; /* 11-bit, ISO-TP, 500k/div */
        e->user1_div = 0x04;  /* 125 kbps */
        bus = ELM_BUS_MS;
        break;
    case 0x52:
    case 0x54:
        proto = 0xB;
        e->user1_opts = 0x01; /* 29-bit, ISO-TP */
        e->user1_div = 0x04;
        bus = ELM_BUS_MS;
        break;
    case 0x61:
    case 0x63:
        proto = 0xC;
        e->user2_opts = 0x81; /* 11-bit, ISO-TP */
        e->user2_div = 0x0A;  /* 50 kbps */
        bus = ELM_BUS_FT;
        break;
    case 0x62:
    case 0x64:
        proto = 0xC;
        e->user2_opts = 0x01; /* 29-bit, ISO-TP */
        e->user2_div = 0x0A;
        bus = ELM_BUS_FT;
        break;
    default:
        return false;
    }
    elm_close_buses(e);
    e->protocol = proto;
    e->bus_override = bus;
    e->stn_proto = code;
    e->proto_auto = false;
    e->proto_found = true;
    return true;
}

static bool parse_filter_pair(const char *arg, size_t len, uint32_t *id, uint32_t *mask, bool *ext)
{
    const char *comma = memchr(arg, ',', len);
    if (!comma) {
        if (len != 3 && len != 8) return false;
        if (!parse_hex_u32(arg, len, id)) return false;
        *ext = (len == 8);
        *mask = *ext ? 0x1FFFFFFFu : 0x7FFu;
        return true;
    }
    size_t id_len = (size_t)(comma - arg);
    size_t m_len = len - id_len - 1;
    if ((id_len != 3 && id_len != 8) || m_len != id_len) return false;
    if (!parse_hex_u32(arg, id_len, id) || !parse_hex_u32(comma + 1, m_len, mask)) return false;
    *ext = (id_len == 8);
    return true;
}

static void cmd_stfap(elm_t *e, const char *arg)
{
    uint32_t id = 0, mask = 0;
    bool ext = false;
    if (!parse_filter_pair(arg, strlen(arg), &id, &mask, &ext)) {
        elm_line(e, "?");
        return;
    }
    if (e->stn_filt_n >= 16) {
        elm_line(e, "OUT OF MEMORY");
        return;
    }
    e->stn_filts[e->stn_filt_n].id = id;
    e->stn_filts[e->stn_filt_n].mask = mask;
    e->stn_filts[e->stn_filt_n].ext = ext;
    e->stn_filt_n++;
    elm_line(e, "OK");
}

static void cmd_stpx(elm_t *e, const char *arg)
{
    uint8_t data[ELM_LINE_MAX / 2];
    size_t data_len = 0;
    bool has_data = false;
    int max_resp = 0; /* 0 = unlimited, -1 = r:0 fire-and-forget, >0 = count */
    uint32_t saved_header = e->header;
    uint32_t saved_tmo = e->timeout_ms_override;
    uint8_t saved_fn = e->stn_filt_n;
    bool saved_cea = e->cea_en;
    uint8_t saved_cea_addr = e->cea_addr;
    bool temp_filt = false;

    const char *p = arg;
    while (*p) {
        const char *comma = strchr(p, ',');
        /* F:id,mask contains a comma inside its own value! */
        if (p[0] == 'F' && p[1] == ':' && comma) {
            const char *next = strchr(comma + 1, ',');
            const char *colon = strchr(comma + 1, ':');
            if (!colon || (next && colon > next)) comma = next;
            else comma = NULL;
        }
        size_t flen = comma ? (size_t)(comma - p) : strlen(p);
        if (flen >= 2 && p[1] == ':') {
            char key = p[0];
            const char *val = p + 2;
            size_t vlen = flen - 2;
            if (key == 'H') {
                uint32_t h = 0;
                if ((vlen != 3 && vlen != 6 && vlen != 8) || !parse_hex_u32(val, vlen, &h)) {
                    elm_line(e, "?");
                    goto restore;
                }
                e->header = (vlen == 8) ? ((h & 0x1FFFFFFFu) | 0x80000000u) : h;
            } else if (key == 'D') {
                if (vlen == 0 || (vlen % 2) != 0 || vlen / 2 > sizeof(data)) {
                    elm_line(e, "?");
                    goto restore;
                }
                for (size_t i = 0; i < vlen / 2; i++) {
                    int hi = hexval(val[2 * i]), lo = hexval(val[2 * i + 1]);
                    if (hi < 0 || lo < 0) {
                        elm_line(e, "?");
                        goto restore;
                    }
                    data[i] = (uint8_t)((hi << 4) | lo);
                }
                data_len = vlen / 2;
                has_data = true;
            } else if (key == 'R') {
                uint32_t r = 0;
                if (!parse_dec_u32(val, vlen, &r)) {
                    elm_line(e, "?");
                    goto restore;
                }
                max_resp = (r == 0) ? -1 : (int)r;
            } else if (key == 'T') {
                uint32_t ms = 0;
                if (!parse_dec_u32(val, vlen, &ms) || ms > 65535u) {
                    elm_line(e, "?");
                    goto restore;
                }
                e->timeout_ms_override = ms;
            } else if (key == 'F') {
                uint32_t fid = 0, fmask = 0;
                bool fext = false;
                if (!parse_filter_pair(val, vlen, &fid, &fmask, &fext)) {
                    elm_line(e, "?");
                    goto restore;
                }
                e->stn_filts[0].id = fid;
                e->stn_filts[0].mask = fmask;
                e->stn_filts[0].ext = fext;
                e->stn_filt_n = 1;
                temp_filt = true;
            } else if (key == 'X') {
                uint32_t xa = 0;
                if (vlen != 2 || !parse_hex_u32(val, 2, &xa)) {
                    elm_line(e, "?");
                    goto restore;
                }
                e->cea_en = true;
                e->cea_addr = (uint8_t)xa;
            }
        }
        if (!comma) break;
        p = comma + 1;
    }

    if (!has_data) {
        elm_line(e, "?");
        goto restore;
    }
    elm_exec_data_bytes(e, data, data_len, max_resp);

restore:
    e->header = saved_header;
    e->timeout_ms_override = saved_tmo;
    e->cea_en = saved_cea;
    e->cea_addr = saved_cea_addr;
    if (temp_filt) e->stn_filt_n = saved_fn;
}

void elm_stn_command(elm_t *e, const char *c)
{
    if (strcmp(c, "I") == 0) { elm_line(e, "STN1170 v4.2.0"); return; }
    if (strcmp(c, "DI") == 0) { elm_line(e, "UniOBD Rev A (ESP32)"); return; }
    if (strcmp(c, "SN") == 0) { elm_line(e, "117000000001"); return; }
    if (strcmp(c, "MFR") == 0) { elm_line(e, ELM_DESC_STRING); return; }

    if (strcmp(c, "PR") == 0) {
        elm_hex(e, current_stn_code(e), 2);
        elm_eol(e);
        return;
    }
    if (strcmp(c, "PRS") == 0) {
        elm_line(e, stn_proto_name(current_stn_code(e)));
        return;
    }

    if (c[0] == 'P' && strlen(c) == 3) {
        uint32_t code = 0;
        if (parse_hex_u32(c + 1, 2, &code) && set_stn_protocol(e, (uint8_t)code)) {
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }

    if (strcmp(c, "PO") == 0) { elm_line(e, "OK"); return; }
    if (strcmp(c, "PC") == 0) { elm_close_buses(e); elm_line(e, "OK"); return; }

    if (strncmp(c, "PTO", 3) == 0) {
        uint32_t ms = 0;
        if (parse_dec_u32(c + 3, strlen(c + 3), &ms) && ms <= 65535u) {
            e->timeout_ms_override = ms;
            elm_line(e, "OK");
        } else {
            elm_line(e, "?");
        }
        return;
    }

    if (strcmp(c, "CSEGR0") == 0 || strcmp(c, "CSEGR1") == 0) {
        e->stn_seg_rx = (c[5] == '1');
        elm_line(e, "OK");
        return;
    }
    if (strcmp(c, "CSEGT0") == 0 || strcmp(c, "CSEGT1") == 0) {
        e->stn_seg_tx = (c[5] == '1');
        elm_line(e, "OK");
        return;
    }

    if (strncmp(c, "FAP", 3) == 0 || strncmp(c, "FPA", 3) == 0) {
        cmd_stfap(e, c + 3);
        return;
    }
    if (strcmp(c, "FCP") == 0 || strcmp(c, "FCA") == 0 || strcmp(c, "FFCA") == 0 ||
        strcmp(c, "FBC") == 0 || strcmp(c, "FCPA") == 0 || strcmp(c, "FCBA") == 0) {
        e->stn_filt_n = 0;
        e->filt_set = false;
        elm_line(e, "OK");
        return;
    }

    if (strncmp(c, "PX", 2) == 0) {
        cmd_stpx(e, c + 2);
        return;
    }

    /* Do not fake UART baud changes; return '?' so host stays at current baud */
    if (strncmp(c, "BR", 2) == 0) {
        elm_line(e, "?");
        return;
    }

    /* Compatibility stubs for sleep/monitor queries */
    if (strcmp(c, "CSWM") == 0 || strncmp(c, "SL", 2) == 0) {
        elm_line(e, "OK");
        return;
    }

    elm_line(e, "?");
}
