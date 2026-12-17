/*
 * OBD adapter simulator: the real elmcore firmware code talking to a virtual
 * vehicle, served on TCP like a WiFi ELM327 (port 35000).
 *
 * Phone apps (Car Scanner, Torque, AlfaOBD...) connect in "WiFi" mode to this
 * PC's IP; PC programs that accept a TCP adapter connect to 127.0.0.1:35000.
 * Every request and answer is logged to the console.
 *
 * Browser apps connect over WebSocket on port+1 (ws://127.0.0.1:35001).
 *
 * Usage: obdsim [fiat|ford|iso9141|kwp|passat98|focus01|vpw] [port]
 */
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <ws2tcpip.h>
#include <mmsystem.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "elm.h"
#include "elm_internal.h" /* elm_j1850_crc */
#include "kwecu.h"

/* ---------- clock ---------- */

static LARGE_INTEGER qpf, qp0;

static uint32_t now(void)
{
    LARGE_INTEGER t;
    QueryPerformanceCounter(&t);
    return (uint32_t)((t.QuadPart - qp0.QuadPart) * 1000 / qpf.QuadPart);
}

static void sleep_until(uint32_t t)
{
    while ((int32_t)(t - now()) > 0) Sleep(1);
}

/* ---------- virtual ECUs ---------- */

typedef enum { KIND_CAN, KIND_K, KIND_J } kind_t;

typedef struct {
    const char *name;
    kind_t kind;
    elm_bus_t bus;      /* CAN: line pair */
    uint32_t bitrate;   /* CAN */
    uint32_t rx_id, tx_id; /* CAN physical addressing */
    bool obd;           /* answers functional 7DF and OBD modes */
    int k_proto;        /* K-line: 3 = ISO 9141, 4 = KWP (5-baud and fast) */
    int j_mode;         /* J1850: 1 = PWM (Ford), 2 = VPW (GM) */
    uint16_t dtcs[4];
    int dtc_n;
    uint8_t config[8];  /* "hidden feature" coding block, DID 0xDE00 */
    bool unlocked;      /* security access passed */
} ecu_t;

static ecu_t ecus[4];
static int ecu_n;
static const char *vin = "ZFA31200000123456";
static const char *profile = "fiat";

static void add_can(const char *name, elm_bus_t bus, uint32_t br, uint32_t rx, uint32_t tx, bool obd)
{
    ecu_t *e = &ecus[ecu_n++];
    memset(e, 0, sizeof(*e));
    e->name = name;
    e->kind = KIND_CAN;
    e->bus = bus;
    e->bitrate = br;
    e->rx_id = rx;
    e->tx_id = tx;
    e->obd = obd;
}

/* VAG KW1281 modules (profile passat98) */
static void kw_push(void *ctx, uint8_t b, uint32_t at);
static kwecu_t kwm[3];
static const char *kwm_name[3];
static int kwm_n;
static kwecu_t *kw_active;

static kwecu_t *add_kw(const char *name, uint8_t addr, uint32_t baud)
{
    kwecu_t *m = &kwm[kwm_n];
    memset(m, 0, sizeof(*m));
    kwm_name[kwm_n++] = name;
    m->addr = addr;
    m->baud = baud;
    m->push = kw_push;
    return m;
}

static void setup_profile(void)
{
    if (strcmp(profile, "passat98") == 0) {
        vin = "WVWZZZ3BZWE000000"; /* no VIN in KW1281 modules; shown for reference */
        kwecu_t *m = add_kw("Motor (Motronic, 01)", 0x01, 9600);
        m->ident[0] = "3B0907551AA 1.8L R4/5VT";
        m->ident[1] = " G   0001";
        m->ident_n = 2;
        m->dtc[0] = 0x0203; m->dtc_el[0] = 0x23; /* 00515 */
        m->dtc[1] = 0x4073; m->dtc_el[1] = 0x24; /* 16499 */
        m->dtc_n = 2;
        m = add_kw("ABS (03)", 0x03, 10400);
        m->ident[0] = "1J0907379G  ABS/ASR 20 IE";
        m->ident_n = 1;
        m->dtc[0] = 0x0283; m->dtc_el[0] = 0x27; /* 00643 */
        m->dtc_n = 1;
        m = add_kw("Gosterge (17)", 0x17, 9600);
        m->ident[0] = "3B0919860B  B5-KOMBIINSTR. VDO V01";
        m->ident_n = 1;
        return;
    }
    if (strcmp(profile, "focus01") == 0 || strcmp(profile, "vpw") == 0) {
        bool pwm = profile[0] == 'f';
        vin = pwm ? "WF0AXXGCDA1A12345" : "1G1JC524417123456";
        ecu_t *e = &ecus[ecu_n++];
        memset(e, 0, sizeof(*e));
        e->name = pwm ? "PCM (J1850 PWM)" : "PCM (J1850 VPW)";
        e->kind = KIND_J;
        e->obd = true;
        e->j_mode = pwm ? 1 : 2;
        e->dtcs[0] = 0x0171; /* P0171 */
        e->dtcs[1] = 0x0300; /* P0300 */
        e->dtc_n = 2;
        return;
    }
    if (strcmp(profile, "ford") == 0) {
        vin = "WF0XXXGCDX1234567";
        add_can("PCM (motor)", ELM_BUS_HS, 500000, 0x7E0, 0x7E8, true);
        ecus[0].dtcs[0] = 0x0171; /* P0171 */
        ecus[0].dtc_n = 1;
        add_can("BCM (govde, MS-CAN)", ELM_BUS_MS, 125000, 0x726, 0x72E, false);
        ecus[1].dtcs[0] = 0x9A01; /* B1A01 */
        ecus[1].dtc_n = 1;
        memcpy(ecus[1].config, "\x2A\x10\x00\x41\x00\x00\x00\x00", 8);
    } else if (strcmp(profile, "iso9141") == 0 || strcmp(profile, "kwp") == 0) {
        vin = "ZFA18800000654321";
        ecu_t *e = &ecus[ecu_n++];
        memset(e, 0, sizeof(*e));
        e->name = profile[0] == 'i' ? "Motor (ISO 9141-2)" : "Motor (KWP2000)";
        e->kind = KIND_K;
        e->obd = true;
        e->k_proto = profile[0] == 'i' ? 3 : 4;
        e->dtcs[0] = 0x0301;
        e->dtcs[1] = 0x0420;
        e->dtc_n = 2;
    } else {
        profile = "fiat";
        add_can("Motor ECU", ELM_BUS_HS, 500000, 0x7E0, 0x7E8, true);
        ecus[0].dtcs[0] = 0x0301; /* P0301 */
        ecus[0].dtcs[1] = 0x0420; /* P0420 */
        ecus[0].dtc_n = 2;
        add_can("Body Computer (B-CAN)", ELM_BUS_FT, 50000, 0x18DA40F1, 0x18DAF140, false);
        ecus[1].dtcs[0] = 0x9011; /* B1011 */
        ecus[1].dtc_n = 1;
        memcpy(ecus[1].config, "\x01\x00\x20\x00\x00\x00\x00\x00", 8);
    }
}

static int put_dtcs(const ecu_t *e, uint8_t *o, bool uds)
{
    int n = 0;
    for (int i = 0; i < e->dtc_n; i++) {
        o[n++] = (uint8_t)(e->dtcs[i] >> 8);
        o[n++] = (uint8_t)e->dtcs[i];
        if (uds) {
            o[n++] = 0x00;
            o[n++] = 0x2F; /* status: confirmed, test failed */
        }
    }
    return n;
}


/* Mode 01 PIDs this ECU supports, in order; the support bitmaps (00, 20, 40) are built from it. */
static const uint8_t pids[] = {0x01, 0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11,
                               0x1C, 0x1F, 0x21, 0x2F, 0x33, 0x42, 0x46};

static bool pid_supported(uint8_t pid)
{
    for (size_t i = 0; i < sizeof(pids); i++)
        if (pids[i] == pid) return true;
    return false;
}

/* Data bytes of one PID, or -1 if not supported. Values drift slowly to look alive. */
static int pid_data(const ecu_t *e, uint8_t pid, uint8_t *d)
{
    uint32_t t = now();
    uint32_t wave = (t / 100) % 200; /* 0..199, 20 s cycle */
    if (wave >= 100) wave = 199 - wave;  /* triangle 0..99 */
    if (pid % 0x20 == 0 && pid <= 0x40) { /* support bitmap for pid+1 .. pid+0x20 */
        uint32_t m = 0;
        for (size_t i = 0; i < sizeof(pids); i++)
            if (pids[i] > pid && pids[i] <= pid + 0x20) m |= 1u << (32 - (pids[i] - pid));
        for (size_t i = 0; i < sizeof(pids); i++)
            if (pids[i] > pid + 0x20) m |= 1; /* next bitmap exists */
        d[0] = (uint8_t)(m >> 24); d[1] = (uint8_t)(m >> 16); d[2] = (uint8_t)(m >> 8); d[3] = (uint8_t)m;
        return 4;
    }
    if (!pid_supported(pid)) return -1;
    switch (pid) {
    case 0x01: d[0] = (uint8_t)((e->dtc_n ? 0x80 : 0) | e->dtc_n); d[1] = 0x07; d[2] = 0x65; d[3] = 0x04; return 4;
    case 0x04: d[0] = (uint8_t)(40 + wave); return 1;              /* load % */
    case 0x05: d[0] = 40 + 83; return 1;                            /* coolant 83 C */
    case 0x0B: d[0] = (uint8_t)(30 + wave / 2); return 1;           /* MAP kPa */
    case 0x0C: { uint32_t rpm4 = (800 + wave * 20) * 4;             /* 800..2780 rpm */
        d[0] = (uint8_t)(rpm4 >> 8); d[1] = (uint8_t)rpm4; return 2; }
    case 0x0D: d[0] = (uint8_t)(wave * 9 / 10); return 1;           /* 0..89 km/h */
    case 0x0E: d[0] = (uint8_t)(128 + 2 * 10); return 1;            /* timing advance 10 deg */
    case 0x0F: d[0] = 40 + 22; return 1;                            /* intake air 22 C */
    case 0x10: { uint32_t maf = 300 + wave * 20;                    /* g/s * 100 */
        d[0] = (uint8_t)(maf >> 8); d[1] = (uint8_t)maf; return 2; }
    case 0x11: d[0] = (uint8_t)(0x20 + wave); return 1;             /* throttle */
    case 0x1C: d[0] = 0x06; return 1;                               /* EOBD */
    case 0x1F: { uint32_t s = t / 1000; d[0] = (uint8_t)(s >> 8); d[1] = (uint8_t)s; return 2; }
    case 0x21: d[0] = 0x00; d[1] = e->dtc_n ? 0x2A : 0; return 2;   /* km with MIL on */
    case 0x2F: d[0] = 0x8C; return 1;                               /* fuel 55 % */
    case 0x33: d[0] = 101; return 1;                                /* baro kPa */
    case 0x42: d[0] = 0x36; d[1] = 0xB0; return 2;                  /* 14.0 V */
    case 0x46: d[0] = 40 + 18; return 1;                            /* ambient 18 C */
    default: return -1;
    }
}

/* Service layer shared by CAN and K-line. Returns the response length. */
static int ecu_service(ecu_t *e, const uint8_t *q, int qn, uint8_t *r, bool can)
{
    uint8_t sid = q[0];
    switch (sid) {
    case 0x01: {
        /* Mode 01 accepts up to 6 PIDs per request (CAN); the answer repeats PID + data
         * for each supported one, unsupported ones are left out. */
        if (!e->obd || qn < 2) break;
        int n = 1;
        r[0] = 0x41;
        for (int i = 1; i < qn && i <= 6; i++) {
            int len = pid_data(e, q[i], r + n + 1);
            if (len < 0) continue;
            r[n] = q[i];
            n += 1 + len;
        }
        if (n > 1) return n;
        break;
    }
    case 0x03:
        if (!e->obd) break;
        r[0] = 0x43;
        if (can) {
            r[1] = (uint8_t)e->dtc_n;
            return 2 + put_dtcs(e, r + 2, false);
        } else {
            memset(r + 1, 0, 6);
            put_dtcs(e, r + 1, false);
            return 7;
        }
    case 0x04:
        if (!e->obd) break;
        e->dtc_n = 0;
        printf("      [%s] ariza kodlari silindi\n", e->name);
        r[0] = 0x44;
        return 1;
    case 0x09:
        if (!e->obd || qn < 2) break;
        if (q[1] == 0x02) {
            r[0] = 0x49;
            r[1] = 0x02;
            r[2] = 0x01;
            memcpy(r + 3, vin, 17);
            return 20;
        }
        if (q[1] == 0x00) { memcpy(r, "\x49\x00\x40\x00\x00\x00", 6); return 6; }
        break;
    case 0x10:
        if (qn < 2) break;
        r[0] = 0x50; r[1] = q[1]; r[2] = 0x00; r[3] = 0x32; r[4] = 0x01; r[5] = 0xF4;
        return 6;
    case 0x3E:
        r[0] = 0x7E;
        r[1] = qn > 1 ? q[1] : 0;
        return qn > 1 ? 2 : 1;
    case 0x14:
        e->dtc_n = 0;
        printf("      [%s] ariza kodlari silindi (UDS)\n", e->name);
        r[0] = 0x54;
        return 1;
    case 0x19:
        if (qn < 2 || q[1] != 0x02) break;
        r[0] = 0x59; r[1] = 0x02; r[2] = 0xFF;
        return 3 + put_dtcs(e, r + 3, true);
    case 0x22: {
        if (qn < 3) break;
        uint16_t did = (uint16_t)(q[1] << 8 | q[2]);
        r[0] = 0x62; r[1] = q[1]; r[2] = q[2];
        if (did == 0xF190) { memcpy(r + 3, vin, 17); return 20; }
        if (did == 0xF187) { memcpy(r + 3, "SIM-ECU-01", 10); return 13; }
        if (did == 0xDE00) { memcpy(r + 3, e->config, 8); return 11; }
        r[0] = 0x7F; r[1] = 0x22; r[2] = 0x31;
        return 3;
    }
    case 0x27:
        if (qn < 2) break;
        if (q[1] & 1) { r[0] = 0x67; r[1] = q[1]; r[2] = 0x12; r[3] = 0x34; return 4; }
        e->unlocked = true;
        r[0] = 0x67; r[1] = q[1];
        return 2;
    case 0x2E: {
        if (qn < 4) break;
        uint16_t did = (uint16_t)(q[1] << 8 | q[2]);
        if (!e->unlocked) { r[0] = 0x7F; r[1] = 0x2E; r[2] = 0x33; return 3; }
        if (did != 0xDE00) { r[0] = 0x7F; r[1] = 0x2E; r[2] = 0x31; return 3; }
        int n = qn - 3 > 8 ? 8 : qn - 3;
        memcpy(e->config, q + 3, n);
        printf("      [%s] kodlama yazildi (gizli ozellik)\n", e->name);
        r[0] = 0x6E; r[1] = q[1]; r[2] = q[2];
        return 3;
    }
    default:
        break;
    }
    r[0] = 0x7F;
    r[1] = sid;
    r[2] = 0x11; /* service not supported */
    return 3;
}

/* ---------- CAN bus ---------- */

typedef struct {
    elm_frame_t f;
    uint32_t at;
} qframe_t;

static qframe_t canq[512];
static int cq_head, cq_tail;
static elm_can_cfg_t can_cfg;
static bool can_open_flag;

/* ISO-TP state per ECU */
static struct {
    uint8_t rx[4096]; int rx_len, rx_got, rx_sn; /* request being received */
    uint8_t tx[4096]; int tx_len, tx_pos, tx_sn; /* response waiting for FC */
} tp[4];

static void can_push(const ecu_t *e, const uint8_t *d, int n, uint32_t at)
{
    qframe_t q = {0};
    q.f.id = e->tx_id;
    q.f.ext = e->tx_id > 0x7FF;
    q.f.dlc = 8;
    memset(q.f.data, 0xAA, 8);
    memcpy(q.f.data, d, n);
    q.at = at;
    canq[cq_tail++ % 512] = q;
}

static void can_respond(int i, const uint8_t *req, int qn)
{
    ecu_t *e = &ecus[i];
    uint8_t r[4096];
    int rn = ecu_service(e, req, qn, r, true);
    uint32_t t = now() + 10;
    if (rn <= 7) {
        uint8_t f[8] = {(uint8_t)rn};
        memcpy(f + 1, r, rn);
        can_push(e, f, rn + 1, t);
        return;
    }
    memcpy(tp[i].tx, r, rn);
    tp[i].tx_len = rn;
    uint8_t ff[8] = {(uint8_t)(0x10 | (rn >> 8)), (uint8_t)rn};
    memcpy(ff + 2, r, 6);
    tp[i].tx_pos = 6;
    tp[i].tx_sn = 1;
    can_push(e, ff, 8, t);
}

static bool addressed(const ecu_t *e, const elm_frame_t *f)
{
    if (f->id == e->rx_id) return true;
    return e->obd && !f->ext && f->id == 0x7DF;
}

static void can_on_tx(const elm_frame_t *f)
{
    for (int i = 0; i < ecu_n; i++) {
        ecu_t *e = &ecus[i];
        if (e->kind != KIND_CAN || can_cfg.listen_only) continue;
        if (can_cfg.bus != e->bus || can_cfg.bitrate != e->bitrate) continue;
        if (!addressed(e, f)) continue;
        const uint8_t *d = f->data;
        uint8_t pci = d[0] >> 4;
        if (pci == 0) {
            int n = d[0] & 0xF;
            if (n >= 1 && n <= 7) can_respond(i, d + 1, n);
        } else if (pci == 1) { /* first frame of a long request */
            tp[i].rx_len = (d[0] & 0xF) << 8 | d[1];
            memcpy(tp[i].rx, d + 2, 6);
            tp[i].rx_got = 6;
            tp[i].rx_sn = 1;
            uint8_t fc[3] = {0x30, 0x00, 0x00};
            can_push(e, fc, 3, now() + 5);
        } else if (pci == 2 && tp[i].rx_len) {
            int take = tp[i].rx_len - tp[i].rx_got;
            if (take > 7) take = 7;
            memcpy(tp[i].rx + tp[i].rx_got, d + 1, take);
            tp[i].rx_got += take;
            if (tp[i].rx_got >= tp[i].rx_len) {
                can_respond(i, tp[i].rx, tp[i].rx_len);
                tp[i].rx_len = 0;
            }
        } else if (pci == 3 && tp[i].tx_len) { /* flow control: send the rest */
            uint32_t t = now() + 1;
            while (tp[i].tx_pos < tp[i].tx_len) {
                uint8_t cf[8] = {(uint8_t)(0x20 | (tp[i].tx_sn++ & 0xF))};
                int take = tp[i].tx_len - tp[i].tx_pos;
                if (take > 7) take = 7;
                memcpy(cf + 1, tp[i].tx + tp[i].tx_pos, take);
                tp[i].tx_pos += take;
                can_push(e, cf, take + 1, t++);
            }
            tp[i].tx_len = 0;
        }
    }
}

static const char *bus_name(elm_bus_t b)
{
    return b == ELM_BUS_HS ? "HS-CAN 6/14" : b == ELM_BUS_MS ? "MS-CAN 3/11" : "B-CAN 1/9";
}

static int io_can_open(void *c, const elm_can_cfg_t *cfg)
{
    (void)c;
    can_cfg = *cfg;
    can_open_flag = true;
    cq_head = cq_tail = 0;
    printf("      [hat] %s, %u kbps%s\n", bus_name(cfg->bus), (unsigned)(cfg->bitrate / 1000),
           cfg->listen_only ? ", sadece dinleme" : "");
    return 0;
}

static void io_can_close(void *c) { (void)c; can_open_flag = false; }

static int io_can_send(void *c, const elm_frame_t *f)
{
    (void)c;
    if (!can_open_flag) return -1;
    can_on_tx(f);
    return 0;
}

static int io_can_recv(void *c, elm_frame_t *f, uint32_t t)
{
    (void)c;
    uint32_t deadline = now() + t;
    for (;;) {
        if (cq_head != cq_tail && (int32_t)(canq[cq_head % 512].at - now()) <= 0) {
            *f = canq[cq_head++ % 512].f;
            return 1;
        }
        if ((int32_t)(deadline - now()) <= 0) return 0;
        Sleep(1);
    }
}

/* ---------- K-line ---------- */

typedef struct {
    uint8_t b;
    uint32_t at;
} kbyte_t;

static kbyte_t kq[512];
static int kq_head, kq_tail;
static int k_state; /* 0 idle, 1 wait ~KB2, 2 session, 3 wait StartComm */
static uint8_t k_rx[64];
static int k_rx_n;
static uint32_t k_rx_last;
static uint32_t k_edge_t[16];
static bool k_edge_low[16];
static int k_edges;

static ecu_t *k_ecu(void)
{
    for (int i = 0; i < ecu_n; i++)
        if (ecus[i].kind == KIND_K) return &ecus[i];
    return NULL;
}

static uint8_t sum8(const uint8_t *d, int n)
{
    uint8_t s = 0;
    for (int i = 0; i < n; i++) s = (uint8_t)(s + d[i]);
    return s;
}

static void k_push(uint8_t b, uint32_t at) { kq[kq_tail++ % 512] = (kbyte_t){b, at}; }

static uint32_t k_send_msg(const ecu_t *e, const uint8_t *d, int n, uint32_t at)
{
    uint8_t m[80];
    int h;
    if (e->k_proto == 3) {
        m[0] = 0x48; m[1] = 0x6B; m[2] = 0x10;
        h = 3;
    } else {
        m[0] = (uint8_t)(0x80 | n); m[1] = 0xF1; m[2] = 0x10;
        h = 3;
    }
    memcpy(m + h, d, n);
    m[h + n] = sum8(m, h + n);
    for (int i = 0; i <= h + n; i++) k_push(m[i], at + i * 2);
    return at + (h + n + 1) * 2;
}

static void k_frame(void)
{
    ecu_t *e = k_ecu();
    if (!e || k_rx_n < 4 || sum8(k_rx, k_rx_n - 1) != k_rx[k_rx_n - 1]) return;
    const uint8_t *d = k_rx + 3;
    int dn = k_rx_n - 4;
    uint32_t t = now() + 30;
    if (k_state == 3) {
        if (dn == 1 && d[0] == 0x81) {
            k_send_msg(e, (const uint8_t *)"\xC1\xEF\x8F", 3, t);
            k_state = 2;
            printf("      [K-line] hizli init tamam\n");
        }
        return;
    }
    if (k_state != 2) return;
    uint8_t r[64];
    int rn = ecu_service(e, d, dn, r, false);
    if (r[0] == 0x49 && rn == 20 && e->k_proto == 3) { /* ISO 9141 VIN: 5 messages */
        for (int i = 0; i < 5; i++) {
            uint8_t m[7] = {0x49, 0x02, (uint8_t)(i + 1), 0, 0, 0, 0};
            for (int j = 0; j < 4; j++) {
                int k = i * 4 + j - 3;
                m[3 + j] = k >= 0 ? (uint8_t)vin[k] : 0;
            }
            t = k_send_msg(e, m, 7, t) + 30;
        }
        return;
    }
    k_send_msg(e, r, rn, t);
}

static bool k_low_at(uint32_t t)
{
    bool low = false;
    for (int i = 0; i < k_edges; i++)
        if ((int32_t)(k_edge_t[i] - t) <= 0) low = k_edge_low[i];
    return low;
}

static int io_k_open(void *c, uint32_t baud)
{
    (void)c;
    (void)baud;
    kq_head = kq_tail = 0;
    k_rx_n = 0;
    ecu_t *e = k_ecu();
    if (k_edges >= 2 && k_edge_low[0]) {
        uint32_t t0 = k_edge_t[0];
        uint32_t low = k_edge_t[1] - t0;
        if (k_edges == 2 && low >= 15 && low <= 40) {
            if (e && e->k_proto == 4) k_state = 3;
        } else {
            uint8_t a = 0;
            for (int i = 0; i < 8; i++)
                if (!k_low_at(t0 + 200 * (i + 1) + 100)) a |= (uint8_t)(1 << i);
            printf("      [K-line] 5-baud adres %02X, %u baud\n", a, (unsigned)baud);
            kw_active = NULL;
            for (int i = 0; i < kwm_n; i++) {
                if (kwm[i].addr != a) continue;
                if (kwm[i].baud == baud) {
                    kw_active = &kwm[i];
                    kwecu_wake(kw_active, now());
                    printf("      [KW1281] %s cevap veriyor\n", kwm_name[i]);
                } else {
                    k_push(0x00, now() + 260); /* sync at the module's own baud: garbage here */
                }
            }
            if (e && a == 0x33) {
                uint32_t t = now() + 250;
                k_push(0x55, t);
                k_push(e->k_proto == 4 ? 0xEF : 0x08, t + 10);
                k_push(e->k_proto == 4 ? 0x8F : 0x08, t + 20);
                k_state = 1;
            }
        }
    }
    k_edges = 0;
    return 0;
}

static void io_k_close(void *c) { (void)c; k_state = 0; }

static void kw_push(void *ctx, uint8_t b, uint32_t at) { (void)ctx; k_push(b, at); }

static void io_k_level(void *c, bool low)
{
    (void)c;
    if (k_edges < 16) {
        k_edge_t[k_edges] = now();
        k_edge_low[k_edges++] = low;
    }
}

static int io_k_send(void *c, uint8_t b)
{
    (void)c;
    k_push(b, now() + 1); /* echo */
    if (kw_active && kw_active->state) {
        kwecu_byte(kw_active, b, now());
        return 0;
    }
    ecu_t *e = k_ecu();
    if (k_state == 1 && e) {
        if (b == (uint8_t)~(e->k_proto == 4 ? 0x8F : 0x08)) {
            k_push(0xCC, now() + 30);
            k_state = 2;
            printf("      [K-line] 5-baud init tamam\n");
        }
        return 0;
    }
    if (k_rx_n < 64) k_rx[k_rx_n++] = b;
    k_rx_last = now();
    return 0;
}

static int io_k_recv(void *c, uint8_t *b, uint32_t t)
{
    (void)c;
    uint32_t deadline = now() + t;
    for (;;) {
        if (kq_head == kq_tail && k_rx_n && now() - k_rx_last > 3) { /* tester finished a request */
            k_frame();
            k_rx_n = 0;
        }
        if (kq_head != kq_tail && (int32_t)(kq[kq_head % 512].at - now()) <= 0) {
            *b = kq[kq_head++ % 512].b;
            return 1;
        }
        if ((int32_t)(deadline - now()) <= 0) return 0;
        Sleep(1);
    }
}

/* ---------- J1850 (frame level) ---------- */

typedef struct { uint8_t b[16]; int n; uint32_t at; } jframe_t;
static jframe_t jq[16];
static int jq_head, jq_tail, j_open_mode;

static ecu_t *j_ecu(void)
{
    for (int i = 0; i < ecu_n; i++)
        if (ecus[i].kind == KIND_J && ecus[i].j_mode == j_open_mode) return &ecus[i];
    return NULL;
}

static uint32_t j_queue(const ecu_t *e, const uint8_t *d, int n, uint32_t at)
{
    if (n > 7) return at; /* longer than a J1850 frame allows: no answer */
    jframe_t *f = &jq[jq_tail++ % 16];
    f->b[0] = e->j_mode == 1 ? 0x41 : 0x48;
    f->b[1] = 0x6B;
    f->b[2] = 0x10;
    memcpy(f->b + 3, d, n);
    f->b[3 + n] = elm_j1850_crc(f->b, 3 + n);
    f->n = 4 + n;
    f->at = at;
    return at + 5;
}

static int io_j_open(void *c, uint8_t mode, uint8_t node, uint8_t ifr)
{
    (void)c; (void)node; (void)ifr;
    j_open_mode = mode;
    jq_head = jq_tail = 0;
    return 0;
}

static void io_j_close(void *c) { (void)c; j_open_mode = 0; }

static int io_j_send(void *c, const uint8_t *f, size_t n)
{
    (void)c;
    ecu_t *e = j_ecu();
    if (!e || n < 5 || elm_j1850_crc(f, n - 1) != f[n - 1]) return 0;
    const uint8_t *d = f + 3;
    int dn = (int)n - 4;
    uint8_t r[64];
    int rn = ecu_service(e, d, dn, r, false);
    uint32_t t = now() + 15;
    if (rn <= 0) return 0;
    if (r[0] == 0x49 && rn == 20) { /* VIN in 5 messages, like ISO 9141 */
        for (int i = 0; i < 5; i++) {
            uint8_t m[7] = {0x49, 0x02, (uint8_t)(i + 1), 0, 0, 0, 0};
            for (int j = 0; j < 4; j++) {
                int k = i * 4 + j - 3;
                m[3 + j] = k >= 0 ? (uint8_t)vin[k] : 0;
            }
            t = j_queue(e, m, 7, t);
        }
        return 0;
    }
    j_queue(e, r, rn, t);
    return 0;
}

static int io_j_recv(void *c, uint8_t *f, size_t max, uint32_t t)
{
    (void)c;
    uint32_t deadline = now() + t;
    for (;;) {
        if (jq_head != jq_tail && (int32_t)(jq[jq_head % 16].at - now()) <= 0) {
            jframe_t *j = &jq[jq_head++ % 16];
            int n = j->n < (int)max ? j->n : (int)max;
            memcpy(f, j->b, n);
            return n;
        }
        if ((int32_t)(deadline - now()) <= 0) return 0;
        Sleep(1);
    }
}

/* ---------- WebSocket (RFC 6455, text frames only) ---------- */

typedef struct { uint32_t h[5]; uint64_t len; uint8_t buf[64]; size_t n; } sha1_t;

static uint32_t rol(uint32_t x, int k) { return (x << k) | (x >> (32 - k)); }

static void sha1_block(sha1_t *c, const uint8_t *p)
{
    uint32_t w[80], a = c->h[0], b = c->h[1], d = c->h[3], e = c->h[4], cc = c->h[2];
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4 * i] << 24 | p[4 * i + 1] << 16 | p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20) { f = (b & cc) | (~b & d); k = 0x5A827999; }
        else if (i < 40) { f = b ^ cc ^ d; k = 0x6ED9EBA1; }
        else if (i < 60) { f = (b & cc) | (b & d) | (cc & d); k = 0x8F1BBCDC; }
        else { f = b ^ cc ^ d; k = 0xCA62C1D6; }
        uint32_t t = rol(a, 5) + f + e + k + w[i];
        e = d; d = cc; cc = rol(b, 30); b = a; a = t;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}

static void sha1(const uint8_t *data, size_t n, uint8_t out[20])
{
    sha1_t c = {{0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0}, 0, {0}, 0};
    uint64_t bits = (uint64_t)n * 8;
    for (size_t i = 0; i < n; i++) {
        c.buf[c.n++] = data[i];
        if (c.n == 64) { sha1_block(&c, c.buf); c.n = 0; }
    }
    c.buf[c.n++] = 0x80;
    if (c.n > 56) { while (c.n < 64) c.buf[c.n++] = 0; sha1_block(&c, c.buf); c.n = 0; }
    while (c.n < 56) c.buf[c.n++] = 0;
    for (int i = 7; i >= 0; i--) c.buf[c.n++] = (uint8_t)(bits >> (8 * i));
    sha1_block(&c, c.buf);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 4; j++) out[4 * i + j] = (uint8_t)(c.h[i] >> (24 - 8 * j));
}

static void base64(const uint8_t *d, size_t n, char *out)
{
    static const char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)d[i] << 16 | (i + 1 < n ? d[i + 1] << 8 : 0) | (i + 2 < n ? d[i + 2] : 0);
        out[o++] = t[v >> 18 & 63];
        out[o++] = t[v >> 12 & 63];
        out[o++] = i + 1 < n ? t[v >> 6 & 63] : '=';
        out[o++] = i + 2 < n ? t[v & 63] : '=';
    }
    out[o] = 0;
}

/* Read the HTTP upgrade request and answer it. */
static bool ws_handshake(SOCKET s)
{
    char req[4096];
    int n = 0;
    while (n < (int)sizeof(req) - 1) {
        int r = recv(s, req + n, (int)sizeof(req) - 1 - n, 0);
        if (r <= 0) return false;
        n += r;
        req[n] = 0;
        if (strstr(req, "\r\n\r\n")) break;
    }
    const char *k = strstr(req, "Sec-WebSocket-Key:");
    if (!k) k = strstr(req, "sec-websocket-key:");
    if (!k) return false;
    k += 18;
    while (*k == ' ') k++;
    char key[128];
    int kn = 0;
    while (*k && *k != '\r' && kn < 60) key[kn++] = *k++;
    key[kn] = 0;
    strcat(key, "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
    uint8_t h[20];
    sha1((const uint8_t *)key, strlen(key), h);
    char acc[40];
    base64(h, 20, acc);
    char resp[256];
    int rn = snprintf(resp, sizeof(resp),
                      "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                      "Sec-WebSocket-Accept: %s\r\n\r\n", acc);
    return send(s, resp, rn, 0) == rn;
}

static void ws_send_text(SOCKET s, const char *d, size_t n)
{
    uint8_t h[4];
    int hn;
    h[0] = 0x81;
    if (n < 126) { h[1] = (uint8_t)n; hn = 2; }
    else { h[1] = 126; h[2] = (uint8_t)(n >> 8); h[3] = (uint8_t)n; hn = 4; }
    send(s, (const char *)h, hn, 0);
    send(s, d, (int)n, 0);
}

/* Unmask complete frames from raw; payload bytes to out. Returns payload length, -1 on close. */
static uint8_t wsraw[8192];
static size_t wsraw_n;

static int ws_decode(uint8_t *out, size_t cap)
{
    size_t o = 0;
    for (;;) {
        if (wsraw_n < 2) break;
        uint8_t op = wsraw[0] & 0x0F;
        size_t len = wsraw[1] & 0x7F, hl = 2;
        if (len == 126) { if (wsraw_n < 4) break; len = (size_t)wsraw[2] << 8 | wsraw[3]; hl = 4; }
        else if (len == 127) return -1;
        bool masked = wsraw[1] & 0x80;
        size_t total = hl + (masked ? 4 : 0) + len;
        if (wsraw_n < total) break;
        const uint8_t *mask = wsraw + hl;
        const uint8_t *p = wsraw + hl + (masked ? 4 : 0);
        if (op == 8) return -1;
        if ((op == 1 || op == 2 || op == 0) && o + len <= cap)
            for (size_t i = 0; i < len; i++) out[o++] = masked ? (uint8_t)(p[i] ^ mask[i % 4]) : p[i];
        memmove(wsraw, wsraw + total, wsraw_n - total);
        wsraw_n -= total;
    }
    return (int)o;
}

/* ---------- host link (TCP or WebSocket) ---------- */

static SOCKET client = INVALID_SOCKET;
static bool client_ws;
static char outbuf[16384];
static size_t outlen;

static void flush_out(void)
{
    if (!outlen) return;
    if (client != INVALID_SOCKET) {
        if (client_ws) ws_send_text(client, outbuf, outlen);
        else send(client, outbuf, (int)outlen, 0);
    }
    /* log the answer, one line per response line */
    printf("  <  ");
    for (size_t i = 0; i < outlen; i++) {
        char ch = outbuf[i];
        if (ch == '\r') printf("\n     ");
        else if (ch != '\n' && ch != '>') putchar(ch);
    }
    printf("\n");
    outlen = 0;
}

static void io_write(void *c, const char *s, size_t n)
{
    (void)c;
    if (outlen + n > sizeof(outbuf)) flush_out();
    memcpy(outbuf + outlen, s, n);
    outlen += n;
}

static bool io_host_pending(void *c)
{
    (void)c;
    if (client == INVALID_SOCKET) return false;
    if (client_ws && wsraw_n) return true;
    fd_set rs;
    FD_ZERO(&rs);
    FD_SET(client, &rs);
    struct timeval tv = {0, 0};
    return select(0, &rs, NULL, NULL, &tv) > 0;
}

static uint32_t io_millis(void *c) { (void)c; return now(); }
static void io_delay(void *c, uint32_t ms) { (void)c; sleep_until(now() + ms); }
static uint16_t io_batt(void *c) { (void)c; return 12600; }

static const elm_io_t io = {
    .write = io_write, .host_pending = io_host_pending,
    .can_open = io_can_open, .can_close = io_can_close, .can_send = io_can_send, .can_recv = io_can_recv,
    .millis = io_millis, .delay_ms = io_delay, .battery_mv = io_batt,
    .kline_open = io_k_open, .kline_close = io_k_close, .kline_level = io_k_level,
    .kline_send = io_k_send, .kline_recv = io_k_recv,
    .j1850_open = io_j_open, .j1850_close = io_j_close, .j1850_send = io_j_send, .j1850_recv = io_j_recv,
};

static void print_ips(int port)
{
    char host[256];
    if (gethostname(host, sizeof(host)) != 0) return;
    struct addrinfo hints = {0}, *res, *p;
    hints.ai_family = AF_INET;
    if (getaddrinfo(host, NULL, &hints, &res) != 0) return;
    for (p = res; p; p = p->ai_next) {
        char ip[64];
        inet_ntop(AF_INET, &((struct sockaddr_in *)p->ai_addr)->sin_addr, ip, sizeof(ip));
        printf("  Telefon (ayni Wi-Fi): IP %s  port %d\n", ip, port);
    }
    freeaddrinfo(res);
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    QueryPerformanceFrequency(&qpf);
    QueryPerformanceCounter(&qp0);
    timeBeginPeriod(1);
    if (argc > 1) profile = argv[1];
    int port = argc > 2 ? atoi(argv[2]) : 35000;
    setup_profile();

    WSADATA w;
    WSAStartup(MAKEWORD(2, 2), &w);
    SOCKET lsock[2];
    for (int i = 0; i < 2; i++) {
        lsock[i] = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        struct sockaddr_in a = {0};
        a.sin_family = AF_INET;
        a.sin_port = htons((u_short)(port + i));
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        BOOL yes = TRUE;
        setsockopt(lsock[i], SOL_SOCKET, SO_REUSEADDR, (const char *)&yes, sizeof(yes));
        if (bind(lsock[i], (struct sockaddr *)&a, sizeof(a)) != 0 || listen(lsock[i], 1) != 0) {
            printf("port %d acilamadi\n", port + i);
            return 1;
        }
    }

    printf("UniOBD simulatoru  (profil: %s, VIN %s)\n", profile, vin);
    for (int i = 0; i < ecu_n; i++) {
        const ecu_t *e = &ecus[i];
        if (e->kind == KIND_CAN)
            printf("  ECU: %-24s %s %u kbps, istek %X / cevap %X, %d ariza kodu\n", e->name, bus_name(e->bus),
                   (unsigned)(e->bitrate / 1000), (unsigned)e->rx_id, (unsigned)e->tx_id, e->dtc_n);
        else if (e->kind == KIND_J)
            printf("  ECU: %-24s %s, %d ariza kodu\n", e->name,
                   e->j_mode == 1 ? "J1850 PWM pin 2/10" : "J1850 VPW pin 2", e->dtc_n);
        else
            printf("  ECU: %-24s K-line pin 7, %d ariza kodu\n", e->name, e->dtc_n);
    }
    for (int i = 0; i < kwm_n; i++)
        printf("  ECU: %-24s K-line KW1281, adres %02X, %u baud, %d ariza kodu\n", kwm_name[i], kwm[i].addr,
               (unsigned)kwm[i].baud, kwm[i].dtc_n);
    printf("  PC programi: 127.0.0.1 port %d\n", port);
    printf("  Web uygulamasi (WebSocket): ws://127.0.0.1:%d\n", port + 1);
    print_ips(port);
    printf("Baglanti bekleniyor...\n");

    static elm_t elm;
    for (;;) {
        fd_set ls_set;
        FD_ZERO(&ls_set);
        FD_SET(lsock[0], &ls_set);
        FD_SET(lsock[1], &ls_set);
        if (select(0, &ls_set, NULL, NULL, NULL) <= 0) continue;
        client_ws = FD_ISSET(lsock[1], &ls_set);
        client = accept(client_ws ? lsock[1] : lsock[0], NULL, NULL);
        if (client == INVALID_SOCKET) continue;
        int one = 1;
        setsockopt(client, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
        wsraw_n = 0;
        if (client_ws && !ws_handshake(client)) {
            closesocket(client);
            client = INVALID_SOCKET;
            continue;
        }
        printf("== uygulama baglandi (%s) ==\n", client_ws ? "WebSocket" : "TCP");
        elm_init(&elm, &io);
        char line[256];
        size_t ll = 0;
        for (;;) {
            fd_set rs;
            FD_ZERO(&rs);
            FD_SET(client, &rs);
            struct timeval tv = {0, 100000};
            int s = select(0, &rs, NULL, NULL, &tv);
            if (s < 0) break;
            if (s == 0) {
                elm_poll(&elm);
                flush_out();
                continue;
            }
            uint8_t buf[4096];
            int n = recv(client, (char *)buf, sizeof(buf), 0);
            if (n <= 0) break;
            if (client_ws) {
                if (wsraw_n + (size_t)n > sizeof(wsraw)) break;
                memcpy(wsraw + wsraw_n, buf, n);
                wsraw_n += n;
                n = ws_decode(buf, sizeof(buf));
                if (n < 0) break;
                if (n == 0) continue;
            }
            for (int i = 0; i < n; i++) { /* log the command line */
                if (buf[i] == '\r') {
                    line[ll] = 0;
                    printf("  >  %s\n", line);
                    ll = 0;
                } else if (buf[i] >= ' ' && ll < sizeof(line) - 1) {
                    line[ll++] = (char)buf[i];
                }
            }
            elm_input(&elm, buf, (size_t)n);
            flush_out();
        }
        closesocket(client);
        client = INVALID_SOCKET;
        printf("== baglanti kapandi, yeni baglanti bekleniyor ==\n");
    }
}
