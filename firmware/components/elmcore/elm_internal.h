#pragma once

#include "elm.h"

#define ELM_HEADER_DEFAULT 0xFFFFFFFFu
#define ELM_ID_STRING "ELM327 v1.5" /* apps check this at connect: keep it */
#define ELM_DESC_STRING "UniOBD"

/* Resolved parameters of a CAN protocol (6..C). */
typedef struct {
    uint32_t bitrate;
    bool ext;       /* transmit with 29-bit IDs */
    bool iso;       /* ISO 15765-4 (ISO-TP) formatting applies */
    bool fixed_dlc; /* pad frames to 8 bytes */
    bool rx_both;   /* accept 11- and 29-bit IDs */
    bool obd_std;   /* standard OBD addressing / default receive filter */
} elm_proto_t;

#define ELM_POLL_SLICE_MS 20 /* host interrupt check interval while waiting */

static inline bool elm_time_before(uint32_t a, uint32_t b) { return (int32_t)(a - b) < 0; }

/* ATST / STPTO response timeout in ms */
static inline uint32_t elm_timeout_ms(const elm_t *e)
{
    return e->timeout_ms_override ? e->timeout_ms_override : (e->timeout ? e->timeout : 1) * 4u;
}

/* Output helpers (elm.c) */
void elm_out(elm_t *e, const char *s);
void elm_eol(elm_t *e);
void elm_line(elm_t *e, const char *s);
void elm_byte(elm_t *e, uint8_t b);
void elm_hex(elm_t *e, uint32_t v, int digits);
bool elm_host_interrupt(elm_t *e);

/* Protocol table & dispatch (elm.c) */
bool elm_proto_params(const elm_t *e, uint8_t proto, elm_proto_t *p);
void elm_close_buses(elm_t *e);
void elm_exec_data_bytes(elm_t *e, const uint8_t *data, size_t n, int max_resp);

/* STN1170 compatibility (elm_stn.c) */
void elm_stn_command(elm_t *e, const char *c);

/* CAN layer (elm_can.c) */
bool elm_can_search(elm_t *e);
void elm_can_request(elm_t *e, const uint8_t *d, size_t n, int max_resp);
void elm_can_monitor(elm_t *e);
void elm_can_close(elm_t *e);

/* K-line layer (elm_kline.c): protocols 3, 4, 5 */
bool elm_kline_search(elm_t *e);
bool elm_kline_init(elm_t *e); /* ATSI / ATFI: init now with the current protocol */
void elm_kline_request(elm_t *e, const uint8_t *d, size_t n, int max_resp);
void elm_kline_monitor(elm_t *e);
void elm_kline_close(elm_t *e);
void elm_kline_poll(elm_t *e);

/* SAE J1850 layer (elm_j1850.c): protocols 1 (PWM) and 2 (VPW) */
bool elm_j1850_search(elm_t *e);
void elm_j1850_request(elm_t *e, const uint8_t *d, size_t n, int max_resp);
void elm_j1850_monitor(elm_t *e);
void elm_j1850_close(elm_t *e);
uint8_t elm_j1850_crc(const uint8_t *d, size_t n);

/* K-line byte level, shared with KW1281 */
int elm_kline_5baud(elm_t *e, uint8_t addr, uint32_t baud, uint8_t kb[2]); /* sync + key bytes; 0 = ok */
int elm_kline_tx(elm_t *e, uint8_t b);                /* send, check echo; 0 = ok */
int elm_kline_rx(elm_t *e, uint8_t *b, uint32_t ms);  /* 1 = byte */

/* VAG KW1281 (elm_kw1281.c): own "VW..." commands, not ELM327 */
void elm_kw_command(elm_t *e, const char *c);
void elm_kw_poll(elm_t *e);
