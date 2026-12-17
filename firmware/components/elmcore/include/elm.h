/*
 * ELM327 v1.5 compatible command interpreter, platform independent.
 *
 * The interpreter talks to hardware only through elm_io_t callbacks, so the
 * same code runs on the ESP32 and in host-side tests.
 *
 * Execution model: elm_input() is called with bytes from the host app. When a
 * line is complete it is executed synchronously; OBD requests block inside
 * elm_input() until responses arrive or time out. This matches the ELM327's
 * strictly half-duplex request/response/prompt protocol.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ELM_LINE_MAX 2048 /* long ISO-TP writes (UDS, coding): up to ~1000 data bytes per line */

/* Physical CAN line pairs on the OBD connector. */
typedef enum {
    ELM_BUS_AUTO = 0, /* choose from bitrate (only valid as an override value) */
    ELM_BUS_HS = 1,   /* pins 6/14, high speed CAN */
    ELM_BUS_MS = 2,   /* pins 3/11, medium speed CAN (Ford) */
    ELM_BUS_FT = 3,   /* pins 1/9, fault tolerant low speed CAN (Fiat B-CAN) */
} elm_bus_t;

typedef struct {
    uint32_t id;
    bool ext; /* 29-bit identifier */
    uint8_t dlc;
    uint8_t data[8];
} elm_frame_t;

typedef struct {
    elm_bus_t bus;    /* never ELM_BUS_AUTO here */
    uint32_t bitrate; /* bits per second */
    bool listen_only; /* do not ACK or transmit */
} elm_can_cfg_t;

typedef struct {
    void *ctx;
    /* Send text to the host app. */
    void (*write)(void *ctx, const char *s, size_t n);
    /* True if the host has sent bytes that are not yet passed to elm_input(). */
    bool (*host_pending)(void *ctx);
    /* Open or reconfigure the CAN controller. Returns 0 on success. */
    int (*can_open)(void *ctx, const elm_can_cfg_t *cfg);
    void (*can_close)(void *ctx);
    /* Queue one frame for transmission. Returns 0 on success. */
    int (*can_send)(void *ctx, const elm_frame_t *f);
    /* Wait up to timeout_ms for a frame. Returns 1 on frame, 0 on timeout, <0 on bus error. */
    int (*can_recv)(void *ctx, elm_frame_t *f, uint32_t timeout_ms);
    /* Monotonic milliseconds. */
    uint32_t (*millis)(void *ctx);
    /* Sleep without busy waiting. */
    void (*delay_ms)(void *ctx, uint32_t ms);
    /* Vehicle battery voltage in millivolts. */
    uint16_t (*battery_mv)(void *ctx);

    /* K-line (optional: leave NULL when the hardware has none).
     * kline_open: UART on the K line at baud, K and L released (idle high), input flushed. 0 = ok.
     * kline_level: drive K and L directly for init patterns (low = pull to ground);
     *              the UART is detached until the next kline_open.
     * kline_send: transmit one byte. Our own byte comes back on the receiver (echo).
     * kline_recv: wait up to timeout_ms for one byte. 1 = byte, 0 = timeout. */
    int (*kline_open)(void *ctx, uint32_t baud);
    void (*kline_close)(void *ctx);
    void (*kline_level)(void *ctx, bool low);
    int (*kline_send)(void *ctx, uint8_t b);
    int (*kline_recv)(void *ctx, uint8_t *b, uint32_t timeout_ms);

    /* SAE J1850 (optional). Works with whole frames (header .. CRC); the driver adds
     * SOF/EOD and does the bit timing.
     * j1850_open: mode 1 = PWM 41.6 kbps (pins 2/10), 2 = VPW 10.4 kbps (pin 2).
     *             node = our physical address (IFR byte); ifr = 0 never send IFR,
     *             1 when the header's K bit asks for one, 2 always (PWM only). 0 = ok.
     * j1850_send: transmit one frame; 0 = ok, <0 = bus error or arbitration lost.
     *             Our own frame is not returned by j1850_recv.
     * j1850_recv: wait up to timeout_ms for a frame; length (incl. CRC), 0 = timeout. */
    int (*j1850_open)(void *ctx, uint8_t mode, uint8_t node, uint8_t ifr);
    void (*j1850_close)(void *ctx);
    int (*j1850_send)(void *ctx, const uint8_t *frame, size_t n);
    int (*j1850_recv)(void *ctx, uint8_t *frame, size_t max, uint32_t timeout_ms);
} elm_io_t;

typedef struct {
    const elm_io_t *io;

    /* line input */
    char line[ELM_LINE_MAX];
    size_t line_len;
    bool line_overflow;
    char last[ELM_LINE_MAX]; /* repeated on an empty line */
    size_t in_remaining;     /* unread bytes of the current elm_input() buffer */
    bool discard_next;       /* drop the byte that interrupted a request */

    /* AT settings */
    bool echo, linefeed, spaces, headers, show_dlc, responses;
    bool auto_format, flow_ctl;
    uint8_t protocol;     /* 0..0xC, 0 = automatic */
    bool proto_auto;      /* ATSP 0 / ATSP Ax: search when needed */
    bool proto_found;     /* protocol confirmed on the bus */
    uint8_t timeout;      /* ATST, units of 4 ms */
    uint32_t header;      /* ATSH value; 0xFFFFFFFF = default */
    uint8_t can_priority; /* ATCP, upper 5 bits of 29-bit IDs */
    uint32_t filt_id, filt_mask;
    bool filt_set;
    bool filt_ext;
    struct {
        uint32_t id, mask;
        bool ext;
    } stn_filts[16];
    uint8_t stn_filt_n;
    uint32_t timeout_ms_override; /* STPTO / STPX T: in ms (0 = use ATST) */
    bool cea_en;
    uint8_t cea_addr; /* ATCEA hh extended addressing */
    bool stn_seg_rx, stn_seg_tx;
    bool var_dlc;     /* ATV1 variable DLC */
    uint8_t fc_mode; /* ATFC SM */
    uint32_t fc_header;
    bool fc_header_set;
    uint8_t fc_data[5];
    uint8_t fc_data_len;
    uint8_t user1_opts, user1_div; /* protocol B, ATPB / PP 2C, 2D */
    uint8_t user2_opts, user2_div; /* protocol C, PP 2E, 2F */
    elm_bus_t bus_override;        /* ATBUS */
    uint8_t stn_proto;             /* STN1170 protocol code (0 = derive from protocol) */

    /* CAN controller state */
    bool can_is_open;
    elm_can_cfg_t can_cfg;

    /* K-line settings */
    uint32_t k_baud;   /* ATIB */
    uint8_t k_iia;     /* ATIIA, 5-baud init address */
    uint8_t k_sw;      /* ATSW, keep-alive period in 20 ms units, 0 = off */
    uint8_t k_wm[6];   /* ATWM, keep-alive message (header + data) */
    uint8_t k_wm_len;  /* 0 = protocol default */
    bool k_kw_check;   /* ATKW: check key bytes after init */

    /* K-line state */
    bool k_is_open;
    bool k_session;    /* init done, ECU expects traffic within P3max */
    uint8_t k_kb[2];   /* key bytes from the last init */
    uint32_t k_last_ms; /* last bus activity */

    /* J1850 */
    uint8_t j_node;   /* ATTA, tester address (default F1) */
    uint8_t j_ifr;    /* ATIFR 0/1/2 */
    bool j_is_open;
    uint8_t j_mode;   /* protocol the driver is open for (1 or 2) */

    /* VAG KW1281 session */
    bool kw_session;
    uint8_t kw_counter; /* block counter for our next block */
    uint8_t kw_addr;
    uint32_t kw_baud;
} elm_t;

void elm_init(elm_t *e, const elm_io_t *io);

/* Feed bytes received from the host app. May block while a request runs. */
void elm_input(elm_t *e, const uint8_t *data, size_t n);

/* Call every ~100 ms while no input is pending: sends K-line keep-alive messages. */
void elm_poll(elm_t *e);

/* Line pair used for a CAN bitrate when no override is set. */
elm_bus_t elm_bus_for_bitrate(uint32_t bitrate);

#ifdef __cplusplus
}
#endif
