/*
 * SAE J1850 driver.
 *
 * Hardware (hardware/TASARIM.md, J1850):
 *   PIN_J_TXP high  -> Bus+ (pin 2) driven to the LM317 level (active)
 *   PIN_J_TXM high  -> Bus- (pin 10) pulled low (active, PWM only)
 *   PIN_J_VSEL high -> 5 V level for PWM, low -> ~8 V for VPW
 *   PIN_J_RX        <- Bus+ through an NPN: low while the bus is active
 *
 * Receive: the RMT peripheral measures pulse widths; a frame ends when the
 * line stays unchanged longer than the end-of-data time. Decoding runs in the
 * RMT interrupt, which also sends the PWM in-frame response (IFR): it must
 * start within ~24 us of end-of-data, too soon for a task.
 *
 * Transmit: bit-banged against the CPU cycle counter with interrupts off on
 * this core (PWM bits are 8/16 us). Every passive period is sampled: if the
 * bus is active while we are passive, another node won arbitration.
 *
 * Symbol timing (SAE J1850, nominal):
 *   PWM 41.6k: bit 24 us, "1" = 8 us active, "0" = 16 us active,
 *              SOF 32 us active + 16 passive, EOD 48 us, IFR = SOF + byte.
 *   VPW 10.4k: SOF 200 us active; then alternating passive/active symbols,
 *              passive 64 = "0", 128 = "1"; active 64 = "1", 128 = "0"; EOD 200 us.
 */
#include "j1850.h"

#include <string.h>

#include "board.h"
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "soc/gpio_reg.h"

#define J_FRAME_MAX 12
#define RX_SYMBOLS 128
#define PWM_EOD_US 48
#define PWM_IDLE_US 36   /* longest in-frame symbol is 32 us (SOF) */
#define VPW_IDLE_US 240  /* longest in-frame symbol is 200 us (SOF), EOF is 280 */

typedef struct {
    uint8_t n;
    uint8_t b[J_FRAME_MAX];
} frame_t;

static rmt_channel_handle_t rx_chan;
static rmt_symbol_word_t rx_buf[RX_SYMBOLS];
static rmt_receive_config_t rx_cfg;
static QueueHandle_t rx_q;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t j_mode; /* 0 closed, 1 PWM, 2 VPW */
static uint8_t j_node, j_ifr;
static volatile bool own_expected; /* our last frame will come back on the receiver */
static frame_t own;

#define TXP_MASK (1u << PIN_J_TXP)
#define TXM_MASK (1u << PIN_J_TXM)
#define RX_MASK (1u << (PIN_J_RX - 32))

static inline IRAM_ATTR bool bus_active(void) { return (REG_READ(GPIO_IN1_REG) & RX_MASK) == 0; }

static inline IRAM_ATTR void drive(bool active)
{
    uint32_t m = TXP_MASK | (j_mode == 1 ? TXM_MASK : 0);
    REG_WRITE(active ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, m);
}

/* ---------- transmit (bit-bang) ---------- */

typedef struct {
    uint32_t t0;      /* cycle count at the start of the frame */
    uint32_t us;      /* elapsed microseconds of the schedule */
    uint32_t per_us;  /* CPU cycles per microsecond */
    bool lost;
} sched_t;

static inline IRAM_ATTR void wait_until(const sched_t *s, uint32_t us)
{
    uint32_t target = s->t0 + us * s->per_us;
    while ((int32_t)(esp_cpu_get_cycle_count() - target) < 0) {
    }
}

/* One symbol: level for us microseconds. Passive symbols are sampled in the middle. */
static IRAM_ATTR void symbol(sched_t *s, bool active, uint32_t us)
{
    if (s->lost) return;
    drive(active);
    if (!active) {
        wait_until(s, s->us + us / 2);
        if (bus_active()) {
            s->lost = true; /* someone else's dominant symbol: stop sending */
            return;
        }
    }
    s->us += us;
    wait_until(s, s->us);
}

static IRAM_ATTR void pwm_byte(sched_t *s, uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        bool one = (b >> i) & 1;
        symbol(s, true, one ? 8 : 16);
        symbol(s, false, one ? 16 : 8);
    }
}

static IRAM_ATTR bool pwm_send(const uint8_t *d, size_t n)
{
    sched_t s = {esp_cpu_get_cycle_count(), 0, esp_rom_get_cpu_ticks_per_us(), false};
    symbol(&s, true, 32);
    symbol(&s, false, 16);
    for (size_t i = 0; i < n; i++) pwm_byte(&s, d[i]);
    drive(false);
    return !s.lost;
}

static IRAM_ATTR bool vpw_send(const uint8_t *d, size_t n)
{
    sched_t s = {esp_cpu_get_cycle_count(), 0, esp_rom_get_cpu_ticks_per_us(), false};
    symbol(&s, true, 200);
    bool active = false; /* the first data symbol is passive */
    for (size_t i = 0; i < n; i++) {
        for (int k = 7; k >= 0; k--) {
            bool one = (d[i] >> k) & 1;
            bool longsym = active ? !one : one;
            symbol(&s, active, longsym ? 128 : 64);
            active = !active;
        }
    }
    drive(false);
    return !s.lost;
}

/* ---------- receive (RMT interrupt) ---------- */

/* Durations as a flat list of (active, us); returns the count. */
static IRAM_ATTR int flatten(const rmt_symbol_word_t *w, size_t nw, uint8_t *lv, uint16_t *us, int max)
{
    int n = 0;
    for (size_t i = 0; i < nw && n + 2 <= max; i++) {
        if (w[i].duration0 == 0) break;
        lv[n] = (uint8_t)w[i].level0;
        us[n++] = (uint16_t)w[i].duration0;
        if (w[i].duration1 == 0) break;
        lv[n] = (uint8_t)w[i].level1;
        us[n++] = (uint16_t)w[i].duration1;
    }
    return n;
}

static IRAM_ATTR int decode_pwm(const uint8_t *lv, const uint16_t *us, int n, uint8_t *out)
{
    if (n < 1 || !lv[0] || us[0] < 26 || us[0] > 40) return 0; /* SOF */
    int bits = 0;
    for (int i = 1; i < n && bits < J_FRAME_MAX * 8; i++) {
        if (!lv[i]) continue;
        if (us[i] < 4 || us[i] > 22) return 0;
        bool one = us[i] < 12;
        if (bits % 8 == 0) out[bits / 8] = 0;
        out[bits / 8] = (uint8_t)((out[bits / 8] << 1) | one);
        bits++;
    }
    return bits / 8;
}

static IRAM_ATTR int decode_vpw(const uint8_t *lv, const uint16_t *us, int n, uint8_t *out)
{
    if (n < 1 || !lv[0] || us[0] < 163 || us[0] > 239) return 0; /* SOF */
    int bits = 0;
    for (int i = 1; i < n && bits < J_FRAME_MAX * 8; i++) {
        if (us[i] < 34 || us[i] > 163) break; /* EOD or noise ends the frame */
        bool longsym = us[i] > 96;
        bool one = lv[i] ? !longsym : longsym;
        if (bits % 8 == 0) out[bits / 8] = 0;
        out[bits / 8] = (uint8_t)((out[bits / 8] << 1) | one);
        bits++;
    }
    return bits / 8;
}

/* SAE J1850 CRC-8 check (poly 0x1D, init 0xFF, inverted); IRAM copy for the ISR. */
static IRAM_ATTR bool crc_ok(const uint8_t *d, int n)
{
    if (n < 2) return false;
    uint8_t crc = 0xFF;
    for (int i = 0; i < n - 1; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x1D : crc << 1);
    }
    return (uint8_t)~crc == d[n - 1];
}

/* PWM in-frame response: SOF + our address, starting at end-of-data. */
static IRAM_ATTR void send_ifr(uint16_t last_active_us, uint32_t t_isr)
{
    /* the receiver fired PWM_IDLE_US after the last edge; compensate for ISR/decode time */
    uint32_t elapsed_us = (esp_cpu_get_cycle_count() - t_isr) / esp_rom_get_cpu_ticks_per_us();
    int since_bit_end = (PWM_IDLE_US - (24 - (int)last_active_us)) + (int)elapsed_us;
    if (since_bit_end < PWM_EOD_US) esp_rom_delay_us((uint32_t)(PWM_EOD_US - since_bit_end));
    sched_t s = {esp_cpu_get_cycle_count(), 0, esp_rom_get_cpu_ticks_per_us(), false};
    symbol(&s, true, 32);
    symbol(&s, false, 16);
    pwm_byte(&s, j_node);
    drive(false);
}

static IRAM_ATTR bool on_rx_done(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *ed, void *arg)
{
    (void)arg;
    uint32_t t_isr = esp_cpu_get_cycle_count();
    static uint8_t lv[RX_SYMBOLS * 2];
    static uint16_t us[RX_SYMBOLS * 2];
    BaseType_t woke = pdFALSE;
    int n = flatten(ed->received_symbols, ed->num_symbols, lv, us, RX_SYMBOLS * 2);
    frame_t f;
    f.n = (uint8_t)(j_mode == 1 ? decode_pwm(lv, us, n, f.b) : decode_vpw(lv, us, n, f.b));

    bool mine = own_expected && f.n == own.n && memcmp(f.b, own.b, f.n) == 0;
    if (mine) own_expected = false;
    if (f.n >= 4 && !mine) { /* shorter: an IFR or a fragment */
        /* acknowledge only a frame that arrived intact (bad CRC: no IFR, as SAE J1850 requires) */
        if (j_mode == 1 && (j_ifr == 2 || (j_ifr == 1 && !(f.b[0] & 0x08))) && crc_ok(f.b, f.n)) {
            uint16_t last_active = 16;
            for (int i = n - 1; i >= 0; i--)
                if (lv[i]) { last_active = us[i]; break; }
            send_ifr(last_active, t_isr);
        }
        xQueueSendFromISR(rx_q, &f, &woke);
    }
    rmt_receive(ch, rx_buf, sizeof(rx_buf), &rx_cfg);
    return woke == pdTRUE;
}

/* ---------- elm_io_t callbacks ---------- */

void j1850_init(void)
{
    gpio_config_t out = {
        .pin_bit_mask = (1ull << PIN_J_TXP) | (1ull << PIN_J_TXM) | (1ull << PIN_J_VSEL),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_set_level(PIN_J_TXP, 0);
    gpio_set_level(PIN_J_TXM, 0);
    gpio_set_level(PIN_J_VSEL, 0);
    gpio_config_t in = {.pin_bit_mask = 1ull << PIN_J_RX, .mode = GPIO_MODE_INPUT};
    gpio_config(&in);
    rx_q = xQueueCreate(8, sizeof(frame_t));
}

int j1850_open(void *ctx, uint8_t mode, uint8_t node, uint8_t ifr)
{
    (void)ctx;
    if (mode != 1 && mode != 2) return -1;
    j1850_close(NULL);
    j_node = node;
    j_ifr = ifr;
    gpio_set_level(PIN_J_VSEL, mode == 1); /* 5 V for PWM */
    rmt_rx_channel_config_t cfg = {
        .gpio_num = PIN_J_RX,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000, /* 1 us ticks */
        .mem_block_symbols = RX_SYMBOLS,
        .flags.invert_in = true,  /* level 1 = bus active */
    };
    if (rmt_new_rx_channel(&cfg, &rx_chan) != ESP_OK) return -1;
    rmt_rx_event_callbacks_t cbs = {.on_recv_done = on_rx_done};
    rmt_rx_register_event_callbacks(rx_chan, &cbs, NULL);
    rmt_enable(rx_chan);
    rx_cfg.signal_range_min_ns = 2000; /* glitch filter */
    rx_cfg.signal_range_max_ns = (mode == 1 ? PWM_IDLE_US : VPW_IDLE_US) * 1000u;
    xQueueReset(rx_q);
    j_mode = mode;
    vTaskDelay(pdMS_TO_TICKS(5)); /* LM317 output settles on the new level */
    if (rmt_receive(rx_chan, rx_buf, sizeof(rx_buf), &rx_cfg) != ESP_OK) {
        j1850_close(NULL);
        return -1;
    }
    return 0;
}

void j1850_close(void *ctx)
{
    (void)ctx;
    if (rx_chan) {
        rmt_disable(rx_chan);
        rmt_del_channel(rx_chan);
        rx_chan = NULL;
    }
    j_mode = 0;
    gpio_set_level(PIN_J_TXP, 0);
    gpio_set_level(PIN_J_TXM, 0);
    gpio_set_level(PIN_J_VSEL, 0);
}

int j1850_send(void *ctx, const uint8_t *frame, size_t n)
{
    (void)ctx;
    if (!j_mode || n < 1 || n > J_FRAME_MAX) return -1;
    /* wait for an idle bus (inter-frame separation) */
    uint32_t idle_us = j_mode == 1 ? 96 : 300;
    uint32_t start = esp_cpu_get_cycle_count();
    uint32_t per_us = esp_rom_get_cpu_ticks_per_us();
    uint32_t quiet_since = esp_cpu_get_cycle_count();
    for (;;) {
        uint32_t now = esp_cpu_get_cycle_count();
        if (bus_active()) quiet_since = now;
        else if ((now - quiet_since) / per_us >= idle_us) break;
        if ((now - start) / per_us > 50000) return -1; /* bus stuck active */
    }
    portENTER_CRITICAL(&mux);
    memcpy(own.b, frame, n);
    own.n = (uint8_t)n;
    own_expected = true;
    bool ok = j_mode == 1 ? pwm_send(frame, n) : vpw_send(frame, n);
    if (!ok) own_expected = false;
    portEXIT_CRITICAL(&mux);
    return ok ? 0 : -1;
}

int j1850_recv(void *ctx, uint8_t *frame, size_t max, uint32_t timeout_ms)
{
    (void)ctx;
    frame_t f;
    if (!j_mode || xQueueReceive(rx_q, &f, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return 0;
    size_t n = f.n < max ? f.n : max;
    memcpy(frame, f.b, n);
    return (int)n;
}
