/*
 * CAN through the ESP32 TWAI controller.
 *
 * Each OBD pin pair has its own transceiver. The single TWAI controller is
 * connected to the selected transceiver through the GPIO matrix when the
 * driver is installed; the others keep TXD high (recessive) and stay in
 * standby where the hardware allows it.
 */
#include <string.h>

#include "board.h"
#include "can_twai.h"
#include "driver/gpio.h"
#include "driver/twai.h"

#define APB_HZ 80000000u

typedef struct {
    int txd, rxd, stby; /* stby: high = standby, -1 = not wired */
} xcvr_t;

static const xcvr_t xcvr[] = {
    [ELM_BUS_HS] = {PIN_HS_TXD, PIN_HS_RXD, PIN_HS_STBY},
    [ELM_BUS_MS] = {PIN_MS_TXD, PIN_MS_RXD, PIN_MS_STBY},
    [ELM_BUS_FT] = {PIN_FT_TXD, PIN_FT_RXD, -1},
};

static bool installed;

static void out_level(int pin, int level)
{
    if (pin < 0) return;
    gpio_reset_pin(pin);
    gpio_set_level(pin, level);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
}

/* All transceivers idle: standby/sleep first, then TXD recessive (avoids dominant glitch). */
static void park_all(void)
{
    out_level(PIN_FT_EN, 0); /* TJA1055 sleep: EN = 0, STB_N = 0 */
    out_level(PIN_FT_STB_N, 0);
    for (int b = ELM_BUS_HS; b <= ELM_BUS_FT; b++) out_level(xcvr[b].stby, 1);
    for (int b = ELM_BUS_HS; b <= ELM_BUS_FT; b++) out_level(xcvr[b].txd, 1);
}

static void wake(elm_bus_t bus)
{
    if (bus == ELM_BUS_FT) {
        out_level(PIN_FT_STB_N, 1); /* normal mode: EN = 1, STB_N = 1 */
        out_level(PIN_FT_EN, 1);
    } else {
        out_level(xcvr[bus].stby, 0);
    }
}

/* Bit timing from the 80 MHz APB clock, ~80 % sample point. Bitrates that do
 * not divide it exactly (33.3k GM SW-CAN, 83.3k, 95.2k) get the closest even
 * prescaler; up to 0.5 % error is accepted, well inside CAN's tolerance. */
static bool timing_for(uint32_t bitrate, twai_timing_config_t *t)
{
    static const uint32_t quanta[] = {20, 16, 10, 8};
    if (bitrate == 0) return false;
    for (size_t i = 0; i < sizeof(quanta) / sizeof(quanta[0]); i++) {
        uint32_t tq = quanta[i];
        uint32_t step = 2 * bitrate * tq; /* brp must be even */
        uint32_t brp = 2 * ((APB_HZ + step / 2) / step);
        if (brp < 2 || brp > 128) continue;
        uint32_t actual = APB_HZ / (brp * tq);
        uint32_t err = actual > bitrate ? actual - bitrate : bitrate - actual;
        if (err * 200 > bitrate) continue; /* > 0.5 % */
        uint32_t tseg1 = tq * 4 / 5 - 1;
        uint32_t tseg2 = tq - 1 - tseg1;
        memset(t, 0, sizeof(*t));
        t->brp = brp;
        t->tseg_1 = tseg1;
        t->tseg_2 = tseg2;
        t->sjw = tseg2 < 4 ? tseg2 : 3;
        t->triple_sampling = false;
        return true;
    }
    return false;
}

void can_twai_init(void) { park_all(); }

int can_twai_open(void *ctx, const elm_can_cfg_t *cfg)
{
    (void)ctx;
    if (installed) can_twai_close(NULL);
    if (cfg->bus < ELM_BUS_HS || cfg->bus > ELM_BUS_FT) return -1;

    twai_timing_config_t t;
    if (!timing_for(cfg->bitrate, &t)) return -1;

    const xcvr_t *x = &xcvr[cfg->bus];
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        x->txd, x->rxd, cfg->listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.rx_queue_len = 64;
    g.tx_queue_len = 8;
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    wake(cfg->bus);
    if (twai_driver_install(&g, &t, &f) != ESP_OK) {
        park_all();
        return -1;
    }
    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        park_all();
        return -1;
    }
    installed = true;
    return 0;
}

void can_twai_close(void *ctx)
{
    (void)ctx;
    if (!installed) return;
    twai_stop();
    twai_driver_uninstall();
    installed = false;
    park_all();
}

int can_twai_send(void *ctx, const elm_frame_t *f)
{
    (void)ctx;
    if (!installed) return -1;
    twai_message_t m = {0};
    uint8_t dlc = f->dlc > 8 ? 8 : f->dlc;
    m.identifier = f->id;
    m.extd = f->ext;
    m.data_length_code = dlc;
    memcpy(m.data, f->data, dlc);
    if (twai_transmit(&m, pdMS_TO_TICKS(50)) == ESP_OK) return 0;
    twai_status_info_t s;
    if (twai_get_status_info(&s) == ESP_OK && s.state != TWAI_STATE_RUNNING) can_twai_close(NULL);
    return -1;
}

int can_twai_recv(void *ctx, elm_frame_t *f, uint32_t timeout_ms)
{
    (void)ctx;
    if (!installed) return -1;
    twai_message_t m;
    esp_err_t r = twai_receive(&m, pdMS_TO_TICKS(timeout_ms));
    if (r == ESP_OK) {
        if (m.rtr) return 0;
        f->id = m.identifier;
        f->ext = m.extd;
        f->dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
        memcpy(f->data, m.data, f->dlc);
        return 1;
    }
    twai_status_info_t s;
    if (r != ESP_ERR_TIMEOUT ||
        (twai_get_status_info(&s) == ESP_OK && s.state != TWAI_STATE_RUNNING)) {
        /* Bus off or stopped: drop the driver; the interpreter reopens on the next request. */
        can_twai_close(NULL);
        return -1;
    }
    return 0;
}
