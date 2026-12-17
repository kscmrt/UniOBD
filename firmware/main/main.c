/*
 * Universal OBD adapter firmware: ELM327-compatible interpreter on ESP32.
 */
#include "board.h"
#include "can_twai.h"
#include "driver/gpio.h"
#include "elm.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host_link.h"
#include "j1850.h"
#include "kline_uart.h"
#include "nvs_flash.h"
#include "power.h"

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t adc_cali;
static adc_channel_t vbat_channel;

static void io_write(void *ctx, const char *s, size_t n)
{
    (void)ctx;
    host_link_write(s, n);
}

static bool io_host_pending(void *ctx)
{
    (void)ctx;
    return host_link_pending();
}

static uint32_t io_millis(void *ctx)
{
    (void)ctx;
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void io_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1));
}

static uint16_t io_battery_mv(void *ctx)
{
    (void)ctx;
    int raw = 0, mv = 0;
    if (!adc || adc_oneshot_read(adc, vbat_channel, &raw) != ESP_OK) return 0;
    if (adc_cali) adc_cali_raw_to_voltage(adc_cali, raw, &mv);
    else mv = raw * 3100 / 4095;
    uint16_t vbat = (uint16_t)((uint32_t)mv * VBAT_DIVIDER_NUM / VBAT_DIVIDER_DEN);
    return vbat > 200 ? (uint16_t)(vbat + 320) : vbat; /* compensate D1 SS34 diode drop */
}

static void battery_init(void)
{
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(PIN_VBAT_ADC, &unit, &vbat_channel) != ESP_OK) return;
    adc_oneshot_unit_init_cfg_t ucfg = {.unit_id = unit};
    if (adc_oneshot_new_unit(&ucfg, &adc) != ESP_OK) {
        adc = NULL;
        return;
    }
    adc_oneshot_chan_cfg_t ccfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_oneshot_config_channel(adc, vbat_channel, &ccfg);
    adc_cali_line_fitting_config_t cal = {
        .unit_id = unit, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    if (adc_cali_create_scheme_line_fitting(&cal, &adc_cali) != ESP_OK) adc_cali = NULL;
}

static uint16_t battery_now(void) { return io_battery_mv(NULL); }

static const elm_io_t io = {
    .write = io_write,
    .host_pending = io_host_pending,
    .can_open = can_twai_open,
    .can_close = can_twai_close,
    .can_send = can_twai_send,
    .can_recv = can_twai_recv,
    .millis = io_millis,
    .delay_ms = io_delay,
    .battery_mv = io_battery_mv,
    .kline_open = kline_uart_open,
    .kline_close = kline_uart_close,
    .kline_level = kline_uart_level,
    .kline_send = kline_uart_send,
    .kline_recv = kline_uart_recv,
    .j1850_open = j1850_open,
    .j1850_close = j1850_close,
    .j1850_send = j1850_send,
    .j1850_recv = j1850_recv,
};

static elm_t elm;
static int64_t led_flash_until_us;

static void led_init(void)
{
    gpio_reset_pin(PIN_LED);
    gpio_set_level(PIN_LED, 0);
    gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
    gpio_reset_pin(PIN_LED_LINK);
    gpio_set_level(PIN_LED_LINK, 1); /* active-low: 1 = OFF */
    gpio_set_direction(PIN_LED_LINK, GPIO_MODE_OUTPUT);
}

static void led_update(bool activity)
{
    int64_t now = esp_timer_get_time();
    if (activity) led_flash_until_us = now + 80000;
    bool on = (now < led_flash_until_us) || ((now / 100000) % 20 == 0);
    gpio_set_level(PIN_LED, on ? 1 : 0);

    bool linked = link_bt_connected() || link_ble_connected() || link_wifi_connected();
    bool link_on = linked || ((now / 500000) % 4 == 0); /* solid when connected, 500ms/2s blink when waiting */
    gpio_set_level(PIN_LED_LINK, link_on ? 0 : 1);
}

static void elm_task(void *arg)
{
    (void)arg;
    uint8_t buf[64];
    for (;;) {
        link_id_t src;
        size_t n = host_link_wait(buf, sizeof(buf), &src, 100);
        if (n) {
            led_update(true);
            power_activity();
            elm_input(&elm, buf, n);
        } else {
            led_update(false);
            elm_poll(&elm); /* idle: K-line keep-alive */
            power_poll();   /* parked and unused for a while: deep sleep */
        }
    }
}

void app_main(void)
{
    /* after a sleep check-up wake this returns only if the car needs us */
    battery_init();
    power_boot(battery_now);
    led_init();

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    can_twai_init();
    kline_uart_init();
    j1850_init();
    host_link_init();
    elm_init(&elm, &io);

    link_uart_start();
    if (link_bt_start()) link_ble_start();
    link_wifi_start();

    /* core 1: the J1850 receive interrupt is installed on the elm task's core and
     * busy-waits during an IFR; keep it away from the Bluetooth stack on core 0 */
    xTaskCreatePinnedToCore(elm_task, "elm", 6144, NULL, 5, NULL, 1);
}
