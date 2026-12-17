/*
 * Sleep when the car is parked and nobody uses the adapter.
 *
 * Asleep: bus drivers & RF (WiFi/BT/BLE) stopped, BUS_PWR off, ESP32 in
 * deep sleep. Every POWER_CHECK_S the ESP32 wakes, measures the battery and
 * goes straight back to sleep unless
 *   - the engine runs (alternator: battery >= POWER_ENGINE_MV), or
 *   - the battery voltage moved by POWER_STEP_MV since we fell asleep
 *     (ignition on, door opened: the load changes the voltage), or
 *   - the BOOT button was pressed (wakes at once).
 */
#include "power.h"

#include "board.h"
#include "can_twai.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "j1850.h"
#include "kline_uart.h"

#define POWER_CHECK_S 8
#define POWER_IDLE_MS (10u * 60u * 1000u)
#define POWER_ENGINE_MV 13450
#define POWER_STEP_MV 200
#define POWER_NO_CAR_MV 6000

static RTC_DATA_ATTR uint16_t sleep_mv; /* battery when we fell asleep */
static uint16_t (*read_mv)(void);
static int64_t last_activity_us;

static uint16_t battery_avg(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += read_mv();
    return (uint16_t)(sum / 8);
}

static void bus_power(bool on)
{
    gpio_hold_dis(PIN_BUS_PWR);
    rtc_gpio_deinit(PIN_BUS_PWR);
    gpio_set_level(PIN_BUS_PWR, on ? 1 : 0);
    gpio_set_direction(PIN_BUS_PWR, GPIO_MODE_OUTPUT);
}

static void sleep_now(uint16_t mv, bool from_awake)
{
    if (from_awake) {
        can_twai_close(NULL);
        kline_uart_close(NULL);
        j1850_close(NULL);
        gpio_set_level(PIN_LED, 0);
        gpio_set_level(PIN_LED_LINK, 1); /* active-low: 1 = OFF */
        esp_wifi_stop();
        if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) esp_bluedroid_disable();
        if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) esp_bt_controller_disable();
        bus_power(false);
        vTaskDelay(pdMS_TO_TICKS(20));
        /* Re-sample under the exact same low-current load as power_boot() */
        mv = battery_avg();
    } else {
        bus_power(false);
    }
    sleep_mv = mv;
    gpio_hold_en(PIN_BUS_PWR); /* stays low through deep sleep */
    esp_sleep_enable_timer_wakeup((uint64_t)POWER_CHECK_S * 1000000u);
    esp_sleep_enable_ext0_wakeup(PIN_BOOT_BTN, 0);
    esp_deep_sleep_start();
}

static bool wake_reason(uint16_t mv)
{
    if (mv >= POWER_ENGINE_MV) return true;
    int d = (int)mv - (int)sleep_mv;
    return d >= POWER_STEP_MV || d <= -POWER_STEP_MV;
}

void power_boot(uint16_t (*battery_mv)(void))
{
    read_mv = battery_mv;
    uint32_t causes = esp_sleep_get_wakeup_causes();
    if ((causes & (1u << ESP_SLEEP_WAKEUP_TIMER)) && !(causes & (1u << ESP_SLEEP_WAKEUP_EXT0))) {
        uint16_t mv = battery_avg();
        if (!wake_reason(mv)) {
            /* follow slow drift (cooling battery) so it does not add up to a step */
            sleep_now((uint16_t)((sleep_mv * 3u + mv) / 4u), false);
        }
    }
    bus_power(true);
    last_activity_us = esp_timer_get_time();
}

void power_activity(void) { last_activity_us = esp_timer_get_time(); }

void power_poll(void)
{
    if (esp_timer_get_time() - last_activity_us < (int64_t)POWER_IDLE_MS * 1000) return;
    uint16_t mv = battery_avg();
    if (mv < POWER_NO_CAR_MV || mv >= POWER_ENGINE_MV) { /* USB only, or engine running */
        power_activity();
        return;
    }
    sleep_now(mv, true);
}
