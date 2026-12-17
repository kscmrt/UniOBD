/*
 * Bluetooth Classic SPP link (Android, Windows). iPhone needs BLE: next step.
 * SPP runs in VFS mode so writes block on congestion instead of dropping data.
 */
#include <errno.h>
#include <string.h>
#include <unistd.h>

#include "board.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "esp_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host_link.h"

static SemaphoreHandle_t spp_mtx;
static volatile int spp_fd = -1;
static uint32_t spp_handle;

static void spp_read_task(void *arg)
{
    int fd = (int)(intptr_t)arg;
    uint8_t buf[64];
    for (;;) {
        ssize_t n = read(fd, buf, sizeof(buf));
        if (n > 0) {
            host_link_rx(LINK_BT_SPP, buf, (size_t)n);
        } else if (n == 0 || (n < 0 && errno != EAGAIN)) {
            break;
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    vTaskDelete(NULL);
}

static void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *p)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        esp_bt_gap_set_device_name(BT_DEVICE_NAME);
        esp_spp_vfs_register();
        esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, "SPP");
        break;
    case ESP_SPP_START_EVT:
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        break;
    case ESP_SPP_SRV_OPEN_EVT:
        xSemaphoreTake(spp_mtx, portMAX_DELAY);
        spp_fd = p->srv_open.fd;
        spp_handle = p->srv_open.handle;
        xSemaphoreGive(spp_mtx);
        xTaskCreate(spp_read_task, "spp_rx", 3072, (void *)(intptr_t)p->srv_open.fd, 6, NULL);
        break;
    case ESP_SPP_CLOSE_EVT:
        xSemaphoreTake(spp_mtx, portMAX_DELAY);
        if (spp_handle == p->close.handle) spp_fd = -1;
        xSemaphoreGive(spp_mtx);
        break;
    default:
        break;
    }
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *p)
{
    if (event == ESP_BT_GAP_CFM_REQ_EVT) {
        esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, true);
    }
}

bool link_bt_start(void)
{
    spp_mtx = xSemaphoreCreateMutex();
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if (esp_bt_controller_init(&cfg) != ESP_OK) return false;
    if (esp_bt_controller_enable(ESP_BT_MODE_BTDM) != ESP_OK) return false;
    if (esp_bluedroid_init() != ESP_OK || esp_bluedroid_enable() != ESP_OK) return false;

    esp_bt_gap_register_callback(gap_cb);

    /* Secure Simple Pairing "just works", legacy PIN 1234 for old hosts. */
    esp_bt_sp_param_t param = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(param, &iocap, sizeof(iocap));
    esp_bt_pin_code_t pin = {'1', '2', '3', '4'};
    esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin);

    esp_spp_register_callback(spp_cb);
    esp_spp_cfg_t spp_cfg = {
        .mode = ESP_SPP_MODE_VFS,
        .enable_l2cap_ertm = true,
        .tx_buffer_size = 0,
    };
    esp_spp_enhanced_init(&spp_cfg);
    return true;
}

void link_bt_send(const uint8_t *d, size_t n)
{
    if (!spp_mtx || n == 0) return;
    xSemaphoreTake(spp_mtx, portMAX_DELAY);
    int fd = spp_fd;
    int tries = 0;
    while (fd >= 0 && n) {
        ssize_t w = write(fd, d, n);
        if (w > 0) {
            d += w;
            n -= (size_t)w;
            tries = 0;
        } else if (w < 0 && errno == EAGAIN && ++tries <= 20) {
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            break;
        }
    }
    xSemaphoreGive(spp_mtx);
}

bool link_bt_connected(void) { return spp_fd >= 0; }
