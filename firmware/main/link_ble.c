/*
 * BLE link for iPhone (iOS has no Bluetooth Classic SPP for third-party apps).
 *
 * Two GATT layouts that iOS OBD apps already know:
 *   FFF0: FFF1 notify (adapter -> app), FFF2 write (app -> adapter)  (Vgate / vLinker style)
 *   FFE0: FFE1 notify + write                                       (HM-10 style)
 * Replies go out on the layout the app last wrote to.
 */
#include <string.h>

#include "board.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gatts_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host_link.h"

#define APP_ID 0x55
#define MTU_MAX 247

enum { A_SVC, A_TX_DECL, A_TX_VAL, A_TX_CCC, A_RX_DECL, A_RX_VAL, A_FFF_COUNT };
enum { B_SVC, B_IO_DECL, B_IO_VAL, B_IO_CCC, B_FFE_COUNT };

static const uint16_t uuid_primary = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t uuid_char_decl = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t uuid_ccc = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint16_t uuid_fff0 = 0xFFF0, uuid_fff1 = 0xFFF1, uuid_fff2 = 0xFFF2;
static const uint16_t uuid_ffe0 = 0xFFE0, uuid_ffe1 = 0xFFE1;
static const uint8_t prop_notify = ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t prop_write = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static const uint8_t prop_rw_notify =
    ESP_GATT_CHAR_PROP_BIT_NOTIFY | ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static uint8_t ccc_fff[2], ccc_ffe[2], val_dummy[1];

#define PERM_RW (ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE)
#define DECL(prop) {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_char_decl, ESP_GATT_PERM_READ, 1, 1, (uint8_t *)&(prop)}}

static const esp_gatts_attr_db_t db_fff[A_FFF_COUNT] = {
    [A_SVC] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_primary, ESP_GATT_PERM_READ, 2, 2, (uint8_t *)&uuid_fff0}},
    [A_TX_DECL] = DECL(prop_notify),
    [A_TX_VAL] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_fff1, ESP_GATT_PERM_READ, MTU_MAX, 0, val_dummy}},
    [A_TX_CCC] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_ccc, PERM_RW, 2, 2, ccc_fff}},
    [A_RX_DECL] = DECL(prop_write),
    [A_RX_VAL] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_fff2, ESP_GATT_PERM_WRITE, MTU_MAX, 0, val_dummy}},
};

static const esp_gatts_attr_db_t db_ffe[B_FFE_COUNT] = {
    [B_SVC] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_primary, ESP_GATT_PERM_READ, 2, 2, (uint8_t *)&uuid_ffe0}},
    [B_IO_DECL] = DECL(prop_rw_notify),
    [B_IO_VAL] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_ffe1, PERM_RW, MTU_MAX, 0, val_dummy}},
    [B_IO_CCC] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&uuid_ccc, PERM_RW, 2, 2, ccc_ffe}},
};

static uint16_t h_fff[A_FFF_COUNT], h_ffe[B_FFE_COUNT];
static esp_gatt_if_t gif = ESP_GATT_IF_NONE;
static uint16_t conn_id;
static volatile bool connected;
static volatile uint16_t mtu = 23;
static volatile uint16_t tx_handle; /* notify handle of the layout in use */

static uint8_t svc_uuid128[16] = {
    /* 0000FFF0-0000-1000-8000-00805F9B34FB, little endian */
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xF0, 0xFF, 0x00, 0x00};

static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = false,
    .min_interval = 0x0006,
    .max_interval = 0x0010,
    .flag = ESP_BLE_ADV_FLAG_GEN_DISC,
    .service_uuid_len = sizeof(svc_uuid128),
    .p_service_uuid = svc_uuid128,
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min = 0x40,
    .adv_int_max = 0x80,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *p)
{
    (void)p;
    if (event == ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT) esp_ble_gap_start_advertising(&adv_params);
}

static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t ifc, esp_ble_gatts_cb_param_t *p)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        gif = ifc;
        esp_ble_gap_set_device_name(BT_DEVICE_NAME);
        esp_ble_gap_config_adv_data(&adv_data);
        esp_ble_gatts_create_attr_tab(db_fff, ifc, A_FFF_COUNT, 0);
        esp_ble_gatts_create_attr_tab(db_ffe, ifc, B_FFE_COUNT, 1);
        break;
    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (p->add_attr_tab.status != ESP_GATT_OK) break;
        if (p->add_attr_tab.num_handle == A_FFF_COUNT) {
            memcpy(h_fff, p->add_attr_tab.handles, sizeof(h_fff));
            esp_ble_gatts_start_service(h_fff[A_SVC]);
        } else if (p->add_attr_tab.num_handle == B_FFE_COUNT) {
            memcpy(h_ffe, p->add_attr_tab.handles, sizeof(h_ffe));
            esp_ble_gatts_start_service(h_ffe[B_SVC]);
        }
        break;
    case ESP_GATTS_CONNECT_EVT:
        conn_id = p->connect.conn_id;
        mtu = 23;
        tx_handle = h_fff[A_TX_VAL];
        connected = true;
        break;
    case ESP_GATTS_DISCONNECT_EVT:
        connected = false;
        esp_ble_gap_start_advertising(&adv_params);
        break;
    case ESP_GATTS_MTU_EVT:
        mtu = p->mtu.mtu;
        break;
    case ESP_GATTS_WRITE_EVT:
        if (p->write.is_prep) break;
        if (p->write.handle == h_fff[A_RX_VAL]) {
            tx_handle = h_fff[A_TX_VAL];
            host_link_rx(LINK_BLE, p->write.value, p->write.len);
        } else if (p->write.handle == h_ffe[B_IO_VAL]) {
            tx_handle = h_ffe[B_IO_VAL];
            host_link_rx(LINK_BLE, p->write.value, p->write.len);
        }
        break;
    default:
        break;
    }
}

void link_ble_start(void)
{
    esp_ble_gap_register_callback(gap_cb);
    esp_ble_gatts_register_callback(gatts_cb);
    esp_ble_gatt_set_local_mtu(MTU_MAX);
    esp_ble_gatts_app_register(APP_ID);
}

void link_ble_send(const uint8_t *d, size_t n)
{
    while (connected && n) {
        uint16_t m = mtu;
        size_t chunk = (m > 3) ? (size_t)(m - 3) : 20u;
        if (chunk > n) chunk = n;
        int tries = 0;
        while (esp_ble_gatts_send_indicate(gif, conn_id, tx_handle, chunk, (uint8_t *)d, false) != ESP_OK) {
            if (!connected || ++tries > 50) return;
            vTaskDelay(pdMS_TO_TICKS(5)); /* stack congested */
        }
        d += chunk;
        n -= chunk;
    }
}

bool link_ble_connected(void) { return connected; }
