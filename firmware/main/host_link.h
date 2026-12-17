#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Host links (USB serial, Bluetooth SPP; BLE and WiFi later) feed one input
 * queue. Replies go to the link that sent the last command.
 */
typedef enum {
    LINK_UART = 0,
    LINK_BT_SPP = 1,
    LINK_BLE = 2,
    LINK_WIFI = 3,
    LINK_COUNT
} link_id_t;

void host_link_init(void);

/* Called by a link driver with bytes from the host app. */
void host_link_rx(link_id_t src, const uint8_t *data, size_t n);

/* Waits up to timeout_ms for input; returns bytes copied (0 on timeout) and the source link. */
size_t host_link_wait(uint8_t *buf, size_t cap, link_id_t *src, uint32_t timeout_ms);

bool host_link_pending(void);

/* Send to the active link (buffered; flushed at line ends and the prompt). */
void host_link_write(const char *s, size_t n);

/* Link driver hooks */
void link_uart_start(void);
void link_uart_send(const uint8_t *d, size_t n);
bool link_bt_start(void);
void link_bt_send(const uint8_t *d, size_t n);
bool link_bt_connected(void);
void link_ble_start(void); /* after link_bt_start(): needs the Bluedroid stack */
void link_ble_send(const uint8_t *d, size_t n);
bool link_ble_connected(void);
void link_wifi_start(void);
void link_wifi_send(const uint8_t *d, size_t n);
bool link_wifi_connected(void);
