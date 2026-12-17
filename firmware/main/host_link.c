#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "host_link.h"

#define CHUNK 64
#define OUT_MAX 256

typedef struct {
    uint8_t src;
    uint8_t len;
    uint8_t data[CHUNK];
} chunk_t;

static QueueHandle_t rxq;
static link_id_t active = LINK_UART;
static char outbuf[OUT_MAX];
static size_t out_len;

void host_link_init(void) { rxq = xQueueCreate(32, sizeof(chunk_t)); }

void host_link_rx(link_id_t src, const uint8_t *data, size_t n)
{
    while (n) {
        chunk_t c = {.src = (uint8_t)src};
        c.len = (uint8_t)(n > CHUNK ? CHUNK : n);
        memcpy(c.data, data, c.len);
        if (xQueueSend(rxq, &c, pdMS_TO_TICKS(100)) != pdTRUE) return; /* host flooding: drop */
        data += c.len;
        n -= c.len;
    }
}

size_t host_link_wait(uint8_t *buf, size_t cap, link_id_t *src, uint32_t timeout_ms)
{
    chunk_t c;
    if (xQueueReceive(rxq, &c, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return 0;
    size_t n = c.len < cap ? c.len : cap;
    memcpy(buf, c.data, n);
    *src = (link_id_t)c.src;
    if (active != *src) {
        out_len = 0;
        active = *src;
    }
    return n;
}

bool host_link_pending(void) { return uxQueueMessagesWaiting(rxq) > 0; }

static void flush(void)
{
    if (!out_len) return;
    switch (active) {
    case LINK_BT_SPP: link_bt_send((const uint8_t *)outbuf, out_len); break;
    case LINK_BLE: link_ble_send((const uint8_t *)outbuf, out_len); break;
    case LINK_WIFI: link_wifi_send((const uint8_t *)outbuf, out_len); break;
    default: link_uart_send((const uint8_t *)outbuf, out_len); break;
    }
    out_len = 0;
}

void host_link_write(const char *s, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        outbuf[out_len++] = s[i];
        if (s[i] == '\r' || s[i] == '>' || out_len == OUT_MAX) flush();
    }
}
