#pragma once

#include <stdbool.h>
#include <stdint.h>

/* K-line on UART2 with the discrete driver; callbacks for elm_io_t. */
void kline_uart_init(void);
int kline_uart_open(void *ctx, uint32_t baud);
void kline_uart_close(void *ctx);
void kline_uart_level(void *ctx, bool low);
int kline_uart_send(void *ctx, uint8_t b);
int kline_uart_recv(void *ctx, uint8_t *b, uint32_t timeout_ms);
