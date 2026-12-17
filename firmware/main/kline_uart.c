/*
 * K-line through UART2 and the discrete driver (hardware/TASARIM.md section 6).
 *
 * TX: GPIO high turns the 2N7002 on and pulls K low, so the UART TX signal is
 * inverted. RX comes through a resistor divider and is not inverted.
 * L line: GPIO25, high = L pulled low; only used during 5-baud / fast init.
 * Init patterns are driven with the pins as plain GPIOs; kline_uart_open()
 * hands K back to the UART.
 */
#include "kline_uart.h"

#include "board.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"

#define K_UART UART_NUM_2
#define K_RX_BUF 512

static bool installed;

static void l_release(void)
{
    gpio_reset_pin(PIN_L_TX);
    gpio_set_direction(PIN_L_TX, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_L_TX, 0);
}

void kline_uart_init(void)
{
    /* K released until first use: TX pin low = transistor off */
    gpio_reset_pin(PIN_K_TX);
    gpio_set_direction(PIN_K_TX, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_K_TX, 0);
    l_release();
}

int kline_uart_open(void *ctx, uint32_t baud)
{
    (void)ctx;
    if (!installed) {
        if (uart_driver_install(K_UART, K_RX_BUF, 0, 0, NULL, 0) != ESP_OK) return -1;
        installed = true;
    }
    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_param_config(K_UART, &cfg) != ESP_OK) return -1;
    uart_set_line_inverse(K_UART, UART_SIGNAL_TXD_INV);
    if (uart_set_pin(K_UART, PIN_K_TX, PIN_K_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return -1;
    /* Hand over every byte at once: message ends are found by timing. */
    uart_set_rx_full_threshold(K_UART, 1);
    uart_set_rx_timeout(K_UART, 1);
    l_release();
    uart_flush_input(K_UART);
    return 0;
}

void kline_uart_close(void *ctx)
{
    (void)ctx;
    if (installed) {
        uart_driver_delete(K_UART);
        installed = false;
    }
    kline_uart_init();
}

void kline_uart_level(void *ctx, bool low)
{
    (void)ctx;
    /* Plain GPIO output detaches the UART signal from the pin. */
    gpio_reset_pin(PIN_K_TX);
    gpio_set_direction(PIN_K_TX, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_K_TX, low ? 1 : 0);
    gpio_set_level(PIN_L_TX, low ? 1 : 0);
}

int kline_uart_send(void *ctx, uint8_t b)
{
    (void)ctx;
    if (!installed) return -1;
    return uart_write_bytes(K_UART, &b, 1) == 1 ? 0 : -1;
}

int kline_uart_recv(void *ctx, uint8_t *b, uint32_t timeout_ms)
{
    (void)ctx;
    if (!installed) return 0;
    TickType_t t = pdMS_TO_TICKS(timeout_ms);
    return uart_read_bytes(K_UART, b, 1, t ? t : 1) == 1 ? 1 : 0;
}
