/* USB link: UART0 through the CH340 USB-serial bridge. */
#include "board.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host_link.h"

#define PORT UART_NUM_0

static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t buf[64];
    for (;;) {
        int n = uart_read_bytes(PORT, buf, 1, portMAX_DELAY);
        if (n > 0) {
            size_t avail = 0;
            uart_get_buffered_data_len(PORT, &avail);
            if (avail > sizeof(buf) - 1) avail = sizeof(buf) - 1;
            if (avail) n += uart_read_bytes(PORT, buf + 1, avail, 0);
            host_link_rx(LINK_UART, buf, (size_t)n);
        }
    }
}

void link_uart_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = HOST_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(PORT, 1024, 2048, 0, NULL, 0);
    uart_param_config(PORT, &cfg);
    xTaskCreate(uart_rx_task, "uart_rx", 3072, NULL, 6, NULL);
}

void link_uart_send(const uint8_t *d, size_t n) { uart_write_bytes(PORT, d, n); }
