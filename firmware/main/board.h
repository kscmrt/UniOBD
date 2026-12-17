/*
 * Pin map. Rev 0 = ESP32 DevKitC on breadboard; the PCB will keep the same map.
 *
 * Avoided: strapping pins 0, 2, 5, 12, 15 for bus signals; flash pins 6..11.
 * PCB notes:
 *  - GPIO15 pulled low silences the ROM boot log on UART0 (keeps the PC link clean).
 *  - TJA1055 EN / STB_N need pull-downs so the FT-CAN transceiver sleeps during boot.
 */
#pragma once

/* HS-CAN, OBD pins 6/14 (TJA1051 / SN65HVD230) */
#define PIN_HS_TXD 4
#define PIN_HS_RXD 34
#define PIN_HS_STBY 18 /* TJA1051 S pin: high = silent (listen only); -1 if not wired */

/* MS-CAN, OBD pins 3/11 */
#define PIN_MS_TXD 13
#define PIN_MS_RXD 35
#define PIN_MS_STBY 19

/* FT-CAN, OBD pins 1/9 (TJA1055/3) */
#define PIN_FT_TXD 14
#define PIN_FT_RXD 36
#define PIN_FT_EN 27
#define PIN_FT_STB_N 26

#define PIN_FT_ERR_N 39

/* K-line, discrete driver (hardware/TASARIM.md section 6), driver in kline_uart.c.
 * TX drives a 2N7002 gate: UART2 TX must be inverted (uart_set_line_inverse). */
#define PIN_K_TX 17
#define PIN_K_RX 16
#define PIN_L_TX 25

/* SAE J1850, discrete driver (hardware/TASARIM.md, J1850), driver in j1850.c */
#define PIN_J_TXP 21  /* high = Bus+ (pin 2) active */
#define PIN_J_TXM 22  /* high = Bus- (pin 10) pulled low, PWM only */
#define PIN_J_VSEL 23 /* high = 5 V bus level (PWM), low = ~8 V (VPW) */
#define PIN_J_RX 33   /* low while Bus+ is active */

/* Battery: OBD pin 16 -> 100k -> ADC -> 22k -> GND */
#define PIN_VBAT_ADC 32
#define VBAT_DIVIDER_NUM 122 /* (100k + 22k) / 22k */
#define VBAT_DIVIDER_DEN 22

#define PIN_LED 2
#define PIN_LED_LINK 5 /* active-low blue BT/BLE/WiFi link LED */

/* Sleep (power.c). GPIO12 is a strapping pin: R9 keeps it low at boot = bus power off. */
#define PIN_BUS_PWR 12  /* high = TJA1051 5 V and J1850 LM317 powered */
#define PIN_BOOT_BTN 0  /* BOOT button, wakes from deep sleep */

/* Host link */
#define HOST_UART_BAUD 38400
#define BT_DEVICE_NAME "UniOBD" /* Bluetooth, BLE (and later WiFi) name shown to users */
