idf_component_register(SRCS "main.c" "can_twai.c" "kline_uart.c" "j1850.c" "power.c" "host_link.c" "link_uart.c" "link_bt.c" "link_ble.c" "link_wifi.c"
                       INCLUDE_DIRS "."
                       REQUIRES elmcore driver esp_driver_rmt esp_driver_gpio bt nvs_flash esp_timer esp_adc vfs esp_wifi esp_netif esp_event lwip)
