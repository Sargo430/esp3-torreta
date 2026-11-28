idf_component_register(
    SRCS "main.c" "pantalla.c" "interfaz.c" "ros.c" "estado.c" "config_red.c" "wifi.c" "consola.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd esp_driver_spi esp_driver_i2c esp_driver_gpio esp_driver_ledc nvs_flash
             esp_wifi esp_netif esp_event esp_driver_uart esp_driver_usb_serial_jtag
)
