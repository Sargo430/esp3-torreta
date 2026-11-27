idf_component_register(
    SRCS "main.c" "pantalla.c" "interfaz.c" "ros.c" "estado.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd esp_driver_spi esp_driver_i2c esp_driver_gpio esp_driver_ledc nvs_flash
)
