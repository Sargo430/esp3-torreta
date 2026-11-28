/*
 * Control remoto táctil de la cámara pan/tilt (bonificación micro-ROS).
 * Placa: ESP32-2424S012C (ESP32-C3, pantalla redonda 1,28" GC9A01, touch CST816).
 *
 * El touch elige AUTO / MANUAL y, en MANUAL, el ángulo del tercer servo
 * (actuador, 90°-120°). Todo pasa por ROS 2: la Raspberry decide y mueve el servo.
 */
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "nvs_flash.h"

#include "config_red.h"
#include "consola.h"
#include "estado.h"
#include "interfaz.h"
#include "pantalla.h"
#include "ros.h"
#include "wifi.h"

void app_main(void)
{
    esp_err_t err = nvs_flash_init();                     /* el WiFi la necesita */
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    estado_iniciar();
    lv_display_t *disp = pantalla_iniciar();
    lvgl_port_lock(0);
    interfaz_crear(disp);
    lvgl_port_unlock();

    config_red_cargar();                                  /* WiFi e IP de la Pi (flash) */
    consola_iniciar();                                    /* configurar por USB */
    wifi_iniciar();
    ros_iniciar();                                        /* micro-ROS */
    ESP_LOGI("main", "Control remoto listo");
}
