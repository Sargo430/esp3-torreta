/*
 * WiFi e IP del agente guardados en la memoria flash (NVS).
 * Se cambian por USB con la consola (consola.c), sin volver a compilar.
 * Si nunca se configuraron, se usan los valores de compilación (sdkconfig.wifi).
 */
#pragma once
#include <stdbool.h>

typedef struct {
    char ssid[33];
    char clave[65];
    char agente_ip[16];
    char agente_puerto[6];
} config_red_t;

void config_red_cargar(void);                 /* llamar después de nvs_flash_init */
config_red_t config_red(void);                /* copia de la configuración actual */
bool config_red_guardar(const config_red_t *c);
