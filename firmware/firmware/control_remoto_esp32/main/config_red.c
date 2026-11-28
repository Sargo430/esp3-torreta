#include "config_red.h"

#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"

static const char *TAG = "config_red";
static config_red_t s_cfg;

static void copiar(char *d, size_t tam, const char *o)
{
    strncpy(d, o ? o : "", tam - 1);
    d[tam - 1] = '\0';
}

static void leer(nvs_handle_t h, const char *clave, char *destino, size_t tam)
{
    size_t largo = tam;
    char tmp[80];
    if (largo > sizeof(tmp)) largo = sizeof(tmp);
    if (nvs_get_str(h, clave, tmp, &largo) == ESP_OK) {
        copiar(destino, tam, tmp);
    }
}

void config_red_cargar(void)
{
    /* valores de compilación */
    copiar(s_cfg.ssid, sizeof(s_cfg.ssid), CONFIG_ESP_WIFI_SSID);
    copiar(s_cfg.clave, sizeof(s_cfg.clave), CONFIG_ESP_WIFI_PASSWORD);
    copiar(s_cfg.agente_ip, sizeof(s_cfg.agente_ip), CONFIG_MICRO_ROS_AGENT_IP);
    copiar(s_cfg.agente_puerto, sizeof(s_cfg.agente_puerto), CONFIG_MICRO_ROS_AGENT_PORT);

    /* lo guardado por la consola tiene prioridad */
    nvs_handle_t h;
    if (nvs_open("red", NVS_READONLY, &h) == ESP_OK) {
        leer(h, "ssid", s_cfg.ssid, sizeof(s_cfg.ssid));
        leer(h, "clave", s_cfg.clave, sizeof(s_cfg.clave));
        leer(h, "ip", s_cfg.agente_ip, sizeof(s_cfg.agente_ip));
        leer(h, "puerto", s_cfg.agente_puerto, sizeof(s_cfg.agente_puerto));
        nvs_close(h);
    }
    ESP_LOGI(TAG, "WiFi '%s', agente %s:%s", s_cfg.ssid, s_cfg.agente_ip, s_cfg.agente_puerto);
}

config_red_t config_red(void)
{
    return s_cfg;
}

bool config_red_guardar(const config_red_t *c)
{
    nvs_handle_t h;
    if (nvs_open("red", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_str(h, "ssid", c->ssid) == ESP_OK &&
              nvs_set_str(h, "clave", c->clave) == ESP_OK &&
              nvs_set_str(h, "ip", c->agente_ip) == ESP_OK &&
              nvs_set_str(h, "puerto", c->agente_puerto) == ESP_OK &&
              nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) s_cfg = *c;
    return ok;
}
