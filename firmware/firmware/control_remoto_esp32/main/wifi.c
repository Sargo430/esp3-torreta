#include "wifi.h"

#include <string.h>
#include "config_red.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

static const char *TAG = "wifi";
static EventGroupHandle_t s_eventos;
#define CONECTADO BIT0

static void al_evento(void *arg, esp_event_base_t base, int32_t id, void *datos)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_eventos, CONECTADO);
        vTaskDelay(pdMS_TO_TICKS(1000));          /* reintenta cada segundo, para siempre */
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)datos;
        ESP_LOGI(TAG, "Conectado, IP " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_eventos, CONECTADO);
    }
}

void wifi_iniciar(void)
{
    s_eventos = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, al_evento, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, al_evento, NULL));

    config_red_t c = config_red();
    wifi_config_t w = {0};
    strncpy((char *)w.sta.ssid, c.ssid, sizeof(w.sta.ssid));
    strncpy((char *)w.sta.password, c.clave, sizeof(w.sta.password));
    w.sta.threshold.authmode = c.clave[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &w));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);                /* menos latencia para micro-ROS */
    ESP_LOGI(TAG, "Conectando a '%s'...", c.ssid);
}

bool wifi_esperar(int ms)
{
    return xEventGroupWaitBits(s_eventos, CONECTADO, pdFALSE, pdTRUE, pdMS_TO_TICKS(ms)) & CONECTADO;
}

bool wifi_conectado(void)
{
    return s_eventos && (xEventGroupGetBits(s_eventos) & CONECTADO);
}
