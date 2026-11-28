#include "estado.h"

#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

static SemaphoreHandle_t s_mutex;
static estado_t s_estado;
static bool s_cambio;

float estado_limitar(float angulo)
{
    if (angulo < CONFIG_CR_ANG_MIN) return CONFIG_CR_ANG_MIN;
    if (angulo > CONFIG_CR_ANG_MAX) return CONFIG_CR_ANG_MAX;
    return angulo;
}

void estado_iniciar(void)
{
    s_mutex = xSemaphoreCreateMutex();
    memset(&s_estado, 0, sizeof(s_estado));
    s_estado.angulo_pedido = CONFIG_CR_ANG_REPOSO;
    s_estado.angulo_real = CONFIG_CR_ANG_REPOSO;
    strcpy(s_estado.modo_pi, "?");
    strcpy(s_estado.seguimiento, "-");
}

#define BLOQUEAR()   xSemaphoreTake(s_mutex, portMAX_DELAY)
#define LIBERAR()    xSemaphoreGive(s_mutex)

estado_t estado_leer(void)
{
    BLOQUEAR();
    estado_t copia = s_estado;
    LIBERAR();
    return copia;
}

void estado_pedir_manual(bool manual)
{
    BLOQUEAR();
    s_estado.manual = manual;
    s_cambio = true;
    LIBERAR();
}

void estado_pedir_angulo(float angulo)
{
    BLOQUEAR();
    s_estado.angulo_pedido = estado_limitar(angulo);
    s_cambio = true;
    LIBERAR();
}

bool estado_tomar_cambio(void)
{
    BLOQUEAR();
    bool c = s_cambio;
    s_cambio = false;
    LIBERAR();
    return c;
}

void estado_conexion(bool wifi, bool agente)
{
    BLOQUEAR();
    s_estado.wifi = wifi;
    s_estado.agente = agente;
    if (!agente) {
        strcpy(s_estado.modo_pi, "?");
        strcpy(s_estado.seguimiento, "-");
    }
    LIBERAR();
}

static void copiar(char *destino, size_t tam, const char *origen)
{
    strncpy(destino, origen, tam - 1);
    destino[tam - 1] = '\0';
}

void estado_modo_pi(const char *modo)
{
    BLOQUEAR();
    copiar(s_estado.modo_pi, sizeof(s_estado.modo_pi), modo);
    s_estado.t_ultimo_us = esp_timer_get_time();
    LIBERAR();
}

void estado_angulo_real(float angulo)
{
    BLOQUEAR();
    s_estado.angulo_real = angulo;
    s_estado.t_ultimo_us = esp_timer_get_time();
    LIBERAR();
}

void estado_seguimiento(const char *texto)
{
    BLOQUEAR();
    copiar(s_estado.seguimiento, sizeof(s_estado.seguimiento), texto);
    s_estado.t_ultimo_us = esp_timer_get_time();
    LIBERAR();
}
