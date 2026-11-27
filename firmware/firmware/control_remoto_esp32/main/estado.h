/*
 * Estado compartido entre la interfaz (tarea de LVGL) y micro-ROS (tarea ROS).
 * Todo acceso pasa por estas funciones, que usan un mutex.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* lo que pide el usuario (interfaz -> ROS) */
    bool manual;            /* true = modo MANUAL pedido con el touch */
    float angulo_pedido;    /* grados, dentro de [CR_ANG_MIN, CR_ANG_MAX] */
    /* lo que informa la Raspberry (ROS -> interfaz) */
    bool wifi;              /* conectado al WiFi */
    bool agente;            /* conectado al agente micro-ROS de la Raspberry */
    char modo_pi[12];       /* "AUTO" / "MANUAL": lo que la Pi está aplicando */
    float angulo_real;      /* ángulo actual del actuador (de servos_node) */
    char seguimiento[16];   /* ESPERANDO / SIGUIENDO / PERDIDO / RETORNANDO */
    int64_t t_ultimo_us;    /* último mensaje recibido de la Pi */
} estado_t;

void estado_iniciar(void);
estado_t estado_leer(void);                       /* copia */

/* interfaz -> ROS (marcan "hay cambio" para publicarlo de inmediato) */
void estado_pedir_manual(bool manual);
void estado_pedir_angulo(float angulo);
bool estado_tomar_cambio(void);                   /* true una vez por cambio */

/* ROS -> interfaz */
void estado_conexion(bool wifi, bool agente);
void estado_modo_pi(const char *modo);
void estado_angulo_real(float angulo);
void estado_seguimiento(const char *texto);

float estado_limitar(float angulo);
