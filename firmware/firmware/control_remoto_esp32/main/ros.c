/*
 * Nodo micro-ROS "control_remoto" (por WiFi, UDP al agente de la Raspberry).
 * El WiFi lo conecta wifi.c; la IP del agente viene de config_red (flash).
 *
 * Publica (2 veces por segundo y apenas cambia algo en el touch):
 *   /control_remoto/manual   std_msgs/Bool     true = el usuario eligió MANUAL
 *                                              (también es la "señal de vida": si deja de
 *                                              llegar, la Pi vuelve sola a AUTO)
 *   /control_remoto/angulo   std_msgs/Float32  ángulo pedido con el arco / botón (90°-120°)
 * Suscribe:
 *   /actuador/modo           std_msgs/String   AUTO / MANUAL que aplica control_node
 *   /actuador/angulo         std_msgs/Float32  ángulo actual del actuador (servos_node)
 *   /pantilt/estado          std_msgs/String   ESPERANDO / SIGUIENDO / PERDIDO / RETORNANDO
 *
 * Si se corta la conexión con el agente, destruye todo y vuelve a intentar
 * cada segundo (se puede apagar y prender la Pi sin reiniciar la ESP32).
 */
#include "ros.h"

#include <string.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/string.h>
#include "config_red.h"
#include "estado.h"
#include "wifi.h"

static const char *TAG = "ros";

#define OK(fn) ((fn) == RCL_RET_OK)
#define IGNORAR(fn) do { rcl_ret_t _r = (fn); (void)_r; } while (0)   /* al destruir, los errores no importan */
#define LARGO_TEXTO 24

/* entidades */
static rclc_support_t s_support;
static rcl_node_t s_nodo;
static rcl_publisher_t s_pub_manual, s_pub_angulo;
static rcl_subscription_t s_sub_modo, s_sub_angulo, s_sub_estado;
static rcl_timer_t s_timer;
static rclc_executor_t s_executor;
static rcl_allocator_t s_alloc;
static bool s_soporte_ok;
static config_red_t s_red;           /* IP y puerto del agente (de la flash) */          /* rclc_support iniciado (hay algo que destruir) */

/* mensajes */
static std_msgs__msg__Bool s_msg_manual;
static std_msgs__msg__Float32 s_msg_angulo_pub;
static std_msgs__msg__String s_msg_modo, s_msg_estado;
static std_msgs__msg__Float32 s_msg_angulo_sub;
static char s_buf_modo[LARGO_TEXTO], s_buf_estado[LARGO_TEXTO];

/* --------------------------------------------------------------- publicar */
static void publicar(void)
{
    estado_t est = estado_leer();
    s_msg_manual.data = est.manual;
    s_msg_angulo_pub.data = est.angulo_pedido;
    rcl_ret_t r1 = rcl_publish(&s_pub_manual, &s_msg_manual, NULL);
    rcl_ret_t r2 = rcl_publish(&s_pub_angulo, &s_msg_angulo_pub, NULL);
    if (r1 != RCL_RET_OK || r2 != RCL_RET_OK) {
        rcl_reset_error();
    }
}

static void al_timer(rcl_timer_t *timer, int64_t ultimo)
{
    (void)ultimo;
    if (timer != NULL) {
        publicar();
    }
}

/* ------------------------------------------------------------- suscribir */
static void texto_de(const std_msgs__msg__String *m, char *destino, size_t tam)
{
    size_t n = m->data.size < tam - 1 ? m->data.size : tam - 1;
    memcpy(destino, m->data.data, n);
    destino[n] = '\0';
}

static void al_modo(const void *msg)
{
    char t[LARGO_TEXTO];
    texto_de((const std_msgs__msg__String *)msg, t, sizeof(t));
    estado_modo_pi(t);
}

static void al_estado(const void *msg)
{
    char t[LARGO_TEXTO];
    texto_de((const std_msgs__msg__String *)msg, t, sizeof(t));
    estado_seguimiento(t);
}

static void al_angulo(const void *msg)
{
    estado_angulo_real(((const std_msgs__msg__Float32 *)msg)->data);
}

/* --------------------------------------------------- crear / destruir */
static void preparar_texto(std_msgs__msg__String *m, char *buf)
{
    m->data.data = buf;
    m->data.size = 0;
    m->data.capacity = LARGO_TEXTO;
}

static bool crear_entidades(void)
{
    s_alloc = rcl_get_default_allocator();
    s_nodo = rcl_get_zero_initialized_node();
    s_pub_manual = rcl_get_zero_initialized_publisher();
    s_pub_angulo = rcl_get_zero_initialized_publisher();
    s_sub_modo = rcl_get_zero_initialized_subscription();
    s_sub_angulo = rcl_get_zero_initialized_subscription();
    s_sub_estado = rcl_get_zero_initialized_subscription();
    rcl_init_options_t opciones = rcl_get_zero_initialized_init_options();
    if (!OK(rcl_init_options_init(&opciones, s_alloc))) return false;
    rmw_init_options_t *rmw_op = rcl_init_options_get_rmw_init_options(&opciones);
    if (!OK(rmw_uros_options_set_udp_address(s_red.agente_ip, s_red.agente_puerto, rmw_op)))
        return false;
    if (!OK(rclc_support_init_with_options(&s_support, 0, NULL, &opciones, &s_alloc))) {
        IGNORAR(rcl_init_options_fini(&opciones));
        return false;
    }
    s_soporte_ok = true;
    if (!OK(rclc_node_init_default(&s_nodo, CONFIG_CR_NOMBRE_NODO, "", &s_support))) return false;

    const rosidl_message_type_support_t *t_bool = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool);
    const rosidl_message_type_support_t *t_f32 = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32);
    const rosidl_message_type_support_t *t_str = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String);

    if (!OK(rclc_publisher_init_default(&s_pub_manual, &s_nodo, t_bool, "control_remoto/manual"))) return false;
    if (!OK(rclc_publisher_init_default(&s_pub_angulo, &s_nodo, t_f32, "control_remoto/angulo"))) return false;
    if (!OK(rclc_subscription_init_default(&s_sub_modo, &s_nodo, t_str, "actuador/modo"))) return false;
    if (!OK(rclc_subscription_init_default(&s_sub_angulo, &s_nodo, t_f32, "actuador/angulo"))) return false;
    if (!OK(rclc_subscription_init_best_effort(&s_sub_estado, &s_nodo, t_str, "pantilt/estado"))) return false;

    s_timer = rcl_get_zero_initialized_timer();
    if (!OK(rclc_timer_init_default2(&s_timer, &s_support, RCL_MS_TO_NS(500), al_timer, true))) return false;

    preparar_texto(&s_msg_modo, s_buf_modo);
    preparar_texto(&s_msg_estado, s_buf_estado);

    s_executor = rclc_executor_get_zero_initialized_executor();
    if (!OK(rclc_executor_init(&s_executor, &s_support.context, 4, &s_alloc))) return false;
    if (!OK(rclc_executor_add_timer(&s_executor, &s_timer))) return false;
    if (!OK(rclc_executor_add_subscription(&s_executor, &s_sub_modo, &s_msg_modo, al_modo, ON_NEW_DATA)))
        return false;
    if (!OK(rclc_executor_add_subscription(&s_executor, &s_sub_angulo, &s_msg_angulo_sub, al_angulo,
                                           ON_NEW_DATA)))
        return false;
    if (!OK(rclc_executor_add_subscription(&s_executor, &s_sub_estado, &s_msg_estado, al_estado, ON_NEW_DATA)))
        return false;
    return true;
}

static void destruir_entidades(void)
{
    if (!s_soporte_ok) {
        rcl_reset_error();
        return;
    }
    s_soporte_ok = false;
    rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);   /* el agente ya no está */
    IGNORAR(rcl_publisher_fini(&s_pub_manual, &s_nodo));
    IGNORAR(rcl_publisher_fini(&s_pub_angulo, &s_nodo));
    IGNORAR(rcl_subscription_fini(&s_sub_modo, &s_nodo));
    IGNORAR(rcl_subscription_fini(&s_sub_angulo, &s_nodo));
    IGNORAR(rcl_subscription_fini(&s_sub_estado, &s_nodo));
    IGNORAR(rcl_timer_fini(&s_timer));
    IGNORAR(rclc_executor_fini(&s_executor));
    IGNORAR(rcl_node_fini(&s_nodo));
    IGNORAR(rclc_support_fini(&s_support));
    rcl_reset_error();
}

/* ---------------------------------------------------------------- tarea */
typedef enum { ESPERANDO_AGENTE, CONECTADO } fase_t;

static bool agente_responde(int timeout_ms, int intentos)
{
    rcl_init_options_t op = rcl_get_zero_initialized_init_options();
    rcl_allocator_t a = rcl_get_default_allocator();
    if (!OK(rcl_init_options_init(&op, a))) return false;
    rmw_init_options_t *rmw_op = rcl_init_options_get_rmw_init_options(&op);
    bool ok = OK(rmw_uros_options_set_udp_address(s_red.agente_ip, s_red.agente_puerto, rmw_op)) &&
              rmw_uros_ping_agent_options(timeout_ms, intentos, rmw_op) == RMW_RET_OK;
    IGNORAR(rcl_init_options_fini(&op));
    return ok;
}

static void tarea_ros(void *arg)
{
    (void)arg;
    fase_t fase = ESPERANDO_AGENTE;
    int64_t t_ping = 0;

    for (;;) {
        if (fase == ESPERANDO_AGENTE) {
            if (!wifi_esperar(1000)) {                  /* sin WiFi: esperar */
                estado_conexion(false, false);
                continue;
            }
            estado_conexion(true, false);
            if (agente_responde(200, 2)) {
                if (crear_entidades()) {
                    ESP_LOGI(TAG, "Conectado al agente %s:%s", s_red.agente_ip, s_red.agente_puerto);
                    estado_conexion(true, true);
                    publicar();
                    fase = CONECTADO;
                    t_ping = esp_timer_get_time();
                } else {
                    ESP_LOGW(TAG, "No se pudieron crear los tópicos; reintento");
                    destruir_entidades();
                }
            }
            if (fase != CONECTADO) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            continue;
        }

        /* CONECTADO */
        rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(10));
        if (estado_tomar_cambio()) {
            publicar();                               /* el touch cambió algo: enviar ya */
        }
        int64_t ahora = esp_timer_get_time();
        if (ahora - t_ping > 1000000) {               /* cada 1 s: ¿sigue el agente? */
            t_ping = ahora;
            if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
                ESP_LOGW(TAG, "Se perdió el agente: reconectando");
                destruir_entidades();
                estado_conexion(wifi_conectado(), false);
                fase = ESPERANDO_AGENTE;
                continue;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void ros_iniciar(void)
{
    s_red = config_red();
    estado_conexion(false, false);
    xTaskCreate(tarea_ros, "micro_ros", CONFIG_CR_PILA_ROS, NULL, 5, NULL);
}
