/*
 * Consola por USB para configurar el WiFi y la IP de la Raspberry sin recompilar.
 * Funciona con el USB nativo del ESP32-C3 y también con un chip USB-serie (UART0).
 *
 * Comandos (115200 baudios, Enter al final):
 *   ssid <nombre de la red>      (puede tener espacios)
 *   clave <clave>                (vacía = red abierta)
 *   agente <ip> [puerto]         IP de la Raspberry; puerto 8888 por defecto
 *   ver                          muestra la configuración
 *   reiniciar                    aplica los cambios
 *   ayuda
 */
#include "consola.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "config_red.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "consola";
static bool s_uart_ok, s_usb_ok;

static void responder(const char *texto)
{
    size_t n = strlen(texto);
    if (s_uart_ok) uart_write_bytes(UART_NUM_0, texto, n);
    if (s_usb_ok) usb_serial_jtag_write_bytes(texto, n, pdMS_TO_TICKS(20));
}

static void responderf(const char *fmt, const char *a, const char *b)
{
    char linea[160];
    snprintf(linea, sizeof(linea), fmt, a, b);
    responder(linea);
}

static const char *AYUDA =
    "\r\n--- Control remoto: configuracion por USB ---\r\n"
    "  ssid <nombre de la red>\r\n"
    "  clave <clave>            (vacia = red abierta)\r\n"
    "  agente <ip> [puerto]     IP de la Raspberry (hostname -I)\r\n"
    "  ver                      muestra la configuracion\r\n"
    "  reiniciar                aplica los cambios\r\n";

static char *saltar_espacios(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static void ejecutar(char *linea)
{
    /* quitar espacios finales */
    size_t n = strlen(linea);
    while (n && isspace((unsigned char)linea[n - 1])) linea[--n] = '\0';
    char *p = saltar_espacios(linea);
    if (!*p) return;

    config_red_t c = config_red();
    char *arg = p;
    while (*arg && *arg != ' ') arg++;
    if (*arg) *arg++ = '\0';
    arg = saltar_espacios(arg);

    if (strcmp(p, "ssid") == 0) {
        if (!*arg) { responder("Falta el nombre: ssid MiRed\r\n"); return; }
        strncpy(c.ssid, arg, sizeof(c.ssid) - 1);
        c.ssid[sizeof(c.ssid) - 1] = '\0';
    } else if (strcmp(p, "clave") == 0) {
        strncpy(c.clave, arg, sizeof(c.clave) - 1);
        c.clave[sizeof(c.clave) - 1] = '\0';
    } else if (strcmp(p, "agente") == 0) {
        char *puerto = arg;
        while (*puerto && *puerto != ' ') puerto++;
        if (*puerto) *puerto++ = '\0';
        puerto = saltar_espacios(puerto);
        int a, b, d, e;
        if (sscanf(arg, "%d.%d.%d.%d", &a, &b, &d, &e) != 4) {
            responder("IP invalida. Ejemplo: agente 192.168.1.50\r\n");
            return;
        }
        strncpy(c.agente_ip, arg, sizeof(c.agente_ip) - 1);
        c.agente_ip[sizeof(c.agente_ip) - 1] = '\0';
        if (*puerto) {
            strncpy(c.agente_puerto, puerto, sizeof(c.agente_puerto) - 1);
            c.agente_puerto[sizeof(c.agente_puerto) - 1] = '\0';
        }
    } else if (strcmp(p, "ver") == 0) {
        responderf("  ssid:   %s%s\r\n", c.ssid, "");
        responderf("  clave:  %s%s\r\n", c.clave[0] ? "********" : "(sin clave)", "");
        responderf("  agente: %s:%s\r\n", c.agente_ip, c.agente_puerto);
        return;
    } else if (strcmp(p, "reiniciar") == 0) {
        responder("Reiniciando...\r\n");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else {
        responder(AYUDA);
        return;
    }

    if (config_red_guardar(&c)) {
        responder("Guardado. Escribe 'reiniciar' para aplicarlo ('ver' para revisar).\r\n");
    } else {
        responder("No se pudo guardar en la flash.\r\n");
    }
}

static void tarea_consola(void *arg)
{
    (void)arg;
    char linea[128];
    size_t n = 0;
    uint8_t buf[32];
    responder(AYUDA);
    for (;;) {
        int leidos = 0;
        if (s_usb_ok) leidos = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (leidos <= 0 && s_uart_ok) leidos = uart_read_bytes(UART_NUM_0, buf, sizeof(buf), pdMS_TO_TICKS(20));
        for (int i = 0; i < leidos; i++) {
            char ch = (char)buf[i];
            if (ch == '\r' || ch == '\n') {
                if (n) {
                    linea[n] = '\0';
                    responder("\r\n");
                    ejecutar(linea);
                    n = 0;
                }
            } else if ((ch == 8 || ch == 127) && n) {      /* borrar */
                n--;
                responder("\b \b");
            } else if (n < sizeof(linea) - 1 && ch >= 32) {
                linea[n++] = ch;
                char eco[2] = {ch, 0};
                responder(eco);                           /* eco: se ve lo que se escribe */
            }
        }
    }
}

void consola_iniciar(void)
{
    s_uart_ok = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0) == ESP_OK;
    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    s_usb_ok = usb_serial_jtag_driver_install(&usb) == ESP_OK;
    if (s_usb_ok) {
        usb_serial_jtag_vfs_use_driver();     /* los mensajes de log también pasan por el driver */
    }
    ESP_LOGI(TAG, "Consola de configuracion lista (uart=%d usb=%d)", s_uart_ok, s_usb_ok);
    xTaskCreate(tarea_consola, "consola", 4096, NULL, 3, NULL);
}
