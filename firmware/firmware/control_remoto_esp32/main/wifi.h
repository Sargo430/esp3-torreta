#pragma once
#include <stdbool.h>

/* Conecta al WiFi de config_red() y reintenta para siempre (no bloquea). */
void wifi_iniciar(void);
/* Espera hasta 'ms' a tener IP. true si hay conexión. */
bool wifi_esperar(int ms);
bool wifi_conectado(void);
