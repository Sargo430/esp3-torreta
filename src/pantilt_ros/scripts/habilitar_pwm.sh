#!/bin/bash
# Habilita el PWM por HARDWARE de la Raspberry Pi 5 en GPIO12 (pan) y GPIO13 (tilt),
# da permiso sobre /dev/gpiochip* (actuador en GPIO18 con gpiozero),
# le da permiso a tu usuario (para correr seguir_rostros.py SIN sudo) y revisa
# que todo esté bien configurado.
#
# Uso (una vez después de cada reinicio):
#     sudo ./habilitar_pwm.sh          # detecta el pwmchip solo
#     sudo ./habilitar_pwm.sh 2        # forzar pwmchip2
set -e
CONFIG=/boot/firmware/config.txt
LINEA="dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4"

if [ "$(id -u)" -ne 0 ]; then
  echo "Ejecuta con sudo:  sudo ./habilitar_pwm.sh"; exit 1
fi

# 1) ¿Está el overlay en config.txt (y no comentado)?
if ! grep -Eq '^[[:space:]]*dtoverlay=pwm-2chan' "$CONFIG"; then
  echo "FALTA el overlay. Agrega esta línea al final de $CONFIG:"
  echo "    $LINEA"
  echo "(si está con # adelante, quítale el #) y reinicia:  sudo reboot"
  exit 1
fi
grep -E '^[[:space:]]*dtoverlay=pwm-2chan' "$CONFIG" | grep -q 'pin=12' || \
  echo "Aviso: el overlay no indica pin=12/pin2=13; sin eso usa GPIO18/19 (canales 2 y 3)."

# 2) ¿El kernel creó el pwmchip? (si no, falta reiniciar)
CHIP="$1"
if [ -z "$CHIP" ]; then
  for c in /sys/class/pwm/pwmchip*; do
    [ -e "$c" ] || continue
    if readlink -f "$c/device" | grep -q 1f00098000; then CHIP="${c##*pwmchip}"; fi
  done
fi
if [ -z "$CHIP" ]; then
  CHIPS=$(ls -d /sys/class/pwm/pwmchip* 2>/dev/null || true)
  if [ -z "$CHIPS" ]; then
    echo "El overlay está en $CONFIG pero no hay pwmchip: reinicia (sudo reboot)."; exit 1
  fi
  if [ "$(echo "$CHIPS" | grep -c pwmchip)" = "1" ]; then
    CHIP="${CHIPS##*pwmchip}"
  else
    echo "No pude detectar el pwmchip. Disponibles:"; echo "$CHIPS"
    echo "Indica cuál:  sudo ./habilitar_pwm.sh N"; exit 1
  fi
fi

# 3) Exportar canales 0 y 1 y dar permiso al usuario
USUARIO="${SUDO_USER:-$USER}"
for CANAL in 0 1; do
  D="/sys/class/pwm/pwmchip$CHIP/pwm$CANAL"
  [ -d "$D" ] || echo "$CANAL" > "/sys/class/pwm/pwmchip$CHIP/export"
  for i in $(seq 1 25); do [ -e "$D/period" ] && break; sleep 0.02; done
  chown "$USUARIO" "$D/period" "$D/duty_cycle" "$D/enable"
done
echo "PWM listo: pwmchip$CHIP, canal 0 = GPIO12 (pan), canal 1 = GPIO13 (tilt), usuario $USUARIO"

# 3b) Permiso para /dev/gpiochip* (actuador con gpiozero en GPIO18).
#     En Ubuntu estos dispositivos son solo de root: sin esto, "can not open gpiochip".
for G in /dev/gpiochip*; do
  [ -e "$G" ] && chown "$USUARIO" "$G" && chmod 660 "$G"
done
echo "GPIO listo para $USUARIO: $(ls /dev/gpiochip* 2>/dev/null | tr '\n' ' ')"

# 4) ¿Los pines quedaron en función PWM?
if command -v pinctrl >/dev/null 2>&1; then
  echo "Estado de los pines (debe decir PWM0_CHAN0 y PWM0_CHAN1):"
  pinctrl get 12-13 | sed 's/^/    /'
  if ! pinctrl get 12-13 | grep -q PWM; then
    echo "Aviso: GPIO12/13 no están en modo PWM. Revisa la línea del overlay y reinicia."
  fi
fi
echo "Prueba los servos:  python3 calibrar_servos.py --servos sysfs"
