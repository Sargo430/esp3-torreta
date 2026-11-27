"""
Servos SG90: backends de PWM + movimiento suave.

Backends (cómo se genera el pulso):
  ServosSysfs (RECOMENDADO): PWM por HARDWARE del chip RP1 vía /sys/class/pwm.
      Pulso exacto, sin temblor. Requiere en /boot/firmware/config.txt
          dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
      y, después de cada reinicio, `sudo ./habilitar_pwm.sh` (permisos).
  ServosGpiozero: gpiozero.AngularServo sobre lgpio. El pulso se genera por
      SOFTWARE y tiembla un poco. Solo funciona SIN ese dtoverlay (el overlay
      reserva GPIO12/13 para el PWM por hardware).
  ServosSim: sin hardware (pruebas y simulación).
  "auto" elige sysfs si el overlay está activo y gpiozero si no.

MovimientoSuave (envuelve a cualquier backend):
  El control entrega un ángulo OBJETIVO unas 10 veces por segundo. Si el servo
  saltara directo a cada objetivo, la cámara se movería a tirones. Este hilo
  actualiza el pulso 50 veces por segundo y lleva el servo hacia el objetivo
  con velocidad y aceleración limitadas (arranca y frena suave).
  Además guarda el historial de ángulos, para saber hacia dónde apuntaba la
  cámara en el instante en que se capturó cada cuadro (ver controlador.py).
"""
import math
import os
import threading
import time
from collections import deque

BASE_PWM = "/sys/class/pwm"
PERIODO_NS = 20_000_000          # 50 Hz
RP1_PWM0 = "1f00098000"          # dirección del PWM0 del RP1 (Pi 5)
PERIODO_SUAVE = 0.02             # el hilo de movimiento corre a 50 Hz (= periodo del servo)


# =============================================================== PWM por hardware
def _leer(ruta, defecto=""):
    try:
        with open(ruta) as f:
            return f.read().strip()
    except OSError:
        return defecto


def chips_pwm():
    """Lista de (numero, canales, ruta_dispositivo) de los pwmchip disponibles."""
    if not os.path.isdir(BASE_PWM):
        return []
    res = []
    for d in os.listdir(BASE_PWM):
        if d.startswith("pwmchip") and d[7:].isdigit():
            ruta = os.path.join(BASE_PWM, d)
            res.append((int(d[7:]), int(_leer(os.path.join(ruta, "npwm"), "0") or 0),
                        os.path.realpath(os.path.join(ruta, "device"))))
    return sorted(res)


def listar_pwm():
    chips = chips_pwm()
    if not chips:
        print(f"No hay pwmchip en {BASE_PWM}. Agrega a /boot/firmware/config.txt:\n"
              "    dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4\ny reinicia.")
    for n, canales, disp in chips:
        marca = "  <- RP1 (Pi 5)" if RP1_PWM0 in disp else ""
        print(f"pwmchip{n}: {canales} canales  {disp}{marca}")


def detectar_chip():
    chips = chips_pwm()
    if not chips:
        raise RuntimeError(
            "No hay PWM por hardware disponible. Agrega a /boot/firmware/config.txt la línea\n"
            "    dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4\n"
            "reinicia, o usa --servos gpiozero / --sim.")
    for n, _, disp in chips:
        if RP1_PWM0 in disp:
            return n
    cuatro = [n for n, canales, _ in chips if canales == 4]
    if len(cuatro) == 1:
        return cuatro[0]
    if len(chips) == 1:
        return chips[0][0]
    raise RuntimeError("Hay varios pwmchip y no sé cuál usar. Revisa con --listar-pwm y "
                       "pásalo con --chip N.")


class CanalPWM:
    def __init__(self, chip, canal):
        self.base = f"{BASE_PWM}/pwmchip{chip}"
        self.ruta = f"{self.base}/pwm{canal}"
        if not os.path.isdir(self.ruta):
            self._escribir(f"{self.base}/export", canal)
            for _ in range(50):                       # udev tarda unos ms en dar permisos
                if os.access(f"{self.ruta}/period", os.W_OK):
                    break
                time.sleep(0.02)
        try:
            self._escribir(f"{self.ruta}/duty_cycle", 0)   # duty <= periodo siempre
        except OSError:
            pass
        self._escribir(f"{self.ruta}/period", PERIODO_NS)
        self._escribir(f"{self.ruta}/enable", 1)
        self.habilitado = True

    @staticmethod
    def _escribir(ruta, valor):
        try:
            with open(ruta, "w") as f:
                f.write(str(int(valor)))
        except PermissionError:
            raise PermissionError(
                f"Sin permiso para escribir {ruta}.\n"
                "Ejecuta (después de cada reinicio):   sudo ./habilitar_pwm.sh\n"
                "y vuelve a correr el programa sin sudo.") from None

    def pulso_us(self, us):
        if not self.habilitado:
            self._escribir(f"{self.ruta}/enable", 1)
            self.habilitado = True
        self._escribir(f"{self.ruta}/duty_cycle", int(us * 1000))

    def relajar(self):
        self._escribir(f"{self.ruta}/duty_cycle", 0)

    def cerrar(self):
        try:
            self._escribir(f"{self.ruta}/duty_cycle", 0)
            self._escribir(f"{self.ruta}/enable", 0)
        except OSError:
            pass
        self.habilitado = False


class ServosBase:
    nombre = "base"

    def __init__(self, cfg):
        self.cfg = cfg
        self.pan = self.tilt = None

    def _a_pulso(self, angulo):
        c = self.cfg
        return c.pulso_min_us + (c.pulso_max_us - c.pulso_min_us) * angulo / 180.0

    def mover(self, pan, tilt):
        raise NotImplementedError

    def relajar(self):
        pass

    def cerrar(self):
        pass


class ServosSim(ServosBase):
    nombre = "sim"

    def mover(self, pan, tilt):
        self.pan, self.tilt = pan, tilt


class ServosSysfs(ServosBase):
    nombre = "sysfs"

    def __init__(self, cfg):
        super().__init__(cfg)
        chip = cfg.pwm_chip if cfg.pwm_chip is not None else detectar_chip()
        print(f"Servos con PWM por hardware: pwmchip{chip}  "
              f"pan=canal {cfg.pwm_canal_pan} (GPIO12)  tilt=canal {cfg.pwm_canal_tilt} (GPIO13)")
        self.canal_pan = CanalPWM(chip, cfg.pwm_canal_pan)
        self.canal_tilt = CanalPWM(chip, cfg.pwm_canal_tilt)

    def mover(self, pan, tilt):
        if pan != self.pan:
            self.canal_pan.pulso_us(self._a_pulso(pan))
            self.pan = pan
        if tilt != self.tilt:
            self.canal_tilt.pulso_us(self._a_pulso(tilt))
            self.tilt = tilt

    def relajar(self):
        self.canal_pan.relajar()
        self.canal_tilt.relajar()
        self.pan = self.tilt = None

    def cerrar(self):
        self.canal_pan.cerrar()
        self.canal_tilt.cerrar()


# ===================================================================== gpiozero
AYUDA_GPIOZERO = """\
No pude cargar gpiozero/lgpio en este entorno de Python. En la Pi, con el venv activo:
    sudo apt install -y swig liblgpio-dev python3-dev
    pip install gpiozero lgpio
y verifica con:  python3 -c "import gpiozero, lgpio" """


AYUDA_PERMISOS_GPIO = """\
Tu usuario no tiene permiso para usar {rutas}.
Solución (después de cada reinicio, junto con el PWM):
    sudo ~/ros2_ws/src/pantilt_ros/scripts/habilitar_pwm.sh
o, para dejarlo permanente:
    sudo groupadd -f gpio && sudo usermod -aG gpio $USER
    echo 'SUBSYSTEM=="gpio", KERNEL=="gpiochip*", GROUP="gpio", MODE="0660"' | \\
        sudo tee /etc/udev/rules.d/60-gpiochip.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger
    (cierra sesión y vuelve a entrar)"""


def chips_gpio():
    """Lista de (numero, etiqueta, accesible) de los /dev/gpiochipN."""
    import glob
    import re
    res = []
    for ruta in glob.glob("/dev/gpiochip*"):
        m = re.fullmatch(r"/dev/gpiochip(\d+)", ruta)
        if not m:
            continue
        n = int(m.group(1))
        accesible = os.access(ruta, os.R_OK | os.W_OK)
        etiqueta = ""
        if accesible:
            try:
                import lgpio
                h = lgpio.gpiochip_open(n)
                etiqueta = lgpio.gpio_get_chip_info(h)[3]
                lgpio.gpiochip_close(h)
            except Exception:
                pass
        res.append((n, etiqueta, accesible))
    return sorted(res)


def elegir_chip_gpio(cfg):
    """El gpiochip de los pines del conector: el del RP1 en la Pi 5."""
    chips = chips_gpio()
    if not chips:
        raise RuntimeError("No hay /dev/gpiochip* en este sistema.")
    if cfg.gpio_chip is not None:
        n = cfg.gpio_chip
        if not any(c[0] == n for c in chips):
            raise RuntimeError(f"No existe /dev/gpiochip{n}. Hay: "
                               + ", ".join(f"gpiochip{c[0]}" for c in chips))
        if not os.access(f"/dev/gpiochip{n}", os.R_OK | os.W_OK):
            raise PermissionError(AYUDA_PERMISOS_GPIO.format(rutas=f"/dev/gpiochip{n}"))
        return n
    accesibles = [c for c in chips if c[2]]
    if not accesibles:
        raise PermissionError(AYUDA_PERMISOS_GPIO.format(
            rutas=", ".join(f"/dev/gpiochip{c[0]}" for c in chips)))
    for clave in ("rp1", "bcm2711", "bcm2835"):          # Pi 5, Pi 4, Pi 3
        for n, etiqueta, _ in accesibles:
            if clave in etiqueta.lower():
                return n
    return accesibles[0][0]


def _fabrica_lgpio(cfg):
    """Pin factory de gpiozero sobre lgpio (la que funciona en la Pi 5)."""
    if os.environ.get("GPIOZERO_PIN_FACTORY"):
        return None  # el usuario eligió otra (p. ej. mock para pruebas)
    try:
        from gpiozero.pins.lgpio import LGPIOFactory
    except ImportError as e:
        raise RuntimeError(f"{AYUDA_GPIOZERO}\n(detalle: {e})") from None
    chip = elegir_chip_gpio(cfg)
    try:
        f = LGPIOFactory(chip=chip)
    except Exception as e:
        lista = ", ".join(f"gpiochip{n} ({et or 'sin permiso'})" for n, et, _ in chips_gpio())
        raise RuntimeError(
            f"No pude abrir /dev/gpiochip{chip} ({e}).\nChips: {lista}\n"
            "Elige otro con el parámetro gpio_chip, por ejemplo:\n"
            "    ros2 run pantilt_ros calibrar --ros-args -p gpio_chip:=0\n"
            "    (o gpio_chip: 0 en config/pantilt.yaml)") from None
    try:
        import lgpio
        info = lgpio.gpio_get_chip_info(f._handle)
        print(f"GPIO: /dev/gpiochip{chip}  ({info[3]})")
    except Exception:
        print(f"GPIO: /dev/gpiochip{chip}")
    return f


class ServosGpiozero(ServosBase):
    nombre = "gpiozero"

    def __init__(self, cfg):
        super().__init__(cfg)
        try:
            from gpiozero import AngularServo
        except ImportError as e:
            raise RuntimeError(f"{AYUDA_GPIOZERO}\n(detalle: {e})") from None
        fab = _fabrica_lgpio(cfg)
        comun = dict(min_angle=0, max_angle=180,
                     min_pulse_width=cfg.pulso_min_us / 1e6,
                     max_pulse_width=cfg.pulso_max_us / 1e6,
                     frame_width=0.02, pin_factory=fab)
        try:
            # initial_angle = centro: si no, gpiozero lo manda a 0° al crearlo
            self.s_pan = AngularServo(cfg.pin_pan, initial_angle=cfg.pan_centro, **comun)
            self.s_tilt = AngularServo(cfg.pin_tilt, initial_angle=cfg.tilt_centro, **comun)
        except Exception as e:
            msg = str(e)
            if "busy" in msg.lower() or "GPIO" in msg:
                msg += ("\n¿Está activa la línea dtoverlay=pwm-2chan en /boot/firmware/config.txt? "
                        "Con ella usa --servos sysfs (PWM por hardware).")
            raise RuntimeError(f"No pude tomar los pines GPIO{cfg.pin_pan}/GPIO{cfg.pin_tilt}: {msg}") from None
        self.pan, self.tilt = cfg.pan_centro, cfg.tilt_centro
        print(f"Servos con gpiozero (PWM por software): pan=GPIO{cfg.pin_pan}  tilt=GPIO{cfg.pin_tilt}")

    def mover(self, pan, tilt):
        if pan != self.pan:
            self.s_pan.angle = max(0.0, min(180.0, pan))
            self.pan = pan
        if tilt != self.tilt:
            self.s_tilt.angle = max(0.0, min(180.0, tilt))
            self.tilt = tilt

    def relajar(self):
        self.s_pan.detach()
        self.s_tilt.detach()
        self.pan = self.tilt = None

    def cerrar(self):
        self.s_pan.close()
        self.s_tilt.close()


def _overlay_pwm_activo():
    return any(RP1_PWM0 in disp for _, _, disp in chips_pwm())


def crear_backend(cfg):
    tipo = cfg.servos
    if tipo == "auto":
        tipo = "sysfs" if _overlay_pwm_activo() else "gpiozero"
    if tipo == "sim":
        return ServosSim(cfg)
    if tipo == "sysfs":
        return ServosSysfs(cfg)
    if tipo == "gpiozero":
        return ServosGpiozero(cfg)
    raise ValueError(f"Backend de servos desconocido: {cfg.servos}")


# ============================================================= movimiento suave
def _hacia(v, objetivo, max_cambio):
    d = objetivo - v
    return objetivo if abs(d) <= max_cambio else v + math.copysign(max_cambio, d)


class MovimientoSuave:
    """Lleva los servos al ángulo objetivo con velocidad y aceleración limitadas.

    hilo=True : un hilo propio actualiza el pulso cada 20 ms (uso real).
    hilo=False: el que lo usa llama a avanzar(t) con su propio reloj (simulación).
    """

    def __init__(self, backend, cfg, hilo=True, reloj=time.perf_counter):
        self.b = backend
        self.cfg = cfg
        self.reloj = reloj
        self.vel_max = cfg.vel_max
        self.acel = cfg.acel_max
        soltar = cfg.soltar_quieto
        if soltar is None:   # auto: solo hace falta con PWM por software
            soltar = 0.5 if backend.nombre == "gpiozero" else 0.0
        self.soltar_quieto = soltar

        self._lock = threading.Lock()
        self.pos = [float(cfg.pan_centro), float(cfg.tilt_centro)]
        self.obj = list(self.pos)
        self.vel = [0.0, 0.0]
        self.v_lim = self.vel_max
        self.enviado = list(self.pos)
        t = reloj()
        self.t_prev = t
        self.t_mov = t
        self.suelto = False
        self.hist = deque(maxlen=300)   # (t, pan, tilt): ~6 s a 50 Hz
        self.hist.append((t, self.pos[0], self.pos[1]))
        self.b.mover(*self.pos)

        self._activo = hilo
        self._hilo = None
        if hilo:
            self._hilo = threading.Thread(target=self._bucle, daemon=True)
            self._hilo.start()

    @property
    def nombre(self):
        return self.b.nombre

    # ----------------------------------------------------------- interfaz
    def ir_a(self, pan, tilt, vel=None):
        """Fija el ángulo objetivo (el movimiento lo hace el hilo)."""
        c = self.cfg
        with self._lock:
            self.obj = [min(max(pan, c.pan_min), c.pan_max), min(max(tilt, c.tilt_min), c.tilt_max)]
            self.v_lim = vel if vel else self.vel_max

    def posicion(self):
        with self._lock:
            return tuple(self.pos)

    def objetivo(self):
        with self._lock:
            return tuple(self.obj)

    def llego(self, tol=0.2):
        with self._lock:
            return all(abs(p - o) <= tol for p, o in zip(self.pos, self.obj)) and \
                self.vel == [0.0, 0.0]

    def angulo_en(self, t):
        """Ángulo (pan, tilt) que tenía el servo en el instante t (interpolado)."""
        with self._lock:
            h = list(self.hist)
        if t <= h[0][0]:
            return h[0][1], h[0][2]
        if t >= h[-1][0]:
            return h[-1][1], h[-1][2]
        for i in range(len(h) - 1, 0, -1):
            t0, p0, q0 = h[i - 1]
            t1, p1, q1 = h[i]
            if t0 <= t <= t1:
                f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                return p0 + f * (p1 - p0), q0 + f * (q1 - q0)
        return h[-1][1], h[-1][2]

    def esperar_llegada(self, timeout=2.0):
        t_fin = time.perf_counter() + timeout
        while not self.llego() and time.perf_counter() < t_fin:
            time.sleep(0.02)

    def cerrar(self):
        self._activo = False
        if self._hilo is not None:
            self._hilo.join(timeout=1.0)
        self.b.cerrar()

    # ----------------------------------------------------------- motor
    def _bucle(self):
        while self._activo:
            t0 = self.reloj()
            try:
                self.avanzar(t0)
            except Exception as e:   # no matar el hilo por un error puntual de escritura
                print(f"Aviso servos: {e}")
            time.sleep(max(0.0, PERIODO_SUAVE - (self.reloj() - t0)))

    def avanzar(self, t):
        with self._lock:
            dt = min(max(t - self.t_prev, 0.0), 0.1)
            self.t_prev = t
            for i in (0, 1):
                d = self.obj[i] - self.pos[i]
                # perfil trapezoidal: velocidad deseada que permite frenar a tiempo
                v_des = math.copysign(min(self.v_lim, math.sqrt(2 * self.acel * abs(d))), d)
                self.vel[i] = _hacia(self.vel[i], v_des, self.acel * dt)
                paso = self.vel[i] * dt
                if abs(d) < 1e-3 or (paso * d > 0 and abs(paso) >= abs(d)):
                    self.pos[i], self.vel[i] = self.obj[i], 0.0     # llegó
                else:
                    self.pos[i] += paso
            self.hist.append((t, self.pos[0], self.pos[1]))

            cambio = max(abs(self.pos[0] - self.enviado[0]), abs(self.pos[1] - self.enviado[1]))
            if cambio >= 0.05:
                self.b.mover(round(self.pos[0], 2), round(self.pos[1], 2))
                self.enviado = list(self.pos)
                self.t_mov = t
                self.suelto = False
            elif (self.soltar_quieto > 0 and not self.suelto
                  and t - self.t_mov > self.soltar_quieto):
                self.b.relajar()      # sin pulso: sin temblor (el próximo movimiento lo reactiva)
                self.suelto = True


def crear_servos(cfg, hilo=True, reloj=time.perf_counter):
    return MovimientoSuave(crear_backend(cfg), cfg, hilo=hilo, reloj=reloj)
