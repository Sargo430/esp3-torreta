"""
Tercer servo: actuador que se activa cuando el rostro queda centrado.

Simula un actuador (por ejemplo, un disparador o un marcador que apunta al
objetivo). Dos partes:

  LogicaActuador : decide CUÁNDO activar, a partir de la información del control
                   (sin hardware; la usa el nodo de control).
  ServoActuador  : mueve el servo físico (lgpio en GPIO18, PWM por hardware
                   o simulado) y lleva la posición que se muestra en el gemelo.

Modos (cfg.act_modo):
  "mantener": se activa tras `act_tiempo_centrado` s centrado y se desactiva
              cuando el rostro sale del centro `act_tiempo_soltar` s (o se pierde).
  "pulso":    se activa una vez, `act_duracion_pulso` s, y no vuelve a activarse
              hasta que el rostro salga del centro (o cambie el objetivo).
"""
import threading
import time


class LogicaActuador:
    def __init__(self, cfg):
        self.cfg = cfg
        self.activo = False
        self.armado = True            # modo pulso: listo para disparar
        self.t_centrado = None        # desde cuándo está centrado
        self.t_fuera = None           # desde cuándo NO está centrado
        self.t_activado = None
        self.activaciones = 0
        self.t_total_activo = 0.0
        self._t_prev = None

    def actualizar(self, info, t):
        """info: InfoControl del controlador. Devuelve (activo, evento)."""
        c = self.cfg
        if self._t_prev is not None and self.activo:
            self.t_total_activo += max(0.0, t - self._t_prev)
        self._t_prev = t

        centrado = info.con_objetivo and info.estado.value == "SIGUIENDO" and info.centrado
        if info.evento == "ADQUIRIDO":
            self.armado = True
        if centrado:
            self.t_fuera = None
            if self.t_centrado is None:
                self.t_centrado = t
        else:
            self.t_centrado = None
            if self.t_fuera is None:
                self.t_fuera = t
            if c.act_modo == "pulso" and not self.activo:
                self.armado = True    # salió del centro: se puede volver a disparar

        evento = ""
        if not self.activo:
            listo = centrado and t - self.t_centrado >= c.act_tiempo_centrado
            if listo and (c.act_modo != "pulso" or self.armado):
                self.activo, self.t_activado, evento = True, t, "ACTUADOR_ON"
                self.activaciones += 1
                self.armado = False
        else:
            if c.act_modo == "pulso":
                apagar = t - self.t_activado >= c.act_duracion_pulso
            else:
                perdido = info.estado.value in ("RETORNANDO", "ESPERANDO")   # se rindió con el objetivo
                apagar = (t - self.t_activado >= c.act_tiempo_min and
                          (perdido or (self.t_fuera is not None and t - self.t_fuera >= c.act_tiempo_soltar)))
            if apagar:
                self.activo, evento = False, "ACTUADOR_OFF"
        return self.activo, evento


class ServoLgpio:
    """Servo con lgpio directo: lgpio genera los pulsos de 50 Hz (tx_servo).
    Misma interfaz que gpiozero.AngularServo en lo que se usa aquí
    (angle, detach, close), sin la detección de placa de gpiozero, que falla
    en algunas instalaciones de Ubuntu."""

    def __init__(self, cfg, pin):
        import lgpio
        from servos import elegir_chip_gpio
        self.lg, self.cfg, self.pin = lgpio, cfg, pin
        self.chip = elegir_chip_gpio(cfg)
        self.h = lgpio.gpiochip_open(self.chip)
        try:
            lgpio.gpio_claim_output(self.h, pin, 0)
        except Exception as e:
            lgpio.gpiochip_close(self.h)
            raise RuntimeError(f"No pude usar GPIO{pin} ({e}). ¿Lo está usando otro programa "
                               "(otro calibrar o pantilt.launch.py)?") from None
        self._angulo = None

    @property
    def angle(self):
        return self._angulo

    @angle.setter
    def angle(self, angulo):
        c = self.cfg
        us = c.pulso_min_us + (c.pulso_max_us - c.pulso_min_us) * angulo / 180.0
        self.lg.tx_servo(self.h, self.pin, int(round(us)), 50)
        self._angulo = angulo

    def detach(self):
        self.lg.tx_servo(self.h, self.pin, 0)      # 0 = sin pulso

    def close(self):
        try:
            self.detach()
            self.lg.gpio_free(self.h, self.pin)
        finally:
            self.lg.gpiochip_close(self.h)


class ServoActuador:
    """Servo del actuador. La posición que reporta avanza a `act_vel` °/s (para el gemelo)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.objetivo = self.limitar(cfg.act_reposo)
        self.pos = self.objetivo
        self._t = time.perf_counter()
        self._lock = threading.Lock()
        self._timer = None
        self.servo = None
        self.canal = None
        tipo = cfg.act_backend
        if tipo == "gpiozero":
            try:
                from servos import _fabrica_lgpio
                from gpiozero import AngularServo
                self.servo = AngularServo(cfg.act_pin, initial_angle=self.objetivo, min_angle=0,
                                          max_angle=180, min_pulse_width=cfg.pulso_min_us / 1e6,
                                          max_pulse_width=cfg.pulso_max_us / 1e6, frame_width=0.02,
                                          pin_factory=_fabrica_lgpio(cfg))
                print(f"Actuador con gpiozero en GPIO{cfg.act_pin}")
            except PermissionError:
                raise
            except Exception as e:
                print(f"gpiozero no funcionó ({e}).\nUso lgpio directo para el actuador.")
                tipo = "lgpio"
        if tipo == "lgpio":
            self.servo = ServoLgpio(cfg, cfg.act_pin)
            print(f"Actuador con lgpio en GPIO{cfg.act_pin} (/dev/gpiochip{self.servo.chip})")
        if tipo == "sysfs":
            from servos import CanalPWM, detectar_chip
            chip = cfg.pwm_chip if cfg.pwm_chip is not None else detectar_chip()
            self.canal = CanalPWM(chip, cfg.act_pwm_canal)
            print(f"Actuador con PWM por hardware: pwmchip{chip} canal {cfg.act_pwm_canal}")
        elif tipo not in ("sim", "lgpio", "gpiozero"):
            raise ValueError(f"act_backend desconocido: {tipo} (usa lgpio, gpiozero, sysfs o sim)")
        self._enviar(self.objetivo)

    def limitar(self, angulo):
        """Recorta el ángulo a [act_min, act_max] (90°-120° por defecto)."""
        return min(max(float(angulo), self.cfg.act_min), self.cfg.act_max)

    def _pulso_us(self, angulo):
        c = self.cfg
        return c.pulso_min_us + (c.pulso_max_us - c.pulso_min_us) * angulo / 180.0

    def _enviar(self, angulo):
        angulo = self.limitar(angulo)
        if self.servo is not None:
            self.servo.angle = angulo
        elif self.canal is not None:
            self.canal.pulso_us(self._pulso_us(angulo))
        # cortar el pulso cuando ya llegó: el servo queda quieto y sin temblor
        if self.cfg.act_soltar > 0 and (self.servo is not None or self.canal is not None):
            if self._timer is not None:
                self._timer.cancel()
            self._timer = threading.Timer(self.cfg.act_soltar, self._soltar)
            self._timer.daemon = True
            self._timer.start()

    def relajar(self):
        """Sin pulso (el servo queda suelto)."""
        if self._timer is not None:
            self._timer.cancel()
        self._soltar()

    def _soltar(self):
        if self.servo is not None:
            self.servo.detach()
        elif self.canal is not None:
            self.canal.relajar()

    def activar(self, activo):
        self.ir_a(self.cfg.act_activo if activo else self.cfg.act_reposo)

    def ir_a(self, angulo, forzar=False):
        """Mueve el actuador a un ángulo (recortado a los límites). Devuelve el ángulo usado."""
        ang = self.limitar(angulo)
        with self._lock:
            if ang == self.objetivo and not forzar:
                return ang
            self.objetivo = ang
        self._enviar(ang)
        return ang

    def posicion(self):
        """Ángulo estimado del servo (avanza hacia el objetivo a act_vel °/s)."""
        with self._lock:
            t = time.perf_counter()
            paso = self.cfg.act_vel * (t - self._t)
            self._t = t
            d = self.objetivo - self.pos
            self.pos = self.objetivo if abs(d) <= paso else self.pos + (paso if d > 0 else -paso)
            return self.pos

    def cerrar(self):
        if self._timer is not None:
            self._timer.cancel()
        try:
            self.objetivo = reposo = self.limitar(self.cfg.act_reposo)
            if self.servo is not None:
                self.servo.angle = reposo
                time.sleep(0.4)
                self.servo.close()
            elif self.canal is not None:
                self.canal.pulso_us(self._pulso_us(reposo))
                time.sleep(0.4)
                self.canal.cerrar()
        except Exception as e:
            print(f"Aviso al cerrar el actuador: {e}")
