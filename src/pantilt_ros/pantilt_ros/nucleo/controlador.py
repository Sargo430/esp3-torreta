"""
Controlador pan/tilt con máquina de estados y compensación del retardo.

Recibe el error (ex, ey) de calcular_error() del código base y lo convierte a
grados con error_a_grados() (aproximación lineal Δθ ≈ e·FOV/W de la clase).

Por qué oscilaba la versión anterior
-------------------------------------
Entre que la cámara toma una imagen y que YOLO entrega el error pasan ~0,1 s,
y en ese tiempo los servos ya se movieron. Si se suma el error al ángulo
ACTUAL, se corrige dos veces lo mismo: la cámara se pasa del rostro, vuelve,
se vuelve a pasar... (oscilación por retardo).

Cómo se corrige
---------------
Se calcula dónde está el rostro en grados ABSOLUTOS, usando el ángulo que
tenía la cámara EN EL INSTANTE EN QUE SE CAPTURÓ el cuadro (lo guarda
servos.MovimientoSuave):

    θ_rostro = θ_cámara(t_captura − retardo) + error_a_grados(ex, ey)

θ_rostro no depende de cuánto se haya movido la cámara después, así que no
se corrige dos veces. Luego:
  1. Filtro EMA sobre θ_rostro (suaviza el ruido de las cajas de YOLO).
  2. Zona muerta con histéresis: si el rostro quedaría a menos de
     `zona_muerta` px del centro, no se mueve el objetivo. Solo se aplica con
     el rostro QUIETO: si se mueve a más de `vel_seguir` °/s, la cámara lo sigue
     de forma continua (si no, avanzaría a escalones).
  3. objetivo += kp · (θ_rostro − objetivo)
  4. MovimientoSuave lleva el servo al objetivo con velocidad y aceleración
     limitadas, actualizando el pulso 50 veces por segundo.

Opcional --kalman: en vez del filtro EMA se usa un filtro de Kalman (kalman.py)
que estima posición y velocidad del rostro, y el objetivo es la posición
PREDICHA para cuando el servo llegue. Sin --kalman el control es exactamente
el de siempre.

Estados:
  ESPERANDO  : en el centro, sin objetivo.
  SIGUIENDO  : hay objetivo; se lo mantiene centrado.
  PERDIDO    : el objetivo dejó de verse; se mantiene la posición
               `tiempo_perdido` segundos por si YOLO falló algunos cuadros.
  RETORNANDO : vuelve al centro a velocidad limitada; luego ESPERANDO.
"""
from collections import deque
from dataclasses import dataclass
from enum import Enum

import detectar_rostros as base
from kalman import KalmanEje


class Estado(Enum):
    ESPERANDO = "ESPERANDO"
    SIGUIENDO = "SIGUIENDO"
    PERDIDO = "PERDIDO"
    RETORNANDO = "RETORNANDO"


@dataclass
class InfoControl:
    estado: Estado
    con_objetivo: bool = False
    ex: int = 0              # error crudo en px (+ = rostro a la derecha)
    ey: int = 0              # (+ = rostro abajo)
    fex: float = 0.0         # error filtrado en px (respecto a la cámara al capturar)
    fey: float = 0.0
    zm_x: bool = True        # dentro de la zona muerta en x
    zm_y: bool = True
    centrado: bool = False   # |ex| y |ey| <= tolerancia del proyecto
    pan: float = 0.0         # ángulo actual de los servos
    tilt: float = 0.0
    obj_pan: float = 0.0     # ángulo objetivo
    obj_tilt: float = 0.0
    d_pan: float = 0.0       # cambio del objetivo en este ciclo
    d_tilt: float = 0.0
    evento: str = ""


def _limitar(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class ControladorPanTilt:
    def __init__(self, cfg, ancho, alto, servos):
        """servos: un servos.MovimientoSuave."""
        self.cfg = cfg
        self.servos = servos
        self.ancho, self.alto = ancho, alto
        self.sp = -1.0 if cfg.invertir_pan else 1.0
        self.st = -1.0 if cfg.invertir_tilt else 1.0
        self.px_por_grado_x = ancho / cfg.fov_h
        self.px_por_grado_y = alto / cfg.fov_v

        self.estado = Estado.ESPERANDO
        self.obj_pan, self.obj_tilt = cfg.pan_centro, cfg.tilt_centro
        self.f_pan = self.f_tilt = None      # posición filtrada del rostro (grados absolutos)
        self.zm_x = self.zm_y = True
        self.t_ultima_vista = 0.0
        self._cam_prev = None
        self._hist_f = deque()               # (t, f_pan, f_tilt) para estimar la velocidad del rostro
        # Opcional (--kalman): estima posición y velocidad del rostro y predice dónde estará
        self.kf_pan = KalmanEje(cfg.kalman_q, cfg.kalman_r)
        self.kf_tilt = KalmanEje(cfg.kalman_q, cfg.kalman_r)
        self.servos.ir_a(self.obj_pan, self.obj_tilt)

    # ------------------------------------------------------------ utilidades
    def _zona(self, e, dentro, zona):
        """Zona muerta con histéresis: entra con |e| <= zona, sale con |e| > zona·h."""
        if dentro:
            return abs(e) <= zona * self.cfg.histeresis
        return abs(e) <= zona

    def _camara_en(self, t_cuadro):
        """Hacia dónde apuntaba la cámara cuando se capturó el cuadro."""
        if t_cuadro is None:
            return self.servos.posicion()
        return self.servos.angulo_en(t_cuadro - self.cfg.retardo)

    def _velocidad_rostro(self, t):
        """°/s (pan, tilt) del rostro filtrado, medida en una ventana de ~0,4 s."""
        h = self._hist_f
        h.append((t, self.f_pan, self.f_tilt))
        while len(h) > 2 and t - h[0][0] > 0.4:
            h.popleft()
        span = h[-1][0] - h[0][0]
        if span < 0.2:
            return 0.0, 0.0
        return (h[-1][1] - h[0][1]) / span, (h[-1][2] - h[0][2]) / span

    def desplazamiento_esperado(self, t_cuadro=None):
        """px que se corrió la imagen entre el cuadro anterior y este, por el giro de la cámara.
        (Lo usa objetivo.py para buscar al mismo rostro donde debería estar.)"""
        if self._cam_prev is None:
            return 0.0, 0.0
        cam = self._camara_en(t_cuadro)
        dx = -self.sp * (cam[0] - self._cam_prev[0]) * self.px_por_grado_x
        dy = -self.st * (cam[1] - self._cam_prev[1]) * self.px_por_grado_y
        return dx, dy

    def recentrar(self):
        self.estado = Estado.RETORNANDO
        self.obj_pan, self.obj_tilt = self.cfg.pan_centro, self.cfg.tilt_centro
        self.servos.ir_a(self.obj_pan, self.obj_tilt, vel=self.cfg.velocidad_retorno)

    # ------------------------------------------------------------- un ciclo
    def paso(self, error, t, dt, t_cuadro=None):
        """error: (ex, ey) en px del objetivo, o None si no se ve.
        t, dt: tiempo del registro. t_cuadro: time.perf_counter() en que llegó el cuadro."""
        c = self.cfg
        info = InfoControl(self.estado)
        cam = self._camara_en(t_cuadro)
        self._cam_prev = cam

        if error is not None:
            if self.estado in (Estado.ESPERANDO, Estado.RETORNANDO):
                info.evento = "ADQUIRIDO"
                self.f_pan = self.f_tilt = None
                self.zm_x = self.zm_y = False
                self._hist_f.clear()
                self.kf_pan.reiniciar()
                self.kf_tilt.reiniciar()
            elif self.estado == Estado.PERDIDO:
                info.evento = "RECUPERADO"
            self.estado = Estado.SIGUIENDO
            self.t_ultima_vista = t

            ex, ey = error
            g_pan, g_tilt = base.error_a_grados(ex, ey, self.ancho, self.alto, c.fov_h, c.fov_v)
            a_pan = cam[0] + self.sp * g_pan          # posición absoluta del rostro
            a_tilt = cam[1] + self.st * g_tilt
            if c.kalman:
                # Kalman: filtra y PREDICE dónde estará el rostro cuando el servo llegue
                ahora = self.servos.reloj()
                t_med = (t_cuadro - c.retardo) if t_cuadro is not None else ahora
                self.kf_pan.actualizar(a_pan, t_med)
                self.kf_tilt.actualizar(a_tilt, t_med)
                horizonte = max(0.0, ahora - t_med) + c.kalman_adelanto
                self.f_pan = self.kf_pan.prediccion(horizonte)
                self.f_tilt = self.kf_tilt.prediccion(horizonte)
                pos_pan, pos_tilt = self.kf_pan.posicion(), self.kf_tilt.posicion()
            else:
                a = c.alfa_filtro
                if self.f_pan is None:
                    self.f_pan, self.f_tilt = a_pan, a_tilt
                else:
                    self.f_pan = a * self.f_pan + (1 - a) * a_pan
                    self.f_tilt = a * self.f_tilt + (1 - a) * a_tilt
                pos_pan, pos_tilt = self.f_pan, self.f_tilt

            # error en px que quedaría si la cámara llega al objetivo actual
            rx = self.sp * (self.f_pan - self.obj_pan) * self.px_por_grado_x
            ry = self.st * (self.f_tilt - self.obj_tilt) * self.px_por_grado_y
            self.zm_x = self._zona(rx, self.zm_x, c.zona_muerta_x)
            self.zm_y = self._zona(ry, self.zm_y, c.zona_muerta_y)
            # Rostro en movimiento: seguirlo aunque esté dentro de la zona muerta, pero
            # solo AVANZANDO en la dirección en que se mueve (nunca retroceder por ruido).
            if c.kalman:
                v_pan, v_tilt = self.kf_pan.velocidad(), self.kf_tilt.velocidad()
            else:
                v_pan, v_tilt = self._velocidad_rostro(t)
            mov_x = abs(v_pan) >= c.vel_seguir and (self.f_pan - self.obj_pan) * v_pan > 0
            mov_y = abs(v_tilt) >= c.vel_seguir and (self.f_tilt - self.obj_tilt) * v_tilt > 0

            # paso_min: correcciones más chicas que esto (grados) se ignoran; el SG90 no las
            # resuelve bien y solo producen pequeños vaivenes alrededor del rostro
            if not self.zm_x or mov_x:
                nuevo = _limitar(self.obj_pan + c.kp * (self.f_pan - self.obj_pan), c.pan_min, c.pan_max)
                if abs(nuevo - self.obj_pan) >= c.paso_min:
                    info.d_pan, self.obj_pan = nuevo - self.obj_pan, nuevo
            if not self.zm_y or mov_y:
                nuevo = _limitar(self.obj_tilt + c.kp * (self.f_tilt - self.obj_tilt), c.tilt_min, c.tilt_max)
                if abs(nuevo - self.obj_tilt) >= c.paso_min:
                    info.d_tilt, self.obj_tilt = nuevo - self.obj_tilt, nuevo
            self.servos.ir_a(self.obj_pan, self.obj_tilt)

            info.con_objetivo = True
            info.ex, info.ey = ex, ey
            info.fex = self.sp * (pos_pan - cam[0]) * self.px_por_grado_x
            info.fey = self.st * (pos_tilt - cam[1]) * self.px_por_grado_y
            info.zm_x, info.zm_y = self.zm_x, self.zm_y
            info.centrado = abs(ex) <= c.tol_centrado and abs(ey) <= c.tol_centrado

        else:
            if self.estado == Estado.SIGUIENDO:
                self.estado = Estado.PERDIDO
                info.evento = "PERDIDO"
            if self.estado == Estado.PERDIDO and t - self.t_ultima_vista >= c.tiempo_perdido:
                info.evento = "RETORNO"
                self.recentrar()
            if self.estado == Estado.RETORNANDO and self.servos.llego():
                self.estado = Estado.ESPERANDO
                info.evento = "EN_CENTRO"

        info.estado = self.estado
        info.pan, info.tilt = self.servos.posicion()
        info.obj_pan, info.obj_tilt = self.obj_pan, self.obj_tilt
        return info
