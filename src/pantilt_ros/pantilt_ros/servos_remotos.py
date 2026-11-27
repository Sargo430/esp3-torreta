"""
ServosRemotos: los servos están en OTRO nodo (servos_node), pero el controlador
del núcleo (controlador.py) los usa como si fueran locales.

Tiene la misma interfaz que servos.MovimientoSuave, que es lo que el
controlador necesita:
  ir_a(pan, tilt, vel)  -> publica el comando en /pantilt/comando
  posicion()            -> último ángulo recibido en /joint_states
  angulo_en(t)          -> ángulo que tenían los servos en el instante t
                           (historial de /joint_states; lo usa la compensación del retardo)
  llego()               -> si los servos ya llegaron al objetivo
  reloj()               -> hora de ROS en segundos (misma base que los stamps)
Así controlador.py funciona sin cambios dentro de ROS 2.
"""
import threading
from collections import deque


class ServosRemotos:
    def __init__(self, cfg, publicar_comando, reloj):
        """publicar_comando(pan, tilt, vel) envía el comando; reloj() devuelve segundos (hora ROS)."""
        self.cfg = cfg
        self._publicar = publicar_comando
        self.reloj = reloj
        self._lock = threading.Lock()
        self.obj = [cfg.pan_centro, cfg.tilt_centro]
        self.hist = deque(maxlen=500)    # (t, pan, tilt) ~10 s a 50 Hz
        self.nombre = "remoto"

    # ------------------------------------------------ datos desde /joint_states
    def recibir(self, t, pan, tilt):
        with self._lock:
            if self.hist and t < self.hist[-1][0]:
                return                      # mensaje viejo fuera de orden
            self.hist.append((t, pan, tilt))

    @property
    def conectado(self):
        return bool(self.hist)

    # ------------------------------------------------- interfaz de MovimientoSuave
    def ir_a(self, pan, tilt, vel=None):
        c = self.cfg
        pan = min(max(pan, c.pan_min), c.pan_max)
        tilt = min(max(tilt, c.tilt_min), c.tilt_max)
        with self._lock:
            self.obj = [pan, tilt]
        self._publicar(pan, tilt, vel or 0.0)

    def objetivo(self):
        with self._lock:
            return tuple(self.obj)

    def posicion(self):
        with self._lock:
            if not self.hist:
                return self.cfg.pan_centro, self.cfg.tilt_centro
            _, p, q = self.hist[-1]
            return p, q

    def llego(self, tol=0.2):
        with self._lock:
            if len(self.hist) < 2:
                return False
            (_, p0, q0), (_, p1, q1) = self.hist[-2], self.hist[-1]
            quieto = abs(p1 - p0) < 0.01 and abs(q1 - q0) < 0.01
            return quieto and abs(p1 - self.obj[0]) <= tol and abs(q1 - self.obj[1]) <= tol

    def angulo_en(self, t):
        with self._lock:
            h = list(self.hist)
        if not h:
            return self.cfg.pan_centro, self.cfg.tilt_centro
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
