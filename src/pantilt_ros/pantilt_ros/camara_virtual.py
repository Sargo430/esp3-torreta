"""
Cámara virtual para probar TODO el sistema sin hardware (lazo cerrado).

    ros2 launch pantilt_ros pantilt.launch.py fuente:=sim:/ruta/video.mp4 servos:=sim act_backend:=sim

El video se pone en el centro de una "escena" grande (con una grilla cada 10°)
y la cámara virtual recorta la parte que vería según los ángulos del gemelo
(/joint_states). Si el pan/tilt se mueve hacia el rostro, el rostro se acerca
al centro de la imagen, igual que con la cámara real. Así se puede ver en RViz
el seguimiento, el retorno al centro y la activación del actuador.

Usa la misma convención del URDF: pan_joint positivo = mira a la izquierda,
tilt_joint positivo = mira hacia abajo.
"""
import math
import threading
import time

import cv2
import numpy as np


class CamaraVirtual:
    def __init__(self, ruta_video, ancho, alto, fov_h, fov_v):
        self.cap = cv2.VideoCapture(ruta_video)
        if not self.cap.isOpened():
            raise RuntimeError(f"No pude abrir el video '{ruta_video}' para la cámara virtual")
        self.ancho, self.alto = ancho, alto
        self.ppg_x = ancho / fov_h          # píxeles por grado
        self.ppg_y = alto / fov_v
        fps = self.cap.get(cv2.CAP_PROP_FPS) or 15.0
        self.periodo = 1.0 / max(1.0, min(fps, 30.0))
        self._lock = threading.Lock()
        self._yaw = self._pitch = 0.0        # grados (izquierda +, abajo +)
        self.t_cuadro = time.perf_counter()
        self._t_prox = time.perf_counter()
        self._video = None

    # ángulos del gemelo (rad) desde /joint_states
    def fijar_joints(self, j_pan, j_tilt):
        with self._lock:
            self._yaw, self._pitch = math.degrees(j_pan), math.degrees(j_tilt)

    def _fondo(self, x0, y0):
        """Escena vacía (gris con grilla cada 10°) para la vista con esquina (x0, y0)."""
        img = np.full((self.alto, self.ancho, 3), 60, np.uint8)
        paso_x, paso_y = 10 * self.ppg_x, 10 * self.ppg_y
        for k in range(int(math.floor(x0 / paso_x)), int(math.ceil((x0 + self.ancho) / paso_x)) + 1):
            x = int(round(k * paso_x - x0))
            if 0 <= x < self.ancho:
                cv2.line(img, (x, 0), (x, self.alto - 1), (90, 90, 90), 1)
        for k in range(int(math.floor(y0 / paso_y)), int(math.ceil((y0 + self.alto) / paso_y)) + 1):
            y = int(round(k * paso_y - y0))
            if 0 <= y < self.alto:
                cv2.line(img, (0, y), (self.ancho - 1, y), (90, 90, 90), 1)
        return img

    def leer(self):
        # ritmo del video
        espera = self._t_prox - time.perf_counter()
        if espera > 0:
            time.sleep(espera)
        self._t_prox = max(self._t_prox + self.periodo, time.perf_counter() - self.periodo)
        ok, frame = self.cap.read()
        if not ok:                                   # fin del video: volver al inicio
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
            if not ok:
                return None
        if frame.shape[1] != self.ancho or frame.shape[0] != self.alto:
            frame = cv2.resize(frame, (self.ancho, self.alto))

        with self._lock:
            yaw, pitch = self._yaw, self._pitch
        # esquina de la vista respecto del video (video en (0,0) cuando yaw = pitch = 0)
        x0 = int(round(-yaw * self.ppg_x))
        y0 = int(round(pitch * self.ppg_y))
        vista = self._fondo(x0, y0)
        # parte del video que cae dentro de la vista
        ax0, ay0 = max(0, x0), max(0, y0)
        ax1, ay1 = min(self.ancho, x0 + self.ancho), min(self.alto, y0 + self.alto)
        if ax1 > ax0 and ay1 > ay0:
            vista[ay0 - y0:ay1 - y0, ax0 - x0:ax1 - x0] = frame[ay0:ay1, ax0:ax1]
        self.t_cuadro = time.perf_counter()
        return vista

    def cerrar(self):
        self.cap.release()
