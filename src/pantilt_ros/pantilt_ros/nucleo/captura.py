"""
Captura de video sobre abrir_camara() del código base.

abrir_camara() busca la webcam USB y la abre. Aquí solo se agrega un hilo
que lee la webcam continuamente y guarda el ÚLTIMO cuadro. Así cada ciclo
procesa la imagen más reciente: si se procesaran cuadros atrasados, el
control reaccionaría a una posición vieja del rostro y sobrecorregiría
(una causa típica de oscilación del servo).

Con un archivo de video se lee cuadro a cuadro, sin hilo.
"""
import shutil
import subprocess
import threading
import time

import cv2

# Cada lector deja en .t_cuadro el time.perf_counter() en que llegó el cuadro
# entregado por leer(). El controlador lo usa para saber hacia dónde apuntaba
# la cámara al capturarlo.

import detectar_rostros as base


def es_webcam(fuente):
    return fuente == "auto" or fuente.isdigit() or fuente.startswith("/dev/video")


class CapturaHilo:
    def __init__(self, cap):
        self.cap = cap
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError("La webcam no entrega imágenes")
        self.alto, self.ancho = frame.shape[:2]
        self._frame, self._id, self._entregado = frame, 0, -1
        self._t = self.t_cuadro = time.perf_counter()
        self._n_recibidos, self._t_primero = 0, None
        self._cond = threading.Condition()
        self._activo = True
        self._hilo = threading.Thread(target=self._bucle, daemon=True)
        self._hilo.start()

    def _bucle(self):
        while self._activo:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            t = time.perf_counter()
            if self._t_primero is None:
                self._t_primero = t
            self._n_recibidos += 1
            with self._cond:
                self._frame, self._id, self._t = frame, self._id + 1, t
                self._cond.notify_all()

    def leer(self, timeout=1.0):
        """Cuadro más reciente aún no procesado (None si la webcam no responde)."""
        with self._cond:
            if self._id == self._entregado:
                self._cond.wait(timeout)
            if self._id == self._entregado:
                return None
            self._entregado = self._id
            self.t_cuadro = self._t
            return self._frame

    @property
    def fps_camara(self):
        """Cuadros por segundo que realmente entrega la webcam (medido)."""
        if self._t_primero is None or self._n_recibidos < 2:
            return 0.0
        return (self._n_recibidos - 1) / max(self._t - self._t_primero, 1e-6)

    def cerrar(self):
        self._activo = False
        self._hilo.join(timeout=1.0)
        self.cap.release()


class CapturaArchivo:
    def __init__(self, cap):
        self.cap = cap
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError("El video está vacío")
        self.alto, self.ancho = frame.shape[:2]
        self._primero = frame
        self.t_cuadro = time.perf_counter()

    def leer(self, timeout=None):
        self.t_cuadro = time.perf_counter()
        if self._primero is not None:
            f, self._primero = self._primero, None
            return f
        ok, frame = self.cap.read()
        return frame if ok else None

    def cerrar(self):
        self.cap.release()


def _v4l2(dispositivo, control, valor):
    """Cambia un control de la webcam con v4l2-ctl (si está instalado). Devuelve True si funcionó."""
    if not shutil.which("v4l2-ctl"):
        return False
    r = subprocess.run(["v4l2-ctl", "-d", dispositivo, "-c", f"{control}={valor}"],
                       capture_output=True, text=True)
    return r.returncode == 0


def configurar_webcam(cap, dispositivo, cfg):
    """Pide a la webcam MJPG a 30 fps y que no baje los fps con poca luz.

    Muchas webcams, con poca luz, alargan la exposición y entregan 5-7 cuadros/s
    (exposición automática con "prioridad"). Y en formato YUYV (sin comprimir)
    algunas no llegan a 30 fps. El código base no configura ninguna de las dos cosas.
    """
    cap.set(cv2.CAP_PROP_BUFFERSIZE, cfg.webcam_buffers)
    if cfg.webcam_mjpg:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.ancho)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.alto)
    cap.set(cv2.CAP_PROP_FPS, cfg.webcam_fps)
    ok, _ = cap.read()
    if not ok and cfg.webcam_mjpg:   # la webcam no acepta MJPG: volver a YUYV
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        cap.read()
    cc = int(cap.get(cv2.CAP_PROP_FOURCC))
    formato = "".join(chr((cc >> 8 * i) & 0xFF) for i in range(4))
    print(f"Webcam: formato {formato}, {cfg.webcam_fps} fps pedidos, {cfg.webcam_buffers} buffers")
    if cfg.exposicion and dispositivo.startswith("/dev/video"):
        listo = (_v4l2(dispositivo, "auto_exposure", 1)
                 and _v4l2(dispositivo, "exposure_time_absolute", cfg.exposicion)) or \
                (_v4l2(dispositivo, "exposure_auto", 1)
                 and _v4l2(dispositivo, "exposure_absolute", cfg.exposicion))
        print(f"Webcam: exposición manual {cfg.exposicion / 10:g} ms" if listo else
              "Aviso: no pude fijar la exposición manual (¿v4l-utils instalado?)")
    if cfg.fps_constante and dispositivo.startswith("/dev/video"):
        # Nombre del control según la versión del kernel/driver
        hecho = any(_v4l2(dispositivo, c, 0) for c in
                    ("exposure_dynamic_framerate", "exposure_auto_priority"))
        if hecho:
            print("Webcam: fps constantes (la exposición automática ya no baja los fps)")
        elif not shutil.which("v4l2-ctl"):
            print("Aviso: instala v4l-utils (sudo apt install v4l-utils) para fijar los fps de la webcam")


def abrir_fuente(cfg):
    cap, nombre = base.abrir_camara(cfg.fuente, cfg.ancho, cfg.alto)
    if es_webcam(cfg.fuente):
        configurar_webcam(cap, nombre, cfg)
        return CapturaHilo(cap)
    return CapturaArchivo(cap)
