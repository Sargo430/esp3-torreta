"""
Nodo detector: detecta rostros con YOLO11n-face (NCNN) usando el código base.

Suscribe:
  /image_raw              (sensor_msgs/Image)
Publica:
  /pantilt/detecciones    (vision_msgs/Detection2DArray)  mismo stamp que la imagen
  /pantilt/detector_ms    (std_msgs/Float32)              tiempo de detección

Siempre procesa la imagen MÁS NUEVA (cola de 1): si YOLO se atrasa, se saltan
cuadros en vez de acumular retardo. Con  detector:=haar  usa el detector Haar
(bonificación).
"""
import signal
import os

os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")   # antes de importar torch/ncnn

import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from pantilt_ros import nucleo  # noqa: F401
from pantilt_ros.conversiones import msg_a_imagen, rostros_a_msg
from pantilt_ros.parametros import cargar_config
import detectar_rostros as base


class NodoDetector(Node):
    def __init__(self):
        super().__init__("detector")
        self.cfg = cargar_config(self)
        self.detectar = self._crear_detector()
        self.pub = self.create_publisher(Detection2DArray, "pantilt/detecciones", 10)
        self.pub_ms = self.create_publisher(Float32, "pantilt/detector_ms", 10)
        self.create_subscription(Image, "image_raw", self.al_recibir, qos_profile_sensor_data)
        self._n, self._ms, self._t_info = 0, 0.0, time.perf_counter()

    def _crear_detector(self):
        c = self.cfg
        if c.detector == "haar":
            from detector_haar import cargar_haar, detectar_haar
            haar = cargar_haar()
            self.get_logger().info("Detector: Haar (Viola-Jones de OpenCV)")
            return lambda img: detectar_haar(haar, img)

        from ultralytics import YOLO
        from rendimiento import ajustar_hilos
        ruta = c.ruta_modelo()
        if not Path(ruta).exists():
            raise RuntimeError(
                f"No encuentro el modelo '{ruta}'. Expórtalo con exportar_ncnn.py del curso y "
                "pon la ruta en config/pantilt.yaml (parámetro 'modelo').")
        fijo = base.imgsz_exportado(ruta)
        if fijo is not None and fijo != c.imgsz:
            self.get_logger().warning(f"El modelo se exportó a {fijo} px: se usa {fijo}.")
            c.imgsz = fijo
        modelo = YOLO(ruta, task="detect")
        negro = np.zeros((c.alto, c.ancho, 3), dtype=np.uint8)
        base.detectar(modelo, negro, c.imgsz, c.confianza)       # calentamiento
        self.get_logger().info(ajustar_hilos(modelo, c))
        base.detectar(modelo, negro, c.imgsz, c.confianza)
        self.get_logger().info(f"Detector: YOLO {ruta} ({c.imgsz} px)")
        return lambda img: base.detectar(modelo, img, c.imgsz, c.confianza)

    def al_recibir(self, msg):
        frame = msg_a_imagen(msg)
        t0 = time.perf_counter()
        rostros = self.detectar(frame)
        ms = (time.perf_counter() - t0) * 1000
        salida = Detection2DArray()
        salida.header = msg.header
        self.pub.publish(rostros_a_msg(rostros, salida, Detection2D, ObjectHypothesisWithPose))
        self.pub_ms.publish(Float32(data=float(ms)))
        self._n += 1
        self._ms += ms
        ahora = time.perf_counter()
        if ahora - self._t_info >= 5.0:
            self.get_logger().info(f"{self._n / (ahora - self._t_info):.1f} cuadros/s, "
                                   f"{self._ms / max(self._n, 1):.1f} ms por detección")
            self._n, self._ms, self._t_info = 0, 0.0, ahora


def main():
    rclpy.init()
    nodo = NodoDetector()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C llega 2 veces (terminal + launch)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
