"""
Nodo camara: lee la webcam USB y publica las imágenes.

Publica:
  /image_raw  (sensor_msgs/Image, bgr8)   stamp = cuándo llegó el cuadro

Usa abrir_camara() del código base y la configuración de la webcam de la
versión sin ROS (MJPG, 4 buffers, fps constantes, hilo que entrega siempre el
cuadro más nuevo). Con  fuente:=video.mp4  publica un video en bucle (pruebas).
Con  fuente:=sim:video.mp4  usa la cámara virtual (camara_virtual.py): la imagen
depende de los ángulos del gemelo, así el lazo se cierra sin hardware.
"""
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState

from pantilt_ros import nucleo  # noqa: F401
from pantilt_ros.camara_virtual import CamaraVirtual
from pantilt_ros.conversiones import a_stamp, imagen_a_msg
from pantilt_ros.parametros import cargar_config
import cv2
from captura import abrir_fuente, es_webcam


class NodoCamara(Node):
    def __init__(self):
        super().__init__("camara")
        self.cfg = cargar_config(self)
        self.declare_parameter("frame_id", "camara_link")
        self.frame_id = self.get_parameter("frame_id").value
        self.pub = self.create_publisher(Image, "image_raw", qos_profile_sensor_data)

        c = self.cfg
        self.virtual = isinstance(c.fuente, str) and c.fuente.startswith("sim:")
        if self.virtual:
            import os
            ruta = os.path.expanduser(c.fuente[4:])
            self.fuente = CamaraVirtual(ruta, c.ancho, c.alto, c.fov_h, c.fov_v)
            self.create_subscription(JointState, "joint_states", self.al_joint_states, 10)
            self.get_logger().info(f"Cámara VIRTUAL sobre {ruta} (sigue los ángulos del gemelo)")
        else:
            self.fuente = abrir_fuente(c)
        self.es_video = not self.virtual and not es_webcam(c.fuente)
        self.periodo_video = 1.0 / 15.0
        if self.es_video:
            fps = self.fuente.cap.get(cv2.CAP_PROP_FPS) or 15.0
            self.periodo_video = 1.0 / max(1.0, min(fps, 30.0))
        self.get_logger().info(f"Cámara: {self.fuente.ancho}x{self.fuente.alto}"
                               + (" (video en bucle)" if self.es_video else ""))
        self._n, self._t_info = 0, time.perf_counter()
        self._activo = True
        self._hilo = threading.Thread(target=self._bucle, daemon=True)
        self._hilo.start()

    def al_joint_states(self, msg):
        try:
            i, j = msg.name.index("pan_joint"), msg.name.index("tilt_joint")
        except ValueError:
            return
        self.fuente.fijar_joints(msg.position[i], msg.position[j])

    def _hora_ros(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _bucle(self):
        from builtin_interfaces.msg import Time
        while self._activo and rclpy.ok():
            t_inicio = time.perf_counter()
            frame = self.fuente.leer()
            if frame is None:
                if self.es_video:          # fin del video: volver al inicio
                    self.fuente.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            # hora ROS del momento en que llegó el cuadro
            t = self._hora_ros() - (time.perf_counter() - self.fuente.t_cuadro)
            msg = Image()
            msg.header.stamp = a_stamp(t, Time)
            msg.header.frame_id = self.frame_id
            try:
                self.pub.publish(imagen_a_msg(frame, msg))
            except Exception:            # ROS ya se cerró (Ctrl+C)
                break
            self._n += 1
            ahora = time.perf_counter()
            if ahora - self._t_info >= 5.0:
                self.get_logger().info(f"Publicando {self._n / (ahora - self._t_info):.1f} cuadros/s")
                self._n, self._t_info = 0, ahora
            if self.es_video:
                time.sleep(max(0.0, self.periodo_video - (time.perf_counter() - t_inicio)))

    def cerrar(self):
        self._activo = False
        self._hilo.join(timeout=1.0)
        self.fuente.cerrar()


def main():
    rclpy.init()
    nodo = NodoCamara()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C llega 2 veces (terminal + launch)
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
