"""
Nodo control: elige y sigue el objetivo, decide el actuador y registra todo.

Suscribe:
  /pantilt/detecciones  (vision_msgs/Detection2DArray)  rostros de cada cuadro
  /joint_states         (sensor_msgs/JointState)        posición de los servos
  /image_raw            (sensor_msgs/Image)             para la imagen anotada y medir fps
  /pantilt/detector_ms  (std_msgs/Float32)
  /control_remoto/manual (std_msgs/Bool)    ESP32: true = modo manual (también es su señal de vida)
  /control_remoto/angulo (std_msgs/Float32) ESP32: ángulo pedido con el touch (60°-120°)
Publica:
  /pantilt/comando      (std_msgs/Float64MultiArray)  [pan°, tilt°, vel] -> servos_node
  /actuador/objetivo    (std_msgs/Float32)            ángulo del tercer servo -> servos_node
  /actuador/estado      (std_msgs/Bool)               true = fuera del reposo
  /actuador/modo        (std_msgs/String)             AUTO (seguimiento) o MANUAL (ESP32)
  /pantilt/error        (geometry_msgs/PointStamped)  x = ex, y = ey (px), z = 1 si centrado
  /pantilt/estado       (std_msgs/String)             ESPERANDO / SIGUIENDO / PERDIDO / RETORNANDO
  /pantilt/imagen       (sensor_msgs/Image)           imagen anotada (para RViz)
  /pantilt/rostro       (visualization_msgs/Marker)   flecha hacia el rostro (gemelo)
Servicio:
  /pantilt/recentrar    (std_srvs/Trigger)            soltar el objetivo y volver al centro

La lógica es la misma de la versión sin ROS (controlador.py, objetivo.py,
registro.py, kalman.py): los servos están en otro nodo y se usan a través de
ServosRemotos. El CSV tiene el mismo formato (sirve analizar_log.py) más la
columna "actuador".
"""
import signal
import time
from collections import OrderedDict

import cv2
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float32, Float64MultiArray, String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker

from pantilt_ros import nucleo  # noqa: F401
from pantilt_ros.conversiones import (direccion_rostro, imagen_a_msg, joints_a_servo,
                                      msg_a_imagen, msg_a_rostros, segundos)
from pantilt_ros.parametros import cargar_config
from pantilt_ros.servos_remotos import ServosRemotos
import detectar_rostros as base
from actuador import LogicaActuador
from pantilt_ros.control_remoto import ArbitroActuador
from controlador import ControladorPanTilt, Estado
from objetivo import SelectorObjetivo
from registro import Metricas, RegistroCSV, fila_csv

COLOR_ESTADO = {Estado.ESPERANDO: (200, 200, 200), Estado.SIGUIENDO: (0, 200, 0),
                Estado.PERDIDO: (0, 140, 255), Estado.RETORNANDO: (255, 160, 0)}


class NodoControl(Node):
    def __init__(self):
        super().__init__("control")
        self.cfg = c = cargar_config(self)
        self.declare_parameter("publicar_imagen", True)
        self.publicar_imagen = self.get_parameter("publicar_imagen").value
        for aviso in c.revisar():
            self.get_logger().warning(aviso)

        self.pub_cmd = self.create_publisher(Float64MultiArray, "pantilt/comando", 10)
        self.pub_act = self.create_publisher(Float32, "actuador/objetivo", 10)
        self.pub_modo = self.create_publisher(String, "actuador/modo", 10)
        self.pub_act_estado = self.create_publisher(Bool, "actuador/estado", 10)
        self.pub_err = self.create_publisher(PointStamped, "pantilt/error", 10)
        self.pub_estado = self.create_publisher(String, "pantilt/estado", 10)
        self.pub_img = self.create_publisher(Image, "pantilt/imagen", qos_profile_sensor_data)
        self.pub_marker = self.create_publisher(Marker, "pantilt/rostro", 10)

        self.servos = ServosRemotos(c, self._publicar_comando, self._hora)
        self.control = None                      # se crea al conocer el tamaño de la imagen
        self.selector = SelectorObjetivo(c.iou_min, c.distancia_max)
        self.logica_act = LogicaActuador(c)
        self.arbitro = ArbitroActuador(c)
        self.activo_auto = False
        self._obj_publicado = None
        self._t_pub_act = 0.0
        self._eventos_act = []                   # MANUAL_ON/OFF... para la próxima fila del CSV
        self.registro = RegistroCSV(c.carpeta_logs)
        self.metricas = Metricas(c.fps_objetivo)
        self.get_logger().info(f"Registrando en {self.registro.ruta}")
        if c.kalman:
            self.get_logger().info(f"Kalman activado (q={c.kalman_q:g}, adelanto {c.kalman_adelanto:g} s)")

        self.ancho = self.alto = None
        self.imagenes = OrderedDict()            # stamp -> imagen (últimas), para anotar
        self.n_img, self.t_img0 = 0, None
        self.det_ms = 0.0
        self.t0 = time.perf_counter()
        self.t_prev = None
        self.n = 0
        self.actuador_on = False
        self._t_info = 0.0

        self.create_subscription(Detection2DArray, "pantilt/detecciones", self.al_detectar, 10)
        self.create_subscription(JointState, "joint_states", self.al_joint_states, 50)
        self.create_subscription(Image, "image_raw", self.al_imagen, qos_profile_sensor_data)
        self.create_subscription(Float32, "pantilt/detector_ms", self.al_ms, 10)
        self.create_service(Trigger, "pantilt/recentrar", self.al_recentrar)
        self.create_subscription(Bool, "control_remoto/manual", self.al_remoto_manual, 10)
        self.create_subscription(Float32, "control_remoto/angulo", self.al_remoto_angulo, 10)
        self.create_timer(0.1, self.actualizar_actuador)          # 10 Hz, aunque no haya cuadros

    # ------------------------------------------------------------ utilidades
    def _hora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publicar_comando(self, pan, tilt, vel):
        self.pub_cmd.publish(Float64MultiArray(data=[float(pan), float(tilt), float(vel)]))

    @property
    def fps_camara(self):
        if self.t_img0 is None or self.n_img < 2:
            return None
        return (self.n_img - 1) / max(time.perf_counter() - self.t_img0, 1e-6)

    # ------------------------------------------------------- tercer servo
    def _t(self):
        return time.perf_counter() - self.t0

    def al_remoto_manual(self, msg):
        self.arbitro.recibir_manual(msg.data, self._t())
        self.actualizar_actuador()

    def al_remoto_angulo(self, msg):
        self.arbitro.recibir_angulo(msg.data, self._t())
        self.actualizar_actuador()

    def actualizar_actuador(self):
        """Decide el ángulo (AUTO / MANUAL) y lo envía a servos_node. Devuelve el evento."""
        t = self._t()
        angulo, modo, evento = self.arbitro.decidir(self.activo_auto, t)
        if evento:
            self.get_logger().info(f"[{t:6.1f} s] {evento:<12} actuador {angulo:5.1f}°")
            self._eventos_act.append(evento)
        # se publica al cambiar y, además, 2 veces por segundo
        if angulo != self._obj_publicado or t - self._t_pub_act >= 0.5:
            self.pub_act.publish(Float32(data=float(angulo)))
            self.pub_modo.publish(String(data=modo))
            self._obj_publicado, self._t_pub_act = angulo, t
        return evento

    # ------------------------------------------------------------ callbacks
    def al_ms(self, msg):
        self.det_ms = msg.data

    def al_joint_states(self, msg):
        try:
            i_pan, i_tilt = msg.name.index("pan_joint"), msg.name.index("tilt_joint")
        except ValueError:
            return
        pan, tilt = joints_a_servo(self.cfg, msg.position[i_pan], msg.position[i_tilt])
        self.servos.recibir(segundos(msg.header.stamp), pan, tilt)

    def al_imagen(self, msg):
        if self.ancho is None:
            self.ancho, self.alto = msg.width, msg.height
            self.control = ControladorPanTilt(self.cfg, self.ancho, self.alto, self.servos)
            self.get_logger().info(f"Imagen {self.ancho}x{self.alto}: control listo")
        self.n_img += 1
        if self.t_img0 is None:
            self.t_img0 = time.perf_counter()
        if self.publicar_imagen:
            self.imagenes[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg
            while len(self.imagenes) > 15:
                self.imagenes.popitem(last=False)

    def al_recentrar(self, _req, resp):
        if self.control is not None:
            self.selector.liberar()
            self.control.recentrar()
        resp.success, resp.message = True, "Volviendo al centro"
        return resp

    def al_detectar(self, msg):
        if self.control is None:
            return
        c = self.cfg
        t_inicio = time.perf_counter()
        t_cuadro = segundos(msg.header.stamp)
        rostros = msg_a_rostros(msg)

        if c.adquirir_solo_en_centro and self.control.estado == Estado.RETORNANDO:
            objetivo = None
        else:
            objetivo = self.selector.actualizar(rostros, self.control.desplazamiento_esperado(t_cuadro))
        error = base.calcular_error(objetivo["centro"], self.ancho, self.alto) if objetivo else None

        t = time.perf_counter() - self.t0
        dt = (t - self.t_prev) if self.t_prev is not None else 0.0
        self.t_prev = t
        info = self.control.paso(error, t, dt, t_cuadro)
        if objetivo is None and info.estado in (Estado.RETORNANDO, Estado.ESPERANDO):
            self.selector.liberar()

        # tercer servo
        self.activo_auto, ev_act = self.logica_act.actualizar(info, t)
        self.actualizar_actuador()
        if self.arbitro.modo != "AUTO":
            ev_act = ""                         # en manual el seguimiento no mueve el actuador
        ev_log = ev_act                          # los de modo ya se mostraron al ocurrir
        ev_act = "+".join(e for e in [ev_act, *self._eventos_act] if e)
        self._eventos_act.clear()
        activo = self.arbitro.activo()
        self.actuador_on = activo
        self.pub_act_estado.publish(Bool(data=activo))

        # registro
        self.metricas.registrar(t, dt, self.det_ms, info)
        fila = fila_csv(t, self.n, dt, self.det_ms, (time.perf_counter() - t_inicio) * 1000,
                        info, rostros, objetivo, self.selector.id, c)
        fila["actuador"] = int(activo)
        fila["act_angulo"] = self.arbitro.objetivo
        fila["modo_actuador"] = self.arbitro.modo
        if ev_act:
            fila["evento"] = f"{fila['evento']}+{ev_act}" if fila["evento"] else ev_act
        self.registro.escribir(fila)
        for ev in (info.evento, ev_log):
            if ev:
                self.get_logger().info(f"[{t:6.1f} s] {ev:<12} pan {info.pan:5.1f}°  tilt {info.tilt:5.1f}°")
        if t - self._t_info >= 5.0 and objetivo is not None:
            self._t_info = t
            self.get_logger().info(f"{self.metricas.fps_suave:4.1f} fps | {info.estado.value} | "
                                   f"ex={info.ex:+4d} ey={info.ey:+4d} px | "
                                   f"{'CENTRADO' if info.centrado else ''}")

        # tópicos para el gemelo / depuración
        e = PointStamped()
        e.header = msg.header
        if objetivo is not None:
            e.point.x, e.point.y, e.point.z = float(info.ex), float(info.ey), float(info.centrado)
            self.pub_err.publish(e)
        self.pub_estado.publish(String(data=info.estado.value))
        self._publicar_marcador(msg.header, info, objetivo)
        if self.publicar_imagen:
            self._publicar_imagen(msg.header, rostros, objetivo, info, activo)
        self.n += 1

    # -------------------------------------------------------------- gemelo
    def _publicar_marcador(self, header, info, objetivo):
        m = Marker()
        m.header.stamp = header.stamp
        m.header.frame_id = "camara_link"
        m.ns, m.id = "rostro", 0
        if objetivo is None:
            m.action = Marker.DELETE
            self.pub_marker.publish(m)
            return
        d = direccion_rostro(self.cfg, info.ex, info.ey, self.ancho, self.alto)
        largo = 0.25
        m.type, m.action = Marker.ARROW, Marker.ADD
        m.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=d[0] * largo, y=d[1] * largo, z=d[2] * largo)]
        m.scale.x, m.scale.y, m.scale.z = 0.004, 0.010, 0.015
        if info.centrado:
            m.color.r, m.color.g, m.color.b = 0.09, 0.64, 0.29
        else:
            m.color.r, m.color.g, m.color.b = 0.9, 0.54, 0.0
        m.color.a = 1.0
        self.pub_marker.publish(m)

    def _publicar_imagen(self, header, rostros, objetivo, info, activo):
        img_msg = self.imagenes.get((header.stamp.sec, header.stamp.nanosec))
        if img_msg is None:
            return
        frame = msg_a_imagen(img_msg).copy()
        c = self.cfg
        error = (info.ex, info.ey) if objetivo is not None else None
        base.dibujar(frame, rostros, objetivo, error, self.metricas.fps_suave, c.confianza, c.imgsz)
        cx, cy = self.ancho // 2, self.alto // 2
        cv2.rectangle(frame, (cx - c.zona_muerta_x, cy - c.zona_muerta_y),
                      (cx + c.zona_muerta_x, cy + c.zona_muerta_y), (255, 255, 0), 1)
        base._texto(frame, f"{info.estado.value}  pan {info.pan:5.1f}  tilt {info.tilt:5.1f}",
                    (8, 50), (0, 0, 0), COLOR_ESTADO[info.estado])
        if activo:
            base._texto(frame, "ACTUADOR ACTIVO", (self.ancho - 170, 50), (255, 255, 255), (0, 0, 220))
        salida = Image()
        salida.header = header
        self.pub_img.publish(imagen_a_msg(frame, salida))

    # -------------------------------------------------------------- cierre
    def cerrar(self):
        c = self.cfg
        try:
            self.pub_act.publish(Float32(data=float(self.arbitro.limitar(c.act_reposo))))
            self.servos.ir_a(c.pan_centro, c.tilt_centro, vel=c.velocidad_retorno)
        except Exception:
            pass
        self.registro.cerrar()
        resumen = self.metricas.resumen(c.tol_centrado, self.fps_camara)
        resumen += [("activaciones_actuador", self.logica_act.activaciones, ""),
                    ("tiempo_actuador_activo", self.logica_act.t_total_activo, "s")]
        self.arbitro.cerrar(self._t())
        resumen += self.arbitro.resumen()
        self.registro.guardar_resumen(resumen, c)
        print("\n================ MÉTRICAS ================")
        for nombre, valor, unidad in resumen:
            v = f"{valor:.2f}" if isinstance(valor, float) else str(valor)
            print(f"{nombre:<40} {v:>10} {unidad}")
        print(f"\nCSV por cuadro : {self.registro.ruta}\nCSV resumen    : {self.registro.ruta_resumen}")


def main():
    rclpy.init()
    nodo = NodoControl()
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
