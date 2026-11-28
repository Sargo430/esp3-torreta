"""
Nodo servos: mueve los 3 servos y publica su estado para el gemelo virtual.

Suscribe:
  /pantilt/comando    (std_msgs/Float64MultiArray)  [pan°, tilt°, vel°/s (0 = normal)]
  /actuador/objetivo  (std_msgs/Float32)            ángulo del actuador (lo decide control_node,
                                                    en AUTO o en MANUAL desde la ESP32); 60°-120°
Publica (50 Hz):
  /joint_states       (sensor_msgs/JointState)      pan_joint, tilt_joint, actuador_joint (rad)
                                                    -> robot_state_publisher -> RViz (gemelo)
  /pantilt/angulos    (std_msgs/Float64MultiArray)  [pan°, tilt°, actuador°, pan_obj°, tilt_obj°]
Publica (10 Hz):
  /actuador/angulo    (std_msgs/Float32)            ángulo actual del actuador (lo muestra la ESP32)

Pan y tilt usan el movimiento suave de la versión sin ROS (servos.MovimientoSuave):
PWM por hardware en GPIO12/13, velocidad y aceleración limitadas a 50 Hz.
El actuador (tercer servo) va en GPIO18 (actuador.ServoActuador).
Con  servos:=sim  y  act_backend:=sim  funciona sin hardware.

Los SG90 no informan su posición real: lo publicado es la posición comandada,
que el servo alcanza en pocos milisegundos porque se mueve más rápido que vel_max.
"""
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64MultiArray

from pantilt_ros import nucleo  # noqa: F401
from pantilt_ros.conversiones import JOINTS, servo_a_joints
from pantilt_ros.parametros import cargar_config
from actuador import ServoActuador
from servos import crear_servos


class NodoServos(Node):
    def __init__(self):
        super().__init__("servos")
        self.cfg = cargar_config(self)
        self.mov = crear_servos(self.cfg)                 # hilo propio a 50 Hz
        self.act = ServoActuador(self.cfg)
        self.get_logger().info(f"Pan/tilt: {self.mov.nombre}  |  actuador: {self.cfg.act_backend}")
        self.pub_js = self.create_publisher(JointState, "joint_states", 10)
        self.pub_ang = self.create_publisher(Float64MultiArray, "pantilt/angulos", 10)
        self.create_subscription(Float64MultiArray, "pantilt/comando", self.al_comando, 10)
        self.pub_act = self.create_publisher(Float32, "actuador/angulo", 10)
        self.create_subscription(Float32, "actuador/objetivo", self.al_actuador, 10)
        self.create_timer(0.02, self.publicar)
        self.create_timer(0.1, self.publicar_actuador)
        self.t_ultimo_cmd = time.perf_counter()

    def al_comando(self, msg):
        d = list(msg.data)
        if len(d) < 2:
            return
        vel = d[2] if len(d) > 2 and d[2] > 0 else None
        self.mov.ir_a(d[0], d[1], vel=vel)
        self.t_ultimo_cmd = time.perf_counter()

    def al_actuador(self, msg):
        self.act.ir_a(msg.data)          # ServoActuador recorta a [act_min, act_max]

    def publicar_actuador(self):
        self.pub_act.publish(Float32(data=float(self.act.posicion())))

    def publicar(self):
        pan, tilt = self.mov.posicion()
        act = self.act.posicion()
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINTS)
        js.position = servo_a_joints(self.cfg, pan, tilt, act)
        self.pub_js.publish(js)
        op, ot = self.mov.objetivo()
        self.pub_ang.publish(Float64MultiArray(data=[pan, tilt, act, op, ot]))

    def cerrar(self):
        c = self.cfg
        self.mov.ir_a(c.pan_centro, c.tilt_centro, vel=c.velocidad_retorno)
        self.mov.esperar_llegada(3.0)
        self.mov.cerrar()
        self.act.cerrar()


def main():
    rclpy.init()
    nodo = NodoServos()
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
