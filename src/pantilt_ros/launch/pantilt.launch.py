"""
Lanza todo el sistema + el gemelo virtual en RViz.

  ros2 launch pantilt_ros pantilt.launch.py
  ros2 launch pantilt_ros pantilt.launch.py rviz:=false            # sin gemelo (más fps)
  ros2 launch pantilt_ros pantilt.launch.py microros:=true          # + agente para la ESP32
  ros2 launch pantilt_ros pantilt.launch.py kalman:=true           # bonificación Kalman
  ros2 launch pantilt_ros pantilt.launch.py detector:=haar         # bonificación Haar
  ros2 launch pantilt_ros pantilt.launch.py servos:=sim act_backend:=sim fuente:=video.mp4

Nodos:  camara -> detector -> control -> servos -> /joint_states
                                                     -> robot_state_publisher -> RViz
Los argumentos vacíos no cambian nada: se usa lo de config/pantilt.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PAQUETE = "pantilt_ros"

# argumento -> (parámetro, descripción)
ARGUMENTOS = {
    "servos": "auto | sysfs | gpiozero | sim",
    "act_backend": "gpiozero | sysfs | sim  (tercer servo)",
    "fuente": "auto | /dev/videoN | ruta a un video",
    "detector": "yolo | haar",
    "kalman": "true | false",
    "modelo": "carpeta del modelo NCNN",
    "act_modo": "mantener | pulso",
}


def _convertir(v):
    if v.lower() in ("true", "false"):
        return v.lower() == "true"
    for tipo in (int, float):
        try:
            return tipo(v)
        except ValueError:
            pass
    return v


def _nodos(context):
    share = get_package_share_directory(PAQUETE)
    config = LaunchConfiguration("config").perform(context) or os.path.join(share, "config", "pantilt.yaml")
    with open(os.path.join(share, "urdf", "pantilt.urdf"), encoding="utf-8") as f:
        urdf = f.read()

    cambios = {}
    for arg in ARGUMENTOS:
        v = LaunchConfiguration(arg).perform(context)
        if v != "":
            cambios[arg] = _convertir(v)
    params = [config, cambios] if cambios else [config]

    nodos = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
        Node(package=PAQUETE, executable="servos", parameters=params, output="screen"),
        Node(package=PAQUETE, executable="camara", parameters=params, output="screen"),
        Node(package=PAQUETE, executable="detector", parameters=params, output="screen"),
        Node(package=PAQUETE, executable="control", parameters=params, output="screen",
             emulate_tty=True),
    ]
    if LaunchConfiguration("microros").perform(context).lower() == "true":
        # puente con el control remoto ESP32 (micro-ROS por WiFi, UDP)
        puerto = LaunchConfiguration("microros_puerto").perform(context)
        nodos.append(Node(package="micro_ros_agent", executable="micro_ros_agent", output="screen",
                          arguments=["udp4", "--port", puerto]))
    if LaunchConfiguration("rviz").perform(context).lower() == "true":
        nodos.append(Node(package="rviz2", executable="rviz2", output="log",
                          arguments=["-d", os.path.join(share, "rviz", "gemelo.rviz")]))
    return nodos


def generate_launch_description():
    args = [DeclareLaunchArgument("config", default_value="",
                                  description="YAML de parámetros (vacío = config/pantilt.yaml)"),
            DeclareLaunchArgument("microros", default_value="false",
                                  description="lanzar el agente micro-ROS (control remoto ESP32)"),
            DeclareLaunchArgument("microros_puerto", default_value="8888",
                                  description="puerto UDP del agente micro-ROS"),
            DeclareLaunchArgument("rviz", default_value="true",
                                  description="abrir el gemelo virtual en RViz")]
    args += [DeclareLaunchArgument(a, default_value="", description=d) for a, d in ARGUMENTOS.items()]
    return LaunchDescription(args + [OpaqueFunction(function=_nodos)])
