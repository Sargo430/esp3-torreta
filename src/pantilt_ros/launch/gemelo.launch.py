"""
Solo el gemelo virtual (robot_state_publisher + RViz).

  ros2 launch pantilt_ros gemelo.launch.py rsp:=false
      Muestra el gemelo de un sistema que YA está corriendo (por ejemplo
      pantilt.launch.py rviz:=false en la Pi, y RViz en otro computador
      de la misma red con el mismo ROS_DOMAIN_ID).

  ros2 launch pantilt_ros gemelo.launch.py sliders:=true
      Sin hardware: mueve las 3 articulaciones con deslizadores
      (necesita ros-lyrical-joint-state-publisher-gui).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context):
    share = get_package_share_directory("pantilt_ros")
    with open(os.path.join(share, "urdf", "pantilt.urdf"), encoding="utf-8") as f:
        urdf = f.read()
    nodos = []
    if LaunchConfiguration("rsp").perform(context).lower() == "true":
        nodos.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                          parameters=[{"robot_description": urdf}]))
    if LaunchConfiguration("sliders").perform(context).lower() == "true":
        nodos.append(Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"))
    nodos.append(Node(package="rviz2", executable="rviz2", output="log",
                      arguments=["-d", os.path.join(share, "rviz", "gemelo.rviz")]))
    return nodos


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sliders", default_value="false",
                              description="mover las articulaciones con deslizadores"),
        DeclareLaunchArgument("rsp", default_value="true",
                              description="false si robot_state_publisher ya corre en la Pi"),
        OpaqueFunction(function=_nodos),
    ])
