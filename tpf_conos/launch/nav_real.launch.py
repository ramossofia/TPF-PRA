#!/usr/bin/env python3
"""Solo navegacion en el robot real (sin detector ni mision), para probar
localizacion y planificacion antes de la mision:

  ros2 launch tpf_conos nav_real.launch.py

Mapa y zonas prohibidas del aula por defecto, odometria /odom, nav_real.yaml y
RViz. Pose inicial con "2D Pose Estimate" y objetivos con "2D Goal Pose".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("tpf_conos")
    nav_share = get_package_share_directory("tpf_nav")
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "nav.launch.py")),
        launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": "false",
                          "odom_topic": LaunchConfiguration("odom_topic"),
                          "params_file": LaunchConfiguration("nav_params"),
                          "keepout_file": LaunchConfiguration("zonas"),
                          "rviz": LaunchConfiguration("rviz")}.items())
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "mapa_aula_v2_limpio.yaml")),
        DeclareLaunchArgument("zonas", default_value=os.path.join(share, "maps", "mapa_aula_v2_zonas.yaml")),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("nav_params",
                              default_value=os.path.join(nav_share, "config", "nav_real.yaml")),
        DeclareLaunchArgument("rviz", default_value="true"),
        nav,
    ])
