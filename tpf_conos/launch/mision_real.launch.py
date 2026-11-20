#!/usr/bin/env python3
"""Parte C en el robot real: mapa del aula + tpf_nav + detector + mision.

  ros2 launch tpf_conos mision_real.launch.py log:=$HOME/mision1.jsonl

Por defecto usa maps/mapa_aula_v2_limpio.yaml y sus zonas prohibidas
(maps/mapa_aula_v2_zonas.yaml). Con otro mapa: map:=/ruta.yaml zonas:=/ruta_zonas.yaml
(o zonas:="" si no hay).

La pose inicial se da con "2D Pose Estimate" en RViz; la mision arranca sola
cuando tpf_nav queda LISTO.

Con el detector corriendo en el robot (docs/detector_en_robot.sh), lanzar con
detector:=false: si el detector corre en esta compu se trae la imagen sin
comprimir por Wi-Fi y eso corta el /scan (el robot queda frenado).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("tpf_conos")
    nav_share = get_package_share_directory("tpf_nav")
    params = LaunchConfiguration("params_file")
    zonas = LaunchConfiguration("zonas")
    # GroupAction con alcance propio: los argumentos que se le pasan a
    # nav.launch.py (params_file, rviz, ...) son configuraciones de launch
    # globales. Sin el grupo, params_file:=nav_real.yaml y rviz:=false pisaban
    # los de este launch: el detector y la mision arrancaban con nav_real.yaml
    # (ignorando conos_real.yaml) y RViz no se abria, sin ningun error.
    nav = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "nav.launch.py")),
        launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": "false",
                          "odom_topic": LaunchConfiguration("odom_topic"),
                          "params_file": LaunchConfiguration("nav_params"),
                          "keepout_file": zonas,
                          "rviz": "false"}.items())])
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "mapa_aula_v2_limpio.yaml"),
                              description="YAML del mapa del aula (map_saver)"),
        DeclareLaunchArgument("zonas", default_value=os.path.join(share, "maps", "mapa_aula_v2_zonas.yaml"),
                              description="Zonas prohibidas del mapa; vacio = ninguna"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("nav_params",
                              default_value=os.path.join(nav_share, "config", "nav_real.yaml")),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(share, "config", "conos_real.yaml")),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("log", default_value=""),
        DeclareLaunchArgument("image_topic", default_value="/cam_1/color/image_raw",
                              description="Plan B: /cam_1/color/image_lento (docs/relay_camara.py en el robot)"),
        DeclareLaunchArgument("detector", default_value="true",
                              description="false = el detector corre en el robot (por ssh)"),
        nav,
        Node(package="tpf_conos", executable="detector", name="detector_conos",
             output="screen",
             parameters=[params, {"image_topic": LaunchConfiguration("image_topic")}],
             condition=IfCondition(LaunchConfiguration("detector"))),
        Node(package="tpf_conos", executable="mision", name="mision_conos", output="screen",
             parameters=[params, {"odom_topic": LaunchConfiguration("odom_topic"),
                                  "log_path": LaunchConfiguration("log"),
                                  "zonas_file": zonas}]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(share, "rviz", "conos.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
