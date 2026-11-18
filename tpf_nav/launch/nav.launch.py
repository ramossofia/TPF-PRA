#!/usr/bin/env python3
"""Carga mapa estatico y ejecuta localizacion/navegacion tpf_nav.

Ejemplo:
  ros2 launch tpf_nav nav.launch.py map:=/ruta/mapa.yaml odom_topic:=/calc_odom
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory("tpf_nav")
    mapa = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    odom_topic = LaunchConfiguration("odom_topic")
    scan_topic = LaunchConfiguration("scan_topic")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    rviz = LaunchConfiguration("rviz")
    params_file = LaunchConfiguration("params_file")
    keepout_file = LaunchConfiguration("keepout_file")

    map_server = Node(
        package="nav2_map_server", executable="map_server", name="map_server",
        output="screen",
        parameters=[{"yaml_filename": mapa, "use_sim_time": use_sim_time}],
    )
    lifecycle = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_map", output="screen",
        parameters=[{"use_sim_time": use_sim_time, "autostart": True,
                     "node_names": ["map_server"]}],
    )
    nav = Node(
        package="tpf_nav", executable="nav", name="tpf_nav", output="screen",
        parameters=[params_file,
                    {"use_sim_time": use_sim_time, "odom_topic": odom_topic,
                     "scan_topic": scan_topic, "cmd_vel_topic": cmd_vel_topic,
                     "keepout_file": keepout_file}],
    )
    rviz_node = Node(
        package="rviz2", executable="rviz2", name="rviz2", output="screen",
        arguments=["-d", os.path.join(pkg, "rviz", "nav.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(rviz),
    )
    return LaunchDescription([
        DeclareLaunchArgument("map", description="Ruta absoluta al YAML exportado por map_saver_cli"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("odom_topic", default_value="/calc_odom"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "params_file", default_value=os.path.join(pkg, "config", "nav.yaml"),
            description="YAML de parametros de tpf_nav (por defecto config/nav.yaml)"),
        DeclareLaunchArgument(
            "keepout_file", default_value="",
            description="YAML de zonas prohibidas (poligonos en el frame del mapa); vacio = ninguna"),
        map_server, lifecycle, nav, rviz_node,
    ])
