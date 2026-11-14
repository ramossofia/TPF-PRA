#!/usr/bin/env python3
"""Parte C en el robot real: mapa del aula + tpf_nav + detector + mision.

  ros2 launch tpf_conos mision_real.launch.py map:=/ruta/mapa_aula.yaml

La pose inicial se da con "2D Pose Estimate" en RViz; la mision arranca sola
cuando tpf_nav queda LISTO.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("tpf_conos")
    nav_share = get_package_share_directory("tpf_nav")
    params = LaunchConfiguration("params_file")
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "nav.launch.py")),
        launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": "false",
                          "odom_topic": LaunchConfiguration("odom_topic"),
                          "params_file": LaunchConfiguration("nav_params"),
                          "rviz": "false"}.items())
    return LaunchDescription([
        DeclareLaunchArgument("map", description="YAML del mapa del aula (map_saver)"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("nav_params",
                              default_value=os.path.join(nav_share, "config", "nav_real.yaml")),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(share, "config", "conos_real.yaml")),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("log", default_value=""),
        nav,
        Node(package="tpf_conos", executable="detector", name="detector_conos",
             output="screen", parameters=[params]),
        Node(package="tpf_conos", executable="mision", name="mision_conos", output="screen",
             parameters=[params, {"odom_topic": LaunchConfiguration("odom_topic"),
                                  "log_path": LaunchConfiguration("log")}]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(share, "rviz", "conos.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
