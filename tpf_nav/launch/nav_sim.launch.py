#!/usr/bin/env python3
"""Gazebo sin SLAM + mapa previo + navegacion tpf_nav."""
import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CLASSIC_LAUNCH = os.path.join(
    "yahboom_robostack_M_silycon", "launch", "simulation.launch.py")


def _find_classic_launch(pkg_custom):
    candidatos = []
    if os.environ.get("PIXI_PROJECT_ROOT"):
        candidatos.append(os.path.join(os.environ["PIXI_PROJECT_ROOT"], CLASSIC_LAUNCH))
    candidatos.append(os.path.join(
        os.path.abspath(os.path.join(pkg_custom, "..", "..", "..", "..")),
        CLASSIC_LAUNCH))
    for ruta in candidatos:
        if os.path.isfile(ruta):
            return ruta
    raise RuntimeError("No se encuentra el bring-up de Gazebo Classic. "
                       "Ejecute en el entorno pixi classic.")


def _armar(context):
    cfg = context.launch_configurations
    backend = cfg.get("backend", "auto")
    if backend == "auto":
        backend = "classic" if platform.system() == "Darwin" else "fortress"
    custom = get_package_share_directory("custom_map")
    modelos = os.path.join(custom, "models")
    acciones = []
    if backend == "classic":
        mundo = cfg.get("world") or os.path.join(custom, "worlds", "cafe_classic.world")
        acciones += [
            AppendEnvironmentVariable("GAZEBO_MODEL_PATH", modelos),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_find_classic_launch(custom)),
                launch_arguments={"world": mundo, "use_sim_time": "true",
                                  "gui": cfg.get("gui", "true"), "rviz": "false"}.items()),
            Node(package="yahboom_rosmaster_gazebo",
                 executable="calculated_odometry.py", name="cmd_vel_odometry",
                 output="screen",
                 parameters=[{"use_sim_time": True, "publish_rate": 50.0,
                              "odom_frame_id": "odom", "base_frame_id": "calc_base",
                              "timeout": 0.5}]),
        ]
        odom_topic = "/calc_odom"
    elif backend == "fortress":
        pkg_gz = get_package_share_directory("yahboom_rosmaster_gazebo")
        mundo = cfg.get("world") or os.path.join(custom, "worlds", "cafe.world")
        acciones += [
            AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", modelos),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", modelos),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    pkg_gz, "launch", "rosmaster_gazebo_fortress.launch.py")),
                launch_arguments={"world": mundo, "use_sim_time": "true",
                                  "rviz": "false"}.items()),
        ]
        # El bring-up de Fortress ya publica /calc_odom (odometria con deriva),
        # igual que el backend Classic. No usar /ground_truth/odom como entrada
        # del filtro: esa pose es verdad-terreno y ocultaria el error odometrico.
        odom_topic = "/calc_odom"
    else:
        raise RuntimeError("backend debe ser auto, classic o fortress")

    nav_launch = os.path.join(
        get_package_share_directory("tpf_nav"), "launch", "nav.launch.py")
    acciones.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            "map": cfg["map"], "use_sim_time": "true",
            "odom_topic": cfg.get("odom_topic") or odom_topic,
            "scan_topic": cfg.get("scan_topic", "/scan"),
            "cmd_vel_topic": cfg.get("cmd_vel_topic", "/cmd_vel"),
            "rviz": cfg.get("rviz", "true"),
            **({"params_file": cfg["params_file"]} if cfg.get("params_file") else {}),
        }.items()))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="auto",
                              description="auto, classic o fortress"),
        DeclareLaunchArgument("world", default_value="",
                              description="vacio = mundo cafe"),
        DeclareLaunchArgument("map", description="Ruta absoluta al mapa YAML de Parte A"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("odom_topic", default_value="",
                              description="vacio = topico por backend"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("params_file", default_value="",
                              description="vacio = config/nav.yaml de tpf_nav"),
        OpaqueFunction(function=_armar),
    ])
