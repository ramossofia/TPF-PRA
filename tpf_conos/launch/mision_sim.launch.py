#!/usr/bin/env python3
"""Parte C en simulacion: cafe + escenario (conos y paredes) + tpf_nav +
detector simulado + mision.

  ros2 launch tpf_conos mision_sim.launch.py escenario:=huecos gui:=false
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _armar(context):
    cfg = context.launch_configurations
    share = get_package_share_directory("tpf_conos")
    esc_path = cfg["escenario"]
    if not esc_path.endswith(".yaml"):
        esc_path = os.path.join(share, "escenarios", esc_path + ".yaml")
    esc = yaml.safe_load(open(esc_path))
    mapa = cfg.get("map") or ""
    if not mapa:
        propio = os.path.join(share, "maps", f"{esc['mapa_base']}_{esc['nombre']}.yaml")
        mapa = propio if os.path.isfile(propio) else os.path.join(
            get_package_share_directory("tpf_slam"), "maps", esc["mapa_base"] + ".yaml")
    params = cfg.get("params_file") or os.path.join(share, "config", "conos_sim.yaml")
    pose = [float(v) for v in esc.get("pose_inicial", [0.0, 0.0, 0.0])]

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("tpf_nav"), "launch", "nav_sim.launch.py")),
        launch_arguments={"map": mapa, "gui": cfg["gui"], "rviz": "false"}.items())
    acciones = [nav,
                Node(package="tpf_conos", executable="spawn_escenario", output="screen",
                     parameters=[{"escenario": esc_path, "use_sim_time": True}]),
                Node(package="tpf_conos", executable="detector_falso", name="detector_falso",
                     output="screen",
                     parameters=[params, {"escenario": esc_path, "use_sim_time": True}]),
                # La mision arranca un poco despues para que los conos ya esten en Gazebo.
                TimerAction(period=float(cfg["retardo_mision"]), actions=[
                    Node(package="tpf_conos", executable="mision", name="mision_conos",
                         output="screen",
                         parameters=[params, {"use_sim_time": True, "pose_inicial": pose,
                                              "log_path": cfg["log"]}])])]
    if cfg["rviz"] == "true":
        acciones.append(Node(package="rviz2", executable="rviz2", output="screen",
                             arguments=["-d", os.path.join(share, "rviz", "conos.rviz")],
                             parameters=[{"use_sim_time": True}]))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("escenario", default_value="huecos",
                              description="nombre en escenarios/ o ruta a un .yaml"),
        DeclareLaunchArgument("map", default_value="",
                              description="vacio = mapa del escenario"),
        DeclareLaunchArgument("params_file", default_value=""),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("log", default_value="",
                              description="ruta .jsonl para registrar eventos de la mision"),
        DeclareLaunchArgument("retardo_mision", default_value="15.0"),
        OpaqueFunction(function=_armar),
    ])
