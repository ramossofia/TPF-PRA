#!/usr/bin/env python3
"""Pone en Gazebo Classic los conos y paredes de un escenario.

Los conos se modelan como cilindros de 0,20 m x 0,30 m del color indicado
(Classic no tiene primitiva cono). El LIDAR los ve, igual que en el aula.

Uso: ros2 run tpf_conos spawn_escenario --ros-args -p escenario:=<ruta.yaml>
"""
import math

import rclpy
import yaml
from gazebo_msgs.srv import SpawnEntity
from rclpy.node import Node

COLORES = {"rojo": "0.8 0.02 0.02 1", "naranja": "1.0 0.45 0.0 1",
           "azul": "0.05 0.15 0.8 1", "verde": "0.1 0.6 0.1 1",
           "amarillo": "0.9 0.85 0.05 1"}


def sdf_caja(nombre, sx, sy, sz, color="0.7 0.7 0.7 1"):
    return (f"<sdf version='1.6'><model name='{nombre}'><static>true</static><link name='l'>"
            f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
            f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
            f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>"
            f"</link></model></sdf>")


def sdf_cono(nombre, color):
    c = COLORES.get(color, "1 1 1 1")
    return (f"<sdf version='1.6'><model name='{nombre}'><static>true</static><link name='l'>"
            f"<collision name='c'><geometry><cylinder><radius>0.10</radius><length>0.30</length>"
            f"</cylinder></geometry></collision>"
            f"<visual name='v'><geometry><cylinder><radius>0.10</radius><length>0.30</length>"
            f"</cylinder></geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse>"
            f"</material></visual></link></model></sdf>")


def main():
    rclpy.init()
    n = Node("spawn_escenario")
    n.declare_parameter("escenario", "")
    esc = yaml.safe_load(open(n.get_parameter("escenario").value))
    cli = n.create_client(SpawnEntity, "/spawn_entity")
    if not cli.wait_for_service(timeout_sec=90.0):
        n.get_logger().error("No aparecio /spawn_entity")
        return
    pedidos = []
    par = esc.get("paredes", {}) or {}
    esp, alt = float(par.get("espesor", 0.1)), float(par.get("altura", 0.6))
    for i, (x0, y0, x1, y1) in enumerate(par.get("segmentos", [])):
        largo = math.hypot(x1 - x0, y1 - y0)
        req = SpawnEntity.Request(name=f"pared_{i}", xml=sdf_caja(f"pared_{i}", largo, esp, alt))
        req.initial_pose.position.x, req.initial_pose.position.y = (x0 + x1) / 2, (y0 + y1) / 2
        req.initial_pose.position.z = alt / 2
        yaw = math.atan2(y1 - y0, x1 - x0)
        req.initial_pose.orientation.z, req.initial_pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        pedidos.append(req)
    for i, c in enumerate(esc.get("conos", [])):
        nombre = f"cono_{i}_{c['color']}"
        req = SpawnEntity.Request(name=nombre, xml=sdf_cono(nombre, c["color"]))
        req.initial_pose.position.x, req.initial_pose.position.y = float(c["x"]), float(c["y"])
        req.initial_pose.position.z = 0.15
        pedidos.append(req)
    for req in pedidos:
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=15.0)
        ok = fut.done() and fut.result() is not None and fut.result().success
        n.get_logger().info(f"spawn {req.name}: {'ok' if ok else 'FALLO'}")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
