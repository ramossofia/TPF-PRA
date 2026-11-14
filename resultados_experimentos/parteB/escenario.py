#!/usr/bin/env python3
"""Corre un escenario de navegacion contra tpf_nav ya lanzado y resume.

Uso: python escenario.py <nombre> '<json>'
json: {"init": [x,y,yaw] | null (= pose real), "init_err": [dx,dy,dyaw],
       "goals": [[t_envio, x, y, yaw_deg], ...], "timeout": s,
       "spawn": [t, x, y, lado] (opcional, caja en Gazebo)}
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

MESAS = [(0.5, -1.6), (2.4, -5.5), (-1.5, -5.5), (2.4, -9.0), (-1.5, -9.0)]
FINALES = ("OBJETIVO_ALCANZADO", "OBJETIVO_INALCANZABLE", "LOCALIZACION_PERDIDA")


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def inclinacion(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return math.degrees(max(abs(roll), abs(pitch)))


class Escenario(Node):
    def __init__(self, cfg):
        super().__init__("escenario")
        self.cfg = cfg
        self.gt = None
        self.est = None
        self.estados = []
        self.max_incl = 0.0
        self.min_mesa = 9.0
        self.recorrido = 0.0
        self.err_max = 0.0
        self.errs = []
        self.ult = None
        self.create_subscription(Odometry, "/odom", self.gt_cb, 20)
        self.create_subscription(PoseStamped, "/amcl_pose", self.est_cb, 20)
        self.create_subscription(String, "/nav_state", self.st_cb, 20)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_goal = self.create_publisher(PoseStamped, "/goal_pose", 10)

    def gt_cb(self, m):
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_de(p.orientation))
        self.max_incl = max(self.max_incl, inclinacion(p.orientation))
        for mx, my in MESAS:
            self.min_mesa = min(self.min_mesa, math.hypot(p.position.x - mx, p.position.y - my))
        if self.ult:
            self.recorrido += math.hypot(p.position.x - self.ult[0], p.position.y - self.ult[1])
        self.ult = (p.position.x, p.position.y)

    def est_cb(self, m):
        self.est = (m.pose.position.x, m.pose.position.y, yaw_de(m.pose.orientation))
        if self.gt:
            e = math.hypot(self.est[0] - self.gt[0], self.est[1] - self.gt[1])
            self.errs.append(e)
            self.err_max = max(self.err_max, e)

    def st_cb(self, m):
        if not self.estados or self.estados[-1][1] != m.data:
            self.estados.append((time.time(), m.data))

    def pose_msg(self, cls, x, y, yaw):
        msg = cls()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        pose = msg.pose.pose if cls is PoseWithCovarianceStamped else msg.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if cls is PoseWithCovarianceStamped:
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.0625
            cov[35] = 0.068
            msg.pose.covariance = cov
        return msg


def esperar(nodo, cond, tmax):
    t0 = time.time()
    while time.time() - t0 < tmax:
        rclpy.spin_once(nodo, timeout_sec=0.1)
        if cond():
            return True
    return False


def spawn_caja(nodo, x, y, lado):
    from gazebo_msgs.srv import SpawnEntity
    cli = nodo.create_client(SpawnEntity, "/spawn_entity")
    if not cli.wait_for_service(timeout_sec=5.0):
        return "sin servicio /spawn_entity"
    sdf = (f"<sdf version='1.6'><model name='caja'><static>true</static><link name='l'>"
           f"<collision name='c'><geometry><box><size>{lado} {lado} 0.5</size></box></geometry></collision>"
           f"<visual name='v'><geometry><box><size>{lado} {lado} 0.5</size></box></geometry></visual>"
           f"</link></model></sdf>")
    req = SpawnEntity.Request(name="caja", xml=sdf)
    req.initial_pose.position.x, req.initial_pose.position.y = float(x), float(y)
    req.initial_pose.position.z = 0.25
    fut = cli.call_async(req)
    esperar(nodo, fut.done, 10.0)
    return "ok" if fut.done() and fut.result().success else "fallo"


def main():
    nombre, cfg = sys.argv[1], json.loads(sys.argv[2])
    rclpy.init()
    n = Escenario(cfg)
    if not esperar(n, lambda: n.gt is not None and n.estados and
                   n.estados[-1][1] == "ESPERANDO_POSE", 90):
        print(f"[{nombre}] el nodo no llego a ESPERANDO_POSE: {n.estados[-1:] }")
        return
    x, y, th = cfg.get("init") or n.gt
    dx, dy, dth = cfg.get("init_err", [0, 0, 0])
    n.pub_init.publish(n.pose_msg(PoseWithCovarianceStamped, x + dx, y + dy, th + math.radians(dth)))
    esperar(n, lambda: False, 2.0)
    t0 = time.time()
    pendientes = sorted(cfg["goals"])
    spawn = cfg.get("spawn")
    res_spawn = None
    timeout = cfg.get("timeout", 120)
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        t = time.time() - t0
        if spawn and res_spawn is None and t >= spawn[0]:
            res_spawn = spawn_caja(n, spawn[1], spawn[2], spawn[3])
        if pendientes and t >= pendientes[0][0]:
            _, gx, gy, gyaw = pendientes.pop(0)
            n.pub_goal.publish(n.pose_msg(PoseStamped, gx, gy, math.radians(gyaw)))
            n.estados.append((time.time(), f"-> goal ({gx},{gy},{gyaw}°)"))
        if not pendientes and n.estados and n.estados[-1][1] in FINALES and t > 3:
            esperar(n, lambda: False, 1.5)
            break
    gx, gy, gyaw = cfg["goals"][-1][1:]
    print(f"[{nombre}]" + (f" spawn caja: {res_spawn}" if spawn else ""))
    for ts, s in n.estados:
        print(f"   {ts - t0:6.1f}s  {s}")
    if n.gt:
        dpos = math.hypot(n.gt[0] - gx, n.gt[1] - gy)
        dyaw = abs((math.degrees(n.gt[2]) - gyaw + 180) % 360 - 180)
        print(f"   final real=({n.gt[0]:.2f},{n.gt[1]:.2f},{math.degrees(n.gt[2]):.0f}°) "
              f"a {dpos:.2f} m / {dyaw:.0f}° del ultimo objetivo")
    em = sum(n.errs) / len(n.errs) if n.errs else float("nan")
    print(f"   recorrido {n.recorrido:.1f} m en {time.time() - t0:.0f} s | error loc medio {em:.3f} "
          f"max {n.err_max:.3f} m | inclinacion max {n.max_incl:.1f}° | "
          f"min dist a centro de mesa {n.min_mesa:.2f} m")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
