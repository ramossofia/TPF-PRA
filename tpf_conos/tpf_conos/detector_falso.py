#!/usr/bin/env python3
"""Detector de conos simulado (en macOS Gazebo no renderiza la camara).

Usa la pose verdadera del robot (gt_topic) y las posiciones de los conos del
escenario para publicar lo mismo que publicaria detector_node:
/conos/observaciones (PoseArray en base_link, un mensaje por cuadro).

Modela los errores del detector real para que la mision se pruebe contra
algo parecido a la realidad:
  - campo de vision y rango maximo de la camara, oclusion por paredes del mapa
  - probabilidad de deteccion < 1 (p_det), peor de lejos
  - ruido en rumbo y distancia (la distancia empeora con la distancia)
  - confusion de color: un cono naranja sale como rojo con prob p_naranja
  - falsos positivos aleatorios (tasa_fp por cuadro)
  - imagen movida: sin detecciones si el robot gira rapido
"""
import math
import random

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DetectorFalso(Node):
    def __init__(self):
        super().__init__("detector_falso")
        d = {"escenario": "", "gt_topic": "/odom", "map_topic": "/map",
             "obs_topic": "/conos/observaciones", "frecuencia": 2.0,
             "cam_x": 0.105, "cam_y": 0.0, "cam_yaw": 0.0, "fov_h": 1.2,
             "rango_max": 4.0, "p_det": 0.9, "p_naranja": 0.03, "tasa_fp": 0.03,
             "sigma_rumbo": 0.02, "sigma_dist_rel": 0.06, "max_w": 0.6,
             "semilla": 1}
        for k, v in d.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in d}
        self.rng = random.Random(int(self.p["semilla"]))
        with open(self.p["escenario"]) as f:
            esc = yaml.safe_load(f)
        self.conos = [(float(c["x"]), float(c["y"]), c["color"]) for c in esc.get("conos", [])]
        self.get_logger().info(f"{len(self.conos)} conos en el escenario: {self.conos}")
        self.gt = None
        self.gt_stamp = None
        self.w = 0.0
        self.mapa = None
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, self.p["map_topic"], self.mapa_cb, q)
        self.create_subscription(Odometry, self.p["gt_topic"], self.gt_cb, 20)
        self.pub = self.create_publisher(PoseArray, self.p["obs_topic"], 10)
        self.create_timer(1.0 / float(self.p["frecuencia"]), self.cuadro)

    def mapa_cb(self, m):
        self.mapa = (np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width) >= 50,
                     m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

    def gt_cb(self, m):
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_de(p.orientation))
        self.gt_stamp = m.header.stamp
        self.w = abs(m.twist.twist.angular.z)

    def visible(self, x0, y0, x1, y1):
        if self.mapa is None:
            return True
        occ, res, ox, oy = self.mapa
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / (0.5 * res)))
        t = np.linspace(0.0, 1.0, n)[:-3]      # sin las ultimas celdas (el cono)
        c = np.floor((x0 + t * (x1 - x0) - ox) / res).astype(int)
        f = np.floor((y0 + t * (y1 - y0) - oy) / res).astype(int)
        ok = (f >= 0) & (f < occ.shape[0]) & (c >= 0) & (c < occ.shape[1])
        return bool(ok.all()) and not occ[f, c].any()

    def cuadro(self):
        if self.gt is None:
            return
        msg = PoseArray()
        msg.header.frame_id = "base_link"
        msg.header.stamp = self.gt_stamp
        if self.w <= float(self.p["max_w"]):
            x, y, th = self.gt
            cx = x + math.cos(th) * self.p["cam_x"] - math.sin(th) * self.p["cam_y"]
            cy = y + math.sin(th) * self.p["cam_x"] + math.cos(th) * self.p["cam_y"]
            cyaw = th + self.p["cam_yaw"]
            fov, rmax = float(self.p["fov_h"]), float(self.p["rango_max"])
            for kx, ky, color in self.conos:
                d = math.hypot(kx - cx, ky - cy)
                rumbo = math.atan2(math.sin(math.atan2(ky - cy, kx - cx) - cyaw),
                                   math.cos(math.atan2(ky - cy, kx - cx) - cyaw))
                if not (0.3 <= d <= rmax and abs(rumbo) <= fov / 2):
                    continue
                if not self.visible(cx, cy, kx, ky):
                    continue
                p_det = float(self.p["p_det"]) * (1.0 - 0.5 * (d / rmax) ** 2)
                if color == "rojo":
                    if self.rng.random() > p_det:
                        continue
                elif color == "naranja":
                    if self.rng.random() > float(self.p["p_naranja"]):
                        continue
                else:
                    continue
                msg.poses.append(self.obs(rumbo, d))
            if self.rng.random() < float(self.p["tasa_fp"]):
                msg.poses.append(self.obs(self.rng.uniform(-fov / 2, fov / 2),
                                          self.rng.uniform(0.5, rmax), ruido=False))
        self.pub.publish(msg)

    def obs(self, rumbo, d, ruido=True):
        sd = float(self.p["sigma_dist_rel"]) * d
        if ruido:
            rumbo += self.rng.gauss(0.0, float(self.p["sigma_rumbo"]))
            d += self.rng.gauss(0.0, sd)
        # Punto en el marco camara -> base_link
        px = self.p["cam_x"] + math.cos(self.p["cam_yaw"] + rumbo) * d
        py = self.p["cam_y"] + math.sin(self.p["cam_yaw"] + rumbo) * d
        p = Pose()
        p.position.x, p.position.y, p.position.z = px, py, 0.05 + sd
        p.orientation.w = 1.0
        return p


def main(args=None):
    rclpy.init(args=args)
    n = DetectorFalso()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
