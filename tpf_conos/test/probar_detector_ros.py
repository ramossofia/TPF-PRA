#!/usr/bin/env python3
"""Prueba de humo del nodo detector: publica imagenes sinteticas (cono rojo +
cono naranja), camera_info y un scan, y verifica /conos/observaciones y
/conos/debug.

Uso (con el detector ya lanzado: ros2 launch tpf_conos detector.launch.py
[image_topic:=/cam_1/color/image_raw/compressed]):
  python3 test/probar_detector_ros.py [raw|compressed] [con_scan|sin_scan]
No correrlo con el robot real conectado: publica en /scan y en los topicos de la camara.
"""
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(AQUI, ".."))
from test_vision import INTR, dibujar_cono, fondo  # noqa: E402

MODO = sys.argv[1] if len(sys.argv) > 1 else "raw"
SCAN = (sys.argv[2] if len(sys.argv) > 2 else "con_scan") == "con_scan"
ROJO_CAM = (2.0, 0.3)          # en el marco camara
CAM_X, LASER = 0.105, (0.043, 0.0, math.pi)
ROJO_BASE = (CAM_X + ROJO_CAM[0], ROJO_CAM[1])


class Prueba(Node):
    def __init__(self):
        super().__init__("probar_detector")
        img = dibujar_cono(fondo(), *ROJO_CAM, (0, 0, 210))
        img = dibujar_cono(img, 1.5, -0.5, (0, 120, 255))     # naranja
        self.bgr = img
        self.pub_img = (self.create_publisher(CompressedImage, "/cam_1/color/image_raw/compressed", 10)
                        if MODO == "compressed" else
                        self.create_publisher(Image, "/cam_1/color/image_raw", 10))
        self.pub_info = self.create_publisher(CameraInfo, "/cam_1/color/camera_info", 10)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 10)
        self.obs, self.debug = [], 0
        self.create_subscription(PoseArray, "/conos/observaciones", lambda m: self.obs.append(m), 10)
        self.create_subscription(Image, "/conos/debug", self.dbg_cb, qos_profile_sensor_data)
        self.create_timer(0.2, self.publicar)

    def dbg_cb(self, m):
        self.debug += 1
        if self.debug == 1:
            a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
            cv2.imwrite(f"/tmp/debug_detector_{MODO}.png", a)

    def publicar(self):
        st = self.get_clock().now().to_msg()
        if MODO == "compressed":
            m = CompressedImage()
            m.format = "jpeg"
            m.data = cv2.imencode(".jpg", self.bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
        else:
            m = Image()
            m.height, m.width = self.bgr.shape[:2]
            m.encoding, m.step = "rgb8", self.bgr.shape[1] * 3
            m.data = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2RGB).tobytes()
        m.header.stamp, m.header.frame_id = st, "cam_1_color_optical_frame"
        self.pub_img.publish(m)
        info = CameraInfo()
        info.header = m.header
        info.width, info.height = INTR.ancho, INTR.alto
        info.k = [INTR.fx, 0.0, INTR.cx, 0.0, INTR.fy, INTR.cy, 0.0, 0.0, 1.0]
        self.pub_info.publish(info)
        if SCAN:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = st, "laser_frame"
            s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / 720
            s.range_min, s.range_max = 0.1, 12.0
            r = np.full(720, 6.0, np.float32)
            dx, dy = ROJO_BASE[0] - LASER[0], ROJO_BASE[1] - LASER[1]
            ang = math.atan2(dy, dx) - LASER[2]
            i = int(round((((ang + math.pi) % (2 * math.pi)) - math.pi + math.pi) / s.angle_increment)) % 720
            r[i] = math.hypot(dx, dy) - 0.06       # cara del cono
            s.ranges = r.tolist()
            self.pub_scan.publish(s)


def main():
    rclpy.init()
    n = Prueba()
    t0 = time.time()
    while time.time() - t0 < 8.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    con = [m for m in n.obs if m.poses]
    print(f"modo={MODO} scan={SCAN}: {len(n.obs)} mensajes, {len(con)} con conos, "
          f"{n.debug} imagenes de debug")
    if con:
        ps = con[-1].poses
        print(f"  frame={con[-1].header.frame_id}  conos por cuadro={len(ps)}")
        for p in ps:
            err = math.hypot(p.position.x - ROJO_BASE[0], p.position.y - ROJO_BASE[1])
            print(f"  cono en base_link ({p.position.x:.3f}, {p.position.y:.3f}) sigma={p.position.z:.3f}"
                  f"  -> error {err:.3f} m respecto del real {ROJO_BASE}")
    ok = bool(con) and all(len(m.poses) == 1 for m in con) and n.debug > 0
    print("RESULTADO:", "OK" if ok else "FALLA")


if __name__ == "__main__":
    main()
