#!/usr/bin/env python3
"""Detector de conos rojos con la camara del robot.

Suscribe:
  image_topic        sensor_msgs/Image (rgb8/bgr8) o CompressedImage si el
                     nombre termina en /compressed
  camera_info_topic  intrinsecos (si no llega, se usan fov_h y el tamano)
  depth_topic        opcional; profundidad alineada al color (16UC1 mm o
                     32FC1 m). Si el ultimo cuadro es mas viejo que
                     max_edad_profundidad se ignora (la de profundidad del
                     robot a veces llega muy lenta) y se usa suelo/tamano.
  scan_topic         opcional; corrige la distancia con el retorno del LIDAR
                     en la direccion del cono.
Publica:
  /conos/observaciones  PoseArray en base_link con el stamp de la imagen; un
                        mensaje por cuadro procesado aunque este vacio.
                        position.z = incertidumbre radial (m)
  /conos/debug          imagen con los blobs aceptados (verde) y rechazados
                        (solo si publicar_debug y alguien la escucha)

Camara bajo demanda (camara_bajo_demanda: true, el modo del robot real):
la imagen del robot va sin comprimir por Wi-Fi (~7 MB/s a 30 fps) y mientras
alguien la escucha tapa el /scan y la /odom. En este modo el detector solo
esta suscripto a la imagen cuando la mision publica True en camara_topic
(std_msgs/Bool), es decir en las pausas de mirar con el robot quieto. Sin
suscriptor el robot no manda la imagen y el Wi-Fi queda libre.
"""
import math
from dataclasses import fields

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import Bool

from tpf_conos.vision import (Intrinsecos, ParamsVision, camara_a_base,
                              detectar_conos, refinar_con_lidar)

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def t_de(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def imagen_a_bgr(msg):
    if isinstance(msg, CompressedImage):
        return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    datos = np.frombuffer(bytes(msg.data), np.uint8)
    img = datos.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding.lower() == "rgb8":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img.copy()


def profundidad_a_metros(msg):
    enc = msg.encoding.upper()
    if enc in ("16UC1", "MONO16"):
        a = np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.step // 2)
        return a[:, :msg.width].astype(np.float32) / 1000.0
    if enc == "32FC1":
        a = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.step // 4)
        return a[:, :msg.width]
    raise ValueError(f"encoding de profundidad no soportado: {msg.encoding}")


class DetectorConos(Node):
    def __init__(self):
        super().__init__("detector_conos")
        d = {"image_topic": "/cam_1/color/image_raw",
             "camera_info_topic": "/cam_1/color/camera_info",
             "depth_topic": "", "scan_topic": "/scan", "usar_lidar": True,
             "obs_topic": "/conos/observaciones", "debug_topic": "/conos/debug",
             "max_hz": 5.0, "max_edad_profundidad": 0.5, "fov_h": 1.5184,
             "cam_x": 0.105, "cam_y": 0.0, "cam_yaw": 0.0,
             "laser_x": 0.043, "laser_y": 0.0, "laser_yaw": math.pi,
             "radio_cono_lidar": 0.06, "rango_max": 5.0, "publicar_debug": True,
             "camara_bajo_demanda": False, "camara_topic": "/conos/camara"}
        for f in fields(ParamsVision):
            d["v_" + f.name] = f.default
        for k, v in d.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in d}
        self.pv = ParamsVision(**{f.name: type(f.default)(self.p["v_" + f.name])
                                  for f in fields(ParamsVision)})
        self.intr = None
        self.prof = None
        self.prof_t = -1e9
        self.scan = None
        self.t_ult = -1e9
        self.n_cuadros = 0
        self.n_con_prof = 0
        self.sub_img = None
        self.n_aperturas = 0

        if self.p["camara_bajo_demanda"]:
            q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Bool, self.p["camara_topic"], self.camara_cb, q)
            self.get_logger().info(
                f"Camara bajo demanda: la imagen se escucha solo cuando {self.p['camara_topic']} = True")
        else:
            self.abrir_camara()
        self.create_subscription(CameraInfo, self.p["camera_info_topic"], self.info_cb,
                                 qos_profile_sensor_data)
        if self.p["depth_topic"]:
            self.create_subscription(Image, self.p["depth_topic"], self.prof_cb,
                                     qos_profile_sensor_data)
        if self.p["usar_lidar"] and self.p["scan_topic"]:
            self.create_subscription(LaserScan, self.p["scan_topic"], self.scan_cb,
                                     qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseArray, self.p["obs_topic"], 10)
        self.pub_dbg = self.create_publisher(Image, self.p["debug_topic"], 2)
        self.create_timer(10.0, self.reporte)

    def abrir_camara(self):
        if self.sub_img is not None:
            return
        tipo = CompressedImage if self.p["image_topic"].endswith("/compressed") else Image
        self.sub_img = self.create_subscription(tipo, self.p["image_topic"], self.imagen_cb,
                                                qos_profile_sensor_data)
        self.n_aperturas += 1

    def cerrar_camara(self):
        if self.sub_img is None:
            return
        self.destroy_subscription(self.sub_img)
        self.sub_img = None

    def camara_cb(self, m):
        antes = self.sub_img is not None
        if m.data:
            self.abrir_camara()
        else:
            self.cerrar_camara()
        if antes != (self.sub_img is not None):
            self.get_logger().info(f"Camara {'ABIERTA' if m.data else 'cerrada'} "
                                   f"({self.n_cuadros} cuadros hasta ahora)")

    def info_cb(self, m):
        if m.k[0] > 0:
            self.intr = Intrinsecos(m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)

    def prof_cb(self, m):
        try:
            self.prof = profundidad_a_metros(m)
            self.prof_t = t_de(m.header.stamp)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)

    def scan_cb(self, m):
        self.scan = m

    def reporte(self):
        extra = ""
        if self.p["camara_bajo_demanda"]:
            extra = f", camara {'abierta' if self.sub_img is not None else 'cerrada'}" \
                    f" ({self.n_aperturas} aperturas)"
        self.get_logger().info(
            f"{self.n_cuadros} cuadros procesados, {self.n_con_prof} con profundidad fresca{extra}")

    def imagen_cb(self, msg):
        t = t_de(msg.header.stamp)
        if t - self.t_ult < 1.0 / float(self.p["max_hz"]):
            return
        self.t_ult = t
        bgr = imagen_a_bgr(msg)
        if bgr is None:
            return
        intr = self.intr
        if intr is None or (intr.ancho, intr.alto) != (bgr.shape[1], bgr.shape[0]):
            intr = Intrinsecos.desde_fov(bgr.shape[1], bgr.shape[0], float(self.p["fov_h"]))
        prof = None
        if self.prof is not None and abs(t - self.prof_t) <= float(self.p["max_edad_profundidad"]):
            prof = self.prof
            self.n_con_prof += 1
        quiere_debug = (bool(self.p["publicar_debug"]) and
                        self.pub_dbg.get_subscription_count() > 0)
        res = detectar_conos(bgr, intr, self.pv, prof, devolver_debug=quiere_debug)
        dets, dbg = res if quiere_debug else (res, None)
        self.n_cuadros += 1

        salida = PoseArray()
        salida.header.frame_id = "base_link"
        salida.header.stamp = msg.header.stamp
        cam = (float(self.p["cam_x"]), float(self.p["cam_y"]), float(self.p["cam_yaw"]))
        laser = (float(self.p["laser_x"]), float(self.p["laser_y"]), float(self.p["laser_yaw"]))
        for det in dets:
            bx, by = camara_a_base(det.punto_camara(), cam)
            sigma = det.sigma
            if self.scan is not None and det.metodo != "profundidad":
                semiancho = 0.5 * det.bbox[2] / intr.fx + math.radians(1.5)
                s = self.scan
                angs = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
                hit = refinar_con_lidar((bx, by), s.ranges, angs, laser, semiancho)
                if hit is not None:
                    ang = math.atan2(hit[1] - laser[1], hit[0] - laser[0])
                    bx = hit[0] + float(self.p["radio_cono_lidar"]) * math.cos(ang)
                    by = hit[1] + float(self.p["radio_cono_lidar"]) * math.sin(ang)
                    sigma = 0.05
                    det.metodo += "+lidar"
            if math.hypot(bx, by) > float(self.p["rango_max"]):
                continue
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(bx), float(by), float(sigma)
            p.orientation.w = 1.0
            salida.poses.append(p)
        self.pub.publish(salida)

        if dbg is not None:
            im = Image()
            im.header = msg.header
            im.height, im.width = dbg.shape[:2]
            im.encoding = "bgr8"
            im.step = dbg.shape[1] * 3
            im.data = dbg.tobytes()
            self.pub_dbg.publish(im)


def main(args=None):
    rclpy.init(args=args)
    n = DetectorConos()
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
