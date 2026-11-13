#!/usr/bin/env python3
"""Registra estimacion, ground truth y senales de navegacion en un CSV."""
import argparse
import csv
import math
import os
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Float32MultiArray, String


from tpf_nav.tools.metricas import gt_a_mapa


def yaw(q):
    return math.atan2(2.0*(q.w*q.z+q.x*q.y),
                      1.0-2.0*(q.y*q.y+q.z*q.z))


def angulo(a):
    return (a+math.pi)%(2.0*math.pi)-math.pi


class Registrador(Node):
    def __init__(self, ruta):
        super().__init__("registrar_evaluacion")
        self.declare_parameter("ground_truth_topic", "/ground_truth/odom")
        self.declare_parameter("pose_topic", "/amcl_pose")
        self.declare_parameter("state_topic", "/nav_state")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("uncertainty_topic", "/nav_uncertainty")
        self.declare_parameter("plan_time_topic", "/nav_plan_time")
        self.declare_parameter("goal_topic", "/goal_pose")
        # Pose del origen del mapa de SLAM expresada en el mundo de Gazebo.
        # Si el mapa se genero con el robot arrancando en (0,0,0) del mundo
        # los tres valen 0. Si no, el error medido incluye un offset constante.
        self.declare_parameter("map_origin_in_world", [0.0, 0.0, 0.0])
        self.offset = tuple(float(v) for v in
                            self.get_parameter("map_origin_in_world").value)
        self.meta = None
        self.gt = self.estado = self.cmd = None
        self.rango_min = float("nan")
        self.incertidumbre = [float("nan")]*4
        self.tiempo_plan = float("nan")
        self.archivo = open(ruta, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.archivo, fieldnames=[
            "stamp_sec", "x_est", "y_est", "yaw_est", "x_gt", "y_gt", "yaw_gt",
            "error_xy_m", "error_yaw_rad", "estado", "cmd_v_m_s", "cmd_w_rad_s",
            "laser_min_m", "sigma_x_m", "sigma_y_m", "sigma_yaw_rad",
            "n_efectivo", "tiempo_plan_s", "x_meta", "y_meta", "dist_meta_m"])
        self.writer.writeheader()
        get = lambda n: self.get_parameter(n).value
        self.create_subscription(Odometry, get("ground_truth_topic"), self.gt_cb, 20)
        self.create_subscription(String, get("state_topic"), self.state_cb, 10)
        self.create_subscription(Twist, get("cmd_topic"), self.cmd_cb, 10)
        self.create_subscription(LaserScan, get("scan_topic"), self.scan_cb, 10)
        self.create_subscription(Float32MultiArray, get("uncertainty_topic"), self.unc_cb, 10)
        self.create_subscription(Float32, get("plan_time_topic"), self.plan_cb, 10)
        self.create_subscription(PoseStamped, get("pose_topic"), self.pose_cb, 20)
        self.create_subscription(PoseStamped, get("goal_topic"), self.meta_cb, 10)
        self.get_logger().info(f"CSV de evaluacion: {os.path.abspath(ruta)}")

    def gt_cb(self, msg):
        p = msg.pose.pose
        # Se transforma al frame del mapa antes de comparar con /amcl_pose.
        self.gt = gt_a_mapa((p.position.x, p.position.y, yaw(p.orientation)),
                            self.offset)

    def meta_cb(self, msg):
        self.meta = (msg.pose.position.x, msg.pose.position.y)

    def state_cb(self, msg):
        self.estado = msg.data

    def cmd_cb(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def scan_cb(self, msg):
        import numpy as np
        r = np.asarray(msg.ranges, dtype=float)
        r = r[np.isfinite(r) & (r > msg.range_min)]
        self.rango_min = float(r.min()) if r.size else float("nan")

    def unc_cb(self, msg):
        if len(msg.data) >= 4:
            self.incertidumbre = list(msg.data[:4])

    def plan_cb(self, msg):
        self.tiempo_plan = float(msg.data)

    def pose_cb(self, msg):
        p = msg.pose
        est = (p.position.x, p.position.y, yaw(p.orientation))
        gt = self.gt
        err_xy = err_yaw = float("nan")
        if gt is not None:
            err_xy = math.hypot(est[0]-gt[0], est[1]-gt[1])
            err_yaw = abs(angulo(est[2]-gt[2]))
        cmd = self.cmd or (float("nan"), float("nan"))
        u = self.incertidumbre
        self.writer.writerow({
            "stamp_sec": msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
            "x_est": est[0], "y_est": est[1], "yaw_est": est[2],
            "x_gt": gt[0] if gt else float("nan"),
            "y_gt": gt[1] if gt else float("nan"),
            "yaw_gt": gt[2] if gt else float("nan"),
            "error_xy_m": err_xy, "error_yaw_rad": err_yaw,
            "estado": self.estado or "",
            "cmd_v_m_s": cmd[0], "cmd_w_rad_s": cmd[1],
            "laser_min_m": self.rango_min,
            "sigma_x_m": u[0], "sigma_y_m": u[1], "sigma_yaw_rad": u[2],
            "n_efectivo": u[3], "tiempo_plan_s": self.tiempo_plan,
            "x_meta": self.meta[0] if self.meta else float("nan"),
            "y_meta": self.meta[1] if self.meta else float("nan"),
            "dist_meta_m": (math.hypot(est[0]-self.meta[0], est[1]-self.meta[1])
                            if self.meta else float("nan"))})
        self.archivo.flush()

    def destroy_node(self):
        self.archivo.close()
        super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="corrida_nav.csv")
    known, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Registrador(known.output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
