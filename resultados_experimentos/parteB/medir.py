#!/usr/bin/env python3
"""Recorre objetivos en secuencia contra tpf_nav ya lanzado y guarda metricas.
Uso: python medir.py <nombre> '<json>' <salida.jsonl>
json: {"goals": [[x,y,yaw_deg],...], "init_err": [dx,dy,dyaw_deg], "timeout_goal": s, "meta": {...}}
"""
import json, math, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String

MESAS = [(0.5, -1.6), (2.4, -5.5), (-1.5, -5.5), (2.4, -9.0), (-1.5, -9.0)]
FINALES = ("OBJETIVO_ALCANZADO", "OBJETIVO_INALCANZABLE", "LOCALIZACION_PERDIDA")

def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def angdif(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi

class Medidor(Node):
    def __init__(self):
        super().__init__("medidor")
        self.gt = None; self.estado = None; self.estados = []
        self.exy = []; self.eyaw = []; self.unc = []; self.tfil = []
        self.recorrido = 0.0; self.ult = None; self.min_mesa = 9.0; self.max_incl = 0.0
        self.min_scan = 99.0; self.n_pose = 0; self.activo = False
        self.create_subscription(Odometry, "/odom", self.gt_cb, 50)
        self.create_subscription(PoseStamped, "/amcl_pose", self.est_cb, 50)
        self.create_subscription(String, "/nav_state", self.st_cb, 50)
        self.create_subscription(Float32MultiArray, "/nav_uncertainty", self.unc_cb, 50)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_goal = self.create_publisher(PoseStamped, "/goal_pose", 10)
    def gt_cb(self, m):
        p = m.pose.pose; q = p.orientation
        self.gt = (p.position.x, p.position.y, yaw_de(q))
        if not self.activo: return
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        self.max_incl = max(self.max_incl, math.degrees(max(abs(roll), abs(pitch))))
        for mx, my in MESAS:
            self.min_mesa = min(self.min_mesa, math.hypot(self.gt[0] - mx, self.gt[1] - my))
        if self.ult: self.recorrido += math.hypot(self.gt[0] - self.ult[0], self.gt[1] - self.ult[1])
        self.ult = self.gt[:2]
    def est_cb(self, m):
        if not (self.activo and self.gt): return
        self.n_pose += 1
        e = (m.pose.position.x, m.pose.position.y, yaw_de(m.pose.orientation))
        self.exy.append(math.hypot(e[0] - self.gt[0], e[1] - self.gt[1]))
        self.eyaw.append(abs(math.degrees(angdif(e[2], self.gt[2]))))
    def unc_cb(self, m):
        if not self.activo: return
        d = list(m.data)
        self.unc.append(d[:4])
        if len(d) > 4: self.tfil.append(d[4])
    def scan_cb(self, m):
        if not self.activo: return
        r = np.asarray(m.ranges); r = r[np.isfinite(r) & (r > m.range_min) & (r < m.range_max)]
        if r.size: self.min_scan = min(self.min_scan, float(r.min()))
    def st_cb(self, m):
        self.estado = m.data
        if not self.estados or self.estados[-1][1] != m.data:
            self.estados.append((time.time(), m.data))
    def pose_msg(self, cls, x, y, yaw):
        msg = cls(); msg.header.frame_id = "map"; msg.header.stamp = self.get_clock().now().to_msg()
        pose = msg.pose.pose if cls is PoseWithCovarianceStamped else msg.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if cls is PoseWithCovarianceStamped:
            cov = [0.0] * 36; cov[0] = cov[7] = 0.0625; cov[35] = 0.068; msg.pose.covariance = cov
        return msg

def girar(n, cond, tmax):
    t0 = time.time()
    while time.time() - t0 < tmax:
        rclpy.spin_once(n, timeout_sec=0.05)
        if cond(): return True
    return False

def pct(v, q): return float(np.percentile(v, q)) if len(v) else float("nan")

def main():
    nombre, cfg, salida = sys.argv[1], json.loads(sys.argv[2]), sys.argv[3]
    rclpy.init(); n = Medidor()
    res = {"nombre": nombre, "meta": cfg.get("meta", {})}
    if not girar(n, lambda: n.gt is not None and n.estado == "ESPERANDO_POSE", 90):
        res["error"] = f"no llego a ESPERANDO_POSE ({n.estado})"
        open(salida, "a").write(json.dumps(res) + "\n"); print(res); return
    x, y, th = n.gt; dx, dy, dth = cfg.get("init_err", [0, 0, 0])
    n.pub_init.publish(n.pose_msg(PoseWithCovarianceStamped, x + dx, y + dy, th + math.radians(dth)))
    girar(n, lambda: n.estado == "LISTO", 5); girar(n, lambda: False, 1.0)
    n.activo = True; t0 = time.time(); objetivos = []
    for gx, gy, gyaw in cfg["goals"]:
        n.estados.append((time.time(), "->goal")); n.estado = None
        n.pub_goal.publish(n.pose_msg(PoseStamped, gx, gy, math.radians(gyaw)))
        tg = time.time()
        girar(n, lambda: n.estado in FINALES, cfg.get("timeout_goal", 200))
        fin = n.estado or "TIMEOUT"
        if fin not in FINALES: fin = "TIMEOUT"
        girar(n, lambda: False, 1.0)
        objetivos.append({"objetivo": [gx, gy, gyaw], "resultado": fin, "tiempo_s": round(time.time() - tg, 1),
                          "err_pos_m": round(math.hypot(n.gt[0] - gx, n.gt[1] - gy), 3),
                          "err_yaw_deg": round(abs(math.degrees(angdif(n.gt[2], math.radians(gyaw)))), 1)})
        if fin == "LOCALIZACION_PERDIDA": break
    n.activo = False
    unc = np.array(n.unc) if n.unc else np.zeros((0, 4))
    tfil = np.array(n.tfil); corr = tfil[tfil > 5e-4] if tfil.size else tfil
    eventos = [s for _, s in n.estados]
    exy = np.array(n.exy); eyaw = np.array(n.eyaw)
    res.update({
        "objetivos": objetivos,
        "llegadas": sum(o["resultado"] == "OBJETIVO_ALCANZADO" for o in objetivos),
        "duracion_s": round(time.time() - t0, 1), "recorrido_m": round(n.recorrido, 2),
        "rmse_xy_m": round(float(np.sqrt(np.mean(exy ** 2))), 4) if exy.size else None,
        "media_xy_m": round(float(exy.mean()), 4) if exy.size else None,
        "p95_xy_m": round(pct(exy, 95), 4), "max_xy_m": round(float(exy.max()), 4) if exy.size else None,
        "rmse_yaw_deg": round(float(np.sqrt(np.mean(eyaw ** 2))), 2) if eyaw.size else None,
        "max_yaw_deg": round(float(eyaw.max()), 2) if eyaw.size else None,
        "sigma_xy_media_m": round(float(np.mean(np.hypot(unc[:, 0], unc[:, 1]))), 4) if len(unc) else None,
        "neff_medio": round(float(unc[:, 3].mean()), 1) if len(unc) else None,
        "hz_pose": round(n.n_pose / max(1e-6, time.time() - t0), 2),
        "t_filtro_ms_medio": round(float(corr.mean()) * 1000, 2) if corr.size else None,
        "t_filtro_ms_p95": round(pct(corr, 95) * 1000, 2) if corr.size else None,
        "correcciones_por_s": round(corr.size / max(1e-6, time.time() - t0), 2),
        "min_dist_mesa_m": round(n.min_mesa, 3), "min_scan_m": round(n.min_scan, 3),
        "inclinacion_max_deg": round(n.max_incl, 2),
        "evasiones": eventos.count("EVADIENDO"), "recuperaciones": eventos.count("RECUPERANDO"),
        "perdidas": eventos.count("LOCALIZACION_PERDIDA"),
        "estados": [[round(t - t0, 1), s] for t, s in n.estados],
    })
    open(salida, "a").write(json.dumps(res) + "\n")
    print(json.dumps({k: v for k, v in res.items() if k != "estados"}, indent=None))
    n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
