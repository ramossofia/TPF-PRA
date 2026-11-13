#!/usr/bin/env python3

import argparse
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from scipy import ndimage

AQUI = os.path.dirname(os.path.abspath(__file__))

# Objetivos fijos (x, y) en la terna map
OBJETIVOS = [(2.5, -1.8), (3.0, -3.5), (-1.1, -2.4), (1.5, 2.9), (-2.5, 5.9), (0.0, 0.0)]


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Prueba(Node):
    def __init__(self, pose_topic):
        super().__init__('navegacion_en_vivo')
        self.verdad = self.estimada = self.mapa = self.cmd = None
        self.plan = None
        self.t_cmd = 0.0
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'verdad', m), 10)
        self.create_subscription(Odometry, pose_topic, lambda m: setattr(self, 'estimada', m), 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 10)
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'mapa', m), qos)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

    def on_cmd(self, m):
        self.cmd = m
        self.t_cmd = time.time()

    def esperar(self, cond, timeout):
        t0 = time.time()
        while not cond() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose-topic', default='/particle_odom')
    ap.add_argument('--etiqueta', default='filtro de particulas')
    ap.add_argument('--timeout', type=float, default=120.0, help='segundos maximos por objetivo')
    args = ap.parse_args()

    rclpy.init()
    n = Prueba(args.pose_topic)
    if not n.esperar(lambda: n.verdad and n.estimada and n.mapa, 20.0):
        print(f'No llegan /odom, {args.pose_topic} o /map. Esta todo lanzado (y la pose inicial marcada)?')
        return
    info = n.mapa.info
    raw = np.array(n.mapa.data).reshape(info.height, info.width)
    dist = ndimage.distance_transform_edt(~((raw >= 40) | (raw < 0))) * info.resolution

    def a_pared(x, y):
        c = int((x - info.origin.position.x) / info.resolution)
        f = int((y - info.origin.position.y) / info.resolution)
        return dist[f, c] if 0 <= f < dist.shape[0] and 0 <= c < dist.shape[1] else 0.0

    def inclinacion():
        q = n.verdad.pose.pose.orientation
        return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))))

    filas = []
    for gx, gy in OBJETIVOS:
        n.plan = None
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.pose.position.x, g.pose.position.y = gx, gy
        g.pose.orientation.w = 1.0
        for _ in range(3):
            n.goal_pub.publish(g)
            rclpy.spin_once(n, timeout_sec=0.1)
        if not n.esperar(lambda: n.plan is not None, 15.0):
            filas.append(f'| ({gx}, {gy}) | sin plan | - | - | - | - | - |')
            print(filas[-1], flush=True)
            continue

        t0, errores, libre_min, quieto_desde, motivo = time.time(), [], math.inf, None, 'timeout'
        recorrido, ultima = 0.0, None
        while time.time() - t0 < args.timeout:
            rclpy.spin_once(n, timeout_sec=0.05)
            v, e = n.verdad.pose.pose.position, n.estimada.pose.pose.position
            errores.append(math.hypot(v.x - e.x, v.y - e.y))
            libre_min = min(libre_min, a_pared(v.x, v.y))
            if ultima is not None:
                recorrido += math.hypot(v.x - ultima[0], v.y - ultima[1])
            ultima = (v.x, v.y)
            if inclinacion() > 10.0:
                motivo = 'volco'
                break
            c = n.cmd
            parado = c is None or (c.linear.x == 0.0 and c.angular.z == 0.0)
            if parado and time.time() - t0 > 2.0 and time.time() - n.t_cmd < 0.5:
                motivo = 'llego'
                break
            # Trabado: se manda avanzar pero el robot no se mueve en 4 s
            vel = math.hypot(n.verdad.twist.twist.linear.x, n.verdad.twist.twist.linear.y)
            if c is not None and abs(c.linear.x) > 0.05 and vel < 0.01:
                quieto_desde = quieto_desde or time.time()
                if time.time() - quieto_desde > 4.0:
                    motivo = 'trabado (choque)'
                    break
            else:
                quieto_desde = None
        v = n.verdad.pose.pose.position
        if motivo == 'llego' and math.hypot(gx - v.x, gy - v.y) > 0.5:
            motivo = 'creyo llegar (no llego)'
        filas.append(f'| ({gx}, {gy}) | {motivo} | {100 * math.hypot(gx - v.x, gy - v.y):.0f} | '
                     f'{libre_min:.2f} | {100 * np.mean(errores):.0f} | {100 * np.max(errores):.0f} | '
                     f'{time.time() - t0:.0f} s, {recorrido:.1f} m |')
        print(filas[-1], flush=True)
        if motivo in ('volco', 'trabado (choque)'):
            print('El robot quedo inutilizado: se corta la prueba (reinicie la simulacion).')
            break

    texto = (f'\n## Navegacion en vivo usando {args.pose_topic} ({args.etiqueta})\n\n'
             '| objetivo | resultado | error real a la meta (cm) | distancia minima a pared (m) | '
             'error de la pose usada: medio (cm) | maximo (cm) | duracion |\n|---|---|---|---|---|---|---|\n'
             + '\n'.join(filas) + '\n')
    with open(os.path.join(AQUI, 'resultados_navegacion_vivo.md'), 'a') as f:
        f.write(texto)
    print(texto)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
