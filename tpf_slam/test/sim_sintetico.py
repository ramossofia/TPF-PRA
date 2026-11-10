#!/usr/bin/env python3
"""
Prueba offline del FastSLAM sin ROS ni Gazebo.

Genera un laberinto, un recorrido, un LIDAR por ray casting y una odometria con
deriva sistematica + ruido. Compara el error de la odometria cruda contra el del
SLAM y guarda una figura con el mapa (si hay matplotlib).

    python3 test/sim_sintetico.py [--particles 30] [--seed 0] [--plot salida.png]
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from tpf_slam.slam_core import FastSlam, SlamParams, normalize_angle  # noqa: E402

RES = 0.05


def build_world():
    """Laberinto de 10 x 8 m con pasillos de ~1.2 m."""
    w, h = int(10 / RES), int(8 / RES)
    g = np.zeros((h, w), dtype=bool)
    t = 3  # espesor de pared en celdas

    def wall(x0, y0, x1, y1):
        c0, c1 = sorted((int(x0 / RES), int(x1 / RES)))
        r0, r1 = sorted((int(y0 / RES), int(y1 / RES)))
        g[r0:r1 + t, c0:c1 + t] = True

    wall(0, 0, 9.85, 0)
    wall(0, 7.85, 9.85, 7.85)
    wall(0, 0, 0, 7.85)
    wall(9.85, 0, 9.85, 7.85)
    wall(2.5, 0, 2.5, 5.5)
    wall(5.0, 2.5, 5.0, 7.85)
    wall(7.5, 0, 7.5, 5.5)
    wall(5.0, 2.5, 6.3, 2.5)   # recoveco
    g[int(6.0 / RES):int(6.4 / RES), int(1.0 / RES):int(1.4 / RES)] = True  # caja
    return g


def raycast(world, pose, angles, rmax=8.0):
    """LIDAR ideal + ruido gaussiano de 1 cm."""
    x, y, th = pose
    t = np.arange(0.0, rmax, RES * 0.5)
    a = th + angles
    px = x + np.cos(a)[:, None] * t[None, :]
    py = y + np.sin(a)[:, None] * t[None, :]
    c = np.clip((px / RES).astype(int), 0, world.shape[1] - 1)
    r = np.clip((py / RES).astype(int), 0, world.shape[0] - 1)
    hit = world[r, c]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    ranges = np.where(first >= 0, t[np.maximum(first, 0)], np.inf)
    return ranges + np.random.normal(0, 0.01, ranges.shape)


def waypoints():
    """Recorrido por todos los pasillos que vuelve a una zona ya vista (cierre de lazo)."""
    return [(1.2, 1.2), (1.2, 6.8), (3.7, 6.8), (3.7, 1.2), (6.2, 1.2),
            (6.2, 1.5), (8.7, 1.5), (8.7, 6.8), (6.2, 6.8), (6.2, 4.0),
            (3.7, 4.0), (3.7, 6.8), (1.2, 6.8), (1.2, 1.2)]


def trajectory(v=0.25, dt=0.1):
    """Poses reales: gira en el lugar y avanza en linea recta."""
    wps = waypoints()
    poses = []
    x, y = wps[0]
    th = math.atan2(wps[1][1] - y, wps[1][0] - x)
    for gx, gy in wps[1:]:
        goal_th = math.atan2(gy - y, gx - x)
        while abs(normalize_angle(goal_th - th)) > 1e-3:
            d = normalize_angle(goal_th - th)
            th += math.copysign(min(abs(d), 0.6 * dt), d)
            poses.append((x, y, th))
        dist = math.hypot(gx - x, gy - y)
        for k in range(1, int(dist / (v * dt)) + 1):
            f = k * v * dt / dist
            poses.append((x + (gx - x) * f, y + (gy - y) * f, th))
        x, y = gx, gy
    return np.array(poses)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--particles', type=int, default=30)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--plot', default=None)
    ap.add_argument('--drift', type=float, default=0.03, help='sesgo de giro (rad/rad)')
    args = ap.parse_args()
    np.random.seed(args.seed)

    world = build_world()
    gt = trajectory()
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)

    # Odometria: sesgo de escala en el giro + ruido -> deriva acumulada
    odom = [gt[0].copy()]
    for a, b in zip(gt[:-1], gt[1:]):
        c, s = math.cos(a[2]), math.sin(a[2])
        dx = c * (b[0] - a[0]) + s * (b[1] - a[1])
        dy = -s * (b[0] - a[0]) + c * (b[1] - a[1])
        dth = normalize_angle(b[2] - a[2])
        dx *= 1.02
        dth = dth * (1 + args.drift) + np.random.normal(0, 0.002)
        o = odom[-1]
        co, so = math.cos(o[2]), math.sin(o[2])
        odom.append(np.array([o[0] + co * dx - so * dy, o[1] + so * dx + co * dy,
                              normalize_angle(o[2] + dth)]))
    odom = np.array(odom)

    # Laser sin offset en este mundo sintetico
    p = SlamParams(num_particles=args.particles, map_size=14.0,
                   laser_x=0.0, laser_yaw=0.0)
    slam = FastSlam(p, start_pose=tuple(gt[0]))
    slam.origin_x, slam.origin_y = -2.0, -3.0

    last = odom[0]
    est, idx_used = [], []
    t0 = time.time()
    n_updates = 0
    for k in range(len(gt)):
        o = odom[k]
        c, s = math.cos(last[2]), math.sin(last[2])
        dx = c * (o[0] - last[0]) + s * (o[1] - last[1])
        dy = -s * (o[0] - last[0]) + c * (o[1] - last[1])
        dth = normalize_angle(o[2] - last[2])
        if k > 0 and math.hypot(dx, dy) < 0.10 and abs(dth) < 0.10:
            continue
        ranges = raycast(world, gt[k], angles)
        slam.update((dx, dy, dth), ranges, angles, 0.1, 8.0)
        n_updates += 1
        last = o
        est.append(slam.poses[slam.best_index()].copy())
        idx_used.append(k)
    dt = time.time() - t0
    est = np.array(est)
    g = gt[idx_used]
    o = odom[idx_used]
    err_slam = np.hypot(*(est[:, :2] - g[:, :2]).T)
    err_odom = np.hypot(*(o[:, :2] - g[:, :2]).T)
    print(f'actualizaciones: {n_updates}, {1000 * dt / n_updates:.0f} ms/actualizacion '
          f'con {args.particles} particulas')
    print(f'error odometria  : medio {err_odom.mean():.3f} m, final {err_odom[-1]:.3f} m, '
          f'max {err_odom.max():.3f} m')
    print(f'error FastSLAM   : medio {err_slam.mean():.3f} m, final {err_slam[-1]:.3f} m, '
          f'max {err_slam.max():.3f} m')

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        occ = slam.occupancy()
        img = np.where(occ == 100, 0.0, np.where(occ == 0, 1.0, 0.6))
        ext = [slam.origin_x, slam.origin_x + p.map_size,
               slam.origin_y, slam.origin_y + p.map_size]
        fig, ax = plt.subplots(1, 2, figsize=(13, 6))
        ax[0].imshow(img, cmap='gray', origin='lower', extent=ext)
        ax[0].plot(g[:, 0], g[:, 1], 'g-', label='real')
        ax[0].plot(o[:, 0], o[:, 1], 'b-', label='odometria')
        ax[0].plot(est[:, 0], est[:, 1], 'r-', label='FastSLAM')
        ax[0].legend()
        ax[0].set_title('Mapa de la mejor particula')
        ax[1].plot(err_odom, 'b', label='odometria')
        ax[1].plot(err_slam, 'r', label='FastSLAM')
        ax[1].set_xlabel('actualizacion')
        ax[1].set_ylabel('error de posicion [m]')
        ax[1].legend()
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f'figura: {args.plot}')


if __name__ == '__main__':
    main()
