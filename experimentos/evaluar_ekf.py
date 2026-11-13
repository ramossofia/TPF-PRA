#!/usr/bin/env python3
"""
Evaluador offline del EKF sobre un rosbag grabado con fov:=360 (el FOV menor se simula).
Uso: pixi run -e classic python "<carpeta TP>/experimentos/evaluar_ekf.py" BAG [opciones]
"""

import argparse
import math
import os
import sys
import types

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, '..', 'tp_parcial'))
from tp_parcial.ekf import EKFNode, normalize_angle  # noqa: E402

# Mismos valores por defecto que ekf.py
DEFAULTS = dict(
    init_std_xy=0.5, init_std_theta=math.radians(10.0),
    q_x=0.02, q_y=0.02, q_theta=0.02,
    sigma_range=0.06, sigma_bearing=0.07, gate_chi2=9.21, fov=360.0,
)


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def leer_bag(path):
    """Devuelve landmarks (M, 2), eventos en orden (odometria y observaciones) y pose verdadera."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='sqlite3'),
                ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    tipos = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    landmarks, eventos, verdad = None, [], []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        if topic not in ('/landmarks', '/calc_odom', '/observed_landmarks', '/odom'):
            continue
        msg = deserialize_message(raw, tipos[topic])
        if topic == '/landmarks':
            landmarks = np.array([[p.position.x, p.position.y] for p in msg.poses])
        elif topic == '/calc_odom':
            p = msg.pose.pose
            eventos.append((t, 'odom', (p.position.x, p.position.y, yaw_de(p.orientation))))
        elif topic == '/observed_landmarks':
            obs = [(p.position.x, p.position.y) for p in msg.poses if p.position.x or p.position.y]
            eventos.append((t, 'obs', obs))
        else:
            p, q = msg.pose.pose, msg.pose.pose.orientation
            inclinacion = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))))
            if inclinacion > 10.0:
                t0 = eventos[0][0] if eventos else t
                print(f'AVISO: el robot volco en t={(t - t0) / 1e9:.1f} s, se usan solo los datos anteriores')
                break
            verdad.append((t, p.position.x, p.position.y, yaw_de(q)))
    return landmarks, eventos, np.array(verdad)


def crear_ekf(params, landmarks):
    f = types.SimpleNamespace(
        Q=np.diag([params['q_x'], params['q_y'], params['q_theta']]),
        R=np.diag([params['sigma_range'] ** 2, params['sigma_bearing'] ** 2]),
        gate_chi2=params['gate_chi2'], landmarks=landmarks, mu=None, Sigma=None,
        n_asociados=0, n_descartados=0, publish_belief=lambda: None)
    for nombre in ('predict', 'expected_measurement', 'innovation', 'observation_callback'):
        setattr(f, nombre, types.MethodType(getattr(EKFNode, nombre), f))
    return f


def pose_array(obs, fov_deg):
    """PoseArray con las observaciones dentro del FOV (centrado al frente del robot)."""
    medio = math.radians(fov_deg) / 2.0
    poses = [types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y))
             for x, y in obs if abs(math.atan2(y, x)) <= medio]
    return types.SimpleNamespace(poses=poses), len(poses)


def correr(landmarks, eventos, verdad, init_offset=(0.0, 0.0, 0.0), serie=False, **overrides):
    params = dict(DEFAULTS)
    params.update(overrides)
    f = crear_ekf(params, landmarks)
    t_v = verdad[:, 0]

    def pose_verdadera(t):
        return verdad[max(0, np.searchsorted(t_v, t) - 1), 1:]

    errores, errores_th, desvios, nees, visibles, filas, tiempos = [], [], [], [], [], [], []
    ultimo, t0 = None, eventos[0][0]
    for t, tipo, dato in eventos:
        if t > t_v[-1]:
            break
        if tipo == 'odom':
            if f.mu is None:
                x0, y0, th0 = pose_verdadera(t)
                f.mu = np.array([x0 + init_offset[0], y0 + init_offset[1], normalize_angle(th0 + init_offset[2])])
                f.Sigma = np.diag([params['init_std_xy'] ** 2, params['init_std_xy'] ** 2,
                                   params['init_std_theta'] ** 2])
            elif ultimo is not None:
                f.predict(ultimo, dato)
            ultimo = dato
        elif f.mu is not None:
            msg, n_vis = pose_array(dato, params['fov'])
            f.observation_callback(msg)
            v = pose_verdadera(t)
            e = f.mu - v
            e[2] = normalize_angle(e[2])
            errores.append(math.hypot(e[0], e[1]))
            errores_th.append(abs(e[2]))
            desvios.append(math.sqrt((f.Sigma[0, 0] + f.Sigma[1, 1]) / 2.0))
            nees.append(float(e @ np.linalg.solve(f.Sigma, e)))
            visibles.append(n_vis)
            tiempos.append((t - t0) / 1e9)
            if serie:
                filas.append(((t - t0) / 1e9, v[0], v[1], errores[-1], desvios[-1], n_vis))

    e = np.array(errores)
    # Convergencia: error < 20 cm durante 10 mensajes seguidos (NaN si nunca)
    t_conv = next((tiempos[i] for i in range(len(e) - 10) if (e[i:i + 10] < 0.2).all()), float('nan'))
    r = dict(
        t_convergencia=t_conv,
        error_medio=float(e.mean()), error_p95=float(np.percentile(e, 95)), error_max=float(e.max()),
        error_final=float(e[-1]), error_th_medio_deg=float(np.degrees(np.mean(errores_th))),
        desvio_medio=float(np.mean(desvios)), nees_medio=float(np.median(nees)),
        perdido=bool(e[-10:].mean() > 1.0), visibles_medio=float(np.mean(visibles)),
        frac_sin_landmarks=float(np.mean(np.array(visibles) == 0)),
        asociados=f.n_asociados, descartados=f.n_descartados,
    )
    if serie:
        r['serie'] = filas
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--offset', type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=('DX', 'DY', 'DTH_DEG'))
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k.replace('_', '-'), type=float, default=v)
    args = ap.parse_args()
    landmarks, eventos, verdad = leer_bag(args.bag)
    params = {k: getattr(args, k) for k in DEFAULTS}
    r = correr(landmarks, eventos, verdad, (args.offset[0], args.offset[1], math.radians(args.offset[2])), **params)
    print(f"error medio {100 * r['error_medio']:.1f} cm | p95 {100 * r['error_p95']:.1f} | max {100 * r['error_max']:.1f} | "
          f"final {100 * r['error_final']:.1f} | theta {r['error_th_medio_deg']:.1f} grados | "
          f"desvio {100 * r['desvio_medio']:.1f} cm | NEES {r['nees_medio']:.2f} | perdido {r['perdido']} | "
          f"landmarks visibles {r['visibles_medio']:.1f} (sin ninguno {100 * r['frac_sin_landmarks']:.0f}%) | "
          f"asociados {r['asociados']}, descartados {r['descartados']}")


if __name__ == '__main__':
    main()
