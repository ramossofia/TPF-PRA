#!/usr/bin/env python3
"""
Evaluador offline del filtro de particulas sobre un rosbag de la simulacion.
Uso: pixi run -e classic python "<carpeta TP>/experimentos/evaluar_filtro.py" BAG [opciones]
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
from tp_parcial.likelihood import LikelihoodMapPublisher  # noqa: E402
from tp_parcial.particles import Odom3Node, normalize_angle  # noqa: E402

# Mismos valores por defecto que particles.py
DEFAULTS = dict(
    sigma=0.2, num_particles=1000, init_std_xy=0.5, init_std_theta=math.radians(20.0),
    alpha1=0.2300, alpha2=0.0012, alpha3=0.0044, alpha4=0.4300, alpha5=0.033, alpha6=0.6383, alpha7=0.0,
    beam_step=10, z_hit=0.9, z_rand=0.1, resample_threshold=0.5, likelihood_exponent=0.05,
    laser_x=0.043, laser_y=0.0, laser_yaw=math.pi,
)


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def leer_bag(path):
    """Devuelve el mapa, los eventos (odometria y scans) en orden y la pose verdadera."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='sqlite3'),
                ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    tipos = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    mapa, eventos, verdad = None, [], []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        if topic not in ('/map', '/calc_odom', '/scan', '/odom'):
            continue
        msg = deserialize_message(raw, tipos[topic])
        if topic == '/map':
            mapa = msg
        elif topic == '/calc_odom':
            p = msg.pose.pose
            eventos.append((t, 'odom', (p.position.x, p.position.y, yaw_de(p.orientation))))
        elif topic == '/scan':
            eventos.append((t, 'scan', msg))
        else:  # /odom = pose verdadera
            p = msg.pose.pose
            q = p.orientation
            # Si el robot vuelca se cortan los datos
            inclinacion = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))))
            if inclinacion > 10.0:
                t0 = eventos[0][0] if eventos else t
                print(f'AVISO: el robot se inclino {inclinacion:.0f} grados en t={(t - t0) / 1e9:.1f} s '
                      f'(vuelco); se usan solo los datos anteriores.')
                break
            verdad.append((t, p.position.x, p.position.y, yaw_de(q)))
    return mapa, eventos, np.array(verdad)


def campo_verosimilitud(mapa, sigma):
    """Corre el map_callback de likelihood.py y devuelve el OccupancyGrid que publicaria."""
    salida = []
    fake = types.SimpleNamespace(
        sigma=sigma,
        pub=types.SimpleNamespace(publish=salida.append),
        get_logger=lambda: types.SimpleNamespace(info=lambda *a, **k: None),
    )
    LikelihoodMapPublisher.map_callback(fake, mapa)
    return salida[0]


def crear_filtro(params, campo):
    """Objeto con los atributos que usan los metodos de Odom3Node (sin ROS)."""
    f = types.SimpleNamespace(**params)
    f.alpha = [params[f'alpha{i}'] for i in range(1, 7)]
    for nombre in ('motion_update', 'resample', 'scan_callback', 'estimate_pose', 'map_callback'):
        setattr(f, nombre, types.MethodType(getattr(Odom3Node, nombre), f))
    f.publish_particles = f.publish_particle_path = f.publish_estimated_pose = lambda: None
    f.get_logger = lambda: types.SimpleNamespace(info=lambda *a, **k: None)
    f.map_received = False
    f.map_callback(campo)
    f.particles = None
    f.weights = None
    f.moved_since_scan = False
    return f


def correr(mapa, eventos, verdad, campos, seed=0, init_offset=(0.0, 0.0, 0.0), **overrides):
    """Corre el filtro sobre el bag y devuelve metricas de error contra la pose verdadera."""
    params = dict(DEFAULTS)
    params.update(overrides)
    sigma = params.pop('sigma')
    if sigma not in campos:
        campos[sigma] = campo_verosimilitud(mapa, sigma)
    np.random.seed(seed)
    f = crear_filtro(params, campos[sigma])

    t_verdad = verdad[:, 0]

    def pose_verdadera(t):
        i = max(0, np.searchsorted(t_verdad, t) - 1)
        return verdad[i, 1:]

    errores, errores_th, desvios, tiempos = [], [], [], []
    ultimo_odom = None
    # Instante en que el robot empieza a moverse
    desplaz = np.hypot(verdad[:, 1] - verdad[0, 1], verdad[:, 2] - verdad[0, 2])
    t_movimiento = verdad[np.argmax(desplaz > 0.05), 0] if np.any(desplaz > 0.05) else verdad[0, 0]
    for t, tipo, dato in eventos:
        if tipo == 'odom':
            if f.particles is None:
                # Inicializacion en la pose verdadera mas init_offset
                x0, y0, th0 = pose_verdadera(t)
                N = int(params['num_particles'])
                f.particles = np.column_stack([
                    np.random.normal(x0 + init_offset[0], params['init_std_xy'], N),
                    np.random.normal(y0 + init_offset[1], params['init_std_xy'], N),
                    normalize_angle(np.random.normal(th0 + init_offset[2], params['init_std_theta'], N)),
                ])
                f.weights = np.full(N, 1.0 / N)
                f.moved_since_scan = True
            elif ultimo_odom is not None:
                f.motion_update(ultimo_odom, dato)
            ultimo_odom = dato
        elif f.particles is not None:
            f.scan_callback(dato)
            x, y, th = f.estimate_pose()
            xv, yv, thv = pose_verdadera(t)
            errores.append(math.hypot(x - xv, y - yv))
            errores_th.append(abs(normalize_angle(th - thv)))
            tiempos.append((t - t_movimiento) / 1e9)
            desvios.append(float(np.sqrt(np.mean(np.var(f.particles[:, :2], axis=0)))))

    e = np.array(errores)
    # Convergencia: error < 20 cm durante 10 scans seguidos (NaN si nunca)
    bien = e < 0.2
    t_conv = float('nan')
    for i in range(len(e) - 10):
        if bien[i:i + 10].all():
            t_conv = max(0.0, tiempos[i])
            break
    return dict(
        t_convergencia=t_conv,
        error_medio=float(e.mean()),
        error_p95=float(np.percentile(e, 95)),
        error_max=float(e.max()),
        error_final=float(e[-1]),
        error_th_medio_deg=float(np.degrees(np.mean(errores_th))),
        frac_bien=float(np.mean(e < 0.3)),      # fraccion del tiempo con error < 30 cm
        perdido=bool(e[-20:].mean() > 1.0),     # termina con error > 1 m
        desvio_medio=float(np.mean(desvios)),   # dispersion de la nube (m)
    )


def resumen(resultados):
    """Promedia las metricas de varias semillas."""
    claves = [k for k in resultados[0] if k != 'perdido']
    r = {k: float(np.nanmean([res[k] for res in resultados])) if not all(
        np.isnan(res[k]) for res in resultados) else float('nan') for k in claves}
    r['no_converge'] = sum(math.isnan(res['t_convergencia']) for res in resultados)
    r['perdido'] = sum(res['perdido'] for res in resultados)
    r['corridas'] = len(resultados)
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--seeds', type=int, default=3, help='cantidad de semillas aleatorias a promediar')
    ap.add_argument('--offset', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    metavar=('DX', 'DY', 'DTH_DEG'), help='error a proposito en la pose inicial')
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k.replace('_', '-'), type=type(v), default=v)
    args = ap.parse_args()

    mapa, eventos, verdad = leer_bag(args.bag)
    params = {k: getattr(args, k) for k in DEFAULTS}
    offset = (args.offset[0], args.offset[1], math.radians(args.offset[2]))
    campos = {}
    res = [correr(mapa, eventos, verdad, campos, seed=s, init_offset=offset, **params)
           for s in range(args.seeds)]
    r = resumen(res)
    print(f"error medio {r['error_medio']:.3f} m | p95 {r['error_p95']:.3f} | max {r['error_max']:.3f} | "
          f"final {r['error_final']:.3f} | theta {r['error_th_medio_deg']:.1f} deg | "
          f"<30cm {100 * r['frac_bien']:.0f}% | perdido {r['perdido']}/{r['corridas']} | "
          f"converge en {r['t_convergencia']:.1f} s (no converge {r['no_converge']}) | "
          f"desvio nube {r['desvio_medio']:.3f} m")


if __name__ == '__main__':
    main()
