#!/usr/bin/env python3
"""
Filtro de particulas sobre el rosbag del robot real (seccion 3), sin pose verdadera.
Uso: pixi run -e classic python "<carpeta TP>/experimentos/evaluar_real.py" BAG [opciones]
"""

import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from evaluar_filtro import DEFAULTS, campo_verosimilitud, crear_filtro, yaw_de  # noqa: E402
from tp_parcial.particles import normalize_angle  # noqa: E402

MAPA = os.path.join(AQUI, '..', 'custom_map', 'maps', 'my_map3.yaml')


def cargar_mapa(path_yaml):
    """OccupancyGrid a partir del .yaml y .pgm, como lo hace map_server en modo trinary."""
    with open(path_yaml) as f:
        cfg = yaml.safe_load(f)
    with open(os.path.join(os.path.dirname(path_yaml), cfg['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        linea = f.readline()
        while linea.startswith(b'#'):
            linea = f.readline()
        ancho, alto = map(int, linea.split())
        maximo = int(f.readline())
        img = np.frombuffer(f.read(), dtype=np.uint8 if maximo < 256 else '>u2').reshape(alto, ancho)
    p = img / float(maximo) if cfg.get('negate', 0) else (maximo - img) / float(maximo)
    data = np.full(p.shape, -1, dtype=np.int8)
    data[p > cfg['occupied_thresh']] = 100
    data[p < cfg['free_thresh']] = 0
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = float(cfg['resolution'])
    msg.info.width, msg.info.height = ancho, alto
    msg.info.origin.position.x, msg.info.origin.position.y = float(cfg['origin'][0]), float(cfg['origin'][1])
    msg.info.origin.orientation.w = 1.0
    msg.data = np.flipud(data).flatten().tolist()  # la fila 0 del pgm es la de arriba
    return msg


def leer_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='sqlite3'),
                ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    reader.set_filter(StorageFilter(topics=['/odom', '/scan']))
    tipos = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    eventos = []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        msg = deserialize_message(raw, tipos[topic])
        if topic == '/odom':
            p = msg.pose.pose
            eventos.append((t, 'odom', (p.position.x, p.position.y, yaw_de(p.orientation))))
        else:
            eventos.append((t, 'scan', msg))
    return eventos


def ajuste_al_mapa(f, pose, scan):
    """Fraccion de puntos del scan que caen sobre una pared del mapa (campo > 0.5) desde la pose."""
    r = np.asarray(scan.ranges, dtype=float)
    a = scan.angle_min + np.arange(r.size) * scan.angle_increment
    v = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
    r, a = r[v][::f.beam_step], a[v][::f.beam_step]
    bx = f.laser_x + r * np.cos(a + f.laser_yaw)
    by = f.laser_y + r * np.sin(a + f.laser_yaw)
    x, y, th = pose
    wx = x + math.cos(th) * bx - math.sin(th) * by
    wy = y + math.sin(th) * bx + math.cos(th) * by
    col = np.floor((wx - f.map_origin_x) / f.map_res).astype(int)
    row = np.floor((wy - f.map_origin_y) / f.map_res).astype(int)
    ok = (col >= 0) & (col < f.field.shape[1]) & (row >= 0) & (row < f.field.shape[0])
    campo = np.zeros(wx.shape)
    campo[ok] = f.field[row[ok], col[ok]]
    return float(np.mean(campo > 0.5))


def correr(mapa, eventos, campos, seed=0, pose_inicial=(0.0, 0.0, 0.0), inicio_real=(0.0, 0.0), serie=False, **overrides):
    params = dict(DEFAULTS)
    params.update(overrides)
    sigma = params.pop('sigma')
    if sigma not in campos:
        campos[sigma] = campo_verosimilitud(mapa, sigma)
    # El ajuste al mapa se mide siempre con el mismo campo (sigma 0.2) para comparar
    if 0.2 not in campos:
        campos[0.2] = campo_verosimilitud(mapa, 0.2)
    np.random.seed(seed)
    f = crear_filtro(params, campos[sigma])
    juez = crear_filtro(params, campos[0.2])

    N = int(params['num_particles'])
    x0, y0, th0 = pose_inicial
    f.particles = np.column_stack([np.random.normal(x0, params['init_std_xy'], N),
                                   np.random.normal(y0, params['init_std_xy'], N),
                                   normalize_angle(np.random.normal(th0, params['init_std_theta'], N))])
    f.weights = np.full(N, 1.0 / N)
    f.moved_since_scan = True

    ajuste_filtro, ajuste_odom, desvios, filas = [], [], [], []
    ultimo, odom_actual, odom_inicial, t0 = None, None, None, eventos[0][0]
    for t, tipo, dato in eventos:
        if tipo == 'odom':
            if ultimo is not None:
                f.motion_update(ultimo, dato)
            else:
                odom_inicial = dato
            ultimo = odom_actual = dato
        elif odom_actual is not None:
            f.scan_callback(dato)
            est = f.estimate_pose()
            # Pose segun la odometria cruda, llevada al mismo origen que la pose inicial
            dx, dy = odom_actual[0] - odom_inicial[0], odom_actual[1] - odom_inicial[1]
            c, s = math.cos(th0 - odom_inicial[2]), math.sin(th0 - odom_inicial[2])
            odo = (x0 + c * dx - s * dy, y0 + s * dx + c * dy, th0 + odom_actual[2] - odom_inicial[2])
            ajuste_filtro.append(ajuste_al_mapa(juez, est, dato))
            ajuste_odom.append(ajuste_al_mapa(juez, odo, dato))
            desvios.append(float(np.sqrt(np.mean(np.var(f.particles[:, :2], axis=0)))))
            if serie:
                filas.append(((t - t0) / 1e9, est[0], est[1], odo[0], odo[1], ajuste_filtro[-1], ajuste_odom[-1], desvios[-1]))

    est = f.estimate_pose()
    r = dict(
        cierre_filtro=math.hypot(est[0] - inicio_real[0], est[1] - inicio_real[1]),
        cierre_odom=math.hypot(odo[0] - inicio_real[0], odo[1] - inicio_real[1]),
        ajuste_inicio=float(np.mean(ajuste_filtro[:10])),
        ajuste_filtro=float(np.mean(ajuste_filtro)), ajuste_filtro_min10=float(np.percentile(ajuste_filtro, 10)),
        ajuste_odom=float(np.mean(ajuste_odom)), desvio_medio=float(np.mean(desvios)),
        desvio_max=float(np.max(desvios)), pose_final=est,
    )
    if serie:
        r['serie'] = filas
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--csv', help='guarda la serie temporal de la semilla 0')
    for k, v in DEFAULTS.items():
        ap.add_argument('--' + k.replace('_', '-'), type=type(v), default=v)
    args = ap.parse_args()
    mapa, eventos, campos = cargar_mapa(MAPA), leer_bag(args.bag), {}
    params = {k: getattr(args, k) for k in DEFAULTS}
    res = [correr(mapa, eventos, campos, seed=s, serie=(s == 0 and args.csv is not None), **params)
           for s in range(args.seeds)]
    for s, r in enumerate(res):
        print(f"semilla {s}: cierre filtro {r['cierre_filtro']:.2f} m (odometria {r['cierre_odom']:.2f} m) | "
              f"ajuste al mapa filtro {100 * r['ajuste_filtro']:.0f}% (peor 10%: {100 * r['ajuste_filtro_min10']:.0f}%) "
              f"vs odometria {100 * r['ajuste_odom']:.0f}% | desvio nube {100 * r['desvio_medio']:.0f} cm (max {100 * r['desvio_max']:.0f})")
    if args.csv:
        with open(args.csv, 'w', newline='') as fcsv:
            w = csv.writer(fcsv)
            w.writerow(['t_s', 'x_filtro', 'y_filtro', 'x_odom', 'y_odom', 'ajuste_filtro', 'ajuste_odom', 'desvio_m'])
            w.writerows(np.round(np.array(res[0]['serie']), 4).tolist())


if __name__ == '__main__':
    main()
