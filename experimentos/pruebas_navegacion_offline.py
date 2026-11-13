#!/usr/bin/env python3

import math
import os
import sys
import time
import types

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from scipy import ndimage

AQUI = os.path.dirname(os.path.abspath(__file__))
TP = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(TP, 'path_planning'))
sys.path.insert(0, os.path.join(TP, 'path_following'))
from evaluar_filtro import leer_bag  # noqa: E402
from path_following.pure_pursuit_node import PurePursuitNode  # noqa: E402
from path_planning.path_planner_node import PathPlanner  # noqa: E402

N_PARES = 15
CERO = Time()


def ns(**kw):
    return types.SimpleNamespace(**kw)


class Mundo:
    """Mapa del cafe y distancia de cada celda a la pared mas cercana."""

    def __init__(self, mapa):
        self.mapa, info = mapa, mapa.info
        self.res, self.ox, self.oy = info.resolution, info.origin.position.x, info.origin.position.y
        raw = np.array(mapa.data).reshape(info.height, info.width)
        self.dist = ndimage.distance_transform_edt(~((raw >= 40) | (raw < 0))) * self.res  # [fila, col]

    def distancia(self, x, y):
        c, f = int((x - self.ox) / self.res), int((y - self.oy) / self.res)
        if 0 <= f < self.dist.shape[0] and 0 <= c < self.dist.shape[1]:
            return self.dist[f, c]
        return 0.0

    def pares_al_azar(self, n, seed=0, separacion=2.0, libre=0.45):
        rng = np.random.default_rng(seed)
        filas, cols = np.nonzero(self.dist > libre)
        pares = []
        while len(pares) < n:
            i, j = rng.integers(len(filas), size=2)
            a = (self.ox + (cols[i] + 0.5) * self.res, self.oy + (filas[i] + 0.5) * self.res)
            b = (self.ox + (cols[j] + 0.5) * self.res, self.oy + (filas[j] + 0.5) * self.res)
            if math.dist(a, b) > separacion:
                pares.append((a, b))
        return pares


def planificar(mundo, inicio, meta, robot_radius):
    """Corre PathPlanner.plan (robot_radius=0 equivale al planner original)."""
    salida = []
    f = ns(map=mundo.mapa, robot_radius=robot_radius, safety_distance=0.4,
           safety_cost=0.35 if robot_radius > 0 else 0.0,
           path_pub=ns(publish=salida.append),
           get_logger=lambda: ns(info=lambda *a: None, warn=lambda *a: None),
           get_clock=lambda: ns(now=lambda: ns(to_msg=lambda: CERO)))
    for m in ('world_to_map', 'map_to_world', 'occupancy_grid_to_array', 'plan'):
        setattr(f, m, types.MethodType(getattr(PathPlanner, m), f))
    f.odom = ns(pose=ns(pose=ns(position=ns(x=inicio[0], y=inicio[1]))))
    t0 = time.time()
    f.plan(ns(pose=ns(position=ns(x=meta[0], y=meta[1]))))
    return (salida[0].poses if salida else None), time.time() - t0


def recorrido(poses):
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    largo = sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:]))
    muestras = [(a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]))
                for a, b in zip(pts[:-1], pts[1:]) for s in np.linspace(0, 1, 40)]
    return largo, muestras


def simular_pure_pursuit(mundo, poses, yaw0, arreglos=True, lookahead=0.3, speed=0.2,
                         tolerance=0.15, T=300.0, dt=0.05):
    """Simulacion cinematica con el control_loop del nodo."""
    cmds = []
    f = ns(lookahead_distance=lookahead, target_speed=speed, goal_tolerance=tolerance,
           # Sin arreglos = comportamiento del TP2
           max_heading_error=math.radians(60.0) if arreglos else math.inf,
           rotate_speed=0.6, path_resolution=0.05, last_closest_idx=0,
           cmd_pub=ns(publish=cmds.append), publish_lookahead_marker=lambda p: None)
    f.get_lookahead_point = types.MethodType(PurePursuitNode.get_lookahead_point, f)
    f.current_path = PurePursuitNode.densify_path(f, poses) if arreglos else list(poses)
    _, ref = recorrido(poses)
    ref = np.array(ref)
    x, y = poses[0].pose.position.x, poses[0].pose.position.y
    th, meta = yaw0, poses[-1].pose.position
    desvio_max, libre_min = 0.0, math.inf
    for i in range(int(T / dt)):
        f.current_pose = ns(position=ns(x=x, y=y), orientation=ns(x=0., y=0., z=math.sin(th / 2), w=math.cos(th / 2)))
        cmds.clear()
        PurePursuitNode.control_loop(f)
        if not cmds:
            continue
        c = cmds[0]
        if c.linear.x == 0.0 and c.angular.z == 0.0:
            return dict(llego=True, tiempo=i * dt, error_meta=math.hypot(meta.x - x, meta.y - y),
                        desvio_max=desvio_max, libre_min=libre_min)
        x += c.linear.x * math.cos(th) * dt
        y += c.linear.x * math.sin(th) * dt
        th += c.angular.z * dt
        desvio_max = max(desvio_max, float(np.min(np.hypot(ref[:, 0] - x, ref[:, 1] - y))))
        libre_min = min(libre_min, mundo.distancia(x, y))
    return dict(llego=False, tiempo=T, error_meta=math.hypot(meta.x - x, meta.y - y),
                desvio_max=desvio_max, libre_min=libre_min)


def main():
    mapa, _, _ = leer_bag(os.path.join(AQUI, 'bag_sim_2'))
    mundo = Mundo(mapa)
    pares = mundo.pares_al_azar(N_PARES)
    out = [f'# Pruebas offline de navegacion ({N_PARES} pares inicio/meta al azar, semilla 0)\n']

    # 1) Planner
    out.append('\n## Planner: original vs inflado (robot_radius)\n\n'
               'El robot mide ~0.21 m de radio (chasis + ruedas): un camino a menos de eso de una '
               'pared implica choque.\n\n'
               '| robot_radius (m) | caminos encontrados | distancia minima a pared: media (m) | peor caso (m) | '
               'caminos a < 0.21 m (choque) | largo relativo | tiempo (s) |\n|---|---|---|---|---|---|---|')
    print(out[-1], flush=True)
    largos_base, caminos_elegidos = {}, {}
    for r in (0.0, 0.2, 0.25, 0.3, 0.35, 0.4):
        libres, rel, tiempos, ok = [], [], [], 0
        for k, (a, b) in enumerate(pares):
            poses, dt = planificar(mundo, a, b, r)
            tiempos.append(dt)
            if poses is None:
                continue
            ok += 1
            largo, muestras = recorrido(poses)
            libres.append(min(mundo.distancia(*p) for p in muestras))
            if r == 0.0:
                largos_base[k] = largo
            elif k in largos_base:
                rel.append(largo / largos_base[k])
            if r == 0.3:
                caminos_elegidos[k] = poses
        nombre = f'{r} (original)' if r == 0 else f'{r}'
        out.append(f'| {nombre} | {ok}/{len(pares)} | {np.mean(libres):.2f} | {np.min(libres):.2f} | '
                   f'{sum(d < 0.21 for d in libres)} | {np.mean(rel) if rel else 1.0:.3f} | {np.mean(tiempos):.2f} |')
        print(out[-1], flush=True)

    # 2) Pure pursuit sobre los caminos del planner elegido (robot_radius = 0.3)
    caminos = list(caminos_elegidos.values())
    rng = np.random.default_rng(1)
    yaws = rng.uniform(-math.pi, math.pi, len(caminos))  # orientacion inicial al azar

    def bloque(titulo, nota, col, configs):
        out.append(f'\n## {titulo}\n\n{nota}\n\n| {col} | llego | tiempo medio (s) | error final medio (cm) | '
                   'desvio max. del camino (cm) | distancia minima a pared (m) |\n|---|---|---|---|---|---|')
        print(out[-1], flush=True)
        for nombre, kw in configs:
            res = [simular_pure_pursuit(mundo, c, y0, **kw) for c, y0 in zip(caminos, yaws)]
            ll = [r for r in res if r['llego']]
            out.append(f"| {nombre} | {len(ll)}/{len(res)} | "
                       f"{np.mean([r['tiempo'] for r in ll]) if ll else float('nan'):.1f} | "
                       f"{100 * np.mean([r['error_meta'] for r in ll]) if ll else float('nan'):.1f} | "
                       f"{100 * np.mean([r['desvio_max'] for r in res]):.1f} | "
                       f"{np.min([r['libre_min'] for r in res]):.2f} |")
            print(out[-1], flush=True)

    nota = ('Simulacion cinematica con pose perfecta (aisla el controlador del filtro). '
            'Orientacion inicial al azar. Por defecto: lookahead 0.3 m, velocidad 0.2 m/s, tolerancia 0.15 m.')
    bloque('Pure pursuit: codigo del TP2 vs arreglos', nota, 'version',
           [('TP2 original', dict(arreglos=False)), ('con giro en el lugar + camino densificado', dict())])
    bloque('Pure pursuit: lookahead_distance', nota, 'lookahead (m)',
           [(f'{l}', dict(lookahead=l)) for l in (0.15, 0.3, 0.5, 0.8, 1.2)])
    bloque('Pure pursuit: target_speed', nota + ' OJO: la simulacion cinematica no modela la dinamica '
           '(en Gazebo el robot volco a 0.5 m/s, y a mas velocidad crece el error de /calc_odom).',
           'velocidad (m/s)',
           [(f'{v}', dict(speed=v)) for v in (0.1, 0.2, 0.3, 0.5)])
    bloque('Pure pursuit: goal_tolerance', nota, 'tolerancia (m)',
           [(f'{t}', dict(tolerance=t)) for t in (0.02, 0.05, 0.15, 0.3)])

    with open(os.path.join(AQUI, 'resultados_navegacion_offline.md'), 'w') as f:
        f.write('\n'.join(out) + '\n')
    print('\nTablas guardadas en experimentos/resultados_navegacion_offline.md')


if __name__ == '__main__':
    main()
