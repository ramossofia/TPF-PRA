#!/usr/bin/env python3
"""
Error de la odometria cruda y barridos de los parametros del filtro.
Uso: pixi run -e classic python "<carpeta TP>/experimentos/ajuste_parametros.py" [BAG]
"""

import math
import os
import sys
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from evaluar_filtro import correr, leer_bag, resumen  # noqa: E402
from tp_parcial.particles import normalize_angle  # noqa: E402

SEMILLAS = 4
OFFSET = (0.4, -0.3, math.radians(15.0))  # error en la pose inicial
ALPHAS_BASE = dict(alpha1=0.2300, alpha2=0.0012, alpha3=0.0044, alpha4=0.4300, alpha5=0.033, alpha6=0.6383)  # TP2


def error_odometria(eventos, verdad):
    """Compara cada tramo de ~1 s de /calc_odom con el movimiento verdadero."""
    odom = [(t, d) for t, k, d in eventos if k == 'odom']

    def verdad_en(t):
        return verdad[max(0, np.searchsorted(verdad[:, 0], t) - 1), 1:]

    def incremento(p, q):  # movimiento de p a q expresado en la terna de p
        dx, dy = q[0] - p[0], q[1] - p[1]
        c, s = math.cos(p[2]), math.sin(p[2])
        return c * dx + s * dy, -s * dx + c * dy, normalize_angle(q[2] - p[2])

    filas = []
    for (t0, a), (t1, b) in zip(odom[:-10:10], odom[10::10]):
        filas.append(incremento(a, b) + incremento(verdad_en(t0), verdad_en(t1)))
    r = np.array(filas)
    tr_o, tr_v = np.hypot(r[:, 0], r[:, 1]), np.hypot(r[:, 3], r[:, 4])
    mov, rot = tr_v > 0.01, np.abs(r[:, 5]) > 0.02
    (t_ini, o_ini), (t_fin, o_fin) = odom[0], odom[-1]
    v_ini, v_fin = verdad_en(t_ini), verdad_en(t_fin)
    deriva = math.hypot((o_fin[0] - o_ini[0]) - (v_fin[0] - v_ini[0]),
                        (o_fin[1] - o_ini[1]) - (v_fin[1] - v_ini[1]))
    return [
        '| medida | valor |', '|---|---|',
        f'| recorrido real | {tr_v.sum():.1f} m, {np.degrees(np.abs(r[:, 5]).sum()):.0f} grados de giro |',
        f'| error de traslacion por tramo (media) | {100 * np.mean(np.abs(tr_o[mov] - tr_v[mov]) / tr_v[mov]):.0f}% del avance |',
        f'| error de rotacion por tramo (media) | {100 * np.mean(np.abs(r[rot, 2] - r[rot, 5]) / np.abs(r[rot, 5])):.0f}% del giro |',
        f'| deriva acumulada al final | {deriva:.2f} m, '
        f'{abs(math.degrees(normalize_angle((o_fin[2] - o_ini[2]) - (v_fin[2] - v_ini[2])))):.0f} grados |',
    ]


def main():
    bag = sys.argv[1] if len(sys.argv) > 1 else os.path.join(AQUI, 'bag_sim_2')
    mapa, eventos, verdad = leer_bag(bag)
    campos = {}
    out = [f'# Ajuste de parametros del filtro ({os.path.basename(bag)}, {SEMILLAS} semillas por fila)\n',
           '## Error de la odometria cruda (/calc_odom) contra la verdad (/odom), tramos de ~1 s\n']
    out += error_odometria(eventos, verdad)
    print('\n'.join(out), flush=True)

    def tabla(titulo, nota, col, filas):
        out.append(f'\n## {titulo}\n\n{nota}\n\n| {col} | init exacta: error medio (cm) | p95 (cm) | perdidas | '
                   f'desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |\n'
                   '|---|---|---|---|---|---|---|---|---|')
        print(out[-1], flush=True)
        for nombre, kw in filas:
            t0 = time.time()
            a = resumen([correr(mapa, eventos, verdad, campos, seed=s, **kw) for s in range(SEMILLAS)])
            b = resumen([correr(mapa, eventos, verdad, campos, seed=s, init_offset=OFFSET, **kw)
                         for s in range(SEMILLAS)])
            n_scans = sum(1 for e in eventos if e[1] == 'scan')
            ms = 1000 * (time.time() - t0) / (2 * SEMILLAS * n_scans)
            out.append(f"| {nombre} | {100 * a['error_medio']:.1f} | {100 * a['error_p95']:.1f} | "
                       f"{a['perdido']}/{a['corridas']} | {100 * a['desvio_medio']:.1f} | "
                       f"{100 * b['error_medio']:.1f} | {100 * b['error_p95']:.1f} | "
                       f"{b['perdido']}/{b['corridas']} | {ms:.1f} |")
            print(out[-1], flush=True)

    # Ruido de movimiento y templado del sensor
    filas = []
    for esc in (0.25, 0.5, 1, 2, 4):
        for ex in (1.0, 0.5, 0.2, 0.1, 0.05, 0.02):
            kw = {k: v * esc for k, v in ALPHAS_BASE.items()}
            filas.append((f'alpha x{esc}, exponente {ex}', dict(likelihood_exponent=ex, **kw)))
    tabla('Ruido de movimiento (alpha x escala) y templado del sensor (likelihood_exponent)',
          'alpha x1 = valores del modelo holonomico del TP2 (0.23, 0.0012, 0.0044, 0.43, 0.033, 0.6383).',
          'configuracion', filas)

    tabla('Ruido traslacional por giro (alpha7, termino del modelo de clase)',
          'Se suma alpha7 * dtheta^2 a las varianzas de x e y. Elegido: 0 (desactivado).',
          'alpha7', [(f'{a}', dict(alpha7=a)) for a in (0.0, 0.001, 0.01, 0.05)])

    tabla('Rayos usados (beam_step)', 'El LIDAR da 1080 rayos; se usa 1 de cada beam_step. Elegido: 10.',
          'beam_step', [(f'{b} ({1080 // b} rayos)', dict(beam_step=b)) for b in (1, 3, 10, 30, 90)])

    tabla('Probabilidad de lectura aleatoria (z_rand, con z_hit = 1 - z_rand)', 'Elegido: 0.1.',
          'z_rand', [(f'{z}', dict(z_rand=z, z_hit=1.0 - z)) for z in (0.01, 0.05, 0.1, 0.2, 0.4)])

    tabla('Umbral de resampleo (se resamplea si N_eff < umbral * N)',
          '1.0 equivale a resamplear en cada scan. Elegido: 0.5.',
          'resample_threshold', [(f'{u}', dict(resample_threshold=u)) for u in (0.1, 0.3, 0.5, 0.8, 1.0)])

    with open(os.path.join(AQUI, 'resultados_ajuste.md'), 'w') as f:
        f.write('\n'.join(out) + '\n')
    print('\nTablas guardadas en experimentos/resultados_ajuste.md')


if __name__ == '__main__':
    main()
