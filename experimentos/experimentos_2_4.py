#!/usr/bin/env python3
"""
Experimentos de las preguntas 1, 2, 3 y 5 del punto 2.4 (EKF).
Uso: pixi run -e classic python "<carpeta TP>/experimentos/experimentos_2_4.py" [BAG]
"""

import csv
import math
import os
import sys

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from evaluar_ekf import correr, leer_bag  # noqa: E402

OFFSET = (0.4, -0.3, math.radians(15.0))  # error en la pose inicial (50 cm y 15 grados)
OFFSET_GRANDE = (1.2, -0.9, math.radians(30.0))  # 1.5 m y 30 grados

ENCABEZADO = ('| {} | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | '
              'desvio (cm) | NEES | descartadas |\n|---|---|---|---|---|---|---|---|---|')


def fila(nombre, r):
    conv = 'nunca' if math.isnan(r['t_convergencia']) else f"{r['t_convergencia']:.1f}"
    return (f"| {nombre} | {100 * r['error_medio']:.1f} | {100 * r['error_p95']:.1f} | "
            f"{100 * r['error_max']:.1f} | {'si' if r['perdido'] else 'no'} | {conv} | "
            f"{100 * r['desvio_medio']:.1f} | {r['nees_medio']:.2f} | {r['descartados']} |")


def main():
    bag = sys.argv[1] if len(sys.argv) > 1 else os.path.join(AQUI, 'bag_ekf_1')
    landmarks, eventos, verdad = leer_bag(bag)
    out = [f'# Resultados del punto 2.4 ({os.path.basename(bag)}, FOV 180 salvo que se indique)\n']

    def seccion(titulo, nota, col, filas):
        out.append(f'\n## {titulo}\n\n{nota}\n\n' + ENCABEZADO.format(col))
        print(out[-1], flush=True)
        for nombre, kw in filas:
            out.append(fila(nombre, correr(landmarks, eventos, verdad, **kw)))
            print(out[-1], flush=True)

    # Pregunta 1: covarianza inicial
    for off, txt in (((0.0, 0.0, 0.0), 'pose inicial exacta'), (OFFSET, 'pose inicial con error de 50 cm y 15 grados'),
                     (OFFSET_GRANDE, 'pose inicial con error de 1.5 m y 30 grados')):
        seccion(f'Pregunta 1: covarianza inicial ({txt})', 'Desvio en theta proporcional (10 grados cada 0.5 m).',
                'desvio inicial xy (m)',
                [(f'{d}', dict(init_std_xy=d, init_std_theta=math.radians(20.0 * d), fov=180.0, init_offset=off))
                 for d in (0.01, 0.05, 0.2, 0.5, 1.0, 3.0)])

    # Pregunta 2: ruido del modelo de movimiento Q
    seccion('Pregunta 2: ruido del modelo de movimiento Q = diag(q, q, q)',
            'Pose inicial exacta. La consigna usa q = 0.02.', 'q',
            [(f'{q}', dict(q_x=q, q_y=q, q_theta=q, fov=180.0))
             for q in (0.00001, 0.0001, 0.001, 0.005, 0.02, 0.1, 0.5)])

    # Pregunta 3: campo de vision
    seccion('Pregunta 3: campo de vision (FOV) del sensor de landmarks',
            'Pose inicial exacta.', 'FOV (grados)',
            [(f'{fov:.0f}', dict(fov=fov)) for fov in (30.0, 60.0, 90.0, 120.0, 180.0, 270.0, 360.0)])

    # Pregunta 5: comportamiento segun la cantidad de landmarks visibles
    r = correr(landmarks, eventos, verdad, fov=180.0, serie=True)
    serie = np.array(r['serie'])
    with open(os.path.join(AQUI, 'serie_ekf_fov180.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'x_real', 'y_real', 'error_m', 'desvio_m', 'landmarks_visibles'])
        w.writerows(np.round(serie, 4).tolist())
    out.append('\n## Pregunta 5: error segun la cantidad de landmarks visibles (FOV 180)\n\n'
               '| landmarks visibles | % del tiempo | error medio (cm) | p95 (cm) | desvio medio (cm) |\n|---|---|---|---|---|')
    for a, b in ((0, 1), (1, 2), (2, 4), (4, 7), (7, 100)):
        m = (serie[:, 5] >= a) & (serie[:, 5] < b)
        if m.any():
            out.append(f"| {a if b == a + 1 else f'{a} a {b - 1}' if b < 100 else f'{a} o mas'} | "
                       f"{100 * m.mean():.0f} | {100 * serie[m, 3].mean():.1f} | "
                       f"{100 * np.percentile(serie[m, 3], 95):.1f} | {100 * serie[m, 4].mean():.1f} |")
    # Tramos de al menos 2 s con menos de 2 landmarks visibles
    pocos = serie[:, 5] < 2
    out.append('\nTramos de al menos 2 s con menos de 2 landmarks visibles:\n\n'
               '| desde (s) | hasta (s) | zona (x, y) real | error max (cm) | desvio max (cm) |\n|---|---|---|---|---|')
    i = 0
    while i < len(serie):
        if pocos[i]:
            j = i
            while j + 1 < len(serie) and pocos[j + 1]:
                j += 1
            if serie[j, 0] - serie[i, 0] >= 2.0:
                tramo = serie[i:j + 1]
                out.append(f"| {serie[i, 0]:.1f} | {serie[j, 0]:.1f} | ({tramo[:, 1].mean():.1f}, {tramo[:, 2].mean():.1f}) | "
                           f"{100 * tramo[:, 3].max():.1f} | {100 * tramo[:, 4].max():.1f} |")
            i = j + 1
        else:
            i += 1
    print('\n'.join(out[out.index(next(x for x in out if x.startswith('\n## Pregunta 5'))):]))

    with open(os.path.join(AQUI, 'resultados_2_4.md'), 'w') as f:
        f.write('\n'.join(out) + '\n')
    print('\nTablas en experimentos/resultados_2_4.md y serie en experimentos/serie_ekf_fov180.csv')


if __name__ == '__main__':
    main()
