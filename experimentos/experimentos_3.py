#!/usr/bin/env python3
"""
Seccion 3: filtro de particulas con el rosbag del robot real y barrido de parametros.
Uso: pixi run -e classic python "<carpeta TP>/experimentos/experimentos_3.py" BAG
"""

import math
import os
import sys

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from evaluar_real import MAPA, cargar_mapa, correr, leer_bag  # noqa: E402

SEMILLAS = 3
ENCABEZADO = ('| {} | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |\n'
              '|---|---|---|---|---|---|')


def main():
    bag = sys.argv[1]
    mapa, eventos, campos = cargar_mapa(MAPA), leer_bag(bag), {}
    out = [f'# Resultados de la seccion 3 ({os.path.basename(bag)}, {SEMILLAS} semillas por fila)\n',
           'Sin pose verdadera. Cierre = distancia entre la pose final y la inicial (el robot vuelve cerca '
           'del inicio). Ajuste al mapa = fraccion de puntos del LIDAR que caen sobre una pared del mapa '
           'con la pose estimada.\n']

    def seccion(titulo, col, filas):
        out.append(f'\n## {titulo}\n\n' + ENCABEZADO.format(col))
        print(out[-1], flush=True)
        for nombre, kw in filas:
            res = [correr(mapa, eventos, campos, seed=s, **kw) for s in range(SEMILLAS)]
            m = {k: np.mean([r[k] for r in res]) for k in res[0] if k != 'pose_final'}
            out.append(f"| {nombre} | {m['cierre_filtro']:.2f} | {100 * m['ajuste_filtro']:.0f}% | "
                       f"{100 * m['ajuste_filtro_min10']:.0f}% | {100 * m['desvio_medio']:.0f} | {100 * m['desvio_max']:.0f} |")
            print(out[-1], flush=True)

    r = correr(mapa, eventos, campos)
    out.append(f"\n## Referencia: odometria cruda\n\nCierre {r['cierre_odom']:.2f} m, ajuste al mapa "
               f"{100 * r['ajuste_odom']:.0f}%.")
    print(out[-1], flush=True)

    seccion('Configuracion de la simulacion (sin cambios)', 'configuracion', [('por defecto', {})])
    seccion('Sigma del campo de verosimilitud', 'sigma (m)',
            [(f'{s}', dict(sigma=s)) for s in (0.05, 0.1, 0.2, 0.35, 0.5, 1.0)])
    seccion('Cantidad de particulas', 'particulas',
            [(f'{n}', dict(num_particles=n)) for n in (50, 100, 250, 500, 1000, 2000)])
    base = dict(alpha1=0.2300, alpha2=0.0012, alpha3=0.0044, alpha4=0.4300, alpha5=0.033, alpha6=0.6383)
    seccion('Ruido de movimiento (alpha del TP2 x escala)', 'escala',
            [(f'x{e}', {k: v * e for k, v in base.items()}) for e in (0.1, 0.25, 1, 4)])
    seccion('Templado del sensor', 'likelihood_exponent',
            [(f'{x}', dict(likelihood_exponent=x)) for x in (0.02, 0.05, 0.2, 1.0)])
    seccion('Pose inicial marcada con error (dispersion inicial 0.5 m y 20 grados)', 'pose inicial (x, y, theta)',
            [(f'({x}, {y}, {d} grados)', dict(pose_inicial=(x, y, math.radians(d))))
             for x, y, d in ((0.3, -0.3, 10), (0.5, 0.5, 20), (1.0, 0.0, 30))])

    with open(os.path.join(AQUI, 'resultados_3.md'), 'w') as f:
        f.write('\n'.join(out) + '\n')
    print('\nTablas en experimentos/resultados_3.md')


if __name__ == '__main__':
    main()
