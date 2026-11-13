#!/usr/bin/env python3
"""
Experimentos de las preguntas 1, 2 y 3 del punto 1.7.
Uso: pixi run -e classic python "<carpeta TP>/experimentos/experimentos_1_7.py" [BAG]
"""

import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from evaluar_filtro import correr, leer_bag, resumen  # noqa: E402

SEMILLAS = 5
# Error en la pose inicial (50 cm y 20 grados)
OFFSET = (0.4, -0.3, math.radians(20.0))
# Caso dificil (1 m y 40 grados)
OFFSET_GRANDE = (0.8, -0.6, math.radians(40.0))


def evaluar(datos, campos, offset=(0.0, 0.0, 0.0), **params):
    mapa, eventos, verdad = datos
    n_scans = sum(1 for e in eventos if e[1] == 'scan')
    t0 = time.time()
    res = [correr(mapa, eventos, verdad, campos, seed=s, init_offset=offset, **params)
           for s in range(SEMILLAS)]
    r = resumen(res)
    r['ms_por_scan'] = 1000.0 * (time.time() - t0) / (SEMILLAS * n_scans)
    return r


def fila(nombre, r):
    conv = 'nunca' if math.isnan(r['t_convergencia']) else f"{r['t_convergencia']:.1f}"
    return (f"| {nombre} | {100 * r['error_medio']:.1f} | {100 * r['error_p95']:.1f} | "
            f"{r['perdido']}/{r['corridas']} | {conv} | {r['no_converge']}/{r['corridas']} | "
            f"{100 * r['desvio_medio']:.1f} | {r['ms_por_scan']:.1f} |")


ENCABEZADO = ("| {} | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | "
              "desvio nube (cm) | ms/scan |\n"
              "|---|---|---|---|---|---|---|---|")


def main():
    bag = sys.argv[1] if len(sys.argv) > 1 else os.path.join(AQUI, 'bag_sim_2')
    datos = leer_bag(bag)
    campos = {}
    salida = [f'# Resultados del punto 1.7 ({os.path.basename(bag)}, {SEMILLAS} semillas por fila)\n']

    def seccion(titulo, nota, col, filas):
        salida.append(f'\n## {titulo}\n\n{nota}\n\n' + ENCABEZADO.format(col))
        for nombre, kw in filas:
            r = evaluar(datos, campos, **kw)
            salida.append(fila(nombre, r))
            print(salida[-1], flush=True)

    # Pregunta 1: sigma del campo de verosimilitud
    for off, txt in (((0.0, 0.0, 0.0), 'pose inicial exacta'),
                     (OFFSET, 'pose inicial con error de 50 cm y 20 grados')):
        seccion(f'Pregunta 1: sigma del campo ({txt})', 'Resto de los parametros por defecto.',
                'sigma (m)',
                [(f'{s}', dict(sigma=s, offset=off)) for s in (0.05, 0.1, 0.2, 0.5, 1.0, 2.0)])

    # Pregunta 2: dispersion inicial
    for n in (100, 1000):
        seccion(f'Pregunta 2: dispersion inicial con {n} particulas',
                'Pose inicial con error de 50 cm y 20 grados. Dispersion en theta proporcional '
                '(20 grados cada 0.5 m).',
                'desvio inicial xy (m)',
                [(f'{d}', dict(init_std_xy=d, init_std_theta=math.radians(40.0 * d),
                               num_particles=n, offset=OFFSET))
                 for d in (0.05, 0.1, 0.25, 0.5, 1.0, 2.0)])

    # Pregunta 3: cantidad de particulas
    seccion('Pregunta 3: cantidad de particulas',
            'Pose inicial con error de 50 cm y 20 grados, dispersion inicial 0.5 m / 20 grados.',
            'particulas',
            [(f'{n}', dict(num_particles=n, offset=OFFSET))
             for n in (5, 10, 25, 50, 100, 250, 500, 1000, 2000)])
    seccion('Pregunta 3: cantidad de particulas, caso dificil',
            'Pose inicial con error de 1 m y 40 grados, dispersion inicial 1 m / 40 grados '
            '(la nube tiene que cubrir un area 4 veces mayor).',
            'particulas',
            [(f'{n}', dict(num_particles=n, offset=OFFSET_GRANDE, init_std_xy=1.0,
                           init_std_theta=math.radians(40.0)))
             for n in (25, 50, 100, 250, 500, 1000, 2000, 4000)])

    with open(os.path.join(AQUI, 'resultados_1_7.md'), 'w') as f:
        f.write('\n'.join(salida) + '\n')
    print('\nTablas guardadas en experimentos/resultados_1_7.md')


if __name__ == '__main__':
    main()
