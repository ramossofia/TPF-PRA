#!/usr/bin/env python3
"""Cola de experimentos de la Parte A (reanudable: saltea lo que ya esta en resultados.jsonl).
Uso: python3 run_all.py [grupo ...]    (sin argumentos corre todo)"""
import sys, traceback
import exp_lib
from exp_lib import ejecutar

NO_MATCH = dict(match_refinements=0)          # sin hill climbing: el peso es solo la verosimilitud (FastSLAM vainilla)
JOBS = []


def J(nombre, grupo, seeds=None, **kw):
    if seeds is None: seeds = (0,) if grupo.startswith(('G7', 'G8')) else (0, 1)
    for s in seeds:
        JOBS.append((grupo, nombre, s, kw))


# G1: referencia
J('base', 'G1_base', seeds=(0, 1, 2), save=True)
# G2: atribucion de error (Q4)
J('solo_odom', 'G2_error', seeds=(0,), save=True, num_particles=1, alpha_scale=0.0, min_match_beams=10**6)
J('odom_perfecta', 'G2_error', odom='truth', save=True)
J('ruido_rango_0.03', 'G2_error', range_noise=0.03)
J('ruido_rango_0.10', 'G2_error', range_noise=0.10, save=True)
J('odom_ruidosa', 'G2_error', odom=dict(yaw_bias=0.0, ruido_xy=0.01, ruido_yaw=0.03), save=True)
# G3: ablaciones sobre el filtro vainilla (informe 4.1)
J('vainilla_N30', 'G3_ablacion', save=True, likelihood_exponent=1.0, **NO_MATCH)
J('sin_matching', 'G3_ablacion', save=True, **NO_MATCH)
J('sin_templado', 'G3_ablacion', likelihood_exponent=1.0)
J('actualiza_cada_scan', 'G3_ablacion', seeds=(0,), linear_update=0.0, angular_update=0.0)
# G4: tamano de grilla (Q6)
J('res_0.10', 'G4_grilla', save=True, resolution=0.10)
J('res_0.20', 'G4_grilla', save=True, resolution=0.20)
J('res_0.025', 'G4_grilla', seeds=(0,), save=True, resolution=0.025)
J('res_0.20_sigma0.20', 'G4_grilla', seeds=(0,), resolution=0.20, sigma_hit=0.20)
# G5: velocidad (Q3): scan_stride=k equivale a recorrer k veces mas rapido
for k in (2, 3, 5, 8):
    J(f'velocidad_x{k}', 'G5_velocidad', save=True, scan_stride=k)
# G6: revisita (Q5)
for b in (0.02, 0.05):
    J(f'revisita_deriva{b}', 'G6_revisita', odom=dict(yaw_bias=b, ruido_xy=0.003), save=True)
    J(f'revisita_deriva{b}_vainilla', 'G6_revisita', odom=dict(yaw_bias=b, ruido_xy=0.003), likelihood_exponent=1.0, **NO_MATCH)
# G7: sensibilidad (Q1, Q2), una variable por vez
for v in (0.03, 0.05, 0.15, 0.30): J(f'sigma_hit={v}', 'G7_sens', sigma_hit=v)
for v in (0.05, 0.5, 1.0): J(f'likelihood_exponent={v}', 'G7_sens', likelihood_exponent=v)
for v in (0.0, 0.5, 2.0, 4.0): J(f'alpha_scale={v}', 'G7_sens', alpha_scale=v)
for v in (0.05, 0.2, 0.4): J(f'update={v}', 'G7_sens', linear_update=v, angular_update=v)
for v in (3.0, 4.5): J(f'match_window={v}', 'G7_sens', match_window=v)
for v in (2,): J(f'match_refinements={v}', 'G7_sens', match_refinements=v)
for v in (0.1, 0.9): J(f'resample_threshold={v}', 'G7_sens', resample_threshold=v)
for lo, lf in ((0.4, -0.2), (1.2, -0.7)): J(f'l_occ={lo}_l_free={lf}', 'G7_sens', l_occ=lo, l_free=lf)
for v in (3.0, 12.0): J(f'max_map_range={v}', 'G7_sens', max_map_range=v, save=(v == 12.0))
# G8: computo (Q7) + particulas (Q1)
for n in (5, 10): J(f'num_particles={n}', 'G8_computo', num_particles=n)
J('num_particles=60', 'G8_computo', num_particles=60)
for v in (2, 3): J(f'map_beam_step={v}', 'G8_computo', map_beam_step=v)
J('num_particles=100', 'G8_computo', seeds=(0,), num_particles=100)

if __name__ == '__main__':
    sel = set(sys.argv[1:])
    for grupo, nombre, s, kw in JOBS:
        if sel and grupo.split('_')[0] not in sel and grupo not in sel: continue
        try:
            ejecutar(nombre, seed=s, grupo=grupo, **kw)
        except Exception:
            print('FALLO', nombre, s, flush=True); traceback.print_exc()
    print('FIN', flush=True)
