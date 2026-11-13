#!/usr/bin/env python3
"""Punto 3.3: viabilidad del mapa para navegacion. A* entre puntos arbitrarios del mapa exportado.
Uso: python3 nav_eval.py [ruta.yaml] [--pares 100] [--radio 0.30]"""
import argparse, json, math, os, sys, time
import numpy as np
from scipy import ndimage
import astar_map as A, mapa_io, runner

RADIO_ROBOT, MARGEN = 0.22, 0.08          # de tpf_nav/config/nav.yaml (robot_radius, safety_margin)


def evaluar(occ, ox, oy, res, ref, n_pares=100, radio=RADIO_ROBOT+MARGEN, seed=0, min_sep=2.0, guardar_paths=False):
    rng = np.random.default_rng(seed)
    libre, dist = A.espacio_libre(occ, res, radio)
    extra = A.costo_proximidad(dist, res)
    lab, ncomp = ndimage.label(libre, structure=np.ones((3, 3)))
    tam = ndimage.sum(libre, lab, range(1, ncomp+1)) if ncomp else np.array([0])
    out = dict(res=res, radio_inflado=radio, celdas_libres_inflado=int(libre.sum()), componentes=int(ncomp),
               pct_en_componente_mayor=float(100*tam.max()/max(1, libre.sum())))
    # Referencia: mapa del bag (desconocido = bloqueado) en su propio marco
    Rocc = ref['data'] == 100
    dref = ndimage.distance_transform_edt(~Rocc)*ref['res']
    libre_ref, _ = A.espacio_libre(np.where(ref['data'] == 100, 100, np.where(ref['data'] == 0, 0, -1)).astype(np.int8), ref['res'], radio)
    # muestrear pares en la componente mayor (o en todo lo libre) separados >= min_sep
    mayor = lab == (1+int(np.argmax(tam))) if ncomp else libre
    cand = np.argwhere(libre)                                  # "puntos arbitrarios": cualquier celda libre-segura
    pares, res_pares = [], []
    t_plan = []
    intentos = 0
    while len(pares) < n_pares and intentos < 20*n_pares:
        intentos += 1
        i, j = cand[rng.integers(len(cand))], cand[rng.integers(len(cand))]
        if math.hypot(*(i-j))*res < min_sep: continue
        pares.append((tuple(int(v) for v in i), tuple(int(v) for v in j)))
    ok = 0; ratios = []; min_clear = []; inseguros = 0; fallos = []; paths = []; ratios_ref = []
    for ini, fin in pares:
        t0 = time.time(); p = A.astar(libre, extra, ini, fin); t_plan.append(time.time()-t0)
        if p is None:
            fallos.append((ini, fin)); continue
        ok += 1; L = A.largo(p, res); D = math.hypot(fin[0]-ini[0], fin[1]-ini[1])*res
        ratios.append(L/D)
        # seguridad contra el mapa de referencia: distancia minima de la ruta a un muro REAL
        xs = np.array([A.celda_a_mundo(c, ox, oy, res) for c in p[::2]])
        rc = np.floor((xs[:, 1]-ref['oy'])/ref['res']).astype(int); cc = np.floor((xs[:, 0]-ref['ox'])/ref['res']).astype(int)
        inb = (rc >= 0) & (rc < ref['h']) & (cc >= 0) & (cc < ref['w'])
        mc = float(dref[rc[inb], cc[inb]].min()) if inb.any() else float('nan')
        min_clear.append(mc)
        if mc < RADIO_ROBOT: inseguros += 1
        if guardar_paths: paths.append(p)
    out.update(pares=len(pares), exitosos=ok, tasa_exito_pct=100*ok/max(1, len(pares)),
               largo_ruta_sobre_recta_medio=float(np.mean(ratios)) if ratios else None,
               despeje_minimo_real_m_medio=float(np.nanmean(min_clear)) if min_clear else None,
               despeje_minimo_real_m_min=float(np.nanmin(min_clear)) if min_clear else None,
               rutas_con_choque_real=int(inseguros), t_plan_ms_medio=1000*float(np.mean(t_plan)), t_plan_ms_max=1000*float(np.max(t_plan)))
    # Comparacion con A* sobre el mapa de referencia, mismos extremos (los validos en ambos mapas)
    comp = []; 
    for (ini, fin) in pares[:min(len(pares), 40)]:
        a = [A.celda_a_mundo(c, ox, oy, res) for c in (ini, fin)]
        rr = [A.mundo_a_celda(x, y, ref['ox'], ref['oy'], ref['res']) for x, y in a]
        if all(0 <= r[0] < ref['h'] and 0 <= r[1] < ref['w'] and libre_ref[r] for r in rr):
            pr = A.astar(libre_ref, A.costo_proximidad(ndimage.distance_transform_edt(libre_ref | True)*0+1, ref['res'], 0, 1), rr[0], rr[1])
            ps = A.astar(libre, extra, ini, fin)
            if pr is not None and ps is not None: comp.append(A.largo(ps, res)/A.largo(pr, ref['res']))
            elif pr is not None and ps is None: comp.append(float('inf'))
    out['largo_slam_sobre_largo_ref_medio'] = float(np.mean([c for c in comp if np.isfinite(c)])) if comp else None
    out['pares_comparados_con_ref'] = len(comp); out['pares_alcanzables_ref_pero_no_slam'] = int(sum(1 for c in comp if not np.isfinite(c)))
    # Fidelidad del espacio navegable: libre-inflado de la referencia (en zona vista) vs el del SLAM
    rr_, cc_ = np.mgrid[0:ref['h'], 0:ref['w']]
    wx = ref['ox']+(cc_+0.5)*ref['res']; wy = ref['oy']+(rr_+0.5)*ref['res']
    sr = np.floor((wy-oy)/res).astype(int); sc = np.floor((wx-ox)/res).astype(int)
    inb = (sr >= 0) & (sr < occ.shape[0]) & (sc >= 0) & (sc < occ.shape[1])
    slam_lib = np.zeros_like(libre_ref); slam_lib[inb] = libre[sr[inb], sc[inb]]
    visto = np.zeros_like(libre_ref); visto[inb] = (occ[sr[inb], sc[inb]] != -1)
    base = libre_ref & visto
    out['navegable_ref_en_zona_vista_celdas'] = int(base.sum())
    out['navegable_ref_recuperado_pct'] = float(100*(base & slam_lib).sum()/max(1, base.sum()))
    out['navegable_slam_fuera_de_ref_pct'] = float(100*(slam_lib & ~libre_ref).sum()/max(1, slam_lib.sum()))
    out['_paths'] = paths; out['_pares'] = pares; out['_libre'] = libre; out['_fallos'] = fallos
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('yaml', nargs='?', default=os.path.join(os.path.dirname(__file__), '..', '..', 'tpf_slam', 'maps', 'mapa_bag_sim_2.yaml'))
    ap.add_argument('--pares', type=int, default=100); ap.add_argument('--radio', type=float, default=RADIO_ROBOT+MARGEN)
    a = ap.parse_args()
    occ, ox, oy, res = mapa_io.leer(a.yaml); ref = runner.cargar()['map']
    o = evaluar(occ, ox, oy, res, ref, n_pares=a.pares, radio=a.radio)
    print(json.dumps({k: v for k, v in o.items() if not k.startswith('_')}, indent=1))
