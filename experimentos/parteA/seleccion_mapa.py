#!/usr/bin/env python3
"""Criterio de selección del mapa final SIN verdad de terreno (variabilidad entre semillas).
Se comparan criterios que solo usan el propio mapa o el acuerdo entre corridas, y se verifica cuánto
correlacionan con la precisión real (que sí usa la referencia, solo para validar el criterio).
Uso: python3 seleccion_mapa.py"""
import glob, json, os, re
import numpy as np
from scipy import ndimage
from scipy.stats import spearmanr
from analizar import R, por_nombre, AQUI

def cargar_mapas():
    M = {}
    for r in por_nombre('base'):
        p = os.path.join(AQUI, 'grillas', f"base_s{r['seed']}.npz")
        if os.path.exists(p): z = np.load(p); M[r['seed']] = (z['occ'] == 100, r)
    return M

def f1_acuerdo(a, b, tol=2):
    da, db = ndimage.distance_transform_edt(~a), ndimage.distance_transform_edt(~b)
    p = (a & (db <= tol)).sum()/max(1, a.sum()); q = (b & (da <= tol)).sum()/max(1, b.sum())
    return 2*p*q/max(1e-9, p+q)

M = cargar_mapas(); S = sorted(M)
filas = []
for s in S:
    o, r = M[s]
    lab, n = ndimage.label(o, structure=np.ones((3, 3))); sz = ndimage.sum(o, lab, range(1, n+1))
    vec = ndimage.convolve(o.astype(int), np.ones((3, 3), int), mode='constant') - 1
    gruesas = float(((vec >= 5) & o).sum()/max(1, o.sum()))
    acuerdo = float(np.mean([f1_acuerdo(o, M[t][0]) for t in S if t != s]))
    filas.append(dict(seed=s, occ_celdas=int(o.sum()), blobs_chicos=int((sz < 8).sum()), frac_celdas_gruesas=gruesas, acuerdo_con_otras_corridas_F1=acuerdo,
                      neff_medio=r['neff_medio'], resampleos=r['resampleos'], precision_real=r['precision_pct'], recall_real=r['recall_pct'], fantasmas_real=r['fantasma_celdas'], ate_cm=100*r['ate_pos_medio']))
out = dict(filas=filas, spearman_vs_precision_real={})
if len(filas) >= 4:
    pr = [f['precision_real'] for f in filas]
    for k in ('occ_celdas', 'blobs_chicos', 'frac_celdas_gruesas', 'acuerdo_con_otras_corridas_F1', 'neff_medio', 'resampleos'):
        rho, p = spearmanr([f[k] for f in filas], pr); out['spearman_vs_precision_real'][k] = dict(rho=float(rho), p=float(p))
elegida = max(filas, key=lambda f: f['acuerdo_con_otras_corridas_F1']) if filas else None
out['elegida_por_acuerdo'] = elegida['seed'] if elegida else None
out['mejor_real_por_precision'] = max(filas, key=lambda f: f['precision_real'])['seed'] if filas else None
json.dump(out, open(os.path.join(AQUI, 'resultados', 'seleccion_mapa.json'), 'w'), indent=1)
print(json.dumps(out, indent=1))
