#!/usr/bin/env python3
"""Tanda extra: 5 semillas más de la config base (3..7) para estudiar la variabilidad entre semillas
y un criterio de selección de mapa que NO use la verdad de terreno (ver seleccion_mapa.py)."""
import traceback
from exp_lib import ejecutar
for s in (3, 4, 5, 6, 7):
    try: ejecutar('base', seed=s, grupo='G1_base', save=True)
    except Exception: traceback.print_exc()
print('FIN_EXTRA', flush=True)
