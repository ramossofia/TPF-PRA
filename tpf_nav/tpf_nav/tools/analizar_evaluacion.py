#!/usr/bin/env python3
"""Calcula metricas reproducibles a partir del CSV de registrar_evaluacion.

Uso: analizar_evaluacion corrida.csv [corrida2.csv ...]
Reporta RMSE, mediana y p95 del error XY, error angular, offset constante
(para detectar origenes de mapa/mundo desalineados), tiempo de planificacion,
distancia minima del LIDAR, estados visitados, tiempo total y llegada.
"""
import argparse
import csv
import json
import math
import statistics

from tpf_nav.tools.metricas import offset_constante, resumen_error


def _f(r, campo):
    try:
        v = float(r[campo])
        return v if math.isfinite(v) else None
    except (ValueError, KeyError, TypeError):
        return None


def analizar(ruta):
    with open(ruta, newline="", encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    xy = [v for v in (_f(r, "error_xy_m") for r in filas) if v is not None]
    yaw = [v for v in (_f(r, "error_yaw_rad") for r in filas) if v is not None]
    tplan = [v for v in (_f(r, "tiempo_plan_s") for r in filas) if v is not None]
    lmin = [v for v in (_f(r, "laser_min_m") for r in filas) if v is not None]
    est, gt = [], []
    for r in filas:
        v = [_f(r, k) for k in ("x_est", "y_est", "x_gt", "y_gt")]
        if None not in v:
            est.append((v[0], v[1]))
            gt.append((v[2], v[3]))
    estados = {}
    for r in filas:
        e = r.get("estado", "")
        if e:
            estados[e] = estados.get(e, 0) + 1
    t = [v for v in (_f(r, "stamp_sec") for r in filas) if v is not None]
    off = offset_constante(est, gt)
    sin_off = [math.hypot(g[0]-e[0]-off[0], g[1]-e[1]-off[1])
               for e, g in zip(est, gt)] if est else []
    ultimo = filas[-1].get("estado", "") if filas else ""
    return {
        "archivo": ruta, "muestras_csv": len(filas),
        "muestras_con_ground_truth": len(xy),
        "error_xy_m": resumen_error(xy),
        "error_yaw_rad": resumen_error(yaw),
        "offset_constante_xy_m": list(off),
        "rmse_xy_sin_offset_m": resumen_error(sin_off)["rmse"],
        "tiempo_planificacion_mediana_s": statistics.median(tplan) if tplan else None,
        "distancia_lidar_minima_m": min(lmin) if lmin else None,
        "duracion_s": (t[-1]-t[0]) if len(t) > 1 else None,
        "estado_final": ultimo,
        "llego_al_objetivo": ultimo == "OBJETIVO_ALCANZADO",
        "conteo_estados": estados}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_path", nargs="+")
    args = parser.parse_args()
    for ruta in args.csv_path:
        print(json.dumps(analizar(ruta), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
