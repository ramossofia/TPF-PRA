#!/usr/bin/env python3
"""Ajuste de umbrales del detector sobre imagenes guardadas (PNG/JPG).

Dos modos:
  ajustar_hsv <carpeta> --ventana      sliders de OpenCV; se ve la mascara y
                                       las detecciones; teclas n/p = imagen
                                       siguiente/anterior, q = salir e imprimir
                                       los parametros en formato YAML.
  ajustar_hsv <carpeta> --evaluar etiquetas.csv
        etiquetas.csv: archivo,conos_rojos   (ej: 1700000.png,1)
        Imprime falsos positivos y negativos por imagen con los parametros
        actuales (sirve para la pregunta 1 de la consigna).
"""
import argparse
import csv
import glob
import os
from dataclasses import asdict

import cv2
import numpy as np

from tpf_conos.vision import Intrinsecos, ParamsVision, detectar_conos, mascara_hsv

DESLIZABLES = [("rojo_h_bajo_max", 30), ("rojo_h_alto_min", 179), ("s_min", 255),
               ("v_min", 255), ("naranja_h_max", 40), ("area_min_px", 500)]


def cargar_params(yaml_path):
    p = ParamsVision()
    if yaml_path:
        import yaml
        d = yaml.safe_load(open(yaml_path))
        d = d.get("detector_conos", d).get("ros__parameters", d)
        for k, v in d.items():
            if k.startswith("v_") and hasattr(p, k[2:]):
                setattr(p, k[2:], type(getattr(p, k[2:]))(v))
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("carpeta")
    ap.add_argument("--params", default="", help="conos_real.yaml para partir de ahi")
    ap.add_argument("--fov", type=float, default=1.2)
    ap.add_argument("--ventana", action="store_true")
    ap.add_argument("--evaluar", default="")
    a = ap.parse_args()
    archivos = sorted(glob.glob(os.path.join(a.carpeta, "*.png")) +
                      glob.glob(os.path.join(a.carpeta, "*.jpg")))
    if not archivos:
        raise SystemExit("no hay imagenes")
    p = cargar_params(a.params)

    if a.evaluar:
        reales = {r[0]: int(r[1]) for r in csv.reader(open(a.evaluar)) if r and not r[0].startswith("#")}
        fp = fn = tp = 0
        for ruta in archivos:
            nombre = os.path.basename(ruta)
            if nombre not in reales:
                continue
            img = cv2.imread(ruta)
            intr = Intrinsecos.desde_fov(img.shape[1], img.shape[0], a.fov)
            n = len(detectar_conos(img, intr, p))
            r = reales[nombre]
            tp += min(n, r)
            fp += max(0, n - r)
            fn += max(0, r - n)
            if n != r:
                print(f"{nombre}: detectados {n}, reales {r}")
        print(f"VP={tp} FP={fp} FN={fn}  precision={tp / max(1, tp + fp):.2f} "
              f"recall={tp / max(1, tp + fn):.2f}")
        return

    cv2.namedWindow("ajuste", cv2.WINDOW_NORMAL)
    for nombre, maximo in DESLIZABLES:
        cv2.createTrackbar(nombre, "ajuste", int(getattr(p, nombre)), maximo, lambda _: None)
    i = 0
    while True:
        for nombre, _ in DESLIZABLES:
            setattr(p, nombre, cv2.getTrackbarPos(nombre, "ajuste"))
        img = cv2.imread(archivos[i])
        intr = Intrinsecos.desde_fov(img.shape[1], img.shape[0], a.fov)
        _, dbg = detectar_conos(img, intr, p, devolver_debug=True)
        rojo, naranja = mascara_hsv(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), p)
        masc = np.zeros_like(img)
        masc[rojo] = (0, 0, 255)
        masc[naranja] = (0, 140, 255)
        cv2.putText(dbg, f"{i + 1}/{len(archivos)} {os.path.basename(archivos[i])}", (5, 15),
                    cv2.FONT_HERSHEY_PLAIN, 1.0, (255, 255, 255), 1)
        cv2.imshow("ajuste", np.hstack([dbg, masc]))
        k = cv2.waitKey(100) & 0xFF
        if k == ord("q"):
            break
        if k == ord("n"):
            i = (i + 1) % len(archivos)
        if k == ord("p"):
            i = (i - 1) % len(archivos)
    cv2.destroyAllWindows()
    print("# pegar en config/conos_real.yaml (detector_conos):")
    for k, v in asdict(p).items():
        print(f"    v_{k}: {v}")


if __name__ == "__main__":
    main()
