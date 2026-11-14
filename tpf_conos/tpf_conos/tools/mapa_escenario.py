#!/usr/bin/env python3
"""Dibuja las paredes de un escenario sobre un mapa PGM/YAML de map_saver.

Equivale a haber mapeado el lugar con esas paredes ya puestas: el mapa queda
con la pared y su hueco, y los conos NO se dibujan (son lo que hay que buscar).

Uso:
  python3 mapa_escenario.py <mapa_base.yaml> <escenario.yaml> <salida_sin_extension>
"""
import math
import os
import sys

import numpy as np
import yaml


def leer_pgm(ruta):
    with open(ruta, "rb") as f:
        datos = f.read()
    partes, i = [], 0
    while len(partes) < 4:
        while datos[i:i + 1].isspace():
            i += 1
        if datos[i:i + 1] == b"#":
            while datos[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not datos[j:j + 1].isspace():
            j += 1
        partes.append(datos[i:j])
        i = j
    ancho, alto = int(partes[1]), int(partes[2])
    return np.frombuffer(datos[i + 1:i + 1 + ancho * alto], np.uint8).reshape(alto, ancho).copy()


def escribir_pgm(ruta, img):
    with open(ruta, "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.tobytes())


def dibujar(img, info, segmentos, espesor):
    """Marca ocupada cada celda cuyo centro cae dentro del rectangulo de la
    pared (largo exacto del segmento, sin extender las puntas: el hueco entre
    dos segmentos queda del ancho indicado)."""
    res = info["resolution"]
    ox, oy = info["origin"][:2]
    alto, ancho = img.shape
    cols, filas = np.meshgrid(np.arange(ancho), np.arange(alto))
    xc = ox + (cols + 0.5) * res
    yc = oy + (alto - 1 - filas + 0.5) * res
    for x0, y0, x1, y1 in segmentos:
        largo = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / largo, (y1 - y0) / largo
        a = (xc - x0) * ux + (yc - y0) * uy          # a lo largo
        b = -(xc - x0) * uy + (yc - y0) * ux         # perpendicular
        img[(a >= 0) & (a <= largo) & (np.abs(b) <= max(espesor / 2, res / 2))] = 0
    return img


def main():
    base, esc, salida = sys.argv[1:4]
    info = yaml.safe_load(open(base))
    pgm = os.path.join(os.path.dirname(os.path.abspath(base)), info["image"])
    e = yaml.safe_load(open(esc))
    par = e.get("paredes", {}) or {}
    img = dibujar(leer_pgm(pgm), info, par.get("segmentos", []), float(par.get("espesor", 0.1)))
    escribir_pgm(salida + ".pgm", img)
    info = dict(info, image=os.path.basename(salida) + ".pgm")
    with open(salida + ".yaml", "w") as f:
        yaml.safe_dump(info, f, sort_keys=False)
    print(f"{salida}.pgm/.yaml: {len(par.get('segmentos', []))} paredes agregadas")


if __name__ == "__main__":
    main()
