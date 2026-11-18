#!/usr/bin/env python3
"""Pruebas de rastreo, exploracion y aproximacion sobre el mapa del escenario
'huecos' (cafe + pared con hueco de 0,30 m en y = -3)."""
import math
import os
import sys
import time

import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, ".."))
sys.path.insert(0, os.path.join(AQUI, "..", "..", "tpf_nav"))
from tpf_nav.nav_core import Mapa, mascara_poligonos  # noqa: E402
from tpf_conos.mision_core import Explorador, Rastreador, en_campo_de_vision  # noqa: E402
from tpf_conos.tools.mapa_escenario import leer_pgm  # noqa: E402


def cargar(nombre="mapa_cafe_huecos"):
    ruta = os.path.join(AQUI, "..", "maps", nombre + ".yaml")
    info = yaml.safe_load(open(ruta))
    img = leer_pgm(os.path.join(os.path.dirname(ruta), info["image"]))[::-1]
    datos = np.where(img < 50, 100, np.where(img > 250, 0, -1))
    return Mapa(datos.ravel(), img.shape[1], img.shape[0], info["resolution"],
                info["origin"][0], info["origin"][1])


MAPA = cargar()


def test_rastreador_confirma_y_descarta():
    r = Rastreador(min_obs=3, min_lapso=0.8, max_fallos=3)
    for k in range(3):
        r.agregar(k * 0.5, 1.0 + 0.05 * k, 2.0, 0.1, 2.0)
    assert len(r.pendientes()) == 1
    # Falso positivo aislado: se borra con evidencia negativa.
    fp = r.agregar(0.0, 5.0, 5.0, 0.3, 3.0)
    for _ in range(3):
        r.no_vistas(set(), lambda h: True)
    assert fp not in r.hipotesis and len(r.pendientes()) == 1
    # Un rojo visto en un solo cuadro (aunque muchas veces) no se confirma.
    h = None
    for _ in range(5):
        h = r.agregar(10.0, -3.0, 0.0, 0.1, 1.0)
    assert h.estado == "candidato"


def test_pared_bloquea_vista_pero_hueco_no():
    e = Explorador(MAPA)
    assert not e.linea_de_vista(-2.0, -1.0, -2.0, -4.0)          # pared llena
    assert e.linea_de_vista(0.3, -1.5, 0.3, -3.9)                # por el hueco


def test_aproximacion_rodea_la_pared():
    e = Explorador(MAPA)
    pts = e.puntos_de_aproximacion(0.30, -3.90, 0.0, 0.0)
    assert pts, "sin puntos de aproximacion"
    x, y, yaw = pts[0]
    assert y < -3.2, f"el punto elegido deberia estar del lado del cono: {pts[0]}"
    dist = e.distancias(0.0, 0.0)
    f, c = MAPA.mundo_a_celda(x, y)
    camino = dist[int(f), int(c)]
    assert camino > 6.0, f"deberia rodear por el este, camino {camino:.1f} m"
    assert abs(math.atan2(-3.9 - y, 0.3 - x) - yaw) < 1e-6


def test_exploracion_avanza_y_termina():
    e = Explorador(MAPA, rango=3.0)
    x, y = 0.0, 0.0
    t0 = time.time()
    e.marcar_vistos(x, y, 0.0, 2 * math.pi)
    puntos = 0
    while puntos < 60:
        vp = e.siguiente_punto(x, y)
        if vp is None:
            break
        x, y = vp[0], vp[1]
        e.marcar_vistos(x, y, 0.0, 2 * math.pi)
        puntos += 1
    cob = e.fraccion_vista()
    print(f"   exploracion simulada: {puntos} puntos, cobertura {cob:.0%}, "
          f"{time.time() - t0:.1f} s de calculo")
    assert vp is None and cob > 0.85


def test_zona_prohibida_sin_candidatos_ni_aproximacion():
    # Una zona prohibida alrededor del origen: no quedan candidatos de
    # exploracion adentro y los puntos de aproximacion a un cono pegado a la
    # zona quedan afuera; la linea de vista no cambia (la camara ve a traves).
    zona = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    prohibido = mascara_poligonos(MAPA, [zona], margen=0.35)
    e = Explorador(MAPA, prohibido=prohibido)
    for f, c in e.candidatos:
        x, y = MAPA.celda_a_mundo(f, c)
        assert not (abs(x) < 1.0 and abs(y) < 1.0), (x, y)
    pts = e.puntos_de_aproximacion(1.2, 0.0, 3.0, 2.0)
    assert pts and all(not prohibido[MAPA.mundo_a_celda(x, y)] for x, y, _ in pts)
    assert e.linea_de_vista(-0.5, 0.0, 0.5, 0.0) == Explorador(MAPA).linea_de_vista(-0.5, 0.0, 0.5, 0.0)


def test_campo_de_vision():
    assert en_campo_de_vision((0, 0, 0), (2, 0.5), 1.2, 3.0)
    assert not en_campo_de_vision((0, 0, 0), (2, 2.0), 1.2, 3.0)
    assert not en_campo_de_vision((0, 0, 0), (-2, 0), 1.2, 3.0)


if __name__ == "__main__":
    for nombre, f in list(globals().items()):
        if nombre.startswith("test_"):
            f()
            print("OK", nombre)
