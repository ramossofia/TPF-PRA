#!/usr/bin/env python3
"""Pruebas del detector con imagenes sinteticas (conos dibujados con la misma
geometria pinhole que usa el detector)."""
import math
import os
import sys

import numpy as np
import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from tpf_conos.vision import (Intrinsecos, ParamsVision, camara_a_base,  # noqa: E402
                              detectar_conos, refinar_con_lidar)

INTR = Intrinsecos.desde_fov(424, 240, 1.5184)
P = ParamsVision()


def fondo():
    img = np.full((240, 424, 3), (150, 150, 150), np.uint8)       # pared gris
    img[int(INTR.cy):, :] = (90, 110, 120)                       # piso
    return img


def dibujar_cono(img, x, y, color_bgr, franja=True, altura=0.30, base=0.20):
    """Cono en (x adelante, y izquierda) respecto de la camara."""
    u = INTR.cx - INTR.fx * y / x
    v_pie = INTR.cy + INTR.fy * P.altura_camara / x
    h = INTR.fy * altura / x
    w = INTR.fx * base / x
    pts = np.array([[u - w / 2, v_pie], [u + w / 2, v_pie], [u, v_pie - h]], np.int32)
    cv2.fillPoly(img, [pts], color_bgr)
    if franja:
        v = int(v_pie - 0.55 * h)
        cv2.line(img, (int(u - w / 4), v), (int(u + w / 4), v), (255, 255, 255),
                 max(1, int(0.08 * h)))
    return img


def test_rojo_distancia_y_rumbo():
    for x, y in [(1.0, 0.0), (1.5, 0.4), (2.5, -0.6), (3.5, 0.5)]:
        img = dibujar_cono(fondo(), x, y, (0, 0, 210))
        dets = detectar_conos(img, INTR, P)
        assert len(dets) == 1, (x, y, len(dets))
        d = dets[0]
        px, py = d.punto_camara()
        assert abs(px - x) < 0.12 * x, (x, px, d.metodo, d.estimaciones)
        assert abs(py - y) < 0.1, (y, py)


def test_rojo_en_sombra():
    img = dibujar_cono(fondo(), 2.0, 0.0, (25, 25, 120))
    assert len(detectar_conos(img, INTR, P)) == 1


def test_naranja_y_azul_rechazados():
    for color in [(0, 120, 255), (0, 70, 160), (200, 80, 20), (40, 180, 40)]:
        img = dibujar_cono(fondo(), 1.5, 0.0, color)
        assert detectar_conos(img, INTR, P) == [], color


def test_naranja_con_sombra_roja_rechazado():
    # Cono naranja cuya parte baja en sombra cae en la banda roja.
    img = dibujar_cono(fondo(), 1.5, 0.0, (0, 110, 240), franja=False)
    v_pie = int(INTR.cy + INTR.fy * P.altura_camara / 1.5)
    franja = img[v_pie - 8:v_pie + 1]
    sombra = np.all(franja == (0, 110, 240), axis=-1)
    franja[sombra] = (5, 20, 150)
    assert detectar_conos(img, INTR, P) == []


def test_rojo_en_la_pared_rechazado():
    img = fondo()
    cv2.rectangle(img, (200, 30), (225, 80), (0, 0, 210), -1)    # cartel rojo alto
    assert detectar_conos(img, INTR, P) == []


def test_ruido_rechazado():
    rng = np.random.default_rng(0)
    img = fondo()
    for _ in range(60):
        u, v = rng.integers(0, 424), rng.integers(130, 240)
        img[v, u] = (0, 0, 220)
    assert detectar_conos(img, INTR, P) == []


def _pie_y_escala(x):
    return INTR.cy + INTR.fy * P.altura_camara / x, INTR.fy / x     # fila del piso, px/m


def test_objetos_rojos_no_conicos_rechazados():
    """Objetos rojos apoyados en el piso, del mismo alto que un cono (0,30 m)."""
    x, u = 1.8, int(INTR.cx)
    v_pie, k = _pie_y_escala(x)
    h, w = int(0.30 * k), int(0.24 * k)
    casos = {}
    img = fondo()                                                    # mochila (elipse)
    cv2.ellipse(img, (u, int(v_pie - h / 2)), (w // 2, h // 2), 0, 0, 360, (0, 0, 210), -1)
    casos["mochila"] = img
    img = fondo()                                                    # silla de frente
    cv2.rectangle(img, (u - w // 2, int(v_pie - h)), (u + w // 2, int(v_pie - 0.45 * h)), (0, 0, 210), -1)
    cv2.rectangle(img, (u - w // 2, int(v_pie - 0.45 * h)), (u - w // 2 + 4, int(v_pie)), (0, 0, 210), -1)
    cv2.rectangle(img, (u + w // 2 - 4, int(v_pie - 0.45 * h)), (u + w // 2, int(v_pie)), (0, 0, 210), -1)
    casos["silla"] = img
    img = fondo()                                                    # triangulo invertido
    pts = np.array([[u - w // 2, v_pie - h], [u + w // 2, v_pie - h], [u, v_pie]], np.int32)
    cv2.fillPoly(img, [pts], (0, 0, 210))
    casos["triangulo invertido"] = img
    img = fondo()                                                    # caja con una franja blanca
    cv2.rectangle(img, (u - w // 2, int(v_pie - h)), (u + w // 2, int(v_pie)), (0, 0, 210), -1)
    cv2.line(img, (u - w // 2, int(v_pie - h / 2)), (u + w // 2, int(v_pie - h / 2)), (255, 255, 255), 3)
    casos["caja"] = img
    for nombre, img in casos.items():
        assert detectar_conos(img, INTR, P) == [], nombre


def test_cono_con_base_cuadrada_sigue_detectado():
    for x in (0.8, 1.5, 3.0):
        img = dibujar_cono(fondo(), x, 0.0, (0, 0, 210))
        v_pie, k = _pie_y_escala(x)
        u = int(INTR.cx)
        cv2.rectangle(img, (int(u - 0.14 * k), int(v_pie - 0.03 * k)), (int(u + 0.14 * k), int(v_pie)),
                      (0, 0, 210), -1)
        assert len(detectar_conos(img, INTR, P)) == 1, x


def test_profundidad_tiene_prioridad():
    img = dibujar_cono(fondo(), 2.0, 0.0, (0, 0, 210))
    prof = np.full((240, 424), 2.0, np.float32)
    det = detectar_conos(img, INTR, P, profundidad=prof)[0]
    assert det.metodo == "profundidad" and abs(det.distancia - 2.0) < 1e-6


def test_dos_conos_rojo_y_naranja():
    img = dibujar_cono(fondo(), 2.0, 0.6, (0, 0, 210))
    img = dibujar_cono(img, 2.0, -0.6, (0, 120, 255))
    dets = detectar_conos(img, INTR, P)
    assert len(dets) == 1 and dets[0].rumbo > 0


def test_lidar_refina():
    # Laser montado al reves (yaw pi) como en el robot.
    laser = (0.04, 0.0, math.pi)
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    ranges = np.full(720, 5.0)
    # Cono real a 1.8 m al frente => en el laser esta en angulo pi.
    i = np.argmin(np.abs(((angles - math.pi) + math.pi) % (2 * math.pi) - math.pi))
    ranges[i] = 1.76
    p = refinar_con_lidar((2.1, 0.0), ranges, angles, laser, math.radians(4))
    assert p is not None and abs(p[0] - 1.80) < 0.03, p
    assert refinar_con_lidar((3.5, 0.0), ranges, angles, laser, math.radians(4)) is None


def test_camara_a_base():
    x, y = camara_a_base((1.0, 0.0), (0.105, 0.0, 0.0))
    assert abs(x - 1.105) < 1e-9 and abs(y) < 1e-9


if __name__ == "__main__":
    for nombre, f in list(globals().items()):
        if nombre.startswith("test_"):
            f()
            print("OK", nombre)
