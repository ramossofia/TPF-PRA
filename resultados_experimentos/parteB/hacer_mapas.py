"""Variantes de mapa_cafe con errores controlados (preguntas 7 y 12)."""
import re, sys
import numpy as np
from scipy import ndimage
SRC = "/Users/luciadefrancesco/Desktop/Robótica/TPF-PRA/tpf_slam/maps/mapa_cafe.pgm"
OUT = sys.argv[1]
d = open(SRC, "rb").read()
m = re.match(rb"P5\s+(?:#.*\n)?\s*(\d+)\s+(\d+)\s+(\d+)\s", d)
w, h, _ = map(int, m.groups())
img = np.frombuffer(d[m.end():], np.uint8).reshape(h, w).copy()
OX, OY, RES = -15.0, -15.0, 0.05
def rc(x, y):
    return h - 1 - int((y - OY) / RES), int((x - OX) / RES)
def guardar(nombre, im, res=RES, origen=(OX, OY)):
    with open(f"{OUT}/{nombre}.pgm", "wb") as f:
        f.write(f"P5\n{im.shape[1]} {im.shape[0]}\n255\n".encode()); f.write(im.astype(np.uint8).tobytes())
    with open(f"{OUT}/{nombre}.yaml", "w") as f:
        f.write(f"image: {nombre}.pgm\nmode: trinary\nresolution: {res}\norigin: [{origen[0]}, {origen[1]}, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
LIBRE, OCUP = 254, 0
# a) pared este borrada entre y=-10.8 y y=-2 (como si el SLAM no la hubiera visto)
a = img.copy()
r0, c0 = rc(3.9, -2.0); r1, c1 = rc(4.6, -10.6)
zona = a[r0:r1, c0:c1]; zona[zona < 50] = LIBRE
guardar("cafe_sin_pared_este", a)
# b) obstaculo fantasma 1x1 m en el medio del salon (esta en el mapa, no en el mundo)
b = img.copy()
r0, c0 = rc(0.0, -3.5); r1, c1 = rc(1.0, -4.5)
b[r0:r1, c0:c1] = OCUP
guardar("cafe_obstaculo_fantasma", b)
# c) mapa rotado 2 grados alrededor del origen (deformacion global)
c = ndimage.rotate(img, 2.0, reshape=False, order=0, cval=205)
guardar("cafe_rotado_2g", c)
# d) ruido: puntos ocupados espurios aislados en zona libre (mapa sucio)
rng = np.random.default_rng(0)
dd = img.copy(); libres = np.argwhere(dd >= 250)
sel = libres[rng.choice(len(libres), 60, replace=False)]
dd[sel[:, 0], sel[:, 1]] = OCUP
guardar("cafe_ruido_60pts", dd)
# e) resolucion 0.10 m (ocupado si cualquier subcelda lo es)
blk = img.reshape(h // 2, 2, w // 2, 2).transpose(0, 2, 1, 3).reshape(h // 2, w // 2, 4)
e = np.where((blk < 50).any(-1), OCUP, np.where((blk >= 250).all(-1), LIBRE, 205))
guardar("cafe_res10cm", e, res=0.10)
# f) resolucion 0.20 m
blk = img.reshape(h // 4, 4, w // 4, 4).transpose(0, 2, 1, 3).reshape(h // 4, w // 4, 16)
f = np.where((blk < 50).any(-1), OCUP, np.where((blk >= 250).sum(-1) >= 8, LIBRE, 205))
guardar("cafe_res20cm", f, res=0.20)
print("ok")
