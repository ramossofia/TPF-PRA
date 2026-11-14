"""Compara un mapa exportado (yaml+pgm) contra los muros reales del mundo de Gazebo (cajas de colision
de custom_cafe y de las mesas, cortadas a la altura del LIDAR). Mismas metricas que el Resumen (tolerancia 10 cm)."""
import re, sys, os, yaml, numpy as np
import xml.etree.ElementTree as ET
from scipy import ndimage
CM = "/Users/luciadefrancesco/Desktop/Robótica/TPF-PRA/custom_map"
H = 0.15  # altura de corte (m, mundo): por encima de la base de las mesas (0.04), por debajo de todo lo demas
RES = 0.05; OX = OY = -15.0; N = 600
def cajas(sdf, off):
    out = []
    for c in ET.parse(sdf).getroot().iter("collision"):
        b = c.find("geometry/box")
        if b is None: continue
        sx, sy, sz = map(float, b.find("size").text.split())
        p = c.find("pose"); px, py, pz = map(float, p.text.split()[:3]) if p is not None else (0, 0, 0)
        x, y, z = px + off[0], py + off[1], pz + off[2]
        if z - sz / 2 <= H <= z + sz / 2 and c.get("name") != "main_floor":
            out.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return out
B = cajas(f"{CM}/models/custom_cafe/model.sdf", (0, 0, -0.1898))
for tx, ty in [(0.5, -1.6), (2.4, -5.5), (-1.5, -5.5), (2.4, -9), (-1.5, -9)]:
    B += cajas(f"{CM}/models/custom_cafe_table/model.sdf", (tx, ty, 0))
ref = np.zeros((N, N), bool)   # fila 0 = y minima
xs = OX + (np.arange(N) + 0.5) * RES
for x0, x1, y0, y1 in B:
    cx = (xs >= x0 - RES / 2) & (xs <= x1 + RES / 2); cy = (xs >= y0 - RES / 2) & (xs <= y1 + RES / 2)
    ref[np.ix_(cy, cx)] = True
# muro "visible": celdas de referencia adyacentes al interior del edificio alcanzable desde (0,0)
interior = ~ref
caja_edif = np.zeros_like(ref); r0, r1 = int((-10.9 - OY) / RES), int((12.3 - OY) / RES); c0, c1 = int((-4.96 - OX) / RES), int((4.18 - OX) / RES)
caja_edif[r0:r1, c0:c1] = True
lab, _ = ndimage.label(interior & caja_edif)
alcanz = lab == lab[int((0 - OY) / RES), int((0 - OX) / RES)]
visible = ref & ndimage.binary_dilation(alcanz)
dist_ref = ndimage.distance_transform_edt(~ref) * RES
def cargar(ym):
    c = yaml.safe_load(open(ym)); d = open(os.path.join(os.path.dirname(ym), c["image"]), "rb").read()
    m = re.match(rb"P5\s+(?:#.*\n)?\s*(\d+)\s+(\d+)\s+(\d+)\s", d); w, h, _ = map(int, m.groups())
    img = np.frombuffer(d[m.end():m.end() + w * h], np.uint8).reshape(h, w)[::-1]
    p = (255 - img.astype(float)) / 255
    return p > c["occupied_thresh"], p < c["free_thresh"], c["resolution"], c["origin"][:2]
def a_ref(mask, res, org):
    """reproyecta celdas del mapa a la grilla de referencia (vecino mas cercano por centros)."""
    out = np.zeros((N, N), bool); rr, cc = np.nonzero(mask)
    x = org[0] + (cc + 0.5) * res; y = org[1] + (rr + 0.5) * res
    k = max(1, int(round(res / RES)))
    for dy in range(k):
        for dx in range(k):
            ci = ((x - res / 2 + (dx + 0.5) * RES - OX) / RES).astype(int); ri = ((y - res / 2 + (dy + 0.5) * RES - OY) / RES).astype(int)
            ok = (ci >= 0) & (ci < N) & (ri >= 0) & (ri < N); out[ri[ok], ci[ok]] = True
    return out
TOL = 0.10
print("| Mapa | celdas ocupadas | precisión [%] | recall muro visible [%] | celdas fantasma | blobs fantasma (≥8 celdas) | dist. mediana a muro [cm] | p95 [cm] | interior libre cubierto [%] |")
print("|---|---|---|---|---|---|---|---|---|")
for ym in sys.argv[1:]:
    occ, free, res, org = cargar(ym)
    o = a_ref(occ, res, org); f = a_ref(free, res, org)
    d = dist_ref[o]
    prec = 100 * (d <= TOL).mean()
    dist_map = ndimage.distance_transform_edt(~o) * RES
    rec = 100 * (dist_map[visible] <= TOL).mean()
    fant = o & (dist_ref > TOL); lab, n = ndimage.label(fant, structure=np.ones((3, 3)))
    sizes = ndimage.sum(fant, lab, range(1, n + 1)) if n else np.array([])
    interior_libre = alcanz & (dist_ref > 0.15)
    cob = 100 * (f & interior_libre).sum() / interior_libre.sum()
    print(f"| {os.path.basename(ym)} | {o.sum()} | {prec:.1f} | {rec:.1f} | {fant.sum()} | {(sizes >= 8).sum()} | {100*np.median(d):.1f} | {100*np.percentile(d,95):.1f} | {cob:.1f} |")
print(f"\n(referencia: {len(B)} cajas de colisión cortadas a z={H} m; muro visible = {visible.sum()} celdas)")
