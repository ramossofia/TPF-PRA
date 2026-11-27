#!/usr/bin/env python3
"""Robustez de la localizacion en el robot real (20/11, Parte C).

Lee los bags de la manana (no estan en el repo; venian en tpf_lab_20nov_final.tar.gz)
y mide, por corrida, desde que el robot empieza a moverse:
  - giro total: suma de |dtheta| segun /odom y segun la pose del filtro
    (/amcl_pose de tpf_nav),
  - deriva de orientacion de la odometria: cuanto cambio el angulo de map->odom
    (pose del filtro compuesta con la inversa de /odom) entre el inicio y el
    final. Es el error de yaw que acumulo la odometria y que el filtro corrigio.
    (El cambio de la traslacion de map->odom no se reporta: es sobre todo el
    efecto de esa rotacion alrededor del origen de odom, que queda a metros.)
  - velocidad en tramos rectos (ventanas de 1 s con v_cmd > 0,1 y |w_cmd| < 0,15):
    odometria contra filtro,
  - fraccion de rayos explicados: rayos del /scan (< 8 m) cuyo extremo, puesto en
    el mapa con la pose del filtro, cae a menos de 0,15 m de una celda ocupada,
  - pose mejor cercana: para ~40 scans por corrida, la pose a +-0,30 m y +-12 grados
    de la del filtro que mas rayos explica. Si queda cerca y explica casi lo mismo,
    el filtro estaba donde el mapa dice; la parte que ni esa pose explica es de lo
    que el mapa no tiene (personas, sillas, patas finas),
  - cortes del /scan (> 2 s): cuanto se movio el robot durante el corte (/odom)
    y cuanto salto la pose del filtro al volver el scan.

El desvio de la nube no se puede medir: /amcl_pose es un PoseStamped (sin
covarianza) y el topico de incertidumbre de tpf_nav no se grabo.

Sin ROS (decodifica el CDR a mano, como resumen_real.py).

Uso (desde la raiz del repo):
  python3 resultados_experimentos/parteC/real/analisis_filtro.py <carpeta_bags>
Escribe lab3_20nov/filtro.json e imprime una tabla.
"""
import json
import math
import os
import sqlite3
import struct
import sys

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from resumen_real import Cdr, CORRIDAS, DIR, MAPA  # noqa: E402

LASER_X, LASER_YAW = 0.043, math.pi        # TF base_link -> laser_link (notas_lab, dia 1)
TOL_EXPLICADO = 0.15                       # m
RANGO_MAX = 8.0                            # m
CORTE = 2.0                                # s sin /scan = corte


def ang(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def leer(carpeta):
    db = [f for f in os.listdir(carpeta) if f.endswith(".db3")][0]
    con = sqlite3.connect(os.path.join(carpeta, db))
    top = {i: n for i, n in con.execute("select id, name from topics")}
    amcl, odom, scans, cmd = [], [], [], []
    for tid, t, data in con.execute("select topic_id, timestamp, data from messages order by timestamp"):
        n, t = top[tid], t * 1e-9
        if n in ("/amcl_pose", "/odom"):
            c = Cdr(data)
            c.header()
            if n == "/odom":
                c.string()                              # child_frame_id
            x, y, _ = c.f64(3)
            _, _, qz, qw = c.f64(4)
            (amcl if n == "/amcl_pose" else odom).append((t, x, y, 2 * math.atan2(qz, qw)))
        elif n == "/scan":
            c = Cdr(data)
            c.header()
            c._al(4)                                    # el frame_id deja el offset desalineado
            a0, _, inc = struct.unpack_from("<3f", c.d, c.o)
            c.o += 4 * 7                                # 7 float32 hasta ranges
            k = c.u32()
            r = np.frombuffer(c.d, dtype="<f4", count=k, offset=c.o).copy()
            scans.append((t, a0, inc, r))
        elif n == "/cmd_vel":
            cmd.append((t,) + Cdr(data).f64(6)[::5])    # (t, v, w)
    con.close()
    return np.array(amcl), np.array(odom), scans, np.array(cmd)


def cargar_mapa():
    meta = yaml.safe_load(open(MAPA))
    img = np.array(Image.open(os.path.join(os.path.dirname(MAPA), meta["image"])).convert("L"))
    occ = img < (1 - meta["occupied_thresh"]) * 255
    return distance_transform_edt(~occ) * meta["resolution"], meta["resolution"], meta["origin"][:2]


def interp(arr, t):
    """(x, y, th) de arr (columnas t, x, y, th) interpolados en los tiempos t."""
    return (np.interp(t, arr[:, 0], arr[:, 1]), np.interp(t, arr[:, 0], arr[:, 2]),
            np.interp(t, arr[:, 0], np.unwrap(arr[:, 3])))


def fraccion_explicada(scan, pose, mapa):
    dist, res, (ox0, oy0) = mapa
    _, a0, inc, r = scan
    px, py, pth = pose
    ok = np.isfinite(r) & (r > 0.05) & (r < RANGO_MAX)
    if ok.sum() < 20:
        return None
    rr, aa = r[ok], a0 + inc * np.nonzero(ok)[0] + LASER_YAW
    bx, by = LASER_X + rr * np.cos(aa), rr * np.sin(aa)
    wx = px + math.cos(pth) * bx - math.sin(pth) * by
    wy = py + math.sin(pth) * bx + math.cos(pth) * by
    col = ((wx - ox0) / res).astype(int)
    fil = (dist.shape[0] - 1 - (wy - oy0) / res).astype(int)     # fila 0 = arriba de la imagen
    d = np.full(rr.size, np.inf)
    m = (col >= 0) & (col < dist.shape[1]) & (fil >= 0) & (fil < dist.shape[0])
    d[m] = dist[fil[m], col[m]]
    return float(np.mean(d < TOL_EXPLICADO))


def analizar(carpeta, mapa):
    amcl, odom, scans, cmd = leer(carpeta)
    mov = np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2])) > 1e-3
    if not mov.any() or len(amcl) < 10:
        return None
    t0 = odom[1:][mov][0, 0]
    a = amcl[amcl[:, 0] >= t0]
    o = odom[odom[:, 0] >= t0]

    # Giro total y deriva de yaw de la odometria (angulo de map->odom).
    giro_odom = math.degrees(np.abs(ang(np.diff(o[:, 3]))).sum())
    giro_filtro = math.degrees(np.abs(ang(np.diff(a[:, 3]))).sum())
    th_mo = ang(a[:, 3] - interp(odom, a[:, 0])[2])
    deriva_yaw = math.degrees(abs(ang(th_mo[-1] - th_mo[0])))

    # Velocidad en tramos rectos.
    vel = []
    for ti in np.arange(cmd[0, 0], cmd[-1, 0] - 1, 1.0):
        m = (cmd[:, 0] >= ti) & (cmd[:, 0] < ti + 1)
        if m.sum() < 3 or not ((cmd[m, 1] > 0.1).all() and (np.abs(cmd[m, 2]) < 0.15).all()):
            continue
        ox, oy, _ = interp(odom, np.array([ti, ti + 1]))
        ax, ay, _ = interp(amcl, np.array([ti, ti + 1]))
        vel.append((math.hypot(ox[1] - ox[0], oy[1] - oy[0]), math.hypot(ax[1] - ax[0], ay[1] - ay[0])))
    vel = np.array(vel)

    # Fraccion de rayos explicados (uno de cada 3 scans).
    fr = []
    for s in scans[::3]:
        if t0 <= s[0] <= a[-1, 0]:
            f = fraccion_explicada(s, tuple(float(v[0]) for v in interp(a, np.array([s[0]]))), mapa)
            if f is not None:
                fr.append(f)

    # Pose mejor cercana (busqueda en grilla alrededor de la del filtro).
    dxy = np.arange(-0.30, 0.301, 0.05)
    dth = np.radians(np.arange(-12, 12.1, 2))
    sel = [x for x in scans if a[0, 0] <= x[0] <= a[-1, 0]]
    mejor = []
    for x in sel[::max(1, len(sel) // 40)]:
        p = [float(v[0]) for v in interp(a, np.array([x[0]]))]
        f0 = fraccion_explicada(x, p, mapa)
        if f0 is None:
            continue
        b = (f0, 0.0, 0.0, 0.0)
        for e in dth:
            for u in dxy:
                for w in dxy:
                    f = fraccion_explicada(x, (p[0] + u, p[1] + w, p[2] + e), mapa)
                    if f > b[0] + 1e-9:
                        b = (f, u, w, e)
        mejor.append((f0, b[0], math.hypot(b[1], b[2]), abs(math.degrees(b[3]))))
    mejor = np.array(mejor)

    # Cortes del /scan.
    st = np.array([s[0] for s in scans if s[0] >= t0])
    cortes = []
    for i in np.where(np.diff(st) > CORTE)[0]:
        ta, tb = st[i], st[i + 1]
        ox, oy, _ = interp(odom, np.array([ta, tb]))
        antes = amcl[amcl[:, 0] < tb - 0.05]
        despues = amcl[(amcl[:, 0] > tb + 0.5) & (amcl[:, 0] < tb + 2.0)]
        salto = salto_th = None
        if len(antes) and len(despues):
            salto = math.hypot(despues[0, 1] - antes[-1, 1], despues[0, 2] - antes[-1, 2])
            salto_th = math.degrees(abs(ang(despues[0, 3] - antes[-1, 3])))
        cortes.append(dict(dur_s=round(tb - ta, 1), mov_m=round(math.hypot(ox[1] - ox[0], oy[1] - oy[0]), 3),
                           salto_m=None if salto is None else round(salto, 3),
                           salto_grados=None if salto_th is None else round(salto_th, 1)))

    return dict(
        duracion_s=round(a[-1, 0] - t0, 1),
        giro_odom_grados=round(giro_odom), giro_filtro_grados=round(giro_filtro),
        deriva_yaw_odom_grados=round(deriva_yaw, 1),
        tramos_rectos=dict(n=len(vel), v_odom=round(float(np.median(vel[:, 0])), 3),
                           v_filtro=round(float(np.median(vel[:, 1])), 3)) if len(vel) else None,
        rayos_explicados=dict(mediana=round(float(np.median(fr)), 3),
                              p10=round(float(np.percentile(fr, 10)), 3), scans=len(fr)) if fr else None,
        pose_mejor_cercana=dict(
            explicados_filtro=round(float(np.median(mejor[:, 0])), 3),
            explicados_mejor=round(float(np.median(mejor[:, 1])), 3),
            desplazamiento_m=dict(mediana=round(float(np.median(mejor[:, 2])), 2),
                                  p90=round(float(np.percentile(mejor[:, 2], 90)), 2)),
            giro_grados=dict(mediana=round(float(np.median(mejor[:, 3])), 1),
                             p90=round(float(np.percentile(mejor[:, 3], 90)), 1)),
            scans=len(mejor)) if len(mejor) else None,
        cortes_scan=cortes,
    )


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    carpeta, mapa, out = sys.argv[1], cargar_mapa(), {}
    for log, bag, turno in CORRIDAS:
        if bag and os.path.isdir(os.path.join(carpeta, bag)):
            r = analizar(os.path.join(carpeta, bag), mapa)
            if r:
                out[log] = dict(bag=bag, turno=turno, **r)
    with open(os.path.join(DIR, "filtro.json"), "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print(f"{'corrida':10} {'dur':>6} {'giro odom/filtro':>17} {'deriva yaw':>10} {'v recta odom/filtro':>20} "
          f"{'rayos med/p10':>14} {'cortes':>6} {'mov max':>7} {'salto max':>12}")
    for k, r in out.items():
        v, ra, c = r["tramos_rectos"] or {}, r["rayos_explicados"] or {}, r["cortes_scan"]
        saltos = [x for x in c if x["salto_m"] is not None]
        print(f"{k:10} {r['duracion_s']:6} {r['giro_odom_grados']:8}/{r['giro_filtro_grados']:<8} "
              f"{r['deriva_yaw_odom_grados']:10} {str(v.get('v_odom', '-')):>10}/{str(v.get('v_filtro', '-')):<9} "
              f"{ra.get('mediana', '-'):>7}/{ra.get('p10', '-'):<6} {len(c):6} "
              f"{max([x['mov_m'] for x in c], default=0):7} "
              f"{max([x['salto_m'] for x in saltos], default=0):5} m {max([x['salto_grados'] for x in saltos], default=0):4}°")


if __name__ == "__main__":
    main()
