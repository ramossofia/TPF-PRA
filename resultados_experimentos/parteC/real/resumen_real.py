#!/usr/bin/env python3
"""Resumen de las misiones en el robot real del 20/11 (Parte C).

Lee los logs de la mision (lab3_20nov/*.jsonl) y, si se le pasa la carpeta con
los bags (no estan en el repo, ver lab3_20nov/README.md), tambien:
  - la trayectoria estimada (/amcl_pose de tpf_nav) y la distancia recorrida,
  - la frecuencia del /scan y sus cortes (huecos de mas de 2 s),
  - la secuencia de estados de tpf_nav (/nav_state).

No necesita ROS: los bags son sqlite3 con mensajes CDR y se decodifican a mano.

Uso (desde la raiz del repo):
  python3 resultados_experimentos/parteC/real/resumen_real.py [carpeta_bags]
Escribe lab3_20nov/resumen.md, lab3_20nov/bags_resumen.json (si hay bags) y la
figura lab3_20nov/trayectorias.png.
"""
import json
import math
import os
import sqlite3
import struct
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
DIR = os.path.join(AQUI, "lab3_20nov")
RAIZ = os.path.normpath(os.path.join(AQUI, "..", "..", ".."))
MAPA = os.path.join(RAIZ, "tpf_conos", "maps", "mapa_aula_v2_limpio.yaml")

# Log de la mision -> bag grabado en esa corrida (emparejados por la hora de
# inicio del bag y la de modificacion del log; los nombres no siempre coinciden).
# Manana: red Wi-Fi del labo, camara bajo demanda, buscar_todos=false.
# Tarde ("red2"): otra red, camara siempre abierta, buscar_todos=true.
CORRIDAS = [
    ("mision1", None, "manana"), ("mision2", None, "manana"),
    ("mision3", "mision_bag_3", "manana"), ("mision4", "mision_bag_4", "manana"),
    ("mision5", "mision_bag_5", "manana"), ("mision6", "mision_bag_6", "manana"),
    ("mision7", None, "manana"), ("mision8", "mision_bag_7", "manana"),
    ("mision9", "mision_bag_9", "manana"), ("mision10", "mision_bag_10", "manana"),
    ("mision_red2_1", None, "tarde"), ("mision_red2_2", None, "tarde"),
    ("mision_red2_3", None, "tarde"), ("mision_red2_4", "mision_bag_red2_4", "tarde"),
    ("mision_red2_5", "mision_bag_red2_5", "tarde"), ("mision_red2_6", "mision_bag_red2_6", "tarde"),
    ("mision_red2_7", "mision_bag_red2_7", "tarde"),
]


# ------------------------------------------------------------------ CDR
class Cdr:
    def __init__(self, data):
        self.d, self.o = data, 4          # 4 bytes de encapsulamiento

    def _al(self, n):
        r = (self.o - 4) % n
        if r:
            self.o += n - r

    def u32(self):
        self._al(4)
        v = struct.unpack_from("<I", self.d, self.o)[0]
        self.o += 4
        return v

    def i32(self):
        self._al(4)
        v = struct.unpack_from("<i", self.d, self.o)[0]
        self.o += 4
        return v

    def f64(self, n=1):
        self._al(8)
        v = struct.unpack_from(f"<{n}d", self.d, self.o)
        self.o += 8 * n
        return v

    def string(self):
        n = self.u32()
        s = self.d[self.o:self.o + n - 1].decode("utf-8", "replace")
        self.o += n
        return s

    def header(self):
        sec, nsec = self.i32(), self.u32()
        return sec + nsec * 1e-9, self.string()


def leer_bag(carpeta):
    db = [f for f in os.listdir(carpeta) if f.endswith(".db3")][0]
    con = sqlite3.connect(os.path.join(carpeta, db))
    topicos = {i: n for i, n in con.execute("select id, name from topics")}
    out = {"poses": [], "scan_t": [], "nav": [], "cmd": []}
    for tid, t, data in con.execute("select topic_id, timestamp, data from messages order by timestamp"):
        nombre, t = topicos[tid], t * 1e-9
        if nombre == "/amcl_pose":
            c = Cdr(data)
            c.header()
            x, y, _ = c.f64(3)
            _, _, qz, qw = c.f64(4)
            out["poses"].append((t, x, y, 2 * math.atan2(qz, qw)))
        elif nombre == "/scan":
            out["scan_t"].append(t)
        elif nombre == "/nav_state":
            s = Cdr(data).string()
            if not out["nav"] or out["nav"][-1][1] != s:
                out["nav"].append((t, s))
        elif nombre == "/cmd_vel":
            out["cmd"].append((t,) + Cdr(data).f64(6)[::5])   # (t, v, w)
    con.close()
    return out


def resumen_bag(b):
    r = {}
    p = b["poses"]
    if p:
        dist = sum(math.hypot(p[i][1] - p[i - 1][1], p[i][2] - p[i - 1][2])
                   for i in range(1, len(p))
                   if math.hypot(p[i][1] - p[i - 1][1], p[i][2] - p[i - 1][2]) < 0.5)
        r["dist_recorrida_m"] = round(dist, 2)
    st = b["scan_t"]
    if len(st) > 1:
        dur = st[-1] - st[0]
        huecos = [st[i] - st[i - 1] for i in range(1, len(st)) if st[i] - st[i - 1] > 2.0]
        r.update(scan_hz=round((len(st) - 1) / dur, 2), scan_cortes_2s=len(huecos),
                 scan_corte_max_s=round(max(huecos), 1) if huecos else 0.0,
                 scan_tiempo_cortado=round(sum(huecos) / dur, 2))
    estados = [s for _, s in b["nav"]]
    r["nav_estados"] = {s: estados.count(s) for s in sorted(set(estados))}
    if b["cmd"]:
        v = [abs(c[1]) for c in b["cmd"]]
        r["v_max"] = round(max(v), 2)
    return r


# ------------------------------------------------------------------ logs
def leer_log(nombre):
    ruta = os.path.join(DIR, nombre + ".jsonl")
    if not os.path.exists(ruta):
        return []
    return [json.loads(l) for l in open(ruta) if l.strip()]


def resumen_log(ev):
    r = {"eventos": len(ev)}
    if not ev:
        r["resultado"] = "no arranco (log vacio)"
        return r
    llegadas = [e for e in ev if e["evento"] == "llegada"]
    fin = [e for e in ev if e["evento"] == "fin"]
    r["t_fin"] = ev[-1]["t"]
    def criterio(e):
        m = e.get("motivo", "")
        for c in ("llegada_cerca", "llegada_atasco"):
            if c in m:
                return c
        return "OBJETIVO_ALCANZADO"

    r["llegadas"] = [(round(e["t"], 1), e["dist_estimada"], criterio(e)) for e in llegadas]
    r["t_primer_cono"] = llegadas[0]["t"] if llegadas else None
    pausas = [e["cuadros"] for e in ev if e["evento"] == "pausa"]
    if pausas:
        r["pausas"] = len(pausas)
        r["cuadros_por_pausa"] = round(sum(pausas) / len(pausas), 1)
        r["pausas_sin_cuadros"] = sum(1 for c in pausas if c == 0)
        r["t_mirando"] = round(sum(e["duracion"] for e in ev if e["evento"] == "pausa"), 1)
    r["reintentos"] = sum(1 for e in ev if e["evento"] == "reintento_aproximacion")
    r["reaproximaciones"] = sum(1 for e in ev if e["evento"] == "reaproximacion")
    r["puntos_exploracion"] = sum(1 for e in ev if e["evento"] == "punto")
    if fin:
        r["resultado"] = fin[0]["motivo"]
    elif llegadas:
        r["resultado"] = f"{len(llegadas)} cono(s) alcanzado(s); cortada a mano"
    else:
        r["resultado"] = "cortada a mano sin llegar a un cono"
    return r


def tabla(filas):
    enc = ("Corrida", "Red / cámara", "Bag", "Dur. (s)", "Conos alcanzados (t s, dist. m, criterio)",
           "Pausas (cuadros/pausa)", "Reintentos", "Recorrido (m)", "/scan Hz", "Cortes >2 s (máx s)",
           "Resultado")
    lineas = ["| " + " | ".join(enc) + " |", "|" + "---|" * len(enc)]
    for f in filas:
        lg, bg = f["log"], f.get("bag") or {}
        lleg = "; ".join(f"{t}, {d}, {m}" for t, d, m in lg.get("llegadas", [])) or "—"
        pa = f"{lg['pausas']} ({lg['cuadros_por_pausa']})" if "pausas" in lg else "—"
        cortes = f"{bg['scan_cortes_2s']} ({bg['scan_corte_max_s']})" if "scan_hz" in bg else "—"
        lineas.append("| " + " | ".join(str(x) for x in (
            f["nombre"], "mañana / bajo demanda" if f["turno"] == "manana" else "tarde / abierta",
            f["bag_nombre"] or "—", lg.get("t_fin", "—"), lleg, pa, lg.get("reintentos", "—"),
            bg.get("dist_recorrida_m", "—"), bg.get("scan_hz", "—"), cortes, lg["resultado"])) + " |")
    return "\n".join(lineas)


def figura(filas, bags):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
        import yaml
        from PIL import Image
    except ImportError as e:
        print(f"Sin figura ({e})")
        return
    meta = yaml.safe_load(open(MAPA))
    img = np.array(Image.open(os.path.join(os.path.dirname(MAPA), meta["image"])))
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    h, w = img.shape[:2]
    exito = [f for f in filas if f["log"].get("llegadas") and f["bag_nombre"] in bags]
    if not exito:
        return
    fig, axs = plt.subplots(1, len(exito), figsize=(3.2 * len(exito), 3.4))
    axs = np.atleast_1d(axs)
    for ax, f in zip(axs, exito):
        ax.imshow(img, cmap="gray", extent=(ox, ox + w * res, oy, oy + h * res), vmin=0, vmax=255)
        p = np.array([q[1:3] for q in bags[f["bag_nombre"]]["poses"]])
        ax.plot(p[:, 0], p[:, 1], "-", color="#1f77b4", lw=1.2)
        ax.plot(p[0, 0], p[0, 1], "o", color="#1f77b4", ms=4)
        for e in leer_log(f["nombre"]):
            if e["evento"] == "llegada":
                ax.plot(*e["cono"], "^", color="#d62728", ms=7)
                ax.plot(*e["pose"][:2], "s", color="#2ca02c", ms=4)
        cx, cy = p[:, 0].mean(), p[:, 1].mean()
        ax.set_xlim(cx - 3.5, cx + 3.5)
        ax.set_ylim(cy - 3.5, cy + 3.5)
        ax.set_title(f["nombre"], fontsize=9)
        ax.tick_params(labelsize=7)
    fig.suptitle("Trayectoria estimada (azul), cono estimado (triángulo), pose de llegada (cuadrado)",
                 fontsize=8)
    fig.tight_layout()
    salida = os.path.join(DIR, "trayectorias.png")
    fig.savefig(salida, dpi=160)
    print(f"Figura: {salida}")


def main():
    carpeta_bags = sys.argv[1] if len(sys.argv) > 1 else None
    bags_json = os.path.join(DIR, "bags_resumen.json")
    bags, bag_res = {}, {}
    if carpeta_bags:
        for _, b, _ in CORRIDAS:
            if b and os.path.isdir(os.path.join(carpeta_bags, b)):
                bags[b] = leer_bag(os.path.join(carpeta_bags, b))
                bag_res[b] = resumen_bag(bags[b])
        json.dump(bag_res, open(bags_json, "w"), indent=1, ensure_ascii=False)
    elif os.path.exists(bags_json):
        bag_res = json.load(open(bags_json))
    filas = []
    for nombre, b, turno in CORRIDAS:
        filas.append(dict(nombre=nombre, bag_nombre=b, turno=turno,
                          log=resumen_log(leer_log(nombre)), bag=bag_res.get(b)))
    md = ["# Corridas de la misión en el robot real (20/11)", "",
          "Generado por `resumen_real.py`. Distancias de llegada = robot al cono **estimado** "
          "(en el aula no hay ground truth). Criterio de llegada: `OBJETIVO_ALCANZADO` de tpf_nav, "
          "`llegada_cerca` o `llegada_atasco` (ver `conos_real.yaml`).", "", tabla(filas), ""]
    con_cono = [f for f in filas if f["log"].get("llegadas")]
    arrancaron = [f for f in filas if f["log"]["eventos"]]
    md.append(f"- Corridas que arrancaron: {len(arrancaron)} de {len(filas)}; con al menos un cono "
              f"alcanzado: {len(con_cono)}.")
    for turno, nom in (("manana", "Mañana"), ("tarde", "Tarde")):
        fs = [f for f in con_cono if f["turno"] == turno]
        if fs:
            t1 = sorted(f["log"]["t_primer_cono"] for f in fs)
            md.append(f"- {nom}: {len(fs)} corridas con cono; tiempo hasta el primer cono "
                      f"{min(t1):.0f}–{max(t1):.0f} s (mediana {t1[len(t1) // 2]:.0f} s).")
        hz = [f["bag"]["scan_hz"] for f in filas if f["turno"] == turno and f.get("bag")
              and "scan_hz" in f["bag"] and f["bag"].get("dist_recorrida_m")]
        if hz:
            md.append(f"- {nom}: `/scan` a {min(hz):.1f}–{max(hz):.1f} Hz en los bags con movimiento "
                      f"(sin la cámara: ~7,4–7,6 Hz).")
    open(os.path.join(DIR, "resumen.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))
    if bags:
        figura(filas, bags)


if __name__ == "__main__":
    main()
