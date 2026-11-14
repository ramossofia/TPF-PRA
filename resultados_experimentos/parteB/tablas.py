"""Imprime tablas markdown desde resultados.jsonl, agrupadas por pregunta."""
import json, sys
R = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
COL = [("llegadas", "Llegó"), ("duracion_s", "Tiempo [s]"), ("rmse_xy_m", "RMSE xy [m]"), ("p95_xy_m", "p95 xy [m]"),
       ("max_xy_m", "máx xy [m]"), ("rmse_yaw_deg", "RMSE yaw [°]"), ("sigma_xy_media_m", "σ filtro [m]"),
       ("neff_medio", "N_eff"), ("t_filtro_ms_medio", "t filtro [ms]"), ("correcciones_por_s", "corr/s"),
       ("min_dist_mesa_m", "mín mesa [m]"), ("evasiones", "evas."), ("recuperaciones", "recup."), ("perdidas", "pérd.")]
def fmt(r, k):
    v = r.get(k)
    if k == "llegadas": return f"{v}/{len(r['objetivos'])}" + ("" if v == len(r["objetivos"]) else " (" + ", ".join(o["resultado"].replace("OBJETIVO_", "") for o in r["objetivos"] if o["resultado"] != "OBJETIVO_ALCANZADO") + ")")
    if k == "max_xy_m" and v is not None: return f"{v:.3f}"
    if k in ("rmse_xy_m", "p95_xy_m", "sigma_xy_media_m") and v is not None: return f"{v:.3f}"
    return "—" if v is None else str(v)
grupos = {}
for r in R:
    if "error" in r: print("ERROR", r["nombre"], r["error"]); continue
    grupos.setdefault(r["meta"]["pregunta"], []).append(r)
for g, rs in grupos.items():
    print(f"\n### {g}\n")
    print("| Corrida | " + " | ".join(c[1] for c in COL) + " |")
    print("|---" * (len(COL) + 1) + "|")
    for r in rs:
        print(f"| {r['nombre']} | " + " | ".join(fmt(r, k) for k, _ in COL) + " |")
