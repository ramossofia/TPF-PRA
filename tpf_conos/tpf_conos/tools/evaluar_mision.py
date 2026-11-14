#!/usr/bin/env python3
"""Resume una corrida de la mision (log .jsonl) contra los conos verdaderos
del escenario.

Uso: python3 evaluar_mision.py <log.jsonl> <escenario.yaml>
"""
import json
import math
import sys

import yaml


def main():
    eventos = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
    conos = yaml.safe_load(open(sys.argv[2]))["conos"]

    def mas_cercano(x, y):
        c = min(conos, key=lambda c: math.hypot(c["x"] - x, c["y"] - y))
        return c, math.hypot(c["x"] - x, c["y"] - y)

    print(f"{'t (s)':>7}  evento")
    for e in eventos:
        if e["evento"] == "confirmado":
            c, d = mas_cercano(e["x"], e["y"])
            ok = "OK" if c["color"] == "rojo" and d < 0.5 else "FALSO POSITIVO"
            print(f"{e['t']:7.1f}  confirmado #{e['id']} ({e['x']:.2f}, {e['y']:.2f}) -> "
                  f"cono {c['color']} a {d:.2f} m  [{ok}]")
        elif e["evento"] == "ir_a_cono":
            print(f"{e['t']:7.1f}  voy al cono #{e['id']}: aproximacion {e['goal'][:2]}, "
                  f"{e['camino_dist']} m de camino vs {e['dist_recta']} m en linea recta"
                  + (" (rodea la pared)" if e["rodea"] else ""))
        elif e["evento"] == "llegada":
            c, d = mas_cercano(*e["cono"])
            px, py = e["pose"][:2]
            print(f"{e['t']:7.1f}  LLEGADA al #{e['id']}: error de la estimacion del cono {d:.2f} m; "
                  f"robot a {math.hypot(c['x'] - px, c['y'] - py):.2f} m del cono real ({c['color']})")
        elif e["evento"] in ("inaccesible", "reintento_aproximacion", "fin"):
            print(f"{e['t']:7.1f}  {e['evento']}: " +
                  json.dumps({k: v for k, v in e.items() if k not in ('t', 'evento')}))
    rojos = [c for c in conos if c["color"] == "rojo"]
    llegadas = [e for e in eventos if e["evento"] == "llegada"]
    alcanzados = {(c["x"], c["y"]) for e in llegadas
                  for c in [mas_cercano(*e["cono"])[0]] if c["color"] == "rojo"}
    print(f"\nconos rojos alcanzados: {len(alcanzados)}/{len(rojos)}")


if __name__ == "__main__":
    main()
