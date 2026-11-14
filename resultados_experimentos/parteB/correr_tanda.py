#!/usr/bin/env python3
"""Corre la tanda de experimentos de la Parte B (uno por vez, headless).
Correr desde ~/Gits_robotica con: pixi run -e classic python correr_tanda.py [filtro]"""
import json, os, subprocess, sys, time, yaml
EXP = os.path.dirname(os.path.abspath(__file__))
REPO = "/Users/luciadefrancesco/Desktop/Robótica/TPF-PRA"
MAPA = f"{REPO}/tpf_slam/maps/mapa_cafe.yaml"
BASE = yaml.safe_load(open(f"{REPO}/tpf_nav/config/nav.yaml"))
SALIDA = f"{EXP}/resultados.jsonl"
RUTA = [[2.4, -7.25, 180], [-3.5, -8.0, 90]]
LIMPIAR = ("tpf_nav|registrar_evaluacion|map_server|lifecycle_manager|calculated_odometry|"
           "robot_state_publisher|ground_truth_path|ros2 launch|cmd_vel_watchdog|medir.py")
M = f"{EXP}/mapas"
# (nombre, pregunta, overrides, mapa, init_err)
E = [("base_1", "base", {}, MAPA, None), ("base_2", "base", {}, MAPA, None), ("base_3", "base", {}, MAPA, None)]
E += [(f"particulas_{k}", "Q1-2", {"num_particles": k}, MAPA, None) for k in (50, 100, 200, 1000, 5000)]
E += [(f"sigma_hit_{s}", "Q1-2", {"sigma_hit": s}, MAPA, None) for s in (0.05, 0.10, 0.35, 0.60)]
E += [("alphas_x0.2", "Q1-2/Q5", {"alpha_x": 0.006, "alpha_y": 0.006, "alpha_theta": 0.008}, MAPA, None),
      ("alphas_x5", "Q1-2/Q5", {"alpha_x": 0.15, "alpha_y": 0.15, "alpha_theta": 0.20}, MAPA, None),
      ("sin_templado", "Q1-2", {"likelihood_exponent": 1.0}, MAPA, None),
      ("solo_odometria_v2", "Q5", {"sigma_hit": 1000.0}, MAPA, None)]
E += [("mapa_sin_pared_este_rep", "Q7/Q12", {}, f"{M}/cafe_sin_pared_este.yaml", None)]
E += [(f"velocidad_{v}", "Q6", {"max_linear_speed": v}, MAPA, None) for v in (0.10, 0.30, 0.45)]
E += [(f"frecuencia_{f}hz", "Q9", {"update_rate_hz": f}, MAPA, None) for f in (0.5, 1.0, 2.0)]
E += [("frecuencia_todos_los_scans", "Q9", {"min_move_xy": 0.0, "min_move_yaw": 0.0}, MAPA, None)]
E += [("init_1m", "Q3", {}, MAPA, [1.0, 0.0, 0.0]), ("init_45g", "Q3", {}, MAPA, [0.0, 0.0, 45.0]),
      ("init_0.5m_30g", "Q3", {}, MAPA, [0.35, 0.35, 30.0])]
E += [("mapa_bag_sim_2", "Q10/Q12", {}, f"{REPO}/tpf_slam/maps/mapa_bag_sim_2.yaml", None),
      ("mapa_my_map", "Q10", {}, f"{REPO}/custom_map/maps/my_map.yaml", None)]
E += [(f"mapa_{k}", "Q7/Q12", {}, f"{M}/cafe_{k}.yaml", None)
      for k in ("sin_pared_este", "obstaculo_fantasma", "rotado_2g", "ruido_60pts", "res10cm", "res20cm")]

def limpio():
    return subprocess.run(["pgrep", "-f", "gzserver|tpf_nav|map_server"], capture_output=True).returncode != 0

def limpiar():
    subprocess.run(["bash", "scripts/stop_sim.sh"], capture_output=True)
    subprocess.run(["pkill", "-f", LIMPIAR]); time.sleep(4)

hechos = set()
if os.path.exists(SALIDA):
    hechos = {json.loads(l)["nombre"] for l in open(SALIDA) if l.strip() and "error" not in json.loads(l)}
filtro = sys.argv[1] if len(sys.argv) > 1 else ""
os.makedirs(f"{EXP}/params", exist_ok=True); os.makedirs(f"{EXP}/logs", exist_ok=True)
for nombre, preg, over, mapa, ierr in E:
    if nombre in hechos or filtro not in nombre: continue
    if not limpio():
        limpiar()
        if not limpio(): print("SUCIO, corto"); break
    p = json.loads(json.dumps(BASE)); p["tpf_nav"]["ros__parameters"].update(over)
    pf = f"{EXP}/params/{nombre}.yaml"; yaml.safe_dump(p, open(pf, "w"))
    log = open(f"{EXP}/logs/{nombre}.launch.log", "w")
    print(f"== {nombre}", flush=True)
    lanz = subprocess.Popen(["ros2", "launch", "tpf_nav", "nav_sim.launch.py", f"map:={mapa}", "backend:=classic",
                             "gui:=false", "rviz:=false", f"params_file:={pf}"], stdout=log, stderr=subprocess.STDOUT)
    t = time.time()
    while time.time() - t < 150 and "ESPERANDO_POSE" not in open(log.name).read(): time.sleep(1)
    time.sleep(6)
    cfg = {"goals": RUTA, "init_err": ierr or [0, 0, 0], "timeout_goal": 200,
           "meta": {"pregunta": preg, "overrides": over, "mapa": os.path.basename(mapa)}}
    subprocess.run(["python", f"{EXP}/medir.py", nombre, json.dumps(cfg), SALIDA])
    lanz.terminate(); limpiar()
print("TANDA TERMINADA")
