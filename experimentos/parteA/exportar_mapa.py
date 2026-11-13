#!/usr/bin/env python3
"""Corre el FastSLAM (tpf_slam.slam_core) sobre bag_sim_2 y exporta el mapa a tpf_slam/maps/ (.pgm + .yaml).
Uso: python3 exportar_mapa.py [--seed 0] [--nombre mapa_bag_sim_2]
Equivale a: ros2 launch tpf_slam slam_real.launch.py use_sim_time:=true odom_topic:=/calc_odom
            + ros2 bag play bag_sim_2 --clock + map_saver_cli (mismos parametros de config/slam_sim.yaml)."""
import argparse, os, sys, time
import numpy as np
import runner, mapa_io, metricas, figuras

AQUI = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser(); ap.add_argument('--seed', type=int, default=0); ap.add_argument('--nombre', default='mapa_bag_sim_2')
ap.add_argument('--desde-grilla', default='', help='npz ya calculado (evita recorrer el bag de nuevo)')
a = ap.parse_args()
dest = os.path.join(AQUI, '..', '..', 'tpf_slam', 'maps')
os.makedirs(dest, exist_ok=True)
if a.desde_grilla:
    z = np.load(a.desde_grilla); occ, ox, oy, res = z['occ'], float(z['ox']), float(z['oy']), float(z['res'])
else:
    d = runner.cargar(); t = time.time()
    r = runner.correr(d, seed=a.seed, verbose=True); s = r['slam']
    occ, ox, oy, res = s.occupancy(), s.origin_x, s.origin_y, s.p.resolution
    print('SLAM listo en %.0f s' % (time.time()-t))
pgm, yml, forma = mapa_io.exportar(occ, ox, oy, res, os.path.join(dest, a.nombre))
print('exportado:', pgm, yml, 'forma', forma)
