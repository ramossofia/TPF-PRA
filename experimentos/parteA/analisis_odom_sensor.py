"""Caracterizacion de las fuentes de error crudas (Q4): odometria /calc_odom y LIDAR, contra la verdad /odom."""
import json, math
import numpy as np
import runner
from runner import interp_pose, relative, normalize_angle

d = runner.cargar(); od, tr = d['odom'], d['truth']
t0 = d['scans'][0][0]
out = {}
# --- Odometria: error por paso (mismos instantes que usa el filtro: cada 0.1 m / 0.1 rad) y deriva acumulada
pose_o = [tuple(interp_pose(od, s[0])) for s in d['scans']]
pose_t = [tuple(interp_pose(tr, s[0])) for s in d['scans']]
# deriva dead-reckoning
err = np.array([math.hypot(a[0]-b[0], a[1]-b[1]) for a, b in zip(pose_o, pose_t)])
erry = np.array([abs(normalize_angle(a[2]-b[2])) for a, b in zip(pose_o, pose_t)])
tt = np.array([s[0]-t0 for s in d['scans']])
dist_rec = np.concatenate([[0], np.cumsum([math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(pose_t[:-1], pose_t[1:])])])
out['odom_error_pos_final_m'] = float(err[-1]); out['odom_error_yaw_final_deg'] = float(math.degrees(erry[-1]))
out['distancia_recorrida_m'] = float(dist_rec[-1])
out['odom_distancia_recorrida_m'] = float(np.sum(np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2]))))
# error incremental (por tramos de ~1 s)
step = 5
dpos, dyaw, mag, rot = [], [], [], []
for i in range(0, len(pose_o)-step, step):
    ro = relative(pose_o[i], pose_o[i+step]); rt = relative(pose_t[i], pose_t[i+step])
    dpos.append(math.hypot(ro[0]-rt[0], ro[1]-rt[1])); dyaw.append(normalize_angle(ro[2]-rt[2]))
    mag.append(math.hypot(*rt[:2])); rot.append(abs(rt[2]))
dpos, dyaw, mag, rot = map(np.array, (dpos, dyaw, mag, rot))
mv = mag > 0.05
out['odom_err_traslacion_por_paso_cm_medio'] = float(100*dpos[mv].mean()); out['odom_err_traslacion_relativa_pct'] = float(100*dpos[mv].sum()/mag[mv].sum())
rt_ = rot > 0.05
out['odom_err_giro_por_paso_deg_medio'] = float(np.degrees(np.abs(dyaw[rt_]).mean())); out['odom_giro_relativo_pct'] = float(100*np.abs(dyaw[rt_]).sum()/rot[rt_].sum())
out['odom_sesgo_giro_pct'] = float(100*dyaw[rt_].sum()/np.sign(1)*1.0/rot[rt_].sum())
# giro acumulado real vs odometrico
yt = np.unwrap([p[2] for p in pose_t]); yo = np.unwrap([p[2] for p in pose_o])
out['giro_total_real_deg'] = float(np.degrees(np.abs(np.diff(yt)).sum())); out['giro_total_odom_deg'] = float(np.degrees(np.abs(np.diff(yo)).sum()))
out['giro_neto_real_deg'] = float(np.degrees(yt[-1]-yt[0])); out['giro_neto_odom_deg'] = float(np.degrees(yo[-1]-yo[0]))
# --- LIDAR: ruido con el robot quieto (primeros ~35 s)
quietos = [s for s in d['scans'] if s[0]-t0 < 30]
R = np.array([s[1] for s in quietos]); fin = np.isfinite(R).all(0)
sd = R[:, fin].std(0)
out['lidar_scans_quietos'] = len(quietos); out['lidar_std_rango_mediana_mm'] = float(1000*np.median(sd)); out['lidar_std_rango_p95_mm'] = float(1000*np.percentile(sd, 95))
allr = np.array([s[1] for s in d['scans']])
out['lidar_pct_infinitos'] = float(100*(~np.isfinite(allr)).mean()); out['lidar_pct_mayor_6m'] = float(100*(np.isfinite(allr) & (allr > 6)).mean())
out['lidar_rango_min_max'] = [float(d['scans'][0][4]), float(d['scans'][0][5])]
out['lidar_haces'] = int(allr.shape[1]); out['lidar_resolucion_angular_deg'] = float(math.degrees(d['scans'][0][3]))
# --- velocidades en el bag
spd = np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2]))/np.diff(tr[:, 0]); mov = spd > 0.02
out['vel_lineal_mediana_mps'] = float(np.median(spd[mov])); out['vel_lineal_max_mps'] = float(spd.max())
wz = np.abs(np.diff(np.unwrap(tr[:, 3]))/np.diff(tr[:, 0]))
out['vel_angular_max_rads'] = float(wz.max()); out['tiempo_quieto_inicial_s'] = float(tr[1:][mov][0, 0]-tr[0, 0])
out['duracion_scans_s'] = float(tt[-1]); out['scans'] = len(tt)
# --- revisitas: pares (i,j) del recorrido verdadero a < 0.3 m con > 20 s de diferencia (excluye el reposo inicial)
P = tr[tr[:, 0] >= tr[1:][mov][0, 0]]
rev = []
for j in range(len(P)):
    for i in range(0, j):
        if P[j, 0]-P[i, 0] > 20 and math.hypot(P[i, 1]-P[j, 1], P[i, 2]-P[j, 2]) < 0.3:
            rev.append((float(P[i, 0]-t0), float(P[j, 0]-t0), float(P[j, 1]), float(P[j, 2])))
            break
out['revisitas_muestra'] = rev[::max(1, len(rev)//12)]
out['revisita_primera_t'] = rev[0][1] if rev else None; out['revisita_ultima_t'] = rev[-1][1] if rev else None
json.dump(out, open('resultados/caracterizacion_odom_sensor.json', 'w'), indent=1)
np.savez('resultados/odom_err_series.npz', t=tt, err_pos=err, err_yaw=erry, dist=dist_rec)
for k, v in out.items(): print(k, v)
