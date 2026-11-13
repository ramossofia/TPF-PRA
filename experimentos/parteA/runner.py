#!/usr/bin/env python3
"""Corre tpf_slam.slam_core.FastSlam offline sobre un rosbag (/scan + /calc_odom).
No necesita ROS: lee el .db3 con la libreria `rosbags`. Replica la logica del nodo
(slam_node.py): el filtro solo se actualiza si el robot se movio linear_update/angular_update.
La verdad de terreno (/odom del simulador) se usa SOLO para evaluar, nunca en el filtro."""
import math, os, pickle, sys, time
import numpy as np
AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, '..', '..', 'tpf_slam'))
sys.path.insert(0, AQUI)
from tpf_slam.slam_core import FastSlam, SlamParams, normalize_angle  # noqa

BAG = os.path.join(AQUI, '..', 'bag_sim_2')
CACHE = os.path.join(AQUI, 'cache_bag_sim_2.pkl')


def cargar(bag=BAG, cache=CACHE):
    if os.path.exists(cache):
        return pickle.load(open(cache, 'rb'))
    import leer_bag
    d = leer_bag.load(bag)
    truth = leer_bag.load_truth(bag) if hasattr(leer_bag, 'load_truth') else None
    d['truth'] = truth
    pickle.dump(d, open(cache, 'wb'))
    return d


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], normalize_angle(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c*a[0] - s*a[1], s*a[0] - c*a[1], -a[2])


def relative(a, b):
    return compose(inverse(a), b)


def interp_pose(arr, t):
    """arr: columnas t,x,y,th (th continuo no requerido: se interpola en el circulo)."""
    i = np.searchsorted(arr[:, 0], t)
    if i <= 0: return arr[0, 1:4]
    if i >= len(arr): return arr[-1, 1:4]
    t0, t1 = arr[i-1, 0], arr[i, 0]
    f = 0.0 if t1 == t0 else (t - t0)/(t1 - t0)
    x = arr[i-1, 1] + f*(arr[i, 1]-arr[i-1, 1]); y = arr[i-1, 2] + f*(arr[i, 2]-arr[i-1, 2])
    th = arr[i-1, 3] + f*normalize_angle(arr[i, 3]-arr[i-1, 3])
    return np.array([x, y, normalize_angle(th)])


def odom_degradada(odom, yaw_bias=0.0, ruido_xy=0.0, ruido_yaw=0.0, escala=1.0, seed=123):
    """Re-integra la odometria agregando deriva: sesgo de giro (rad/s), ruido por paso y error de escala."""
    rng = np.random.default_rng(seed)
    out = odom.copy(); pose = np.array(odom[0, 1:4], float)
    for i in range(1, len(odom)):
        a, b = odom[i-1, 1:4], odom[i, 1:4]
        dx, dy, dth = relative(a, b)
        dt = odom[i, 0]-odom[i-1, 0]
        dx, dy = escala*dx + rng.normal(0, ruido_xy), escala*dy + rng.normal(0, ruido_xy)
        dth = dth + yaw_bias*dt + rng.normal(0, ruido_yaw)
        pose = np.array(compose(tuple(pose), (dx, dy, dth)))
        out[i, 1:4] = pose
    return out


TIMED = ('motion_update', '_local_field', '_hill_climb', 'maybe_resample', 'integrate_scan')


def correr(d, seed=0, linear_update=0.10, angular_update=0.10, odom_override=None,
           max_scans=None, scan_stride=1, verbose=False, range_noise=0.0, alpha_scale=1.0,
           hook=None, profile=False, **kw):
    """Devuelve dict con slam, trayectoria estimada (t,x,y,th), tiempos por update.
    range_noise: sigma (m) de ruido gaussiano agregado a cada rango. alpha_scale: multiplica los 6 alphas.
    hook(slam, k, ts, odom_pose): se llama tras cada update (para registrar particulas, snapshots, etc.)."""
    np.random.seed(seed)
    rng_n = np.random.default_rng(1000 + seed)
    if alpha_scale != 1.0:
        base = SlamParams().alpha
        kw['alpha'] = tuple(alpha_scale*a for a in base)
    P = SlamParams(**kw)
    acc = {k: 0.0 for k in TIMED}
    odom = d['odom'] if odom_override is None else odom_override
    slam = None; odom_last = None; traj = []; times = []; neff = []; resamp = 0
    scans = d['scans'][::scan_stride]
    if max_scans: scans = scans[:max_scans]
    for (ts, ranges, amin, ainc, rmin, rmax) in scans:
        o = tuple(interp_pose(odom, ts))
        if slam is None:
            slam = FastSlam(P, start_pose=o); delta = (0., 0., 0.)
            if profile:
                import functools
                for nm in TIMED:
                    f = getattr(slam, nm)
                    def w(*a, __f=f, __n=nm, **k):
                        t_ = time.perf_counter(); r_ = __f(*a, **k); acc[__n] += time.perf_counter()-t_; return r_
                    setattr(slam, nm, w)
        else:
            delta = relative(odom_last, o)
            if math.hypot(delta[0], delta[1]) < linear_update and abs(delta[2]) < angular_update:
                continue
        angles = amin + np.arange(ranges.size)*ainc
        if range_noise > 0:
            fin_ = np.isfinite(ranges); ranges = ranges.copy()
            ranges[fin_] += rng_n.normal(0, range_noise, fin_.sum())
        t0 = time.time()
        r = slam.update(delta, ranges, angles, rmin, rmax)
        times.append(time.time()-t0); neff.append(slam.n_eff); resamp += int(r)
        odom_last = o
        b = slam.poses[slam.best_index()]
        traj.append((ts, b[0], b[1], b[2]))
        if hook is not None:
            hook(slam, len(traj)-1, ts, o)
        if verbose and len(traj) % 20 == 0:
            print(f'{len(traj)} upd, t={ts-scans[0][0]:.0f}s, {1000*np.mean(times[-20:]):.0f} ms/upd, neff {slam.n_eff:.1f}', flush=True)
    return dict(slam=slam, traj=np.array(traj), times=np.array(times), neff=np.array(neff), resamp=resamp, params=P, prof=acc)
