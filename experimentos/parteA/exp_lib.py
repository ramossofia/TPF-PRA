"""Ejecuta una configuracion del FastSLAM sobre bag_sim_2 y devuelve metricas de trayectoria, mapa y computo."""
import json, os, resource, sys, time
import numpy as np
import runner, metricas

AQUI = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(AQUI, 'resultados', 'resultados.jsonl')
_cache = {}


def contexto():
    if 'd' not in _cache:
        d = runner.cargar()
        orc = metricas.mapa_oraculo(d, d['truth'])
        _cache['d'], _cache['orc'] = d, orc
    return _cache['d'], _cache['orc']


def ya_hecho(nombre, seed):
    if not os.path.exists(RES): return False
    for l in open(RES):
        r = json.loads(l)
        if r['nombre'] == nombre and r['seed'] == seed: return True
    return False


def guardar_grilla(nombre, seed, slam):
    g = slam.grids[slam.best_index()]
    occ = np.full(g.shape, -1, np.int8); occ[g < slam.p.free_thresh] = 0; occ[g > slam.p.occ_thresh] = 100
    np.savez_compressed(os.path.join(AQUI, 'grillas', f'{nombre}_s{seed}.npz'), occ=occ, ox=slam.origin_x, oy=slam.origin_y, res=slam.p.resolution)


def ejecutar(nombre, seed=0, grupo='', odom='calc', verbose=False, save=False, **kw):
    """odom: 'calc' (/calc_odom), 'truth' (pose verdadera como odometria) o dict de odom_degradada."""
    if ya_hecho(nombre, seed): return None
    d, orc = contexto()
    od = None
    if odom == 'truth': od = d['truth']
    elif isinstance(odom, dict): od = runner.odom_degradada(d['odom'], **odom)
    t0 = time.time()
    r = runner.correr(d, seed=seed, odom_override=od, profile=True, **kw)
    dt = time.time()-t0
    slam = r['slam']
    a, e = metricas.ate(r['traj'], d['truth'])
    m = metricas.evaluar_mapa(slam, d['map'], orc)
    m = {k: v for k, v in m.items() if not k.startswith('_')}
    ncell = slam.width*slam.height
    out = dict(nombre=nombre, grupo=grupo, seed=seed, params={k: (list(v) if isinstance(v, tuple) else v) for k, v in kw.items()},
               odom=odom if isinstance(odom, str) else 'degradada:'+json.dumps(odom),
               n_updates=len(r['traj']), tiempo_total_s=dt, ms_por_update=1000*r['times'].mean(), ms_p95=1000*np.percentile(r['times'], 95),
               neff_medio=float(r['neff'].mean()), resampleos=r['resamp'], mem_grillas_MB=ncell*4*slam.p.num_particles/1e6,
               rss_pico_MB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024, prof_s=r['prof'],
               **{'ate_'+k: float(v) for k, v in a.items()}, **{k: (float(v) if not isinstance(v, int) else v) for k, v in m.items()})
    out['err_pos_serie'] = [round(float(x), 4) for x in e[:, 0]]
    out['err_t'] = [round(float(t-d['scans'][0][0]), 2) for t in r['traj'][:, 0]]
    with open(RES, 'a') as f: f.write(json.dumps(out)+'\n')
    if save: guardar_grilla(nombre, seed, slam)
    print(f"[{grupo}] {nombre} s{seed}: ATE {100*a['pos_medio']:.1f} cm, prec {m['precision_pct']:.1f}%, rec {m['recall_pct']:.1f}%, "
          f"fant {m['fantasma_celdas']}, {out['ms_por_update']:.0f} ms/upd, {dt:.0f}s", flush=True)
    return out
