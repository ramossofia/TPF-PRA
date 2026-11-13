#!/usr/bin/env python3
"""Análisis adicionales de la Parte A (Q3 velocidad/giros, Q5 revisita, Q1-2 sensibilidad, Q7 cómputo, 3.3 A*).
Lee resultados/resultados.jsonl y grillas/*.npz; escribe resultados/extra.md, resultados/extra.json y figuras_informe/*.png.
Uso: python3 analisis_extra.py"""
import json, math, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import ndimage
import runner, metricas, nav_eval, mapa_io
from analizar import R, por_nombre, grilla, dibujar, FIG, AQUI, REF, TR, T0

d = runner.cargar()
OUT = {}
MD = ['# Análisis adicionales (generado por analisis_extra.py)\n']


def get(nombre, clave, esc=1.0, seeds=None):
    v = [r[clave]*esc for r in por_nombre(nombre) if clave in r and (seeds is None or r['seed'] in seeds)]
    return (float(np.mean(v)), float(np.std(v)), len(v)) if v else None


# ------------------------------------------------------------ Q3: error vs velocidad angular / tramos rectos
def omega_verdad(t, ventana=1.0):
    a = runner.interp_pose(TR, t-ventana/2); b = runner.interp_pose(TR, t+ventana/2)
    return abs(runner.normalize_angle(b[2]-a[2]))/ventana


def q3():
    # Odometría cruda: error por tramo de 1 s vs |omega| verdadera (¿la odometría falla más al girar?)
    od = d['odom']; ts = np.arange(T0+36, T0+198, 1.0); filas = []
    for t in ts:
        o0, o1 = runner.interp_pose(od, t), runner.interp_pose(od, t+1.0)
        g0, g1 = runner.interp_pose(TR, t), runner.interp_pose(TR, t+1.0)
        do, dg = runner.relative(o0, o1), runner.relative(g0, g1)
        filas.append((abs(dg[2]), math.hypot(dg[0], dg[1]), math.hypot(do[0]-dg[0], do[1]-dg[1]), abs(runner.normalize_angle(do[2]-dg[2]))))
    f = np.array(filas); giro = f[:, 0] > 0.15; rect = (f[:, 0] < 0.05) & (f[:, 1] > 0.1)
    res = dict(n_tramos_giro=int(giro.sum()), n_tramos_recto=int(rect.sum()),
               odom_err_trasl_cm_giro=float(100*f[giro, 2].mean()) if giro.any() else None,
               odom_err_trasl_cm_recto=float(100*f[rect, 2].mean()) if rect.any() else None,
               odom_err_yaw_deg_giro=float(np.degrees(f[giro, 3]).mean()) if giro.any() else None,
               odom_err_yaw_deg_recto=float(np.degrees(f[rect, 3]).mean()) if rect.any() else None)
    # SLAM (base): error de posición según el robot gire o vaya recto
    for n in ('base',):
        gi, re_ = [], []
        for r in por_nombre(n):
            for t, e in zip(r['err_t'], r['err_pos_serie']):
                w = omega_verdad(T0+t)
                (gi if w > 0.15 else re_ if w < 0.05 else []).append(e)
        res['slam_base_err_cm_giro'] = float(100*np.mean(gi)) if gi else None
        res['slam_base_err_cm_recto'] = float(100*np.mean(re_)) if re_ else None
    OUT['q3_giros'] = res
    MD.append('## Q3 – error en giros vs tramos rectos (robot a velocidad nominal)\n\n```json\n' + json.dumps(res, indent=1) + '\n```\n')
    # Figura velocidad: ATE/precisión/recall vs factor de aceleración
    ks = [(1, 'base'), (2, 'velocidad_x2'), (3, 'velocidad_x3'), (5, 'velocidad_x5'), (8, 'velocidad_x8')]
    ks = [(k, n) for k, n in ks if get(n, 'ate_pos_medio')]
    if len(ks) > 1:
        fig, ax = plt.subplots(1, 2, figsize=(8, 3))
        x = [k for k, _ in ks]
        ax[0].semilogy(x, [get(n, 'ate_pos_medio', 100)[0] for _, n in ks], 'o-'); ax[0].set_ylabel('ATE medio (cm)')
        ax[1].plot(x, [get(n, 'precision_pct')[0] for _, n in ks], 'o-', label='precisión'); ax[1].plot(x, [get(n, 'recall_pct')[0] for _, n in ks], 's-', label='recall'); ax[1].legend(); ax[1].set_ylabel('%')
        for a in ax: a.set_xlabel('factor de velocidad (×0,226 m/s; ω máx ×0,47 rad/s)'); a.grid(alpha=.3)
        plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_velocidad_metricas.png'), dpi=110); plt.close()


# ------------------------------------------------------------ Q5: revisitas
def ventanas_revisita(dmax=0.5, sep_min=20.0):
    """Instantes (relativos a T0) en que el robot, en movimiento, pasa a < dmax de un punto ya visitado hace > sep_min s."""
    t = np.arange(T0+35.85, T0+188, 0.5); P = np.array([runner.interp_pose(TR, x)[:2] for x in t]); out = []
    for j in range(len(t)):
        i = np.where((t[j]-t) > sep_min)[0]
        if i.size and np.min(np.hypot(*(P[i]-P[j]).T)) < dmax: out.append(t[j]-T0)
    out = np.array(out)
    if not out.size: return []
    tr = np.split(out, np.where(np.diff(out) > 2.0)[0]+1)
    return [(float(g[0]), float(g[-1])) for g in tr]


def q5():
    W = ventanas_revisita(); OUT['q5_ventanas_revisita_s'] = W
    MD.append('## Q5 – revisitas detectadas con la trayectoria verdadera (|Δ|<0,5 m, >20 s después, robot en movimiento)\n\n' + ', '.join(f'{a:.1f}–{b:.1f} s' for a, b in W) + '\n')
    nombres = [('base', 'base (match+templado)'), ('revisita_deriva0.02', 'deriva 0,02 rad/s + match'), ('revisita_deriva0.02_vainilla', 'deriva 0,02 vainilla'),
               ('revisita_deriva0.05', 'deriva 0,05 rad/s + match'), ('revisita_deriva0.05_vainilla', 'deriva 0,05 vainilla')]
    filas = []
    fig, ax = plt.subplots(figsize=(8, 3.8))
    for n, lab in nombres:
        rs = por_nombre(n)
        if not rs: continue
        r = rs[0]; t = np.array(r['err_t']); e = np.array(r['err_pos_serie'])
        ax.semilogy(t, np.maximum(e, 1e-3), label=lab, lw=1)
        fila = dict(config=n, seed=r['seed'], ate_cm=100*r['ate_pos_medio'], err_final_cm=100*e[-1], precision=r['precision_pct'], recall=r['recall_pct'], fantasmas=r['fantasma_celdas'])
        for k, (a, b) in enumerate(W):
            m = (t >= a) & (t <= b)
            if m.any():
                fila[f'err_ini_ventana{k}_cm'] = 100*float(e[m][:3].mean()); fila[f'err_fin_ventana{k}_cm'] = 100*float(e[m][-3:].mean())
        filas.append(fila)
    for a, b in W: ax.axvspan(a, b, color='gold', alpha=.25)
    ax.set_xlabel('tiempo (s)'); ax.set_ylabel('error de posición (m)'); ax.grid(alpha=.3, which='both'); ax.legend(fontsize=6)
    ax.set_title('Error vs tiempo; franjas amarillas = revisitas', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_revisita.png'), dpi=110); plt.close()
    OUT['q5_tabla'] = filas
    # Dónde están los fantasmas: ¿cerca de la zona de revisita (corrección local) o repartidos (global)?
    zona = []
    for a, b in W:
        for t in np.arange(a, b, 1.0): zona.append(runner.interp_pose(TR, T0+t)[:2])
    zona = np.array(zona) if zona else None
    loc = []
    for n, _ in nombres:
        g = grilla(n)
        if g is None or zona is None: continue
        occ, ox, oy, res = g
        o = np.zeros((REF['h'], REF['w']), bool)
        rr, cc = np.nonzero(occ == 100); x = ox+(cc+.5)*res; y = oy+(rr+.5)*res
        ir = np.floor((y-REF['oy'])/REF['res']).astype(int); ic = np.floor((x-REF['ox'])/REF['res']).astype(int)
        ok = (ir >= 0) & (ir < REF['h']) & (ic >= 0) & (ic < REF['w']); o[ir[ok], ic[ok]] = True
        dref = ndimage.distance_transform_edt(REF['data'] != 100)
        fant = o & (dref > 2); fr, fc = np.nonzero(fant)
        fx = REF['ox']+(fc+.5)*REF['res']; fy = REF['oy']+(fr+.5)*REF['res']
        dz = np.array([np.min(np.hypot(zona[:, 0]-a, zona[:, 1]-b)) for a, b in zip(fx, fy)]) if fx.size else np.array([])
        loc.append(dict(config=n, fantasmas=int(fant.sum()), fantasmas_a_menos_de_2m_de_la_revisita=int((dz < 2.0).sum()), fantasmas_a_mas_de_2m=int((dz >= 2.0).sum())))
    OUT['q5_fantasmas_cerca_lejos'] = loc
    MD.append('### Revisita: error y localización de fantasmas\n\n```json\n' + json.dumps(dict(tabla=filas, fantasmas=loc), indent=1) + '\n```\n')


# ------------------------------------------------------------ Q1/Q2: sensibilidad
def sens():
    base = get('base', 'ate_pos_medio', 100, seeds=(0,)); bp = get('base', 'precision_pct', seeds=(0,))
    sens_r = [r for r in R if r['grupo'] in ('G7_sens',)]
    grupos = {}
    for r in sens_r:
        k = r['nombre'].split('=')[0] if '=' in r['nombre'] else r['nombre']
        grupos.setdefault(k, []).append(r)
    if not grupos: return
    names = sorted(grupos); fig, axs = plt.subplots(1, 2, figsize=(10, max(4, .38*sum(len(v) for v in grupos.values()))))
    labs, ate, pre = [], [], []
    for k in names:
        for r in sorted(grupos[k], key=lambda r: r['nombre']): labs.append(r['nombre']); ate.append(100*r['ate_pos_medio']); pre.append(r['precision_pct'])
    y = np.arange(len(labs))
    axs[0].barh(y, ate, color='tab:blue'); axs[0].axvline(base[0], color='r', ls='--'); axs[0].set_yticks(y); axs[0].set_yticklabels(labs, fontsize=6); axs[0].set_xlabel('ATE medio (cm) [rojo: base s0]'); axs[0].set_xscale('log')
    axs[1].barh(y, pre, color='tab:green'); axs[1].axvline(bp[0], color='r', ls='--'); axs[1].set_yticks(y); axs[1].set_yticklabels([]); axs[1].set_xlabel('precisión (%) [rojo: base s0]')
    for a in axs: a.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_sensibilidad.png'), dpi=110); plt.close()
    sp = {}
    b0 = {k: [r[k] for r in por_nombre('base') if r['seed'] in (0, 1, 2)] for k in ('ate_pos_medio', 'precision_pct')}
    OUT['q1_variabilidad_base_3semillas'] = dict(ate_cm_std=float(100*np.std(b0['ate_pos_medio'])), precision_std=float(np.std(b0['precision_pct'])))
    MD.append('## Q1 – referencia de variabilidad entre semillas (base s0..s2): ' + json.dumps(OUT['q1_variabilidad_base_3semillas']) + '\n')


# ------------------------------------------------------------ Q7: cómputo
def computo():
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.4))
    N = [(5, 'num_particles=5'), (10, 'num_particles=10'), (30, 'base'), (60, 'num_particles=60'), (100, 'num_particles=100')]
    N = [(n, k) for n, k in N if get(k, 'ms_por_update')]
    if N:
        ax[0].plot([n for n, _ in N], [get(k, 'ms_por_update')[0] for _, k in N], 'o-'); ax[0].set_xlabel('partículas'); ax[0].set_ylabel('ms / actualización')
        ax2 = ax[0].twinx(); ax2.plot([n for n, _ in N], [get(k, 'precision_pct')[0] for _, k in N], 'g--s'); ax2.set_ylabel('precisión (%)', color='g')
    Rs = [(0.025, 'res_0.025'), (0.05, 'base'), (0.10, 'res_0.10'), (0.20, 'res_0.20')]; Rs = [(r, k) for r, k in Rs if get(k, 'ms_por_update')]
    if Rs:
        ax[1].loglog([r for r, _ in Rs], [get(k, 'ms_por_update')[0] for _, k in Rs], 'o-'); ax[1].set_xlabel('resolución (m)'); ax[1].set_ylabel('ms / actualización')
    b = por_nombre('base')
    if b:
        et = ['integrate_scan', '_local_field', '_hill_climb', 'maybe_resample', 'motion_update']
        v = [np.mean([r['prof_s'][e] for r in b]) for e in et]; ax[2].bar(range(len(et)), v); ax[2].set_xticks(range(len(et))); ax[2].set_xticklabels([e.replace('_', ' ') for e in et], rotation=30, fontsize=7); ax[2].set_ylabel('s totales (base)')
    for a in ax: a.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_computo.png'), dpi=110); plt.close()
    if b:
        tot = np.mean([sum(r['prof_s'].values()) for r in b])
        OUT['q7_perfil_base_pct'] = {e: float(100*np.mean([r['prof_s'][e] for r in b])/tot) for e in b[0]['prof_s']}
        OUT['q7_base'] = dict(ms_por_update=get('base', 'ms_por_update'), tiempo_total_s=get('base', 'tiempo_total_s'), duracion_bag_s=199.0, factor_tiempo_real=float(np.mean([r['tiempo_total_s'] for r in b])/199.0),
                              mem_grillas_MB=b[0]['mem_grillas_MB'], rss_pico_MB=max(r['rss_pico_MB'] for r in b), n_updates=b[0]['n_updates'])
        MD.append('## Q7 – cómputo (base)\n\n```json\n' + json.dumps({k: OUT[k] for k in ('q7_perfil_base_pct', 'q7_base')}, indent=1) + '\n```\n')


# ------------------------------------------------------------ 3.3: A* sobre varios mapas
def astar_multi():
    cand = [('base', 0), ('base', 1), ('base', 2), ('res_0.025', 0), ('res_0.10', 0), ('res_0.10', 1), ('res_0.20', 0), ('res_0.20', 1), ('vainilla_N30', 0), ('sin_matching', 0), ('solo_odom', 0)]
    out = []
    for n, s in cand:
        g = grilla(n, s)
        if g is None: continue
        occ, ox, oy, res = g
        o, ox2, oy2 = mapa_io.recortar(occ, ox, oy, res)
        e = nav_eval.evaluar(o, ox2, oy2, res, REF, n_pares=100)
        e = {k: v for k, v in e.items() if not k.startswith('_')}; e['mapa'] = f'{n}_s{s}'; out.append(e)
    OUT['astar_multi'] = out
    if out:
        cols = ['mapa', 'res', 'celdas_libres_inflado', 'componentes', 'tasa_exito_pct', 'largo_ruta_sobre_recta_medio', 'despeje_minimo_real_m_medio', 'rutas_con_choque_real', 't_plan_ms_medio', 'navegable_ref_recuperado_pct', 'navegable_slam_fuera_de_ref_pct']
        MD.append('## 3.3 – A* (100 pares, radio inflado 0,30 m) sobre mapas de distintas configuraciones\n\n| ' + ' | '.join(cols) + ' |\n|' + '---|'*len(cols) + '\n' +
                  '\n'.join('| ' + ' | '.join((f'{e[c]:.3g}' if isinstance(e.get(c), float) else str(e.get(c))) for c in cols) + ' |' for e in out) + '\n')


def figura_rutas():
    occ, ox, oy, res = mapa_io.leer(os.path.join(AQUI, '..', '..', 'tpf_slam', 'maps', 'mapa_bag_sim_2.yaml'))
    e = nav_eval.evaluar(occ, ox, oy, res, REF, n_pares=20, guardar_paths=True)
    fig, ax = plt.subplots(figsize=(5, 8))
    dibujar(ax, (np.where(occ == -1, -1, np.where(occ == 100, 100, 0)).astype(np.int8), ox, oy, res), 'A* (20 pares, radio 0,30 m) sobre el mapa exportado', recorte=(ox, ox+occ.shape[1]*res, oy, oy+occ.shape[0]*res), ref=False)
    for p in e['_paths']:
        xy = np.array([(ox+(c+.5)*res, oy+(r+.5)*res) for r, c in p]); ax.plot(xy[:, 0], xy[:, 1], lw=.8)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_rutas_astar.png'), dpi=110); plt.close()


if __name__ == '__main__':
    for f in (q3, q5, sens, computo, astar_multi, figura_rutas):
        try: f()
        except Exception as ex:
            import traceback; traceback.print_exc(); MD.append(f'\n(FALLÓ {f.__name__}: {ex})\n')
    json.dump(OUT, open(os.path.join(AQUI, 'resultados', 'extra.json'), 'w'), indent=1)
    open(os.path.join(AQUI, 'resultados', 'extra.md'), 'w').write('\n'.join(MD))
    print('\n'.join(MD))
