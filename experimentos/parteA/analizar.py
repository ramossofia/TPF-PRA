#!/usr/bin/env python3
"""Lee resultados/resultados.jsonl y genera tablas (resultados/tablas.md) y figuras (figuras_informe/)."""
import json, os, sys, math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import runner

AQUI = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(AQUI, 'figuras_informe'); os.makedirs(FIG, exist_ok=True)
R = [json.loads(l) for l in open(os.path.join(AQUI, 'resultados', 'resultados.jsonl'))]
d = runner.cargar(); REF = d['map']; TR = d['truth']; T0 = d['scans'][0][0]
CAR = json.load(open(os.path.join(AQUI, 'resultados', 'caracterizacion_odom_sensor.json')))

CLAVES = [('ate_pos_medio', 'ATE medio (cm)', 100), ('ate_pos_max', 'ATE max (cm)', 100), ('ate_yaw_medio', 'yaw medio (°)', 1),
          ('precision_pct', 'precisión (%)', 1), ('recall_pct', 'recall muros (%)', 1), ('fantasma_celdas', 'celdas fantasma', 1),
          ('ruido_blobs_chicos(<8 celdas)', 'blobs chicos', 1), ('ms_por_update', 'ms/update', 1)]


def por_nombre(nombre):
    return [r for r in R if r['nombre'] == nombre]


def ms(nombre, clave, esc=1):
    v = [r[clave]*esc for r in por_nombre(nombre) if clave in r]
    if not v: return None
    return float(np.mean(v)), float(np.std(v)) if len(v) > 1 else 0.0, len(v)


def fmt(m, dec=1):
    if m is None: return '–'
    return f'{m[0]:.{dec}f}' + (f' ± {m[1]:.{dec}f}' if m[2] > 1 else '')


def tabla(nombres, titulo, claves=CLAVES, etiquetas=None):
    cab = '| configuración | n | ' + ' | '.join(c[1] for c in claves) + ' |\n|' + '---|'*(len(claves)+2)
    filas = []
    for n in nombres:
        rs = por_nombre(n)
        if not rs: continue
        et = (etiquetas or {}).get(n, n)
        filas.append(f'| {et} | {len(rs)} | ' + ' | '.join(fmt(ms(n, c[0], c[2]), 0 if c[0] in ('fantasma_celdas', 'ruido_blobs_chicos(<8 celdas)', 'ms_por_update') else 1) for c in claves) + ' |')
    return f'\n### {titulo}\n\n{cab}\n' + '\n'.join(filas) + '\n'


def grilla(nombre, seed=0):
    p = os.path.join(AQUI, 'grillas', f'{nombre}_s{seed}.npz')
    if not os.path.exists(p): return None
    z = np.load(p); return z['occ'], float(z['ox']), float(z['oy']), float(z['res'])


def dibujar(ax, g, titulo, recorte=(-6, 5, -11.5, 9.5), traj=None, ref=True):
    occ, ox, oy, res = g
    img = np.where(occ == -1, 0.55, np.where(occ == 100, 0.0, 1.0))
    ext = [ox, ox+occ.shape[1]*res, oy, oy+occ.shape[0]*res]
    ax.imshow(img, cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1, interpolation='nearest')
    if ref:
        ys, xs = np.nonzero(REF['data'] == 100)
        ax.plot(REF['ox']+(xs+.5)*REF['res'], REF['oy']+(ys+.5)*REF['res'], 's', ms=1.0, color='tab:red', alpha=.5, lw=0)
    if traj is not None: ax.plot(traj[:, 1], traj[:, 2], '-', color='tab:blue', lw=.7)
    ax.set_xlim(recorte[0], recorte[1]); ax.set_ylim(recorte[2], recorte[3]); ax.set_aspect('equal'); ax.set_title(titulo, fontsize=8)
    ax.tick_params(labelsize=6)


def fig_mapa_final():
    g = grilla('base')
    fig, ax = plt.subplots(1, 2, figsize=(9, 7.5))
    dibujar(ax[0], g, 'Mapa del FastSLAM (negro = ocupado, gris = desconocido)\nmuros de referencia del bag en rojo', traj=TR)
    ref_img = np.where(REF['data'] == -1, 0.55, np.where(REF['data'] == 100, 0.0, 1.0))
    ext = [REF['ox'], REF['ox']+REF['w']*REF['res'], REF['oy'], REF['oy']+REF['h']*REF['res']]
    ax[1].imshow(ref_img, cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1, interpolation='nearest'); ax[1].set_title('Mapa de referencia (/map del bag)', fontsize=8)
    ax[1].plot(TR[:, 1], TR[:, 2], 'g-', lw=.7); ax[1].set_xlim(-6, 5); ax[1].set_ylim(-11.5, 9.5); ax[1].set_aspect('equal'); ax[1].tick_params(labelsize=6)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_mapa_final.png'), dpi=110); plt.close()


def fig_error_tiempo():
    s = np.load(os.path.join(AQUI, 'resultados', 'odom_err_series.npz'))
    fig, ax = plt.subplots(figsize=(7, 3.6))
    ax.semilogy(s['t'], np.maximum(s['err_pos'], 1e-3), 'r-', label='odometría /calc_odom (integrada)')
    for n, c, lab in (('base', 'b', 'FastSLAM (base)'), ('odom_perfecta', 'g', 'FastSLAM con odometría = verdad')):
        for r in por_nombre(n)[:1]:
            ax.semilogy(r['err_t'], np.maximum(r['err_pos_serie'], 1e-3), c+'-', label=lab)
    ax.set_xlabel('tiempo (s)'); ax.set_ylabel('error de posición (m)'); ax.grid(alpha=.3, which='both'); ax.legend(fontsize=7)
    ax.set_title('Error de posición vs. verdad (escala log)', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, 'fig_error_tiempo.png'), dpi=110); plt.close()


def fig_grid_de(nombres_titulos, archivo, recorte=(-6, 5, -11.5, 9.5), cols=3, size=3.2):
    gs = [(n, t, grilla(n)) for n, t in nombres_titulos]; gs = [x for x in gs if x[2] is not None]
    if not gs: return
    rows = math.ceil(len(gs)/cols)
    fig, axs = plt.subplots(rows, cols, figsize=(cols*size, rows*size*1.5 if recorte[3]-recorte[2] > 12 else rows*size*1.1), squeeze=False)
    for a in axs.ravel(): a.axis('off')
    for a, (n, t, g) in zip(axs.ravel(), gs):
        a.axis('on'); dibujar(a, g, t, recorte)
    plt.tight_layout(); plt.savefig(os.path.join(FIG, archivo), dpi=100); plt.close()


if __name__ == '__main__':
    out = ['# Tablas de resultados (generadas por analizar.py)\n']
    out.append(tabla(['base'], 'G1 – configuración base (config/slam_sim.yaml)'))
    out.append(tabla(['solo_odom', 'odom_perfecta', 'base', 'ruido_rango_0.03', 'ruido_rango_0.10', 'odom_ruidosa'], 'G2 – atribución de error (Q4)'))
    out.append(tabla(['base', 'vainilla_N30', 'sin_matching', 'sin_templado', 'actualiza_cada_scan'], 'G3 – ablación de modificaciones'))
    out.append(tabla(['res_0.025', 'base', 'res_0.10', 'res_0.20', 'res_0.20_sigma0.20'], 'G4 – tamaño de grilla (Q6)'))
    out.append(tabla(['base', 'velocidad_x2', 'velocidad_x3', 'velocidad_x5', 'velocidad_x8'], 'G5 – velocidad (Q3)'))
    out.append(tabla(['base', 'revisita_deriva0.02', 'revisita_deriva0.02_vainilla', 'revisita_deriva0.05', 'revisita_deriva0.05_vainilla'], 'G6 – revisita con deriva extra (Q5)'))
    sens = sorted({r['nombre'] for r in R if r['grupo'] in ('G7_sens', 'G8_computo')})
    out.append(tabla(['base'] + sens, 'G7/G8 – sensibilidad una variable por vez (Q1, Q2) y cómputo (Q7)'))
    open(os.path.join(AQUI, 'resultados', 'tablas.md'), 'w').write('\n'.join(out))
    fig_mapa_final(); fig_error_tiempo()
    fig_grid_de([('solo_odom', 'Solo odometría (sin SLAM)'), ('odom_perfecta', 'SLAM con odometría = verdad'), ('base', 'SLAM base'),
                 ('ruido_rango_0.10', 'SLAM + ruido LIDAR σ=10 cm'), ('odom_ruidosa', 'SLAM + odometría ruidosa'), ('vainilla_N30', 'FastSLAM vainilla (N=30)')], 'fig_atribucion.png')
    fig_grid_de([('res_0.025', 'res 2.5 cm'), ('base', 'res 5 cm'), ('res_0.10', 'res 10 cm'), ('res_0.20', 'res 20 cm')], 'fig_grilla.png', recorte=(-5.6, -3.2, -7.2, -4.6), cols=4, size=3.0)
    fig_grid_de([('base', 'x1 (0.24 m/s)'), ('velocidad_x2', 'x2'), ('velocidad_x3', 'x3'), ('velocidad_x5', 'x5'), ('velocidad_x8', 'x8')], 'fig_velocidad.png', cols=5, size=2.6)
    print(open(os.path.join(AQUI, 'resultados', 'tablas.md')).read())
