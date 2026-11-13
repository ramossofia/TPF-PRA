import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def mapa_img(slam, i=None):
    g = slam.grids[slam.best_index() if i is None else i]
    img = np.full(g.shape, 0.5); img[g < slam.p.free_thresh] = 1.0; img[g > slam.p.occ_thresh] = 0.0
    return img

def overlay(ax, slam, ref, titulo='', recorte=None, truth=None, traj=None, extra=None):
    ext = [slam.origin_x, slam.origin_x+slam.width*slam.p.resolution, slam.origin_y, slam.origin_y+slam.height*slam.p.resolution]
    ax.imshow(mapa_img(slam), cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1)
    R = ref['data'] == 100
    ys, xs = np.nonzero(R)
    ax.plot(ref['ox']+(xs+0.5)*ref['res'], ref['oy']+(ys+0.5)*ref['res'], 's', ms=1.2, color='tab:red', alpha=.55, lw=0, label='muros de referencia')
    if truth is not None: ax.plot(truth[:, 1], truth[:, 2], 'g-', lw=.8, label='trayectoria real')
    if traj is not None: ax.plot(traj[:, 1], traj[:, 2], 'b-', lw=.8, label='trayectoria SLAM')
    ax.set_aspect('equal'); ax.set_title(titulo, fontsize=9)
    if recorte: ax.set_xlim(recorte[0], recorte[1]); ax.set_ylim(recorte[2], recorte[3])
