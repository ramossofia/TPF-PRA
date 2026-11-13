"""Metricas de trayectoria y de calidad de mapa (enunciado 3.1 y 3.2)."""
import math
import numpy as np
from scipy import ndimage
from runner import interp_pose, normalize_angle


def ate(traj, truth):
    """Error de pose (m, rad) del SLAM vs verdad en los instantes del filtro. Ambos parten en el mismo origen."""
    e = []
    for t, x, y, th in traj:
        g = interp_pose(truth, t)
        e.append((math.hypot(x-g[0], y-g[1]), abs(normalize_angle(th-g[2]))))
    e = np.array(e)
    return dict(pos_medio=e[:, 0].mean(), pos_rmse=math.sqrt((e[:, 0]**2).mean()), pos_max=e[:, 0].max(),
                pos_final=e[-1, 0], yaw_medio=math.degrees(e[:, 1].mean()), yaw_final=math.degrees(e[-1, 1])), e


def grilla_slam(slam, i=None):
    """(occ bool, free bool, known bool) de la grilla log-odds de la particula i, con origen/res."""
    g = slam.grids[slam.best_index() if i is None else i]
    return g > slam.p.occ_thresh, g < slam.p.free_thresh


def a_marco_ref(mask, slam_origin, slam_res, ref):
    """Remuestrea una mascara de la grilla SLAM (fila=y, col=x) a las celdas del mapa de referencia."""
    H, W = ref['h'], ref['w']
    rr, cc = np.mgrid[0:H, 0:W]
    x = ref['ox'] + (cc+0.5)*ref['res']; y = ref['oy'] + (rr+0.5)*ref['res']
    c = np.floor((x-slam_origin[0])/slam_res).astype(int); r = np.floor((y-slam_origin[1])/slam_res).astype(int)
    ok = (r >= 0) & (r < mask.shape[0]) & (c >= 0) & (c < mask.shape[1])
    out = np.zeros((H, W), bool)
    out[ok] = mask[r[ok], c[ok]]
    return out


def mapa_oraculo(d, truth, P_kw=None):
    """Mapa que se obtendria con la pose VERDADERA: sirve para separar 'lo que el LIDAR nunca vio' de 'lo que el SLAM erro'."""
    from tpf_slam.slam_core import FastSlam, SlamParams
    P = SlamParams(num_particles=1, **(P_kw or {}))
    slam = None; last = None
    for (ts, ranges, amin, ainc, rmin, rmax) in d['scans']:
        o = interp_pose(truth, ts)
        if slam is None:
            slam = FastSlam(P, start_pose=tuple(o)); slam.initialized = True
        elif math.hypot(o[0]-last[0], o[1]-last[1]) < 0.1 and abs(normalize_angle(o[2]-last[2])) < 0.1:
            continue
        slam.poses[0] = o
        angles = amin + np.arange(ranges.size)*ainc
        rg = np.asarray(ranges, float); fin = np.isfinite(rg)
        valid = (rg > rmin) & (~fin | (rg <= rmax)); rg, an, fin = rg[valid], angles[valid], fin[valid]
        hit = fin & (rg < min(rmax*0.99, P.max_map_range)); mr = np.where(hit, rg, P.max_map_range)
        slam.integrate_scan(slam.grids[0], o, mr, an, hit); last = o
    return slam


def evaluar_mapa(slam, ref, oraculo=None, tol_cells=2, min_blob=8, i=None):
    """Calidad del mapa SLAM vs mapa de referencia del bag.
    tol_cells: tolerancia en celdas de 5 cm (2 -> 10 cm) para considerar que dos muros coinciden."""
    occ, free = grilla_slam(slam, i)
    o = a_marco_ref(occ, (slam.origin_x, slam.origin_y), slam.p.resolution, ref)
    f = a_marco_ref(free, (slam.origin_x, slam.origin_y), slam.p.resolution, ref)
    R = ref['data'] == 100
    res = ref['res']
    dist_ref = ndimage.distance_transform_edt(~R)          # celdas hasta el muro real mas cercano
    dist_slam = ndimage.distance_transform_edt(~o)
    out = {}
    # Obstaculos fantasma: ocupados del SLAM sin muro real cerca
    fant = o & (dist_ref > tol_cells)
    lab, n = ndimage.label(fant, structure=np.ones((3, 3)))
    sizes = ndimage.sum(fant, lab, range(1, n+1)) if n else np.array([])
    out['occ_slam'] = int(o.sum()); out['fantasma_celdas'] = int(fant.sum())
    out['fantasma_pct'] = 100*fant.sum()/max(1, o.sum())
    out['fantasma_blobs'] = int(n); out['fantasma_blobs_>=%d' % min_blob] = int((sizes >= min_blob).sum())
    out['precision_pct'] = 100*(o & (dist_ref <= tol_cells)).sum()/max(1, o.sum())
    d_s2r = dist_ref[o]*res
    out['dist_slam_a_ref_media_cm'] = 100*d_s2r.mean() if d_s2r.size else float('nan')
    out['dist_slam_a_ref_mediana_cm'] = 100*np.median(d_s2r) if d_s2r.size else float('nan')
    out['dist_slam_a_ref_p95_cm'] = 100*np.percentile(d_s2r, 95) if d_s2r.size else float('nan')
    # Ruido disperso: blobs ocupados diminutos (aisladas) incluso si caen sobre un muro
    labo, no = ndimage.label(o, structure=np.ones((3, 3)))
    so = ndimage.sum(o, labo, range(1, no+1)) if no else np.array([])
    out['ruido_blobs_chicos(<%d celdas)' % min_blob] = int((so < min_blob).sum())
    # Paredes omitidas: muro real (de lo que el LIDAR pudo ver con poses verdaderas) sin ocupado SLAM cerca
    if oraculo is not None:
        oc, _ = grilla_slam(oraculo, 0)
        oc = a_marco_ref(oc, (oraculo.origin_x, oraculo.origin_y), oraculo.p.resolution, ref)
        dist_orc = ndimage.distance_transform_edt(~oc)
        alc = R & (dist_orc <= tol_cells)                    # muro real que el LIDAR efectivamente vio
    else:
        alc = R
    om = alc & (dist_slam > tol_cells)
    labm, nm = ndimage.label(om, structure=np.ones((3, 3)))
    sm = ndimage.sum(om, labm, range(1, nm+1)) if nm else np.array([])
    out['muro_visible_celdas'] = int(alc.sum()); out['omitidas_celdas'] = int(om.sum())
    out['recall_pct'] = 100*(1 - om.sum()/max(1, alc.sum()))
    out['omitidas_tramos>=%d' % min_blob] = int((sm >= min_blob).sum())
    # Muro real pintado como libre por el SLAM (muro 'borrado')
    out['muro_borrado_celdas'] = int((alc & f).sum())
    # Cobertura del recinto: celdas libres de referencia dentro del area explorable que el SLAM marco libres
    F = ref['data'] == 0
    out['cobertura_libre_pct'] = 100*(F & f).sum()/max(1, F.sum())
    out['_fantasma'] = fant; out['_omitidas'] = om; out['_o'] = o; out['_f'] = f
    return out
