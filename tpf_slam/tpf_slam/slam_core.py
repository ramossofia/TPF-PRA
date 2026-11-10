"""
FastSLAM con grilla de ocupacion (filtro de particulas Rao-Blackwellizado).

Cada particula lleva una hipotesis de trayectoria (solo la pose actual) y su
propio mapa de log-odds. En cada actualizacion:

  1. Modelo de movimiento: se muestrea la pose con el modelo holonomico
     (mecanum) del TP parcial.
  2. Propuesta mejorada (scan matching): a partir de la pose muestreada se
     busca, por hill climbing, la pose que maximiza la verosimilitud del scan
     contra el mapa de la propia particula (campo de verosimilitud local).
  3. Peso: verosimilitud del scan en la pose corregida.
  4. Resampleo de baja varianza si N_eff cae debajo del umbral.
  5. Actualizacion del mapa de cada particula con el modelo inverso del sensor.

Este modulo no depende de ROS para poder probarlo con datos sinteticos.
"""
import math

import numpy as np
from scipy import ndimage


def normalize_angle(a):
    """Lleva un angulo (o array) a [-pi, pi)."""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class SlamParams:
    """Hiperparametros del filtro (todos sobreescribibles desde ROS)."""

    def __init__(self, **kw):
        # Particulas
        self.num_particles = 30
        self.resample_threshold = 0.5
        # Modelo de movimiento holonomico del TP parcial
        self.alpha = (0.2300, 0.0012, 0.0044, 0.4300, 0.033, 0.6383)
        # Grilla
        self.resolution = 0.05
        self.map_size = 30.0          # metros por lado, centrado en el inicio
        self.l_occ = 0.85
        self.l_free = -0.40
        self.l_min = -5.0
        self.l_max = 5.0
        self.occ_thresh = 0.6         # log-odds > occ_thresh -> ocupado
        self.free_thresh = -0.6       # log-odds < free_thresh -> libre
        self.max_map_range = 6.0      # rayos mas largos solo marcan libre
        self.map_beam_step = 1
        # Modelo de sensor / scan matching
        self.match_beam_step = 3
        self.sigma_hit = 0.08
        self.z_hit = 0.9
        self.z_rand = 0.1
        self.likelihood_exponent = 0.15   # "temperatura" del peso
        self.match_window = 7.0       # m: semilado de la ventana del campo local
        self.match_step_xy = 0.10
        self.match_step_theta = 0.06
        self.match_refinements = 4
        self.min_match_beams = 30
        # Terna del LIDAR en base_link
        self.laser_x = 0.043
        self.laser_y = 0.0
        self.laser_yaw = math.pi
        for k, v in kw.items():
            if not hasattr(self, k):
                raise KeyError(f'parametro desconocido: {k}')
            setattr(self, k, v)


class FastSlam:

    def __init__(self, params: SlamParams, start_pose=(0.0, 0.0, 0.0)):
        self.p = params
        n = params.num_particles
        cells = int(round(params.map_size / params.resolution))
        self.width = self.height = cells
        self.origin_x = start_pose[0] - params.map_size / 2.0
        self.origin_y = start_pose[1] - params.map_size / 2.0

        self.poses = np.tile(np.asarray(start_pose, dtype=float), (n, 1))
        self.log_w = np.zeros(n)
        # grids[i][fila=y, columna=x]
        self.grids = [np.zeros((cells, cells), dtype=np.float32) for _ in range(n)]
        self.initialized = False
        self.last_match_gain = 0.0
        self.n_eff = float(n)

    # ------------------------------------------------------------------ util
    def world_to_cell(self, x, y):
        col = np.floor((x - self.origin_x) / self.p.resolution).astype(np.int64)
        row = np.floor((y - self.origin_y) / self.p.resolution).astype(np.int64)
        return row, col

    def beams_to_robot_frame(self, ranges, angles):
        """Puntos finales de los rayos en la terna del robot (base_link)."""
        a = angles + self.p.laser_yaw
        bx = self.p.laser_x + ranges * np.cos(a)
        by = self.p.laser_y + ranges * np.sin(a)
        return bx, by

    @staticmethod
    def transform(pose, bx, by):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * bx - s * by, pose[1] + s * bx + c * by

    def weights(self):
        w = np.exp(self.log_w - np.max(self.log_w))
        return w / np.sum(w)

    def best_index(self):
        return int(np.argmax(self.log_w))

    # ------------------------------------------------------- 1. movimiento
    def motion_update(self, delta):
        """delta = (dx, dy, dth) en la terna del robot (de la odometria)."""
        dx, dy, dth = delta
        a1, a2, a3, a4, a5, a6 = self.p.alpha
        var_x = a1 * dx ** 2 + a2 * dy ** 2
        var_y = a3 * dx ** 2 + a4 * dy ** 2
        var_th = a5 * dth ** 2 + a6 * (dx ** 2 + dy ** 2)
        n = self.poses.shape[0]
        dxh = dx + np.random.normal(0.0, math.sqrt(var_x), n)
        dyh = dy + np.random.normal(0.0, math.sqrt(var_y), n)
        dthh = dth + np.random.normal(0.0, math.sqrt(var_th), n)
        th = self.poses[:, 2]
        self.poses[:, 0] += np.cos(th) * dxh - np.sin(th) * dyh
        self.poses[:, 1] += np.sin(th) * dxh + np.cos(th) * dyh
        self.poses[:, 2] = normalize_angle(th + dthh)

    # ------------------------------------------------ 2-3. matching y peso
    def _local_field(self, grid, pose):
        """Campo de verosimilitud (log) en una ventana alrededor de la pose."""
        res = self.p.resolution
        half = int(self.p.match_window / res)
        r0, c0 = self.world_to_cell(np.array(pose[0]), np.array(pose[1]))
        r_lo, r_hi = max(0, int(r0) - half), min(self.height, int(r0) + half)
        c_lo, c_hi = max(0, int(c0) - half), min(self.width, int(c0) + half)
        if r_hi <= r_lo or c_hi <= c_lo:
            return None
        occ = grid[r_lo:r_hi, c_lo:c_hi] > self.p.occ_thresh
        if not np.any(occ):
            return None
        dist = ndimage.distance_transform_edt(~occ) * res
        p_hit = np.exp(-(dist ** 2) / (2.0 * self.p.sigma_hit ** 2))
        log_field = np.log(self.p.z_hit * p_hit + self.p.z_rand)
        return log_field, r_lo, c_lo

    def _score(self, field_info, poses, bx, by):
        """Log-verosimilitud del scan para un lote de poses (K, 3) -> (K,)."""
        log_field, r_lo, c_lo = field_info
        c = np.cos(poses[:, 2:3])
        s = np.sin(poses[:, 2:3])
        wx = poses[:, 0:1] + c * bx - s * by
        wy = poses[:, 1:2] + s * bx + c * by
        row, col = self.world_to_cell(wx, wy)
        row -= r_lo
        col -= c_lo
        h, w = log_field.shape
        inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        vals = np.full(wx.shape, math.log(self.p.z_rand))
        vals[inside] = log_field[row[inside], col[inside]]
        return vals.sum(axis=1)

    def _hill_climb(self, field_info, pose, bx, by):
        step = np.array([self.p.match_step_xy, self.p.match_step_xy,
                         self.p.match_step_theta])
        moves = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0],
                          [0, -1, 0], [0, 0, 1], [0, 0, -1]], dtype=float)
        best = np.asarray(pose, dtype=float).copy()
        best_score = self._score(field_info, best[None, :], bx, by)[0]
        start_score = best_score
        refinements = 0
        while refinements < self.p.match_refinements:
            cand = best[None, :] + moves * step[None, :]
            scores = self._score(field_info, cand, bx, by)
            k = int(np.argmax(scores))
            if scores[k] > best_score:
                best, best_score = cand[k], scores[k]
            else:
                step = step / 2.0
                refinements += 1
        best[2] = normalize_angle(best[2])
        return best, best_score, best_score - start_score

    def measurement_update(self, bx, by):
        """Scan matching por particula + actualizacion de pesos."""
        gains = []
        for i in range(self.poses.shape[0]):
            info = self._local_field(self.grids[i], self.poses[i])
            if info is None:
                continue
            pose, score, gain = self._hill_climb(info, self.poses[i], bx, by)
            self.poses[i] = pose
            self.log_w[i] += self.p.likelihood_exponent * score
            gains.append(gain)
        self.last_match_gain = float(np.mean(gains)) if gains else 0.0
        self.log_w -= np.max(self.log_w)

    # ------------------------------------------------------- 4. resampleo
    def maybe_resample(self):
        w = self.weights()
        n = w.size
        self.n_eff = 1.0 / np.sum(w ** 2)
        if self.n_eff >= self.p.resample_threshold * n:
            return False
        positions = (np.random.uniform() + np.arange(n)) / n
        cumsum = np.cumsum(w)
        cumsum[-1] = 1.0
        idx = np.searchsorted(cumsum, positions)
        self.poses = self.poses[idx].copy()
        # Cada particula necesita su propia copia del mapa
        seen = set()
        new_grids = []
        for j in idx:
            if j in seen:
                new_grids.append(self.grids[j].copy())
            else:
                new_grids.append(self.grids[j])
                seen.add(j)
        self.grids = new_grids
        self.log_w = np.zeros(n)
        return True

    # ------------------------------------------------- 5. mapa (inverso)
    def integrate_scan(self, grid, pose, ranges, angles, hit_mask):
        res = self.p.resolution
        # Origen del rayo = posicion del LIDAR en el mundo
        ox, oy = self.transform(pose, np.array(self.p.laser_x), np.array(self.p.laser_y))
        world_a = pose[2] + angles + self.p.laser_yaw
        ca, sa = np.cos(world_a), np.sin(world_a)

        # Celdas libres: muestreo cada media celda hasta justo antes del impacto
        step = res * 0.5
        n_steps = int(math.ceil(self.p.max_map_range / step))
        t = np.arange(n_steps) * step
        free_len = np.where(hit_mask, ranges - res, ranges)
        mask = t[None, :] < free_len[:, None]
        fx = ox + ca[:, None] * t[None, :]
        fy = oy + sa[:, None] * t[None, :]
        fr, fc = self.world_to_cell(fx[mask], fy[mask])
        ok = (fr >= 0) & (fr < self.height) & (fc >= 0) & (fc < self.width)
        free_idx = np.unique(fr[ok] * self.width + fc[ok])

        # Celdas ocupadas: punto final de los rayos con impacto
        hx = ox + ca[hit_mask] * ranges[hit_mask]
        hy = oy + sa[hit_mask] * ranges[hit_mask]
        hr, hc = self.world_to_cell(hx, hy)
        ok = (hr >= 0) & (hr < self.height) & (hc >= 0) & (hc < self.width)
        occ_idx = np.unique(hr[ok] * self.width + hc[ok])
        free_idx = np.setdiff1d(free_idx, occ_idx, assume_unique=True)

        flat = grid.reshape(-1)
        flat[free_idx] += self.p.l_free
        flat[occ_idx] += self.p.l_occ
        np.clip(flat, self.p.l_min, self.p.l_max, out=flat)

    # ----------------------------------------------------------- todo junto
    def update(self, delta, ranges, angles, range_min, range_max):
        """Un paso completo del filtro. Devuelve True si se resampleo."""
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        finite = np.isfinite(ranges)
        valid = (ranges > range_min) & (~finite | (ranges <= range_max))
        ranges, angles, finite = ranges[valid], angles[valid], finite[valid]

        # Para mapear: un rayo infinito o mas largo que max_map_range
        # solo libera celdas hasta max_map_range.
        hit = finite & (ranges < min(range_max * 0.99, self.p.max_map_range))
        map_r = np.where(hit, ranges, self.p.max_map_range)

        self.motion_update(delta)

        resampled = False
        if self.initialized:
            sel = np.zeros(ranges.size, dtype=bool)
            sel[::self.p.match_beam_step] = True
            sel &= hit
            if np.count_nonzero(sel) >= self.p.min_match_beams:
                bx, by = self.beams_to_robot_frame(ranges[sel], angles[sel])
                self.measurement_update(bx, by)
                resampled = self.maybe_resample()

        step = self.p.map_beam_step
        for i in range(self.poses.shape[0]):
            self.integrate_scan(self.grids[i], self.poses[i],
                                map_r[::step], angles[::step], hit[::step])
        self.initialized = True
        return resampled

    def occupancy(self, i=None):
        """Grilla trinaria (0 libre, 100 ocupado, -1 desconocido) de la particula i."""
        grid = self.grids[self.best_index() if i is None else i]
        out = np.full(grid.shape, -1, dtype=np.int8)
        out[grid < self.p.free_thresh] = 0
        out[grid > self.p.occ_thresh] = 100
        return out
