"""A* global sobre una grilla de ocupacion (punto 3.3 del enunciado): viabilidad del mapa para navegar."""
import heapq, math, time
import numpy as np
from scipy import ndimage

SQ2 = math.sqrt(2.0)
VEC = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]


def espacio_libre(occ, res, radio, desconocido_libre=False):
    """True donde el centro del robot puede estar: libre y a >= radio de todo obstaculo (y del desconocido)."""
    bloq = (occ == 100) if desconocido_libre else (occ != 0)
    dist = ndimage.distance_transform_edt(~bloq)*res
    return (occ == 0) & (dist >= radio), dist


def astar(libre, costo_extra, ini, fin):
    """A* 8-conexo. libre: bool (fila, col). Devuelve lista de celdas o None."""
    if not (libre[ini] and libre[fin]): return None
    H, W = libre.shape
    g = np.full(libre.shape, np.inf); g[ini] = 0.0
    padre = {}
    h = lambda r, c: math.hypot(r-fin[0], c-fin[1])
    pq = [(h(*ini), 0.0, ini)]
    while pq:
        f, gc, cur = heapq.heappop(pq)
        if cur == fin:
            path = [cur]
            while cur in padre: cur = padre[cur]; path.append(cur)
            return path[::-1]
        if gc > g[cur]: continue
        for dr, dc, w in VEC:
            r, c = cur[0]+dr, cur[1]+dc
            if 0 <= r < H and 0 <= c < W and libre[r, c]:
                if dr and dc and not (libre[cur[0], c] and libre[r, cur[1]]): continue   # sin cortar esquinas
                ng = gc + w + costo_extra[r, c]
                if ng < g[r, c]:
                    g[r, c] = ng; padre[(r, c)] = cur
                    heapq.heappush(pq, (ng + h(r, c), ng, (r, c)))
    return None


def costo_proximidad(dist, res, peso=3.0, dmax=0.6):
    """Penaliza (como en tpf_nav: path_proximity_*) pasar cerca de paredes."""
    d = np.clip(dist, 0, dmax)
    return peso*(1.0 - d/dmax)


def celda_a_mundo(rc, ox, oy, res):
    return ox + (rc[1]+0.5)*res, oy + (rc[0]+0.5)*res


def mundo_a_celda(x, y, ox, oy, res):
    return int((y-oy)/res), int((x-ox)/res)


def largo(path, res):
    return sum(math.hypot(a[0]-b[0], a[1]-b[1]) for a, b in zip(path[:-1], path[1:]))*res
