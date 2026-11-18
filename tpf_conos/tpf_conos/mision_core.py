"""Logica de la mision de conos sin ROS: rastreo de hipotesis, exploracion por
cobertura de camara y eleccion del punto de aproximacion.

Se apoya en tpf_nav.nav_core.Mapa (grilla con libre/ocupado/desconocido y
distancia a obstaculos)."""
import math
from collections import deque

import numpy as np


def normalizar(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def componer(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            normalizar(a[2] + b[2]))


def inversa(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


# ---------------------------------------------------------------- rastreo
class Hipotesis:
    _siguiente_id = 0

    def __init__(self, t, x, y, sigma):
        Hipotesis._siguiente_id += 1
        self.id = Hipotesis._siguiente_id
        w = 1.0 / max(sigma, 0.02) ** 2
        self.x, self.y, self.w = x, y, w
        self.n = 1
        self.t0 = self.t_ult = t
        self.fallos = 0
        self.estado = "candidato"     # candidato, confirmado, visitado, inaccesible

    def fusionar(self, t, x, y, sigma):
        w = 1.0 / max(sigma, 0.02) ** 2
        # Tope al peso acumulado: la estimacion sigue pudiendo moverse si la
        # localizacion mejora (no se congela tras muchas observaciones).
        tot = self.w + w
        self.x = (self.w * self.x + w * x) / tot
        self.y = (self.w * self.y + w * y) / tot
        self.w = min(tot, 400.0)
        self.n += 1
        self.t_ult = t
        self.fallos = 0

    @property
    def sigma(self):
        return 1.0 / math.sqrt(self.w)


class Rastreador:
    """Agrupa observaciones (en el marco map) en hipotesis de cono.

    Una hipotesis se confirma con min_obs observaciones repartidas en al
    menos min_lapso segundos (descarta reflejos de un solo cuadro). Las no
    confirmadas que deberian verse y no se ven acumulan fallos y se borran
    (evidencia negativa)."""

    def __init__(self, compuerta=0.45, compuerta_rel=0.15, min_obs=3,
                 min_lapso=0.8, max_fallos=4):
        self.compuerta = compuerta
        self.compuerta_rel = compuerta_rel
        self.min_obs = min_obs
        self.min_lapso = min_lapso
        self.max_fallos = max_fallos
        self.hipotesis = []

    def agregar(self, t, x, y, sigma, distancia=0.0):
        gate = self.compuerta + self.compuerta_rel * distancia
        mejor, dmin = None, gate
        for h in self.hipotesis:
            d = math.hypot(h.x - x, h.y - y)
            if d < dmin:
                mejor, dmin = h, d
        if mejor is None:
            mejor = Hipotesis(t, x, y, sigma)
            self.hipotesis.append(mejor)
        else:
            mejor.fusionar(t, x, y, sigma)
        if (mejor.estado == "candidato" and mejor.n >= self.min_obs and
                mejor.t_ult - mejor.t0 >= self.min_lapso):
            mejor.estado = "confirmado"
        return mejor

    def no_vistas(self, vistas_ids, deberia_verse):
        """vistas_ids: ids asociados en este cuadro. deberia_verse(h) -> bool."""
        quedan = []
        for h in self.hipotesis:
            if h.estado == "candidato" and h.id not in vistas_ids and deberia_verse(h):
                h.fallos += 1
                if h.fallos >= self.max_fallos:
                    continue
            quedan.append(h)
        self.hipotesis = quedan

    def pendientes(self):
        return [h for h in self.hipotesis if h.estado == "confirmado"]


# ------------------------------------------------------------ exploracion
class Explorador:
    """Exploracion por cobertura de camara (next-best-view codicioso).

    - "vistos": celdas libres del mapa que ya pasaron por el campo de vision
      de la camara a menos de rango metros y sin pared en el medio.
    - Candidatos: puntos de una grilla de paso m sobre lo libre con margen y
      alcanzable desde el robot.
    - Puntaje = ganancia (m2 libres no vistos visibles desde el candidato con
      un giro de 360) / (distancia geodesica + costo_giro). Se va al mejor y
      ahi se gira solo hacia los sectores que todavia tienen algo por ver."""

    def __init__(self, mapa, radio_seguro=0.35, paso=1.0, rango=3.5,
                 n_rayos=144, ganancia_min_m2=0.75, costo_giro=2.0, prohibido=None):
        self.mapa = mapa
        self.rango = rango
        self.n_rayos = n_rayos
        self.ganancia_min = ganancia_min_m2 / mapa.resolucion ** 2
        self.costo_giro = costo_giro
        self.seguro = mapa.libre & (mapa.distancia >= radio_seguro)
        if prohibido is not None:
            # Zonas prohibidas (islas de mesas): ni candidatos ni caminos por ahi.
            # La vista no se bloquea: la camara si ve entre las patas.
            self.seguro &= ~np.asarray(prohibido, dtype=bool)
        self.vistos = np.zeros(mapa.libre.shape, dtype=bool)
        self.descartados = set()
        paso_c = max(1, int(round(paso / mapa.resolucion)))
        filas, cols = np.nonzero(self.seguro)
        sel = (filas % paso_c == paso_c // 2) & (cols % paso_c == paso_c // 2)
        self.candidatos = list(zip(filas[sel].tolist(), cols[sel].tolist()))
        n_pasos = int(math.ceil(rango / (0.5 * mapa.resolucion)))
        self._radios = (np.arange(1, n_pasos + 1) * 0.5 * mapa.resolucion)

    # --- geometria
    def _celda(self, x, y):
        f, c = self.mapa.mundo_a_celda(x, y)
        return int(f), int(c)

    def visibles(self, x, y, yaw=0.0, fov=2 * math.pi):
        """Celdas libres visibles desde (x, y) dentro del abanico fov. Rayos
        vectorizados: cada rayo se corta en la primera celda ocupada o
        desconocida (la camara no "ve" a traves de lo no mapeado)."""
        n = max(3, int(self.n_rayos * fov / (2 * math.pi)))
        angs = yaw + np.linspace(-fov / 2, fov / 2, n)
        xs = x + np.cos(angs)[:, None] * self._radios[None, :]
        ys = y + np.sin(angs)[:, None] * self._radios[None, :]
        f, c = self.mapa.mundo_a_celda(xs, ys)
        dentro = (f >= 0) & (f < self.mapa.alto) & (c >= 0) & (c < self.mapa.ancho)
        f = np.clip(f, 0, self.mapa.alto - 1)
        c = np.clip(c, 0, self.mapa.ancho - 1)
        bloquea = ~self.mapa.libre[f, c] | ~dentro
        # Hasta el primer bloqueo (exclusive) por rayo.
        hay = bloquea.any(axis=1)
        primero = np.where(hay, bloquea.argmax(axis=1), bloquea.shape[1])
        ok = np.arange(bloquea.shape[1])[None, :] < primero[:, None]
        return f[ok], c[ok]

    def linea_de_vista(self, x0, y0, x1, y1):
        d = math.hypot(x1 - x0, y1 - y0)
        n = max(2, int(d / (0.5 * self.mapa.resolucion)))
        t = np.linspace(0.0, 1.0, n)
        f, c = self.mapa.mundo_a_celda(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        if f.min() < 0 or c.min() < 0 or f.max() >= self.mapa.alto or c.max() >= self.mapa.ancho:
            return False
        return not self.mapa.ocupado[f, c].any()

    def marcar_vistos(self, x, y, yaw, fov):
        f, c = self.visibles(x, y, yaw, fov)
        self.vistos[f, c] = True

    def fraccion_vista(self):
        return float((self.vistos & self.mapa.libre).sum()) / max(1, int(self.mapa.libre.sum()))

    def ganancia(self, x, y, yaw=0.0, fov=2 * math.pi):
        f, c = self.visibles(x, y, yaw, fov)
        if f.size == 0:
            return 0
        celdas = np.unique(f * self.mapa.ancho + c)
        return int((~self.vistos.ravel()[celdas]).sum())

    # --- distancias geodesicas
    def distancias(self, x, y, mascara=None):
        """BFS 8-conexo sobre la mascara (por defecto lo libre con margen).
        Devuelve una grilla de distancias en metros (inf = inalcanzable)."""
        libre = self.seguro if mascara is None else mascara
        dist = np.full(libre.shape, np.inf)
        f0, c0 = self._celda(x, y)
        if not (0 <= f0 < libre.shape[0] and 0 <= c0 < libre.shape[1]):
            return dist
        if not libre[f0, c0]:
            # El robot puede estar dentro del margen: arrancar en la celda
            # libre mas cercana.
            fs, cs = np.nonzero(libre)
            if fs.size == 0:
                return dist
            k = np.argmin((fs - f0) ** 2 + (cs - c0) ** 2)
            f0, c0 = int(fs[k]), int(cs[k])
        r = self.mapa.resolucion
        dist[f0, c0] = 0.0
        cola = deque([(f0, c0)])
        vecinos = [(-1, 0, r), (1, 0, r), (0, -1, r), (0, 1, r),
                   (-1, -1, r * 1.4142), (-1, 1, r * 1.4142),
                   (1, -1, r * 1.4142), (1, 1, r * 1.4142)]
        alto, ancho = libre.shape
        while cola:
            f, c = cola.popleft()
            d = dist[f, c]
            for df, dc, paso in vecinos:
                nf, nc = f + df, c + dc
                if 0 <= nf < alto and 0 <= nc < ancho and libre[nf, nc] and d + paso < dist[nf, nc]:
                    dist[nf, nc] = d + paso
                    cola.append((nf, nc))
        return dist

    # --- decisiones
    def siguiente_punto(self, x, y, dist=None):
        """Mejor punto de observacion o None si ya no queda nada por ver."""
        dist = self.distancias(x, y) if dist is None else dist
        mejor, puntaje_max = None, 0.0
        for fc in self.candidatos:
            if fc in self.descartados or not math.isfinite(dist[fc]):
                continue
            px, py = self.mapa.celda_a_mundo(*fc)
            g = self.ganancia(px, py)
            if g < self.ganancia_min:
                continue
            puntaje = g / (dist[fc] + self.costo_giro)
            if puntaje > puntaje_max:
                mejor, puntaje_max = fc, puntaje
        if mejor is None:
            return None
        return self.mapa.celda_a_mundo(*mejor) + (mejor,)

    def descartar(self, fc):
        self.descartados.add(fc)

    def sectores_a_mirar(self, x, y, yaw_actual, fov, n=6, min_m2=0.3):
        """Orientaciones (en orden de barrido desde yaw_actual) cuyo abanico
        todavia tiene al menos min_m2 sin ver."""
        umbral = min_m2 / self.mapa.resolucion ** 2
        yaws = [normalizar(yaw_actual + 2 * math.pi * k / n) for k in range(1, n + 1)]
        return [a for a in yaws if self.ganancia(x, y, a, fov) >= umbral]

    def puntos_de_aproximacion(self, cx, cy, rx, ry, radios=(0.55, 0.75, 1.0),
                               n=16, dist=None):
        """Poses (x, y, yaw mirando al cono) alrededor del cono, alcanzables y
        ordenadas por distancia geodesica desde el robot. Como se ordena por
        camino y no en linea recta, si el cono se vio por un hueco de la pared
        se elige un punto del lado del cono y el robot da la vuelta."""
        dist = self.distancias(rx, ry) if dist is None else dist
        salida = []
        for r in radios:
            for k in range(n):
                a = 2 * math.pi * k / n
                px, py = cx + r * math.cos(a), cy + r * math.sin(a)
                f, c = self._celda(px, py)
                if not (0 <= f < self.mapa.alto and 0 <= c < self.mapa.ancho):
                    continue
                if not math.isfinite(dist[f, c]):
                    continue
                if not self.linea_de_vista(px, py, cx, cy):
                    continue
                yaw = math.atan2(cy - py, cx - px)
                salida.append((dist[f, c] + 0.5 * (r - radios[0]), px, py, yaw))
            if len(salida) >= 3:
                break
        salida.sort()
        return [(x, y, yaw) for _, x, y, yaw in salida]


def en_campo_de_vision(pose_cam, punto, fov, rango_max, rango_min=0.25):
    x, y, yaw = pose_cam
    dx, dy = punto[0] - x, punto[1] - y
    d = math.hypot(dx, dy)
    return rango_min <= d <= rango_max and abs(normalizar(math.atan2(dy, dx) - yaw)) <= fov / 2
