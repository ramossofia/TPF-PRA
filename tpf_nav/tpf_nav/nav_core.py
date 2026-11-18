"""
Logica de navegacion 2D independiente de ROS.

Incluye localizacion Monte Carlo, planificacion A* sobre grilla inflada y
control Pure Pursuit. Los mensajes ROS se adaptan en nav_node.py.
"""
import heapq
import math
import numpy as np

try:
    from scipy import ndimage
except Exception:
    ndimage = None


def normalizar_angulo(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def componer(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1],
            a[1] + s*b[0] + c*b[1],
            normalizar_angulo(a[2] + b[2]))


def inversa(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c*a[0] - s*a[1], s*a[0] - c*a[1], -a[2])


def relativo(a, b):
    return componer(inversa(a), b)


class Mapa:
    """Mapa ROS OccupancyGrid: -1 desconocido, 0 libre, 100 ocupado."""

    def __init__(self, datos, ancho, alto, resolucion, origen_x, origen_y,
                 umbral_ocupado=50):
        self.ancho = int(ancho)
        self.alto = int(alto)
        self.resolucion = float(resolucion)
        self.origen_x = float(origen_x)
        self.origen_y = float(origen_y)
        self.datos = np.asarray(datos, dtype=np.int16).reshape(self.alto, self.ancho)
        self.umbral_ocupado = int(umbral_ocupado)
        self.ocupado = self.datos >= self.umbral_ocupado
        self.desconocido = self.datos < 0
        self.libre = (~self.ocupado) & (~self.desconocido)
        self.distancia = self._distancia_a_obstaculo()

    def _distancia_a_obstaculo(self):
        obstaculos = self.ocupado
        if not np.any(obstaculos):
            return np.full(obstaculos.shape, 5.0, dtype=float)
        if ndimage is not None:
            return ndimage.distance_transform_edt(~obstaculos) * self.resolucion
        # Alternativa simple para entornos sin SciPy.
        dist = np.full(obstaculos.shape, np.inf, dtype=float)
        dist[obstaculos] = 0.0
        for _ in range(max(self.ancho, self.alto)):
            anterior = dist.copy()
            dist[1:, :] = np.minimum(dist[1:, :], anterior[:-1, :] + self.resolucion)
            dist[:-1, :] = np.minimum(dist[:-1, :], anterior[1:, :] + self.resolucion)
            dist[:, 1:] = np.minimum(dist[:, 1:], anterior[:, :-1] + self.resolucion)
            dist[:, :-1] = np.minimum(dist[:, :-1], anterior[:, 1:] + self.resolucion)
            if np.array_equal(dist, anterior):
                break
        return dist

    def mundo_a_celda(self, x, y):
        col = np.floor((np.asarray(x) - self.origen_x) / self.resolucion).astype(int)
        fila = np.floor((np.asarray(y) - self.origen_y) / self.resolucion).astype(int)
        return fila, col

    def celda_a_mundo(self, fila, col):
        return (self.origen_x + (float(col) + 0.5) * self.resolucion,
                self.origen_y + (float(fila) + 0.5) * self.resolucion)

    def valida(self, fila, col):
        return 0 <= fila < self.alto and 0 <= col < self.ancho

    def es_libre(self, fila, col):
        return self.valida(fila, col) and self.libre[fila, col]


class LocalizadorParticulas:
    """Filtro Monte Carlo con modelo odometrico y likelihood field del LIDAR."""

    def __init__(self, cantidad=400, sigma_hit=0.18, alpha=(0.03, 0.03, 0.04),
                 semilla=None, z_rand=0.05, exponente_verosimilitud=1.0,
                 fraccion_aleatoria=0.0, std_inyeccion=0.30,
                 min_mov_xy=0.0, min_mov_yaw=0.0):
        """
        z_rand: piso del modelo de medicion (mezcla hit + aleatorio).
        exponente_verosimilitud: templado (<1 aplana la verosimilitud y evita
            colapsar la nube con un solo scan).
        fraccion_aleatoria: fraccion de particulas re-sembradas alrededor de la
            estimacion en cada remuestreo (recuperacion ante errores de pose).
        min_mov_xy / min_mov_yaw: si el robot se movio menos que esto desde la
            ultima correccion, no se corrige con el LIDAR (evita empobrecer las
            particulas con el robot quieto).
        """
        if cantidad < 50:
            raise ValueError("Se requieren al menos 50 particulas")
        self.cantidad = int(cantidad)
        self.sigma_hit = float(sigma_hit)
        self.alpha = tuple(alpha)
        self.z_rand = float(z_rand)
        self.exponente = float(exponente_verosimilitud)
        self.fraccion_aleatoria = float(fraccion_aleatoria)
        self.std_inyeccion = float(std_inyeccion)
        self.min_mov_xy = float(min_mov_xy)
        self.min_mov_yaw = float(min_mov_yaw)
        self._pendiente = (0.0, 0.0, 0.0)
        self._primera = True
        self.correcciones = 0
        self.correcciones_omitidas = 0
        self.rng = np.random.default_rng(semilla)
        self.particulas = None
        self.pesos = None
        self.mapa = None
        self.n_efectivo = 0.0
        self.inicializado = False

    def establecer_mapa(self, mapa):
        self.mapa = mapa

    def inicializar(self, pose, covarianza=None):
        if self.mapa is None:
            raise RuntimeError("No hay mapa para localizar")
        cov = np.asarray(covarianza if covarianza is not None else
                         [0.20**2, 0.20**2, 0.15**2], dtype=float)
        desv = np.sqrt(np.maximum(cov, 1e-6))
        self.particulas = np.empty((self.cantidad, 3), dtype=float)
        self.particulas[:, 0] = self.rng.normal(pose[0], desv[0], self.cantidad)
        self.particulas[:, 1] = self.rng.normal(pose[1], desv[1], self.cantidad)
        self.particulas[:, 2] = self.rng.normal(pose[2], desv[2], self.cantidad)
        self.particulas[:, 2] = normalizar_angulo(self.particulas[:, 2])
        self.pesos = np.full(self.cantidad, 1.0 / self.cantidad)
        self.inicializado = True
        self._pendiente = (0.0, 0.0, 0.0)
        self._primera = True

    def prediccion(self, delta):
        if not self.inicializado:
            return
        dx, dy, dth = delta
        a1, a2, a3 = self.alpha
        sx = math.sqrt(max(1e-8, a1*dx*dx + a2*dy*dy))
        sy = math.sqrt(max(1e-8, a2*dx*dx + a1*dy*dy))
        st = math.sqrt(max(1e-8, a3*(dx*dx + dy*dy) + 0.02*dth*dth))
        ruido = self.rng.normal(size=(self.cantidad, 3))
        dxs, dys, dths = dx + sx*ruido[:, 0], dy + sy*ruido[:, 1], dth + st*ruido[:, 2]
        th = self.particulas[:, 2].copy()
        self.particulas[:, 0] += np.cos(th)*dxs - np.sin(th)*dys
        self.particulas[:, 1] += np.sin(th)*dxs + np.cos(th)*dys
        self.particulas[:, 2] = normalizar_angulo(th + dths)

    def _medicion(self, ranges, angles, range_min, range_max, laser_pose=(0, 0, 0),
                  paso=5, max_rayos=60):
        indices = np.arange(0, len(ranges), max(1, int(paso)))
        r = np.asarray(ranges, dtype=float)[indices]
        a = np.asarray(angles, dtype=float)[indices]
        validos = np.isfinite(r) & (r > range_min + 0.02) & (r < min(range_max, 6.0))
        r, a = r[validos], a[validos]
        if r.size > max_rayos:
            sel = np.linspace(0, r.size - 1, max_rayos).astype(int)
            r, a = r[sel], a[sel]
        if r.size < 5:
            return
        lx, ly, lth = laser_pose
        bx = lx + r*np.cos(a + lth)
        by = ly + r*np.sin(a + lth)
        th = self.particulas[:, 2:3]
        wx = self.particulas[:, 0:1] + np.cos(th)*bx - np.sin(th)*by
        wy = self.particulas[:, 1:2] + np.sin(th)*bx + np.cos(th)*by
        filas, cols = self.mapa.mundo_a_celda(wx, wy)
        dentro = ((filas >= 0) & (filas < self.mapa.alto) &
                  (cols >= 0) & (cols < self.mapa.ancho))
        dist = np.full(wx.shape, 2.0, dtype=float)
        dist[dentro] = self.mapa.distancia[filas[dentro], cols[dentro]]
        # Likelihood field: una lectura cercana a una celda ocupada aporta evidencia.
        p_hit = np.exp(-0.5*(dist/self.sigma_hit)**2)
        p = self.z_rand + (1.0 - self.z_rand)*p_hit
        log_likelihood = self.exponente*np.sum(np.log(np.maximum(p, 1e-12)), axis=1)
        log_w = np.log(np.maximum(self.pesos, 1e-300)) + log_likelihood
        log_w -= np.max(log_w)
        w = np.exp(log_w)
        total = np.sum(w)
        if not np.isfinite(total) or total <= 0:
            return
        self.pesos = w / total
        self.n_efectivo = 1.0 / np.sum(self.pesos**2)
        if self.n_efectivo < 0.55*self.cantidad:
            self._resamplear()

    def _resamplear(self):
        posiciones = (self.rng.random() + np.arange(self.cantidad)) / self.cantidad
        acumulados = np.cumsum(self.pesos)
        acumulados[-1] = 1.0
        indices = np.searchsorted(acumulados, posiciones)
        self.particulas = self.particulas[indices].copy()
        self.pesos.fill(1.0/self.cantidad)
        self._inyectar_aleatorias()

    def _inyectar_aleatorias(self):
        """Reemplaza una fraccion de particulas por muestras dispersas en torno a
        la estimacion, solo en celdas libres. Permite recuperarse de una nube
        colapsada en un minimo local sin hacer localizacion global."""
        n = int(round(self.fraccion_aleatoria*self.cantidad))
        if n <= 0 or self.mapa is None:
            return
        x, y, th = self.estimar()
        cand = np.column_stack([
            self.rng.normal(x, self.std_inyeccion, 4*n),
            self.rng.normal(y, self.std_inyeccion, 4*n),
            self.rng.normal(th, 0.5*self.std_inyeccion + 0.1, 4*n)])
        filas, cols = self.mapa.mundo_a_celda(cand[:, 0], cand[:, 1])
        ok = ((filas >= 0) & (filas < self.mapa.alto) &
              (cols >= 0) & (cols < self.mapa.ancho))
        ok[ok] = self.mapa.libre[filas[ok], cols[ok]]
        cand = cand[ok][:n]
        if len(cand) == 0:
            return
        cand[:, 2] = normalizar_angulo(cand[:, 2])
        idx = self.rng.choice(self.cantidad, size=len(cand), replace=False)
        self.particulas[idx] = cand

    def actualizar(self, delta, ranges, angles, range_min, range_max,
                   laser_pose=(0, 0, 0)):
        if not self.inicializado or self.mapa is None:
            return None
        # Acumula el movimiento hasta superar el umbral minimo de correccion.
        self._pendiente = componer(self._pendiente, delta)
        mov = math.hypot(self._pendiente[0], self._pendiente[1])
        if (not self._primera and mov < self.min_mov_xy and
                abs(self._pendiente[2]) < self.min_mov_yaw):
            self.correcciones_omitidas += 1
            return self.estimar()
        self.prediccion(self._pendiente)
        self._pendiente = (0.0, 0.0, 0.0)
        self._primera = False
        self.correcciones += 1
        self._medicion(ranges, angles, range_min, range_max, laser_pose)
        return self.estimar()

    def estimar(self):
        if not self.inicializado:
            return None
        x = float(np.sum(self.pesos*self.particulas[:, 0]))
        y = float(np.sum(self.pesos*self.particulas[:, 1]))
        s = float(np.sum(self.pesos*np.sin(self.particulas[:, 2])))
        c = float(np.sum(self.pesos*np.cos(self.particulas[:, 2])))
        th = math.atan2(s, c)
        return (x, y, th)

    def incertidumbre(self):
        if not self.inicializado:
            return (float("inf"),)*3
        media = self.estimar()
        dx = self.particulas[:, 0] - media[0]
        dy = self.particulas[:, 1] - media[1]
        da = normalizar_angulo(self.particulas[:, 2] - media[2])
        return (float(np.sqrt(np.sum(self.pesos*dx*dx))),
                float(np.sqrt(np.sum(self.pesos*dy*dy))),
                float(np.sqrt(np.sum(self.pesos*da*da))))


def inflar_obstaculos(mapa, radio):
    """Devuelve mascara de celdas no transitables con margen de seguridad."""
    radio_celdas = max(1, int(math.ceil(radio / mapa.resolucion)))
    if ndimage is not None:
        yy, xx = np.ogrid[-radio_celdas:radio_celdas+1,
                          -radio_celdas:radio_celdas+1]
        estructura = (xx*xx + yy*yy) <= radio_celdas**2
        return ndimage.binary_dilation(mapa.ocupado | mapa.desconocido,
                                       structure=estructura)
    base = mapa.ocupado | mapa.desconocido
    salida = base.copy()
    for dy in range(-radio_celdas, radio_celdas+1):
        for dx in range(-radio_celdas, radio_celdas+1):
            if dx*dx + dy*dy <= radio_celdas**2:
                origen_y = slice(max(0, -dy), min(mapa.alto, mapa.alto-dy))
                origen_x = slice(max(0, -dx), min(mapa.ancho, mapa.ancho-dx))
                destino_y = slice(max(0, dy), min(mapa.alto, mapa.alto+dy))
                destino_x = slice(max(0, dx), min(mapa.ancho, mapa.ancho+dx))
                salida[destino_y, destino_x] |= base[origen_y, origen_x]
    return salida


def dilatar(mascara, radio, resolucion):
    """Agranda una mascara booleana `radio` metros (disco)."""
    mascara = np.asarray(mascara, dtype=bool)
    radio_celdas = int(math.ceil(radio / resolucion))
    if radio_celdas <= 0 or not mascara.any():
        return mascara.copy()
    yy, xx = np.ogrid[-radio_celdas:radio_celdas+1, -radio_celdas:radio_celdas+1]
    disco = (xx*xx + yy*yy) <= radio_celdas**2
    if ndimage is not None:
        return ndimage.binary_dilation(mascara, structure=disco)
    alto, ancho = mascara.shape
    salida = mascara.copy()
    for dy, dx in zip(*np.nonzero(disco)):
        dy, dx = int(dy) - radio_celdas, int(dx) - radio_celdas
        salida[max(0, dy):alto+min(0, dy), max(0, dx):ancho+min(0, dx)] |= \
            mascara[max(0, -dy):alto-max(0, dy), max(0, -dx):ancho-max(0, dx)]
    return salida


def mascara_poligonos(mapa, poligonos, margen=0.0):
    """Celdas del mapa cuyo centro cae dentro de alguno de los poligonos
    (listas de (x, y) en metros, frame del mapa), agrandadas `margen` metros.
    Se usa para las zonas prohibidas: islas de mesas y sillas que el LIDAR
    solo ve como patas sueltas y que el planificador cruzaria entre pata y pata."""
    salida = np.zeros((mapa.alto, mapa.ancho), dtype=bool)
    if not poligonos:
        return salida
    filas, cols = np.mgrid[0:mapa.alto, 0:mapa.ancho]
    xs = mapa.origen_x + (cols + 0.5) * mapa.resolucion
    ys = mapa.origen_y + (filas + 0.5) * mapa.resolucion
    for pol in poligonos:
        dentro = np.zeros_like(salida)
        n = len(pol)
        for i in range(n):
            (x1, y1), (x2, y2) = pol[i], pol[(i + 1) % n]
            if y1 == y2:
                continue
            cruza = (y1 > ys) != (y2 > ys)
            x_corte = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
            dentro ^= cruza & (xs < x_corte)
        salida |= dentro
    return dilatar(salida, margen, mapa.resolucion) if margen > 0 else salida


def cargar_zonas(ruta):
    """Lee un YAML de zonas prohibidas:
        margen: 0.25
        zonas:
          - nombre: isla_1
            puntos: [[x1, y1], [x2, y2], [x3, y3], ...]
    Devuelve (lista de poligonos, margen). Ruta vacia -> ([], 0.0)."""
    if not ruta:
        return [], 0.0
    import yaml
    with open(ruta) as f:
        datos = yaml.safe_load(f) or {}
    poligonos = []
    for zona in datos.get("zonas", []) or []:
        puntos = [(float(p[0]), float(p[1])) for p in zona["puntos"]]
        if len(puntos) < 3:
            raise ValueError(f"zona {zona.get('nombre', '?')}: hacen falta 3 puntos o mas")
        poligonos.append(puntos)
    return poligonos, float(datos.get("margen", 0.0))


def _segmento_libre(a, b, bloqueado, distancia, despeje_min):
    """True si el segmento entre las celdas a y b no toca celdas bloqueadas y
    no pasa mas cerca de los obstaculos que despeje_min (metros)."""
    n = int(max(abs(b[0]-a[0]), abs(b[1]-a[1]))) * 2 + 1
    f = np.rint(np.linspace(a[0], b[0], n)).astype(int)
    c = np.rint(np.linspace(a[1], b[1], n)).astype(int)
    return not bloqueado[f, c].any() and distancia[f, c].min() >= despeje_min


def _suavizar_camino(celdas, bloqueado, distancia, tolerancia):
    """Reemplaza la escalera de A* (solo 8 direcciones) por tramos rectos.
    Desde cada vertice se estira el tramo mientras: no cruce celdas bloqueadas
    (paredes infladas, zonas prohibidas, obstaculos) y no pase mas cerca de los
    obstaculos que el tramo de A* que reemplaza (asi no pierde el despeje que
    eligio el costo por cercania). Devuelve la lista de celdas vertice."""
    salida = [celdas[0]]
    i, n = 0, len(celdas)
    while i < n - 1:
        j = i + 1
        despeje = min(distancia[celdas[i]], distancia[celdas[j]])
        while j + 1 < n:
            despeje_sig = min(despeje, distancia[celdas[j + 1]])
            if not _segmento_libre(celdas[i], celdas[j + 1], bloqueado, distancia,
                                   despeje_sig - tolerancia):
                break
            despeje = despeje_sig
            j += 1
        salida.append(celdas[j])
        i = j
    return salida


def planificar_astar(mapa, inicio, objetivo, radio_robot=0.22, mascara_extra=None,
                     peso_cercania=0.0, distancia_cercania=0.6, suavizar=False):
    """A* 8-conexo. Devuelve una lista de poses XY en metros o [] si no hay ruta.

    peso_cercania > 0 agrega un costo por cercania a obstaculos: cada paso se
    multiplica por 1 + peso*(1 - d/distancia_cercania) para d < distancia_cercania.
    El factor es >= 1, asi que la heuristica euclidea sigue siendo admisible."""
    bloqueado = inflar_obstaculos(mapa, radio_robot)
    if mascara_extra is not None:
        bloqueado |= np.asarray(mascara_extra, dtype=bool)
    fi, ci = mapa.mundo_a_celda(inicio[0], inicio[1])
    fg, cg = mapa.mundo_a_celda(objetivo[0], objetivo[1])
    fi, ci, fg, cg = int(fi), int(ci), int(fg), int(cg)
    if not mapa.valida(fi, ci) or not mapa.valida(fg, cg):
        return []
    # No se debe cambiar silenciosamente un objetivo marcado sobre una pared.
    if bloqueado[fg, cg]:
        return []
    if bloqueado[fi, ci]:
        # La pose estimada puede caer dentro de la zona inflada; buscar salida cercana.
        candidatos = []
        radio = max(2, int(math.ceil(0.45 / mapa.resolucion)))
        for dy in range(-radio, radio+1):
            for dx in range(-radio, radio+1):
                y, x = fi+dy, ci+dx
                if mapa.valida(y, x) and not bloqueado[y, x]:
                    candidatos.append((dy*dy+dx*dx, y, x))
        if not candidatos:
            return []
        _, fi, ci = min(candidatos)

    if peso_cercania > 0:
        factor_costo = 1.0 + peso_cercania*np.clip(
            1.0 - mapa.distancia/max(distancia_cercania, 1e-6), 0.0, 1.0)
    else:
        factor_costo = np.ones(mapa.distancia.shape)
    movimientos = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                   (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
                   (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    inicio_nodo = (fi, ci)
    meta = (fg, cg)
    cola = [(0.0, inicio_nodo)]
    anterior = {}
    costo = {inicio_nodo: 0.0}
    visitados = set()
    while cola:
        _, actual = heapq.heappop(cola)
        if actual in visitados:
            continue
        if actual == meta:
            break
        visitados.add(actual)
        y, x = actual
        for dy, dx, paso in movimientos:
            ny, nx = y+dy, x+dx
            if not mapa.valida(ny, nx) or bloqueado[ny, nx]:
                continue
            if dy and dx and (bloqueado[y, nx] or bloqueado[ny, x]):
                continue
            vecino = (ny, nx)
            nuevo = costo[actual] + paso*factor_costo[ny, nx]
            if nuevo < costo.get(vecino, float("inf")):
                costo[vecino] = nuevo
                anterior[vecino] = actual
                heur = math.hypot(fg-ny, cg-nx)
                heapq.heappush(cola, (nuevo+heur, vecino))
    if meta not in costo:
        return []
    celdas = [meta]
    while celdas[-1] != inicio_nodo:
        celdas.append(anterior[celdas[-1]])
    celdas.reverse()
    if suavizar and len(celdas) > 2:
        return [mapa.celda_a_mundo(y, x)
                for y, x in _suavizar_camino(celdas, bloqueado, mapa.distancia,
                                             0.5 * mapa.resolucion)]
    puntos = [mapa.celda_a_mundo(y, x) for y, x in celdas]
    # Reduccion conservadora de puntos colineales (no modifica seguridad de A*).
    if len(puntos) > 2:
        reducidos = [puntos[0]]
        direccion = None
        for i in range(1, len(puntos)):
            nuevo_dir = (round(puntos[i][0]-puntos[i-1][0], 5),
                         round(puntos[i][1]-puntos[i-1][1], 5))
            if direccion is not None and nuevo_dir != direccion:
                reducidos.append(puntos[i-1])
            direccion = nuevo_dir
        reducidos.append(puntos[-1])
        puntos = reducidos
    return puntos


def _punto_adelante(camino, indice, x, y, lookahead):
    """Punto del camino a distancia 'lookahead' (a lo largo de la ruta) de la
    proyeccion del robot. Devuelve (punto, indice_de_segmento_actual)."""
    n = len(camino)
    # Segmento mas cercano a partir del indice actual (progreso monotono).
    mejor, mejor_d, mejor_t = indice, float("inf"), 0.0
    for k in range(indice, min(n-1, indice+30)):
        ax, ay = camino[k]
        bx, by = camino[k+1]
        sx, sy = bx-ax, by-ay
        l2 = sx*sx + sy*sy
        t = 0.0 if l2 < 1e-12 else max(0.0, min(1.0, ((x-ax)*sx + (y-ay)*sy)/l2))
        d = math.hypot(ax+t*sx-x, ay+t*sy-y)
        if d < mejor_d - 1e-9:
            mejor, mejor_d, mejor_t = k, d, t
    k = mejor
    ax, ay = camino[k]
    bx, by = camino[k+1]
    px, py = ax+mejor_t*(bx-ax), ay+mejor_t*(by-ay)
    restante = lookahead
    while True:
        bx, by = camino[k+1]
        tramo = math.hypot(bx-px, by-py)
        if tramo >= restante:
            f = restante/tramo if tramo > 1e-9 else 0.0
            return (px+f*(bx-px), py+f*(by-py)), mejor
        restante -= tramo
        px, py = bx, by
        k += 1
        if k >= n-1:
            return camino[-1], mejor


def pure_pursuit(pose, camino, indice, lookahead=0.35, velocidad=0.18,
                 velocidad_angular_max=1.0, distancia_frenado=0.5):
    """Pure Pursuit con punto a distancia 'lookahead' sobre la ruta.

    Devuelve (v, w, nuevo_indice) con indice = segmento actual de la ruta.
    Reduce la velocidad al acercarse al final (distancia_frenado) y en giros."""
    if not camino:
        return 0.0, 0.0, indice
    x, y, th = pose
    if len(camino) == 1:
        objetivo, i = camino[0], 0
    else:
        i = max(0, min(int(indice), len(camino)-2))
        objetivo, i = _punto_adelante(camino, i, x, y, lookahead)
    dx, dy = objetivo[0]-x, objetivo[1]-y
    distancia = math.hypot(dx, dy)
    if distancia < 1e-6:
        return 0.0, 0.0, i
    angulo = normalizar_angulo(math.atan2(dy, dx)-th)
    v = velocidad*max(0.15, math.cos(angulo))
    if abs(angulo) > 0.8:
        v *= 0.35
    restante = math.hypot(camino[-1][0]-x, camino[-1][1]-y)
    if restante < distancia_frenado:
        v = min(v, max(0.05, velocidad*restante/distancia_frenado))
    w = 2.0*v*math.sin(angulo)/max(distancia, 1e-2)
    if abs(angulo) > 0.8:   # girar casi en el lugar si el objetivo esta de costado
        w = math.copysign(velocidad_angular_max*0.6, angulo)
    w = max(-velocidad_angular_max, min(velocidad_angular_max, w))
    return v, w, i


def en_zona_de_llegada(distancia, tolerancia, tolerancia_salida, enganchado):
    """Histeresis de llegada: se entra a la fase de giro final con
    distancia <= tolerancia, pero una vez adentro solo se sale si la distancia
    supera tolerancia_salida. Sin esto, el ruido de la estimacion mientras el
    robot gira en el lugar lo saca y lo vuelve a meter en la tolerancia, y
    alterna entre giro final y Pure Pursuit sin avanzar (falso atasco)."""
    limite = max(tolerancia, tolerancia_salida) if enganchado else tolerancia
    return distancia <= limite


def comando_giro_final(pose, objetivo, tolerancia_angular=0.06, k=1.8,
                       max_angular=0.6):
    error = normalizar_angulo(objetivo[2]-pose[2])
    if abs(error) <= tolerancia_angular:
        return 0.0, True
    return max(-max_angular, min(max_angular, k*error)), False



# ---------------------------------------------------------------------------
# Supervision de localizacion, obstaculos no mapeados y recuperacion
# ---------------------------------------------------------------------------

def limitar_covarianza_inicial(varianzas, max_std_xy=0.35, max_std_yaw=0.30):
    """RViz publica por defecto sigma_xy ~ 0.5 m y sigma_yaw ~ 0.26 rad.
    Se acota para que la nube inicial no exceda el umbral de perdida."""
    vx, vy, vt = varianzas
    return [min(vx, max_std_xy**2), min(vy, max_std_xy**2),
            min(vt, max_std_yaw**2)]


class MonitorLocalizacion:
    """Decide si la localizacion esta perdida, con gracia inicial, tiempo de
    sostenimiento e histeresis para recuperarse sola."""

    def __init__(self, max_pos=0.8, max_yaw=0.7, gracia=5.0, sostener=2.0,
                 factor_recuperacion=0.6):
        self.max_pos, self.max_yaw = max_pos, max_yaw
        self.gracia, self.sostener = gracia, sostener
        self.factor = factor_recuperacion
        self.t_init = None
        self.t_exceso = None
        self.perdida = False

    def reiniciar(self, t):
        self.t_init, self.t_exceso, self.perdida = t, None, False

    def actualizar(self, t, sigma_pos, sigma_yaw):
        """sigma_pos = hypot(sx, sy). Devuelve True si esta perdida."""
        if self.t_init is None:
            self.t_init = t
        excede = sigma_pos > self.max_pos or sigma_yaw > self.max_yaw
        bajo = (sigma_pos < self.factor*self.max_pos and
                sigma_yaw < self.factor*self.max_yaw)
        if self.perdida:
            if bajo:
                self.perdida, self.t_exceso = False, None
            return self.perdida
        if t - self.t_init < self.gracia:
            return False
        if excede:
            if self.t_exceso is None:
                self.t_exceso = t
            if t - self.t_exceso >= self.sostener:
                self.perdida = True
        else:
            self.t_exceso = None
        return self.perdida


def puntos_no_mapeados(mapa, pose, ranges, angles, range_min, range_max,
                       laser_pose=(0, 0, 0), umbral=0.25, max_rango=3.0,
                       min_puntos=2, tol_angular=0.05):
    """Retornos del LIDAR que NO se explican con el mapa estatico.

    Un retorno es 'nuevo' si cae a mas de 'umbral' metros de toda celda ocupada
    del mapa. Paredes, puertas y esquinas mapeadas quedan excluidas (la
    tolerancia debe superar el error de localizacion; se amplia con el rango
    en 'tol_angular' m por metro porque un error de yaw se magnifica con la
    distancia). Devuelve un arreglo
    (N, 2) en coordenadas del mapa; vacio si hay menos de 'min_puntos'
    (filtra lecturas espurias aisladas)."""
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    ok = np.isfinite(r) & (r > range_min + 0.02) & (r < min(range_max, max_rango))
    if not np.any(ok):
        return np.empty((0, 2))
    r, a = r[ok], a[ok]
    lx, ly, lth = laser_pose
    bx, by = lx + r*np.cos(a+lth), ly + r*np.sin(a+lth)
    c, s_ = math.cos(pose[2]), math.sin(pose[2])
    wx = pose[0] + c*bx - s_*by
    wy = pose[1] + s_*bx + c*by
    filas, cols = mapa.mundo_a_celda(wx, wy)
    dentro = ((filas >= 0) & (filas < mapa.alto) & (cols >= 0) & (cols < mapa.ancho))
    d = np.full(wx.shape, np.inf)
    d[dentro] = mapa.distancia[filas[dentro], cols[dentro]]
    # Fuera del mapa o sobre celdas desconocidas tampoco se consideran 'nuevos'.
    nuevo = dentro & (d > umbral + tol_angular*r)
    nuevo[dentro] &= ~mapa.desconocido[filas[dentro], cols[dentro]]
    pts = np.column_stack([wx[nuevo], wy[nuevo]])
    return pts if len(pts) >= min_puntos else np.empty((0, 2))


def distancia_frontal(pose, puntos, semiancho=0.55, semiangulo=0.55):
    """Distancia minima a 'puntos' (mapa) dentro de un sector frontal del robot."""
    if len(puntos) == 0:
        return float("inf")
    c, s_ = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = puntos[:, 0]-pose[0], puntos[:, 1]-pose[1]
    bx, by = c*dx + s_*dy, -s_*dx + c*dy
    ang = np.arctan2(by, bx)
    sel = (np.abs(ang) < semiangulo) & (bx > 0)
    if not np.any(sel):
        return float("inf")
    return float(np.min(np.hypot(bx[sel], by[sel])))


def ruta_bloqueada(camino, indice, puntos, radio, horizonte=1.5, paso=0.05):
    """True si algun punto no mapeado queda a menos de 'radio' de la ruta que
    falta recorrer dentro de 'horizonte' metros."""
    if len(puntos) == 0 or not camino:
        return False
    muestras, recorrido = [], 0.0
    i = max(0, min(int(indice), len(camino)-1))
    muestras.append(camino[i])
    while i < len(camino)-1 and recorrido < horizonte:
        ax, ay = camino[i]
        bx, by = camino[i+1]
        l = math.hypot(bx-ax, by-ay)
        n = max(1, int(l/paso))
        for k in range(1, n+1):
            muestras.append((ax+(bx-ax)*k/n, ay+(by-ay)*k/n))
        recorrido += l
        i += 1
    m = np.asarray(muestras)
    d = np.hypot(m[:, None, 0]-puntos[None, :, 0], m[:, None, 1]-puntos[None, :, 1])
    return bool(np.min(d) < radio)


class MemoriaObstaculos:
    """Recuerda obstaculos no mapeados 'ttl' segundos para que la re-planificacion
    no oscile cuando el obstaculo sale del campo de vision."""

    def __init__(self, ttl=6.0, max_puntos=2000):
        self.ttl, self.max_puntos = ttl, max_puntos
        self.items = []   # (t, array Nx2)

    def agregar(self, t, puntos):
        if len(puntos):
            self.items.append((t, np.asarray(puntos)))
        self.purgar(t)

    def purgar(self, t):
        self.items = [(ti, p) for ti, p in self.items if t-ti <= self.ttl]

    def puntos(self, t):
        self.purgar(t)
        if not self.items:
            return np.empty((0, 2))
        p = np.vstack([p for _, p in self.items])
        return p[-self.max_puntos:]

    def mascara(self, mapa, t, radio):
        """Mascara booleana de celdas bloqueadas (puntos + radio del robot)."""
        m = np.zeros((mapa.alto, mapa.ancho), dtype=bool)
        p = self.puntos(t)
        if len(p) == 0:
            return m
        filas, cols = mapa.mundo_a_celda(p[:, 0], p[:, 1])
        ok = (filas >= 0) & (filas < mapa.alto) & (cols >= 0) & (cols < mapa.ancho)
        m[filas[ok], cols[ok]] = True
        r = max(1, int(math.ceil(radio/mapa.resolucion)))
        if ndimage is not None:
            yy, xx = np.ogrid[-r:r+1, -r:r+1]
            m = ndimage.binary_dilation(m, structure=(xx*xx+yy*yy <= r*r))
        return m


class DetectorAtasco:
    """Detecta falta de progreso: si en 'ventana' segundos el robot se desplazo
    menos de 'min_avance' metros mientras debia avanzar. Solo mira la
    traslacion (girar en el lugar no cuenta como progreso); por eso el nodo no
    lo consulta durante el giro final en el objetivo."""

    def __init__(self, ventana=8.0, min_avance=0.08):
        self.ventana, self.min_avance = ventana, min_avance
        self.hist = []

    def reiniciar(self):
        self.hist = []

    def actualizar(self, t, pose):
        self.hist.append((t, pose[0], pose[1]))
        self.hist = [h for h in self.hist if t-h[0] <= self.ventana+1.0]
        if self.hist[0][0] > t-self.ventana:
            return False
        t0, x0, y0 = self.hist[0]
        return math.hypot(pose[0]-x0, pose[1]-y0) < self.min_avance


def motivo_falla_plan(mapa, inicio, objetivo, radio_robot):
    """Explica por que A* no encontro ruta (para el log y el estado
    OBJETIVO_INALCANZABLE)."""
    fg, cg = (int(v) for v in mapa.mundo_a_celda(objetivo[0], objetivo[1]))
    if not mapa.valida(fg, cg):
        return "objetivo fuera del mapa"
    if mapa.desconocido[fg, cg]:
        return "objetivo en zona desconocida"
    if mapa.ocupado[fg, cg]:
        return "objetivo sobre un obstaculo"
    if inflar_obstaculos(mapa, radio_robot)[fg, cg]:
        return "objetivo demasiado cerca de una pared (zona inflada)"
    return "sin camino libre hasta el objetivo"
