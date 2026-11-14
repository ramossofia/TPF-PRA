"""Deteccion de conos rojos por color (numpy + OpenCV, sin ROS).

Convenciones:
  - Imagen BGR uint8 (como la usa OpenCV). HSV de OpenCV: H en [0, 179].
  - Marco "camara": x hacia adelante, y hacia la izquierda (no el optico).
  - Distancias en metros, angulos en radianes (izquierda positiva).

Cadena de filtros (cada uno ataca un tipo de falso positivo):
  1. Umbral HSV en las dos bandas del rojo (el tono da la vuelta en 0/180).
  2. Morfologia: apertura (ruido de pixeles) y cierre vertical (une las
     partes del cono separadas por la franja blanca reflectiva).
  3. Componentes conexas filtradas por area, relacion alto/ancho y llenado
     del bbox (un cono es un triangulo: llena ~50 % de su bbox).
  4. Pie del blob debajo del horizonte: un cono apoya en el piso; un objeto
     rojo colgado en una pared queda arriba del horizonte.
  5. Forma conica: el ancho medio del tercio superior del blob tiene que ser
     bastante menor que el del tercio inferior. Un cono se angosta hacia la
     punta; una caja, una mochila o una silla roja del mismo tamano no.
  6. Rechazo de naranja: alrededor del blob se cuentan pixeles naranjas
     (tono justo arriba de la banda roja); si son muchos es un cono naranja
     cuya parte en sombra cayo en la banda roja.
"""
import math
from dataclasses import dataclass, field

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover - cv2 esta en el entorno pixi
    cv2 = None


@dataclass
class ParamsVision:
    rojo_h_bajo_max: int = 8        # banda 1 del rojo: H en [0, este valor]
    rojo_h_alto_min: int = 170      # banda 2 del rojo: H en [este valor, 179]
    s_min: int = 120
    v_min: int = 60
    naranja_h_max: int = 22         # (rojo_h_bajo_max, naranja_h_max] = naranja
    fraccion_naranja_max: float = 0.35
    area_min_px: int = 40
    relacion_min: float = 0.6       # alto/ancho del bbox
    relacion_max: float = 4.0
    llenado_min: float = 0.25
    llenado_max: float = 0.95
    conicidad_max: float = 0.6      # ancho(tercio sup.) / ancho(tercio inf.)
    conicidad_min_alto_px: int = 10  # mas chico que esto no se evalua la forma
    margen_horizonte_px: float = 2.0
    kernel_apertura: int = 3
    kernel_cierre_alto: int = 9
    kernel_cierre_ancho: int = 3
    # Geometria del cono y de la camara (para estimar distancia sin profundidad)
    altura_cono: float = 0.30
    altura_camara: float = 0.13     # sobre el piso
    pitch_camara: float = 0.0       # positivo = mira hacia abajo
    # Profundidad
    profundidad_min: float = 0.15
    profundidad_max: float = 6.0
    profundidad_percentil: float = 30.0
    profundidad_min_px: int = 10
    # Fusion suelo/tamano
    acuerdo_max: float = 0.35       # diferencia relativa tolerada entre metodos


@dataclass
class Intrinsecos:
    fx: float
    fy: float
    cx: float
    cy: float
    ancho: int
    alto: int

    @staticmethod
    def desde_fov(ancho, alto, fov_h):
        f = ancho / (2.0 * math.tan(fov_h / 2.0))
        return Intrinsecos(f, f, ancho / 2.0, alto / 2.0, ancho, alto)


@dataclass
class Deteccion:
    bbox: tuple                 # (u0, v0, ancho, alto) en pixeles
    area: int
    u: float                    # columna del centroide
    v_pie: float                # fila del borde inferior
    rumbo: float                # angulo en el marco camara (izquierda +)
    distancia: float = float("nan")   # a lo largo del eje de la camara
    sigma: float = float("nan")       # incertidumbre radial (m)
    metodo: str = ""
    recortado: bool = False
    estimaciones: dict = field(default_factory=dict)

    def punto_camara(self):
        """(x adelante, y izquierda) del cono en el marco de la camara."""
        return self.distancia, self.distancia * math.tan(self.rumbo)


def mascara_hsv(hsv, p):
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    sat = (s >= p.s_min) & (v >= p.v_min)
    rojo = sat & ((h <= p.rojo_h_bajo_max) | (h >= p.rojo_h_alto_min))
    naranja = sat & (h > p.rojo_h_bajo_max) & (h <= p.naranja_h_max)
    return rojo, naranja


def limpiar(mascara, p):
    m = mascara.astype(np.uint8)
    if p.kernel_apertura > 1:
        k = np.ones((p.kernel_apertura, p.kernel_apertura), np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    if p.kernel_cierre_alto > 1 or p.kernel_cierre_ancho > 1:
        k = np.ones((p.kernel_cierre_alto, p.kernel_cierre_ancho), np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return m


def conicidad(etiquetas, idx, v0, h):
    """Ancho medio del tercio superior / ancho medio del tercio inferior del
    blob (filas con al menos un pixel). Triangulo ideal ~0.2, rectangulo 1."""
    bloque = etiquetas[v0:v0 + h] == idx
    anchos = bloque.sum(axis=1).astype(float)
    tercio = max(1, h // 3)
    arriba = anchos[:tercio]
    abajo = anchos[h - tercio:]
    arriba, abajo = arriba[arriba > 0], abajo[abajo > 0]
    if arriba.size == 0 or abajo.size == 0:
        return 1.0
    return float(arriba.mean() / abajo.mean())


def fila_horizonte(intr, p):
    return intr.cy - intr.fy * math.tan(p.pitch_camara)


def distancia_por_suelo(v_pie, intr, p):
    """Interseccion del rayo del pie del cono con el piso (camara a altura h)."""
    ang = math.atan2(v_pie - intr.cy, intr.fy) + p.pitch_camara
    if ang < math.radians(0.8):
        return float("nan")
    return p.altura_camara / math.tan(ang)


def distancia_por_tamano(alto_px, intr, p):
    if alto_px < 4:
        return float("nan")
    return intr.fy * p.altura_cono / alto_px


def distancia_por_profundidad(prof, etiquetas, idx, intr, p):
    """Percentil bajo de la profundidad dentro del blob (la cara del cono es lo
    mas cercano; por los bordes se cuela fondo). prof en metros, puede tener
    otra resolucion que la imagen color: se reescala por vecino mas cercano."""
    if prof is None:
        return float("nan")
    m = (etiquetas == idx).astype(np.uint8)
    m = cv2.erode(m, np.ones((3, 3), np.uint8))
    if prof.shape[:2] != m.shape:
        m = cv2.resize(m, (prof.shape[1], prof.shape[0]),
                       interpolation=cv2.INTER_NEAREST)
    vals = prof[m.astype(bool)]
    vals = vals[np.isfinite(vals) & (vals >= p.profundidad_min) &
                (vals <= p.profundidad_max)]
    if vals.size < p.profundidad_min_px:
        return float("nan")
    return float(np.percentile(vals, p.profundidad_percentil))


def fusionar(est, recortado, p):
    """Elige la distancia y su sigma a partir de las estimaciones disponibles."""
    d = est.get("profundidad", float("nan"))
    if math.isfinite(d):
        return d, 0.03 + 0.02 * d, "profundidad"
    suelo = est.get("suelo", float("nan"))
    tam = est.get("tamano", float("nan")) if not recortado else float("nan")
    ok_s, ok_t = math.isfinite(suelo), math.isfinite(tam)
    if ok_s and ok_t:
        media = 0.5 * (suelo + tam)
        if abs(suelo - tam) / media <= p.acuerdo_max:
            return media, 0.05 + 0.08 * media, "suelo+tamano"
        return media, 0.35 * media, "suelo/tamano en desacuerdo"
    if ok_s:
        return suelo, 0.05 + 0.12 * suelo, "suelo"
    if ok_t:
        return tam, 0.05 + 0.15 * tam, "tamano"
    return float("nan"), float("nan"), ""


def detectar_conos(bgr, intr, p=None, profundidad=None, devolver_debug=False):
    """Devuelve la lista de conos rojos detectados (y opcionalmente una imagen
    de depuracion con los blobs aceptados en verde y los rechazados en gris)."""
    p = p or ParamsVision()
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    rojo, naranja = mascara_hsv(hsv, p)
    limpia = limpiar(rojo, p)
    n, etiquetas, stats, centroides = cv2.connectedComponentsWithStats(limpia, 8)
    horizonte = fila_horizonte(intr, p)
    alto_img, ancho_img = limpia.shape
    debug = bgr.copy() if devolver_debug else None
    if debug is not None:
        cv2.line(debug, (0, int(horizonte)), (ancho_img - 1, int(horizonte)),
                 (255, 255, 0), 1)
    salida = []
    for i in range(1, n):
        u0, v0, w, h, area = (int(x) for x in stats[i])
        motivo = ""
        if area < p.area_min_px:
            motivo = "chico"
        elif not p.relacion_min <= h / max(w, 1) <= p.relacion_max:
            motivo = "forma"
        elif not p.llenado_min <= area / float(w * h) <= p.llenado_max:
            motivo = "llenado"
        elif v0 + h - 1 < horizonte + p.margen_horizonte_px:
            motivo = "sobre horizonte"
        elif (h >= p.conicidad_min_alto_px and
              conicidad(etiquetas, i, v0, h) > p.conicidad_max):
            motivo = "no conico"
        else:
            # Pixeles naranjas en el entorno del blob (dilatado) vs rojos.
            mx = max(2, w // 4)
            ua, ub = max(0, u0 - mx), min(ancho_img, u0 + w + mx)
            va, vb = max(0, v0 - mx), min(alto_img, v0 + h + mx)
            n_nar = int(naranja[va:vb, ua:ub].sum())
            n_roj = int(rojo[va:vb, ua:ub].sum())
            if n_nar > p.fraccion_naranja_max * (n_nar + n_roj):
                motivo = "naranja"
        if motivo:
            if debug is not None:
                cv2.rectangle(debug, (u0, v0), (u0 + w, v0 + h), (128, 128, 128), 1)
                cv2.putText(debug, motivo, (u0, max(12, v0 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)
            continue
        u = float(centroides[i][0])
        v_pie = float(v0 + h - 1)
        rumbo = -math.atan2(u - intr.cx, intr.fx)
        recortado = (u0 <= 0 or v0 <= 0 or u0 + w >= ancho_img or v0 + h >= alto_img)
        est = {
            "profundidad": distancia_por_profundidad(profundidad, etiquetas, i, intr, p),
            "suelo": (distancia_por_suelo(v_pie, intr, p)
                      if v0 + h < alto_img else float("nan")),
            "tamano": distancia_por_tamano(h, intr, p),
        }
        dist, sigma, metodo = fusionar(est, recortado, p)
        if not math.isfinite(dist):
            continue
        det = Deteccion((u0, v0, w, h), area, u, v_pie, rumbo, dist, sigma,
                        metodo, recortado, est)
        salida.append(det)
        if debug is not None:
            cv2.rectangle(debug, (u0, v0), (u0 + w, v0 + h), (0, 255, 0), 2)
            cv2.putText(debug, f"{dist:.2f} m", (u0, max(12, v0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
    salida.sort(key=lambda d: -d.area)
    return (salida, debug) if devolver_debug else salida


def camara_a_base(punto_cam, cam_pose):
    """Pasa (x, y) del marco camara al de base_link. cam_pose = (x, y, yaw)."""
    cx, cy, cyaw = cam_pose
    x, y = punto_cam
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * x - s * y, cy + s * x + c * y


def refinar_con_lidar(punto_base, ranges, angles, laser_pose, semiancho,
                      tolerancia_rel=0.3, tolerancia_abs=0.3):
    """Busca en el scan un retorno en la direccion del cono y a una distancia
    compatible con la estimacion visual. Devuelve el punto (base_link) del
    retorno mas cercano o None. Sirve para corregir la distancia, que es lo
    menos preciso de la camara sin profundidad."""
    lx, ly, lyaw = laser_pose
    px, py = punto_base
    dx, dy = px - lx, py - ly
    r_vis = math.hypot(dx, dy)
    rumbo_laser = math.atan2(dy, dx) - lyaw
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    dif = np.abs((a - rumbo_laser + math.pi) % (2 * math.pi) - math.pi)
    tol = max(tolerancia_abs, tolerancia_rel * r_vis)
    ok = np.isfinite(r) & (dif <= semiancho) & (np.abs(r - r_vis) <= tol)
    if not np.any(ok):
        return None
    i = np.flatnonzero(ok)[np.argmin(r[ok])]
    ang = a[i] + lyaw
    return lx + r[i] * math.cos(ang), ly + r[i] * math.sin(ang)
