"""Metricas de error de localizacion, independientes de ROS (testeables)."""
import math
import statistics


def angulo(a):
    return (a + math.pi) % (2.0*math.pi) - math.pi


def gt_a_mapa(gt, offset):
    """Lleva una pose del ground truth (frame del mundo de Gazebo) al frame del
    mapa. 'offset' es la pose del origen del mapa expresada en el mundo
    (ox, oy, oyaw): p_mapa = offset^-1 * p_mundo."""
    ox, oy, oyaw = offset
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = gt[0]-ox, gt[1]-oy
    return (c*dx + s*dy, -s*dx + c*dy, angulo(gt[2]-oyaw))


def percentil(valores, p):
    v = sorted(valores)
    if not v:
        return float("nan")
    pos = (len(v)-1)*p
    lo, hi = math.floor(pos), math.ceil(pos)
    return v[lo] if lo == hi else v[lo]*(hi-pos) + v[hi]*(pos-lo)


def resumen_error(errores):
    """RMSE, mediana, p95 y maximo de una lista de errores >= 0."""
    e = [x for x in errores if math.isfinite(x)]
    if not e:
        return {"n": 0, "rmse": None, "mediana": None, "p95": None, "max": None}
    return {"n": len(e), "rmse": math.sqrt(sum(x*x for x in e)/len(e)),
            "mediana": statistics.median(e), "p95": percentil(e, 0.95),
            "max": max(e)}


def offset_constante(est, gt):
    """Desplazamiento medio (gt - est) en XY: si es grande y el error sin
    offset es chico, el origen del mapa no coincide con el del mundo."""
    n = len(est)
    if n == 0:
        return (float("nan"), float("nan"))
    return (sum(g[0]-e[0] for e, g in zip(est, gt))/n,
            sum(g[1]-e[1] for e, g in zip(est, gt))/n)
