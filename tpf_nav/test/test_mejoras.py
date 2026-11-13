#!/usr/bin/env python3
"""Pruebas de las mejoras de la Parte B (sin ROS)."""
import math
import os
import sys
import unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from tpf_nav.nav_core import (
    Mapa, LocalizadorParticulas, DetectorAtasco, MemoriaObstaculos,
    MonitorLocalizacion, distancia_frontal, limitar_covarianza_inicial,
    motivo_falla_plan, planificar_astar, pure_pursuit, puntos_no_mapeados,
    ruta_bloqueada, en_zona_de_llegada)
from tpf_nav.tools.metricas import gt_a_mapa, resumen_error, offset_constante


def sala(n=100, res=0.1):
    d = np.zeros((n, n), dtype=np.int16)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    return Mapa(d, n, n, res, 0.0, 0.0)


def scan_desde(mapa, pose, n=360, rmax=8.0, extra=None):
    """Lidar sintetico por trazado de rayos (extra: lista de (x, y, r) discos)."""
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    rs = np.full(n, rmax)
    for i, a in enumerate(ang):
        for r in np.arange(0.1, rmax, 0.02):
            x = pose[0]+r*math.cos(pose[2]+a)
            y = pose[1]+r*math.sin(pose[2]+a)
            f, c = (int(v) for v in mapa.mundo_a_celda(x, y))
            if not mapa.valida(f, c) or mapa.ocupado[f, c]:
                rs[i] = r
                break
            if extra and any(math.hypot(x-ox, y-oy) < rad for ox, oy, rad in extra):
                rs[i] = r
                break
    return rs, ang


class TestCovarianzaYMonitor(unittest.TestCase):
    def test_covarianza_por_defecto_de_rviz_ya_no_pierde_la_localizacion(self):
        # RViz: var_xy = 0.25, var_yaw = 0.0685 -> dispersion ~0.70 m.
        var = limitar_covarianza_inicial([0.25, 0.25, 0.0685])
        mapa = sala()
        f = LocalizadorParticulas(cantidad=400, semilla=1)
        f.establecer_mapa(mapa)
        f.inicializar((5.0, 5.0, 0.0), var)
        sx, sy, st = f.incertidumbre()
        self.assertLess(math.hypot(sx, sy), 0.8)   # umbral por defecto
        self.assertLess(st, 0.7)

    def test_monitor_gracia_sostenimiento_e_histeresis(self):
        m = MonitorLocalizacion(max_pos=0.8, max_yaw=0.7, gracia=5, sostener=2)
        m.reiniciar(0.0)
        self.assertFalse(m.actualizar(1.0, 2.0, 0.0))      # dentro de la gracia
        self.assertFalse(m.actualizar(6.0, 2.0, 0.0))      # empieza el exceso
        self.assertFalse(m.actualizar(7.0, 2.0, 0.0))
        self.assertTrue(m.actualizar(8.1, 2.0, 0.0))       # sostenido 2 s
        self.assertTrue(m.actualizar(9.0, 0.7, 0.0))       # histeresis: aun perdida
        self.assertFalse(m.actualizar(10.0, 0.3, 0.1))     # se recupera sola

    def test_pico_transitorio_no_pierde_localizacion(self):
        m = MonitorLocalizacion(gracia=0, sostener=2)
        m.reiniciar(0.0)
        self.assertFalse(m.actualizar(1.0, 2.0, 0.0))
        self.assertFalse(m.actualizar(1.5, 0.2, 0.0))
        self.assertFalse(m.actualizar(4.0, 2.0, 0.0))


class TestFiltro(unittest.TestCase):
    def test_no_corrige_con_robot_quieto(self):
        mapa = sala()
        f = LocalizadorParticulas(cantidad=100, semilla=2, min_mov_xy=0.05,
                                  min_mov_yaw=0.05)
        f.establecer_mapa(mapa)
        f.inicializar((5, 5, 0), [0.01, 0.01, 0.01])
        rs, ang = scan_desde(mapa, (5, 5, 0), n=90)
        f.actualizar((0, 0, 0), rs, ang, 0.05, 8.0)      # primera: siempre corrige
        for _ in range(10):
            f.actualizar((0.001, 0, 0), rs, ang, 0.05, 8.0)
        self.assertEqual(f.correcciones, 1)
        self.assertEqual(f.correcciones_omitidas, 10)
        f.actualizar((0.06, 0, 0), rs, ang, 0.05, 8.0)   # el movimiento se acumula
        self.assertEqual(f.correcciones, 2)

    def test_inyeccion_mantiene_particulas_en_celdas_libres(self):
        mapa = sala()
        f = LocalizadorParticulas(cantidad=200, semilla=3, fraccion_aleatoria=0.2)
        f.establecer_mapa(mapa)
        f.inicializar((5, 5, 0), [0.01, 0.01, 0.01])
        f._resamplear()
        fi, ci = mapa.mundo_a_celda(f.particulas[:, 0], f.particulas[:, 1])
        self.assertTrue(np.all(mapa.libre[fi, ci]))
        self.assertGreater(float(np.std(f.particulas[:, 0])), 0.05)

    def test_converge_con_pose_inicial_desplazada(self):
        mapa = sala()
        # Mapa asimetrico para que la pose sea observable.
        mapa.datos[40:60, 60:63] = 100
        mapa = Mapa(mapa.datos, 100, 100, 0.1, 0.0, 0.0)
        real = (3.0, 5.0, 0.0)
        f = LocalizadorParticulas(cantidad=400, semilla=4,
                                  exponente_verosimilitud=0.5,
                                  fraccion_aleatoria=0.05)
        f.establecer_mapa(mapa)
        f.inicializar((3.25, 5.2, 0.1), [0.35**2, 0.35**2, 0.3**2])
        rs, ang = scan_desde(mapa, real, n=180)
        for _ in range(15):
            f.actualizar((0.02, 0, 0), rs, ang, 0.05, 8.0)
            real = (real[0]+0.02, real[1], real[2])
            rs, ang = scan_desde(mapa, real, n=180)
        est = f.estimar()
        self.assertLess(math.hypot(est[0]-real[0], est[1]-real[1]), 0.25)


class TestPlanificacionYControl(unittest.TestCase):
    def test_costo_de_cercania_aleja_la_ruta_de_las_paredes(self):
        mapa = sala(60)
        mapa.datos[25:35, 10:50] = 100          # un bloque grande
        mapa = Mapa(mapa.datos, 60, 60, 0.1, 0.0, 0.0)
        a, b = (0.5, 3.0, 0), (5.5, 3.0, 0)   # hay que rodear el bloque
        sin = planificar_astar(mapa, a, b, 0.15)
        con = planificar_astar(mapa, a, b, 0.15, peso_cercania=4.0,
                               distancia_cercania=0.8)

        def dmin(r):
            f, c = mapa.mundo_a_celda(np.array([p[0] for p in r]),
                                      np.array([p[1] for p in r]))
            return float(mapa.distancia[f, c].min())
        self.assertGreater(dmin(con), dmin(sin) + 0.05)

    def test_pure_pursuit_apunta_a_punto_a_distancia_lookahead(self):
        camino = [(0.0, 0.0), (0.0, 3.0)]      # recta hacia +Y
        v, w, i = pure_pursuit((0.0, 0.0, 0.0), camino, 0, lookahead=1.0)
        # El objetivo esta a 90 grados a la izquierda: debe girar a la izquierda.
        self.assertGreater(w, 0.0)

    def test_pure_pursuit_no_corta_la_esquina(self):
        camino = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
        # Robot sobre el primer tramo, lejos de la esquina: mira hacia delante.
        v, w, i = pure_pursuit((0.0, 0.0, 0.0), camino, 0, lookahead=0.35)
        self.assertAlmostEqual(w, 0.0, places=3)
        self.assertEqual(i, 0)
        # Pasada la esquina cambia de segmento.
        v, w, i = pure_pursuit((2.0, 0.5, math.pi/2), camino, 0, lookahead=0.35)
        self.assertEqual(i, 1)

    def test_pure_pursuit_frena_cerca_del_final(self):
        camino = [(0.0, 0.0), (2.0, 0.0)]
        v_lejos, _, _ = pure_pursuit((0.0, 0.0, 0.0), camino, 0, velocidad=0.2)
        v_cerca, _, _ = pure_pursuit((1.9, 0.0, 0.0), camino, 0, velocidad=0.2)
        self.assertLess(v_cerca, v_lejos)

    def test_motivo_de_falla(self):
        mapa = sala()
        self.assertIn("pared", motivo_falla_plan(mapa, (5, 5, 0), (0.15, 5.0, 0), 0.3))
        self.assertIn("fuera", motivo_falla_plan(mapa, (5, 5, 0), (50, 5.0, 0), 0.3))
        self.assertIn("obstaculo", motivo_falla_plan(mapa, (5, 5, 0), (0.05, 5.0, 0), 0.3))

    def test_detector_de_atasco(self):
        d = DetectorAtasco(ventana=4.0, min_avance=0.1)
        res = [d.actualizar(t*0.5, (1.0, 1.0, 0.0)) for t in range(12)]
        self.assertFalse(res[0])
        self.assertTrue(res[-1])
        d.reiniciar()
        res = [d.actualizar(t*0.5, (0.1*t*0.5, 0.0, 0.0)) for t in range(12)]
        self.assertFalse(any(res))

    def test_histeresis_de_llegada(self):
        # Caso medido en Gazebo: la distancia estimada oscila 0.14-0.19 m
        # mientras el robot gira en el lugar, con tolerancia 0.16 m.
        tol, salida = 0.16, 0.32
        enganchado = False
        historia = []
        for d in [0.30, 0.20, 0.15, 0.18, 0.19, 0.14, 0.17, 0.31]:
            enganchado = en_zona_de_llegada(d, tol, salida, enganchado)
            historia.append(enganchado)
        self.assertEqual(historia, [False, False, True, True, True, True, True, True])
        # Solo se sale si se aleja mas que la tolerancia de salida.
        self.assertFalse(en_zona_de_llegada(0.33, tol, salida, True))
        # Sin enganchar, 0.18 m no alcanza para empezar el giro final.
        self.assertFalse(en_zona_de_llegada(0.18, tol, salida, False))


class TestObstaculosNoMapeados(unittest.TestCase):
    def test_paredes_del_mapa_no_son_obstaculos(self):
        mapa = sala()
        pose = (5.0, 5.0, 0.0)
        rs, ang = scan_desde(mapa, pose, n=180)
        pts = puntos_no_mapeados(mapa, pose, rs, ang, 0.05, 8.0, max_rango=8.0)
        self.assertEqual(len(pts), 0)

    def test_paredes_cercanas_no_frenan_pero_un_obstaculo_nuevo_si(self):
        mapa = sala()
        pose = (1.0, 5.0, math.pi)             # mirando una pared a 0.9 m
        rs, ang = scan_desde(mapa, pose, n=180)
        pts = puntos_no_mapeados(mapa, pose, rs, ang, 0.05, 8.0)
        self.assertEqual(distancia_frontal(pose, pts), float("inf"))
        pose = (3.0, 5.0, 0.0)
        rs, ang = scan_desde(mapa, pose, n=180, extra=[(3.8, 5.0, 0.15)])
        pts = puntos_no_mapeados(mapa, pose, rs, ang, 0.05, 8.0)
        self.assertGreater(len(pts), 2)
        self.assertAlmostEqual(distancia_frontal(pose, pts), 0.65, delta=0.1)

    def test_tolerancia_al_error_de_pose(self):
        mapa = sala()
        real = (5.0, 5.0, 0.0)
        rs, ang = scan_desde(mapa, real, n=180)
        est = (5.1, 4.92, 0.03)                 # error de localizacion realista
        pts = puntos_no_mapeados(mapa, est, rs, ang, 0.05, 8.0, max_rango=8.0)
        self.assertEqual(len(pts), 0)

    def test_ruta_bloqueada_y_memoria(self):
        camino = [(0.0, 0.0), (3.0, 0.0)]
        obst = np.array([[1.5, 0.05], [1.5, -0.05], [1.55, 0.0]])
        self.assertTrue(ruta_bloqueada(camino, 0, obst, 0.22))
        lejos = obst + np.array([0.0, 1.0])
        self.assertFalse(ruta_bloqueada(camino, 0, lejos, 0.22))
        mem = MemoriaObstaculos(ttl=5.0)
        mem.agregar(0.0, obst)
        self.assertEqual(len(mem.puntos(4.0)), 3)
        self.assertEqual(len(mem.puntos(6.0)), 0)

    def test_replanificacion_rodea_un_obstaculo_nuevo(self):
        mapa = sala()
        mem = MemoriaObstaculos()
        mem.agregar(0.0, np.array([[5.0, 5.0 + 0.05*k] for k in range(-6, 7)]))
        mask = mem.mascara(mapa, 0.0, 0.30)
        ruta = planificar_astar(mapa, (2.0, 5.0, 0), (8.0, 5.0, 0), 0.2,
                                mascara_extra=mask)
        self.assertGreater(len(ruta), 2)
        self.assertTrue(any(abs(y-5.0) > 0.4 for x, y in ruta if 4.5 < x < 5.5))


class TestMetricas(unittest.TestCase):
    def test_gt_a_mapa_quita_el_offset(self):
        # Origen del mapa en (2, 1) con yaw 90 grados en el mundo.
        off = (2.0, 1.0, math.pi/2)
        # Un robot en el origen del mapa esta en (2,1,pi/2) del mundo.
        p = gt_a_mapa((2.0, 1.0, math.pi/2), off)
        self.assertAlmostEqual(p[0], 0.0)
        self.assertAlmostEqual(p[1], 0.0)
        self.assertAlmostEqual(p[2], 0.0)
        # 1 m adelante del robot en el mapa (x_mapa=1) es +Y en el mundo.
        p = gt_a_mapa((2.0, 2.0, math.pi/2), off)
        self.assertAlmostEqual(p[0], 1.0)
        self.assertAlmostEqual(p[1], 0.0)

    def test_resumen_y_offset(self):
        r = resumen_error([0.1, 0.2, 0.3, 0.4, 1.0])
        self.assertAlmostEqual(r["mediana"], 0.3)
        self.assertGreater(r["p95"], r["mediana"])
        self.assertGreater(r["rmse"], r["mediana"])
        est = [(0, 0), (1, 1)]
        gt = [(0.5, -0.2), (1.5, 0.8)]
        self.assertAlmostEqual(offset_constante(est, gt)[0], 0.5)
        self.assertAlmostEqual(offset_constante(est, gt)[1], -0.2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
