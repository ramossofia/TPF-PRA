#!/usr/bin/env python3
"""Pruebas unitarias de la logica tpf_nav; no requieren ROS."""
import math
import os
import sys
import unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from tpf_nav.nav_core import (Mapa, LocalizadorParticulas, planificar_astar,
                              pure_pursuit, comando_giro_final, normalizar_angulo,
                              mascara_poligonos, cargar_zonas)


def mapa_laberinto():
    n = 80
    data = np.zeros((n, n), dtype=np.int16)
    data[0, :] = data[-1, :] = 100
    data[:, 0] = data[:, -1] = 100
    data[10:70, 39:42] = 100
    data[35:45, 39:42] = 0
    return Mapa(data, n, n, 0.1, -4.0, -4.0)


class TestNavegacion(unittest.TestCase):
    def test_astar_encuentra_ruta_por_apertura(self):
        mapa = mapa_laberinto()
        ruta = planificar_astar(mapa, (-2.0, 0.0, 0.0), (2.0, 0.0, 0.0),
                                radio_robot=0.15)
        self.assertGreaterEqual(len(ruta), 2)
        # La ruta debe pasar por la apertura del muro, no por el muro.
        self.assertTrue(any(abs(y) < 0.8 for x, y in ruta))

    def test_astar_no_acepta_objetivo_sobre_pared(self):
        mapa = mapa_laberinto()
        ruta = planificar_astar(mapa, (-2.0, 0.0, 0.0), (0.0, 1.5, 0.0),
                                radio_robot=0.15)
        self.assertEqual(ruta, [])

    def test_astar_rechaza_objetivo_inalcanzable(self):
        data = np.zeros((30, 30), dtype=np.int16)
        data[:, 14:16] = 100
        mapa = Mapa(data, 30, 30, 0.1, 0.0, 0.0)
        ruta = planificar_astar(mapa, (0.5, 0.5, 0.0), (2.5, 0.5, 0.0),
                                radio_robot=0.15)
        self.assertEqual(ruta, [])

    def test_particulas_inicializan_y_estiman(self):
        mapa = mapa_laberinto()
        filtro = LocalizadorParticulas(cantidad=120, semilla=7)
        filtro.establecer_mapa(mapa)
        filtro.inicializar((0.0, 0.0, math.pi-0.02), [0.01, 0.01, 0.01])
        estimada = filtro.estimar()
        self.assertLess(abs(estimada[0]), 0.1)
        self.assertLess(abs(estimada[1]), 0.1)
        self.assertLess(abs(normalizar_angulo(estimada[2]-math.pi)), 0.2)
        self.assertAlmostEqual(float(np.sum(filtro.pesos)), 1.0, places=6)

    def test_odometria_predice_movimiento(self):
        filtro = LocalizadorParticulas(cantidad=100, semilla=3)
        filtro.establecer_mapa(mapa_laberinto())
        filtro.inicializar((0.0, 0.0, 0.0), [1e-5, 1e-5, 1e-5])
        filtro.prediccion((0.5, 0.0, 0.0))
        self.assertGreater(filtro.estimar()[0], 0.35)

    def test_actualizacion_con_lidar_mantiene_pesos_validos(self):
        data = np.zeros((100, 100), dtype=np.int16)
        data[0, :] = data[-1, :] = 100
        data[:, 0] = data[:, -1] = 100
        mapa = Mapa(data, 100, 100, 0.1, 0.0, 0.0)
        filtro = LocalizadorParticulas(cantidad=100, semilla=11)
        filtro.establecer_mapa(mapa)
        filtro.inicializar((5.0, 5.0, 0.0), [0.02, 0.02, 0.02])
        rangos = np.full(181, 4.0, dtype=float)
        angulos = np.linspace(-math.pi/2, math.pi/2, len(rangos))
        pose = filtro.actualizar((0.05, 0.0, 0.01), rangos, angulos,
                                 0.05, 8.0)
        self.assertTrue(np.all(np.isfinite(pose)))
        self.assertAlmostEqual(float(np.sum(filtro.pesos)), 1.0, places=6)

    def test_pure_pursuit_y_orientacion_final(self):
        v, w, idx = pure_pursuit((0.0, 0.0, 0.0), [(1.0, 0.0), (2.0, 0.0)], 0)
        self.assertGreater(v, 0.0)
        self.assertAlmostEqual(w, 0.0, places=6)
        w, listo = comando_giro_final((0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
        self.assertFalse(listo)
        self.assertGreater(w, 0.0)
        w, listo = comando_giro_final((0.0, 0.0, 0.48), (0.0, 0.0, 0.5))
        self.assertTrue(listo)

    def test_mascara_poligonos_y_margen(self):
        mapa = mapa_laberinto()
        cuadrado = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        m = mascara_poligonos(mapa, [cuadrado])
        f, c = mapa.mundo_a_celda(0.0, 0.0)
        self.assertTrue(m[f, c])
        f, c = mapa.mundo_a_celda(1.2, 0.0)
        self.assertFalse(m[f, c])
        self.assertAlmostEqual(m.sum() * mapa.resolucion**2, 4.0, delta=0.2)
        con_margen = mascara_poligonos(mapa, [cuadrado], margen=0.3)
        self.assertTrue(con_margen[f, c])
        self.assertFalse(mascara_poligonos(mapa, []).any())

    def test_astar_rodea_zona_prohibida(self):
        # Mapa vacio con una "isla" prohibida en el medio: sin zona la ruta
        # va recta; con zona la rodea y ningun punto cae adentro.
        n = 80
        data = np.zeros((n, n), dtype=np.int16)
        data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
        mapa = Mapa(data, n, n, 0.1, -4.0, -4.0)
        isla = [(-0.5, -2.0), (0.5, -2.0), (0.5, 2.0), (-0.5, 2.0)]
        zona = mascara_poligonos(mapa, [isla], margen=0.25)
        recta = planificar_astar(mapa, (-2.0, 0.0, 0.0), (2.0, 0.0, 0.0), radio_robot=0.2)
        rodea = planificar_astar(mapa, (-2.0, 0.0, 0.0), (2.0, 0.0, 0.0), radio_robot=0.2,
                                 mascara_extra=zona)
        def pisa_isla(ruta):   # revisa los tramos, no solo los vertices
            for (x0, y0), (x1, y1) in zip(ruta, ruta[1:]):
                for k in np.linspace(0.0, 1.0, 20):
                    x, y = x0 + k*(x1-x0), y0 + k*(y1-y0)
                    if abs(x) < 0.5 and abs(y) < 2.0:
                        return True
            return False
        self.assertTrue(pisa_isla(recta))
        self.assertGreaterEqual(len(rodea), 2)
        self.assertFalse(pisa_isla(rodea))

    def test_suavizado_quita_la_escalera_sin_cruzar_paredes(self):
        # Ruta en diagonal "rara" (no multiplo de 45 grados) con el muro del
        # laberinto en el medio: suavizada tiene menos vertices, no es mas
        # larga y ningun tramo pisa celdas bloqueadas.
        from tpf_nav.nav_core import inflar_obstaculos
        mapa = mapa_laberinto()
        a, b = (-3.0, -2.5, 0.0), (3.0, 1.2, 0.0)
        escalera = planificar_astar(mapa, a, b, radio_robot=0.2, peso_cercania=3.0)
        suave = planificar_astar(mapa, a, b, radio_robot=0.2, peso_cercania=3.0, suavizar=True)
        self.assertGreaterEqual(len(suave), 2)
        self.assertLess(len(suave), len(escalera))
        largo = lambda r: sum(math.hypot(q[0]-p[0], q[1]-p[1]) for p, q in zip(r, r[1:]))
        self.assertLessEqual(largo(suave), largo(escalera) + 1e-6)
        bloqueado = inflar_obstaculos(mapa, 0.2)
        for (x0, y0), (x1, y1) in zip(suave, suave[1:]):
            for k in np.linspace(0.0, 1.0, 50):
                f, c = mapa.mundo_a_celda(x0 + k*(x1-x0), y0 + k*(y1-y0))
                self.assertFalse(bloqueado[int(f), int(c)])

    def test_zonas_del_aula_cargan(self):
        ruta = os.path.join(os.path.dirname(__file__), "..", "..", "tpf_conos", "maps",
                            "mapa_aula_v2_zonas.yaml")
        if not os.path.exists(ruta):
            self.skipTest("sin tpf_conos al lado")
        poligonos, margen = cargar_zonas(ruta)
        self.assertEqual(len(poligonos), 2)
        self.assertGreater(margen, 0.0)
        self.assertEqual(cargar_zonas(""), ([], 0.0))


if __name__ == "__main__":
    unittest.main(verbosity=2)
