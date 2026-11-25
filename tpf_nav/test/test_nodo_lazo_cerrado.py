#!/usr/bin/env python3
"""Prueba de integracion del nodo con ROS simulado (stubs) y robot cinematico.

No reemplaza una corrida en Gazebo: valida la maquina de estados, la evasion
y el criterio de llegada con un LIDAR sintetico por trazado de rayos.
"""
import math
import os
import sys
import types
import unittest
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))


class _Auto:
    """Objeto que crea atributos anidados al vuelo (mensajes ROS de juguete)."""
    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, n):
        if n.startswith("__"):
            raise AttributeError(n)
        v = _Auto()
        self.__dict__[n] = v
        return v

    def __setattr__(self, n, v):
        self.__dict__[n] = v


def _instalar_stubs():
    def modulo(nombre, **attrs):
        m = types.ModuleType(nombre)
        m.__dict__.update(attrs)
        sys.modules[nombre] = m
        return m

    class Reloj:
        t = 0.0

        class _Now:
            @property
            def nanoseconds(self):
                return int(Reloj.t*1e9)

            def to_msg(self):
                return _Auto(sec=int(Reloj.t), nanosec=int((Reloj.t % 1)*1e9))

        def now(self):
            return Reloj._Now()

    class Pub:
        def __init__(self):
            self.msgs = []

        def publish(self, m):
            self.msgs.append(m)

    class Node:
        def __init__(self, nombre):
            self._params = {}
            self._reloj = Reloj()

        def declare_parameter(self, n, v):
            self._params[n] = v

        def get_parameter(self, n):
            return _Auto(value=self._params[n])

        def create_publisher(self, tipo, topic, qos):
            return Pub()

        def create_subscription(self, *a, **k):
            pass

        def create_timer(self, *a, **k):
            pass

        def get_clock(self):
            return self._reloj

        def get_logger(self):
            return _Auto(info=lambda *a: None, warn=lambda *a: None,
                         error=lambda *a: None)

    modulo("rclpy", init=lambda *a, **k: None, ok=lambda: False,
           shutdown=lambda: None, spin=lambda n: None)
    modulo("rclpy.node", Node=Node)
    modulo("rclpy.qos", DurabilityPolicy=_Auto(TRANSIENT_LOCAL=1),
           QoSProfile=lambda **k: None, ReliabilityPolicy=_Auto(RELIABLE=1),
           qos_profile_sensor_data=None)
    modulo("geometry_msgs")
    modulo("geometry_msgs.msg", PointStamped=_Auto, PoseStamped=_Auto, PoseWithCovarianceStamped=_Auto,
           TransformStamped=_Auto,
           Twist=lambda: _Auto(linear=_Auto(x=0.0), angular=_Auto(z=0.0)))
    modulo("nav_msgs")
    modulo("nav_msgs.msg", OccupancyGrid=_Auto, Odometry=_Auto,
           Path=lambda: _Auto(poses=[]))
    modulo("sensor_msgs")
    modulo("sensor_msgs.msg", LaserScan=_Auto)
    modulo("std_msgs")
    modulo("std_msgs.msg", Float32=_Auto, Float32MultiArray=_Auto, String=_Auto)
    modulo("tf2_ros", TransformBroadcaster=lambda n: _Auto(sendTransform=lambda t: None))
    return Reloj


Reloj = _instalar_stubs()
from tpf_nav import nav_node  # noqa: E402
from tpf_nav.nav_core import Mapa  # noqa: E402


def raycast(mapa, laser_mundo, angulos_mundo, obstaculos, rmax=8.0, paso=0.03):
    r = np.arange(0.1, rmax, paso)
    x = laser_mundo[0] + r[None, :]*np.cos(angulos_mundo)[:, None]
    y = laser_mundo[1] + r[None, :]*np.sin(angulos_mundo)[:, None]
    f, c = mapa.mundo_a_celda(x, y)
    fuera = (f < 0) | (f >= mapa.alto) | (c < 0) | (c >= mapa.ancho)
    f, c = np.clip(f, 0, mapa.alto-1), np.clip(c, 0, mapa.ancho-1)
    golpe = fuera | mapa.ocupado[f, c]
    for ox, oy, rad in obstaculos:
        golpe |= np.hypot(x-ox, y-oy) < rad
    primero = np.where(golpe.any(axis=1), golpe.argmax(axis=1), len(r)-1)
    return r[primero]


def mapa_sala(n=100, res=0.1):
    d = np.zeros((n, n), dtype=np.int16)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[60:100, 30:33] = 100         # pared parcial (asimetria para observabilidad)
    return d


class Mundo:
    """Robot diferencial perfecto + LIDAR sintetico alrededor del nodo."""

    def __init__(self, obstaculo_en=None, params=None, corte_scan=None, zonas=None):
        self.datos = mapa_sala()
        self.mapa_real = Mapa(self.datos, 100, 100, 0.1, 0.0, 0.0)
        self.nodo = nav_node.NavegacionNode()
        self.nodo._params.update(params or {})
        self.nodo.p.update(params or {})
        if zonas:
            self.nodo.poligonos_zonas, self.nodo.margen_zonas = zonas, 0.1
        self.corte_scan = corte_scan         # (t_inicio, t_fin): no llega /scan
        self.cmds = []                       # (t, v, w, x, y)
        self.pose = [2.0, 3.0, 0.0]
        self.obst = []
        self.obstaculo_en = obstaculo_en     # (t, x, y, r)
        self.min_dist_obst = float("inf")
        self.estados = []
        self._n_estados = 0
        m = _Auto(data=self.datos.flatten().tolist())
        m.info = _Auto(width=100, height=100, resolution=0.1)
        m.info.origin = _Auto(position=_Auto(x=0.0, y=0.0),
                              orientation=_Auto(x=0, y=0, z=0, w=1))
        self.nodo.mapa_cb(m)
        self._odom()
        ip = _Auto()
        ip.header = _Auto(frame_id="map")
        ip.pose = _Auto(pose=_Auto(position=_Auto(x=2.0, y=3.0),
                                   orientation=_Auto(x=0, y=0, z=0, w=1)),
                        covariance=[0.25]+[0]*6+[0.25]+[0]*27+[0.0685])
        self.nodo.initial_pose_cb(ip)

    def _odom(self):
        o = _Auto()
        o.header = _Auto(frame_id="odom")
        o.pose = _Auto(pose=_Auto(
            position=_Auto(x=self.pose[0], y=self.pose[1]),
            orientation=_Auto(x=0, y=0, z=math.sin(self.pose[2]/2),
                              w=math.cos(self.pose[2]/2))))
        self.nodo.odom_cb(o)

    def poner_goal(self, x, y, yaw=0.0):
        g = _Auto()
        g.header = _Auto(frame_id="map")
        g.pose = _Auto(position=_Auto(x=x, y=y),
                       orientation=_Auto(x=0, y=0, z=math.sin(yaw/2), w=math.cos(yaw/2)))
        self.nodo.goal_cb(g)

    def paso(self, dt=0.1):
        Reloj.t += dt
        t = Reloj.t
        if self.obstaculo_en and t >= self.obstaculo_en[0]:
            self.obst = [self.obstaculo_en[1:]]
        # LIDAR (montado hacia atras como en el robot real: laser_yaw = pi)
        lx, ly, lyaw = 0.043, 0.0, math.pi
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        lw = (self.pose[0]+c*lx-s*ly, self.pose[1]+s*lx+c*ly)
        ang = np.linspace(-math.pi, math.pi, 180, endpoint=False)
        rs = raycast(self.mapa_real, lw, self.pose[2]+lyaw+ang, self.obst)
        scan = _Auto(ranges=rs.tolist(), angle_min=-math.pi,
                     angle_increment=2*math.pi/180, range_min=0.05, range_max=8.0)
        scan.header = _Auto(stamp=_Auto(sec=int(t), nanosec=int((t % 1)*1e9)))
        self._odom()
        if not (self.corte_scan and self.corte_scan[0] <= t < self.corte_scan[1]):
            self.nodo.scan_cb(scan)
        self.nodo.control_cb()
        cmd = self.nodo.cmd_pub.msgs[-1]
        v, w = cmd.linear.x, cmd.angular.z
        self.cmds.append((t, v, w, self.pose[0], self.pose[1]))
        self.pose[2] += w*dt
        self.pose[0] += v*math.cos(self.pose[2])*dt
        self.pose[1] += v*math.sin(self.pose[2])*dt
        for ox, oy, rad in self.obst:
            self.min_dist_obst = min(self.min_dist_obst,
                                     math.hypot(self.pose[0]-ox, self.pose[1]-oy)-rad)
        # Se lee la secuencia de estados publicados (una transicion intermedia,
        # como EVADIENDO -> SIGUIENDO_RUTA, puede ocurrir dentro de un mismo ciclo).
        for m in self.nodo.estado_pub.msgs[self._n_estados:]:
            if not self.estados or self.estados[-1] != m.data:
                self.estados.append(m.data)
        self._n_estados = len(self.nodo.estado_pub.msgs)

    def correr(self, segundos, hasta=("OBJETIVO_ALCANZADO", "OBJETIVO_INALCANZABLE")):
        for _ in range(int(segundos/0.1)):
            self.paso()
            if self.nodo.estado in hasta:
                break


class TestNodoLazoCerrado(unittest.TestCase):
    def setUp(self):
        Reloj.t = 100.0

    def test_la_pose_inicial_por_defecto_de_rviz_no_pierde_localizacion(self):
        w = Mundo()
        w.correr(8, hasta=())
        self.assertNotIn("LOCALIZACION_PERDIDA", w.estados)
        self.assertIn(w.nodo.estado, ("LISTO", "ESPERANDO_POSE"))

    def test_navega_al_objetivo_con_angulo_final(self):
        w = Mundo()
        w.poner_goal(8.0, 3.0, math.pi/2)
        w.correr(120)
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
        self.assertLess(math.hypot(w.pose[0]-8.0, w.pose[1]-3.0), 0.25)
        self.assertLess(abs(math.atan2(math.sin(w.pose[2]-math.pi/2),
                                       math.cos(w.pose[2]-math.pi/2))), 0.15)

    def test_evade_un_obstaculo_nuevo_y_llega(self):
        w = Mundo(obstaculo_en=(Reloj.t+6.0, 5.0, 3.0, 0.2))
        w.poner_goal(8.0, 3.0, 0.0)
        w.correr(180)
        self.assertIn("EVADIENDO", w.estados)
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
        self.assertGreater(w.min_dist_obst, 0.05)     # no choco
        # Tras evadir, debe volver a SIGUIENDO_RUTA (el robot se mueve).
        i = w.estados.index("EVADIENDO")
        self.assertIn("SIGUIENDO_RUTA", w.estados[i:])

    def test_objetivo_sobre_pared_es_inalcanzable_sin_reintentar_para_siempre(self):
        w = Mundo()
        w.poner_goal(0.1, 3.0, 0.0)
        w.correr(30)
        self.assertEqual(w.nodo.estado, "OBJETIVO_INALCANZABLE", w.estados)

    def test_nuevo_goal_reemplaza_al_inalcanzable(self):
        w = Mundo()
        w.poner_goal(0.1, 3.0, 0.0)
        w.correr(30)
        w.poner_goal(8.0, 3.0, 0.0)
        w.correr(120)
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)

    def test_pared_cercana_al_objetivo_no_frena(self):
        w = Mundo()
        w.poner_goal(8.0, 1.0, 0.0)       # objetivo a ~0.8 m de la pared inferior
        w.correr(150)
        self.assertNotIn("EVADIENDO", w.estados)
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)

    def test_corte_de_scan_frena_y_despues_llega(self):
        # Como en el aula: /scan deja de llegar 20 s en medio de la ruta.
        t0 = Reloj.t
        corte = (t0 + 4.0, t0 + 24.0)
        w = Mundo(params={"scan_timeout": 0.6, "goal_timeout": 60.0}, corte_scan=corte)
        w.poner_goal(8.0, 3.0, 0.0)
        w.correr(150)
        # Desde 0,6 s despues del corte (+0,5 s de margen) hasta que vuelve: quieto.
        quieto = [(v, wz) for t, v, wz, _, _ in w.cmds if corte[0] + 1.1 <= t < corte[1]]
        self.assertTrue(quieto)
        self.assertTrue(all(v == 0.0 and wz == 0.0 for v, wz in quieto))
        xs = [x for t, _, _, x, _ in w.cmds if corte[0] + 1.1 <= t < corte[1]]
        self.assertLess(max(xs) - min(xs), 1e-9)
        # El tiempo parado no cuenta para goal_timeout (60 s con 20 s de corte).
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
        self.assertNotIn("LOCALIZACION_PERDIDA", w.estados)

    def test_sin_watchdog_sigue_avanzando_a_ciegas(self):
        # Referencia (simulacion, scan_timeout = 0): durante el corte el robot
        # sigue moviendose con el ultimo scan; por eso en el real va activado.
        t0 = Reloj.t
        corte = (t0 + 4.0, t0 + 14.0)
        w = Mundo(corte_scan=corte)
        w.poner_goal(8.0, 3.0, 0.0)
        w.correr(20, hasta=())
        xs = [x for t, _, _, x, _ in w.cmds if corte[0] + 1.1 <= t < corte[1]]
        self.assertGreater(max(xs) - min(xs), 0.3)

    def test_zona_prohibida_se_rodea(self):
        # Una "isla" que corta el camino recto de (2,3) a (8,3).
        isla = [(4.5, 1.5), (5.5, 1.5), (5.5, 4.5), (4.5, 4.5)]
        w = Mundo(zonas=[isla])
        w.poner_goal(8.0, 3.0, 0.0)
        w.correr(180)
        self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
        adentro = [(x, y) for _, _, _, x, y in w.cmds if 4.5 < x < 5.5 and 1.5 < y < 4.5]
        self.assertFalse(adentro, adentro[:3])

    def test_cono_objetivo_ignorado_se_llega_sin_chocarlo(self):
        # 20/11: el LIDAR ve el cono que se busca como obstaculo no mapeado y
        # tpf_nav quedaba EVADIENDO al lado. Con ignorar_topic (lo publica la
        # mision en /conos/objetivo) se llega al punto de aproximacion.
        # Parametros de nav_real.yaml. El cono real esta 0,25 m mas cerca que
        # la estimacion (error visto el 20/11): el punto de aproximacion queda a
        # 0,15 m del cono. Sin ignorar_topic este mismo caso termina en
        # EVADIENDO -> OBJETIVO_INALCANZABLE.
        real = {"robot_radius": 0.17, "safety_margin": 0.08, "lookahead": 0.6,
                "goal_tolerance": 0.16, "goal_tolerance_exit": 0.32, "yaw_tolerance": 0.06,
                "obstacle_map_tolerance": 0.25, "emergency_stop_distance": 0.30}
        estimado, cono = (8.0, 3.0), (7.75, 3.0, 0.06)
        for ignorar in (False, True):
            Reloj.t = 100.0
            p = dict(real)
            if ignorar:
                p.update(ignorar_topic="/conos/objetivo", ignorar_radio=0.35,
                         ignorar_emergencia=0.20)
            w = Mundo(obstaculo_en=(Reloj.t, *cono), params=p)
            if ignorar:
                m = _Auto()
                m.header = _Auto(frame_id="map")
                m.point = _Auto(x=estimado[0], y=estimado[1])
                w.nodo.ignorar_cb(m)
            w.poner_goal(estimado[0] - 0.40, estimado[1], 0.0)
            w.correr(120)
            if not ignorar:
                self.assertIn("EVADIENDO", w.estados)
                self.assertNotEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
                continue
            self.assertEqual(w.nodo.estado, "OBJETIVO_ALCANZADO", w.estados)
            self.assertNotIn("EVADIENDO", w.estados)
            self.assertGreater(w.min_dist_obst, 0.17)     # no choco el cono (radio del robot)


if __name__ == "__main__":
    unittest.main(verbosity=2)
