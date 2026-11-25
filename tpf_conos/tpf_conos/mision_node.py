#!/usr/bin/env python3
"""Mision de busqueda de conos rojos sobre tpf_nav.

Entradas:
  /map                    mapa estatico (el mismo que usa tpf_nav)
  /conos/observaciones    PoseArray en base_link, un mensaje por cuadro de
                          camara (vacio = se miro y no habia conos rojos).
                          position.z = incertidumbre radial (m)
  odom_topic + /amcl_pose para ubicar cada observacion en el mapa al instante
                          de la imagen (odometria interpolada + correccion
                          map->odom del filtro)
  /nav_state              estado de tpf_nav
Salidas:
  /goal_pose              objetivos para tpf_nav (unico duenio de /cmd_vel)
  /conos/objetivo         coordenada estimada del cono que se esta buscando
  /conos/estado_mision, /conos/marcadores, /conos/cobertura, /conos/llegada
  /conos/camara           Bool (solo con camara_bajo_demanda): True = el
                          detector puede escuchar la imagen. Se pide solo en
                          las pausas de MIRANDO con el robot quieto, porque en
                          el real la imagen por Wi-Fi tapa el /scan. Dentro de
                          la pausa la camara se abre de a ventana_camara s y se
                          cierra descanso_camara s (20/11: los primeros ~1,5 s
                          llegan bien, despues casi nada, y cuanto mas tiempo
                          queda abierta mas tarda en volver el /scan). La pausa
                          dura al menos pausa_mirar y sigue hasta juntar
                          cuadros_min_pausa cuadros (o hasta pausa_max), y
                          mientras haya un candidato visto en esta pausa que
                          todavia no se confirmo.

Maquina de estados:
  INICIANDO -> MIRANDO (giro inicial) -> EXPLORANDO -> YENDO_A_PUNTO -> MIRANDO
  ... cualquier estado de exploracion -> YENDO_A_CONO (al confirmar un rojo)
  YENDO_A_CONO -> EN_CONO -> EXPLORANDO (buscar_todos) o TERMINADO
"""
import json
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped,
                               PoseWithCovarianceStamped)
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from tpf_nav.nav_core import Mapa, cargar_zonas, mascara_poligonos
from tpf_conos.mision_core import (Explorador, Rastreador, componer,
                                   en_campo_de_vision, inversa, normalizar)

ACK = ("PLANIFICANDO", "SIGUIENDO_RUTA", "EVADIENDO", "RECUPERANDO")
FINALES = ("OBJETIVO_ALCANZADO", "OBJETIVO_INALCANZABLE")


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def t_de(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Mision(Node):
    def __init__(self):
        super().__init__("mision_conos")
        d = {
            "map_topic": "/map", "odom_topic": "/calc_odom",
            "obs_topic": "/conos/observaciones", "pose_inicial": [0.0],
            # camara respecto de base_link
            "cam_x": 0.105, "cam_y": 0.0, "cam_yaw": 0.0,
            "fov_h": 1.2, "rango_cobertura": 3.0,
            "max_w_obs": 0.35,
            # rastreo
            "compuerta": 0.45, "min_obs": 3, "min_lapso": 0.8, "max_fallos": 4,
            "dist_min_pared": 0.04,
            # exploracion
            "radio_seguro": 0.35, "paso_candidatos": 1.0,
            "ganancia_min_m2": 0.75, "costo_giro": 2.0,
            "sectores": 6, "pausa_mirar": 1.5, "giro_inicial": True,
            # camara bajo demanda (robot real, ver docstring)
            "camara_bajo_demanda": False, "camara_topic": "/conos/camara",
            "cuadros_min_pausa": 4, "pausa_max": 15.0,
            "ventana_camara": 2.0, "descanso_camara": 3.0,
            # aproximacion
            "standoff": 0.55, "pausa_en_cono": 3.0,
            # al llegar, si quedo a mas de standoff + esto del cono (la estimacion
            # se refino en el camino) se hace una aproximacion corta mas
            "margen_reaproximacion": 0.2,
            # >0: se da por llegado al estar a menos de esto del cono aunque
            # tpf_nav no diga OBJETIVO_ALCANZADO (en el real el LIDAR ve el cono
            # como obstaculo no mapeado y tpf_nav se queda EVADIENDO al lado)
            "llegada_cerca": 0.0,
            # Si tpf_nav se traba (RECUPERANDO / INALCANZABLE) ya cerca del cono
            # (la base del cono o un error de la estimacion no lo deja entrar),
            # se da por llegado a menos de esta distancia. 0 = desactivado.
            "llegada_atasco": 0.0,
            # s quieto tras inicializar la localizacion antes de arrancar (que
            # el filtro de particulas converja; si no, el primer tramo va a tirones)
            "espera_inicial": 0.0,
            "buscar_todos": True, "tiempo_max": 1200.0,
            "log_path": "",
            # YAML de zonas prohibidas (el mismo que usa tpf_nav); "" = ninguna
            "zonas_file": "",
        }
        for k, v in d.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in d}

        self.mapa = None
        self.exp = None
        self.rast = Rastreador(self.p["compuerta"], 0.15, int(self.p["min_obs"]),
                               float(self.p["min_lapso"]), int(self.p["max_fallos"]))
        self.odom_buf = deque(maxlen=400)
        self.correccion = None          # pose map<-odom
        self.nav_estado = ""
        self.estado = "INICIANDO"
        self.t_estado = self.ahora()
        self.t_inicio = None
        self.goal = None
        self.goal_t = 0.0
        self.goal_ack = False
        self.resultado = None
        self.vp = None
        self.sectores = []
        self.t_pausa = None
        self.t_listo = None             # cuando tpf_nav quedo LISTO (espera_inicial)
        self.cono = None
        self.cono_plan = None
        self.intentos = []
        self.reaproximaciones = 0
        self.t_init_pub = -10.0
        self.t_reval = 0.0
        self.camara = None              # ultimo valor publicado en camara_topic
        self.cuadros_pausa = 0
        self.ids_pausa = set()
        self.stats = {"cuadros": 0, "cuadros_girando": 0, "obs": 0,
                      "obs_en_pared": 0, "llegadas": [], "pausas": []}
        self.log = open(self.p["log_path"], "a") if self.p["log_path"] else None

        qmap = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, self.p["map_topic"], self.mapa_cb, qmap)
        self.create_subscription(Odometry, self.p["odom_topic"], self.odom_cb, 50)
        self.create_subscription(PoseStamped, "/amcl_pose", self.amcl_cb, 10)
        self.create_subscription(String, "/nav_state", self.nav_cb, 20)
        self.create_subscription(PoseArray, self.p["obs_topic"], self.obs_cb, 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.obj_pub = self.create_publisher(PointStamped, "/conos/objetivo", 10)
        self.lleg_pub = self.create_publisher(PointStamped, "/conos/llegada", 10)
        self.est_pub = self.create_publisher(String, "/conos/estado_mision", 10)
        self.mk_pub = self.create_publisher(MarkerArray, "/conos/marcadores", 10)
        self.cob_pub = self.create_publisher(OccupancyGrid, "/conos/cobertura", qmap)
        self.cam_pub = None
        if self.p["camara_bajo_demanda"]:
            self.cam_pub = self.create_publisher(Bool, self.p["camara_topic"], qmap)
            self.poner_camara(False)
        self.create_timer(0.2, self.paso)
        self.create_timer(1.0, self.publicar_visual)

    # ------------------------------------------------------------ utilidades
    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def evento(self, tipo, **datos):
        datos.update(t=round(self.ahora() - (self.t_inicio or self.ahora()), 2), evento=tipo)
        if self.log:
            self.log.write(json.dumps(datos, default=float) + "\n")
            self.log.flush()

    def cambiar(self, nuevo, motivo=""):
        if nuevo != self.estado:
            self.get_logger().info(f"Mision: {self.estado} -> {nuevo}" + (f" ({motivo})" if motivo else ""))
            self.evento("estado", desde=self.estado, hacia=nuevo, motivo=motivo)
            self.estado = nuevo
            self.t_estado = self.ahora()
        m = String()
        m.data = self.estado
        self.est_pub.publish(m)

    def poner_camara(self, abierta):
        if self.cam_pub is None or abierta == self.camara:
            return
        self.camara = abierta
        m = Bool()
        m.data = abierta
        self.cam_pub.publish(m)

    def enviar_goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.orientation.w = math.cos(yaw / 2)
        self.goal = (x, y, yaw)
        self.goal_t = self.ahora()
        self.goal_ack = False
        self.resultado = None
        self.goal_pub.publish(msg)

    def tomar_resultado(self):
        if self.goal is not None and not self.goal_ack and self.ahora() - self.goal_t > 2.0:
            self.get_logger().warn("tpf_nav no acuso el objetivo; se reenvia")
            self.enviar_goal(*self.goal)
        r, self.resultado = self.resultado, None
        return r

    # ------------------------------------------------------------ callbacks
    def mapa_cb(self, msg):
        self.mapa = Mapa(msg.data, msg.info.width, msg.info.height, msg.info.resolution,
                         msg.info.origin.position.x, msg.info.origin.position.y)
        prohibido = None
        poligonos, margen = cargar_zonas(self.p["zonas_file"])
        if poligonos:
            prohibido = mascara_poligonos(self.mapa, poligonos,
                                          margen + float(self.p["radio_seguro"]))
            self.get_logger().info(f"{len(poligonos)} zonas prohibidas de {self.p['zonas_file']}")
        self.exp = Explorador(self.mapa, float(self.p["radio_seguro"]),
                              float(self.p["paso_candidatos"]),
                              float(self.p["rango_cobertura"]),
                              ganancia_min_m2=float(self.p["ganancia_min_m2"]),
                              costo_giro=float(self.p["costo_giro"]),
                              prohibido=prohibido)
        self.get_logger().info(f"Mapa recibido; {len(self.exp.candidatos)} puntos candidatos")

    def odom_cb(self, msg):
        p = msg.pose.pose
        self.odom_buf.append((t_de(msg.header.stamp),
                              (p.position.x, p.position.y, yaw_de(p.orientation))))

    def odom_en(self, t):
        if not self.odom_buf:
            return None
        if t >= self.odom_buf[-1][0]:
            return self.odom_buf[-1][1]
        if t <= self.odom_buf[0][0]:
            return None
        prev = self.odom_buf[0]
        for actual in self.odom_buf:
            if actual[0] >= t:
                t0, a = prev
                t1, b = actual
                k = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return (a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]),
                        normalizar(a[2] + k * normalizar(b[2] - a[2])))
            prev = actual
        return None

    def vel_angular_en(self, t, ventana=0.3):
        a, b = self.odom_en(t - ventana), self.odom_en(t)
        if a is None or b is None:
            return 0.0
        return abs(normalizar(b[2] - a[2])) / ventana

    def amcl_cb(self, msg):
        o = self.odom_en(t_de(msg.header.stamp))
        if o is None and self.odom_buf:
            o = self.odom_buf[-1][1]
        if o is None:
            return
        pose = (msg.pose.position.x, msg.pose.position.y, yaw_de(msg.pose.orientation))
        self.correccion = componer(pose, inversa(o))

    def pose_en(self, t):
        o = self.odom_en(t)
        if o is None or self.correccion is None:
            return None
        return componer(self.correccion, o)

    def pose_actual(self):
        if not self.odom_buf or self.correccion is None:
            return None
        return componer(self.correccion, self.odom_buf[-1][1])

    def nav_cb(self, msg):
        self.nav_estado = msg.data
        if self.goal is None:
            return
        if not self.goal_ack and msg.data in ACK:
            self.goal_ack = True
        elif self.goal_ack and msg.data in FINALES:
            self.resultado = msg.data

    def obs_cb(self, msg):
        if self.exp is None:
            return
        t = t_de(msg.header.stamp)
        pose = self.pose_en(t)
        if pose is None:
            return
        self.stats["cuadros"] += 1
        if self.vel_angular_en(t) > float(self.p["max_w_obs"]):
            self.stats["cuadros_girando"] += 1     # imagen movida: no se usa
            return
        if self.estado == "MIRANDO" and self.goal is None:
            self.cuadros_pausa += 1
        cam = componer(pose, (self.p["cam_x"], self.p["cam_y"], self.p["cam_yaw"]))
        vistas = set()
        for ps in msg.poses:
            bx, by, sigma = ps.position.x, ps.position.y, max(0.03, ps.position.z)
            x, y, _ = componer(pose, (bx, by, 0.0))
            f, c = self.mapa.mundo_a_celda(x, y)
            f, c = int(f), int(c)
            if not self.mapa.valida(f, c):
                continue
            self.stats["obs"] += 1
            if self.mapa.distancia[f, c] < float(self.p["dist_min_pared"]):
                # Cae adentro de una pared: reflejo o algo rojo pegado a la pared.
                self.stats["obs_en_pared"] += 1
                continue
            h = self.rast.agregar(t, x, y, sigma, math.hypot(bx, by))
            vistas.add(h.id)
            if self.estado == "MIRANDO" and self.goal is None:
                self.ids_pausa.add(h.id)
            if h.estado == "confirmado" and h.n == self.rast.min_obs:
                self.get_logger().info(f"Cono rojo confirmado #{h.id} en ({h.x:.2f}, {h.y:.2f})")
                self.evento("confirmado", id=h.id, x=round(h.x, 3), y=round(h.y, 3), n=h.n)
        fov, rango = float(self.p["fov_h"]), float(self.p["rango_cobertura"])
        self.rast.no_vistas(vistas, lambda h: en_campo_de_vision(cam, (h.x, h.y), 0.8 * fov, 0.8 * rango)
                            and self.exp.linea_de_vista(cam[0], cam[1], h.x, h.y))
        self.exp.marcar_vistos(cam[0], cam[1], cam[2], fov)

    # ------------------------------------------------------------ maquina
    def paso(self):
        try:
            self.paso_maquina()
        finally:
            # Camara abierta solo con el robot quieto en una pausa de mirar.
            self.poner_camara(self.estado == "MIRANDO" and self.goal is None
                              and self.en_ventana())

    def paso_maquina(self):
        if self.exp is None:
            return
        pose = self.pose_actual()
        if self.estado == "INICIANDO":
            pi = list(self.p["pose_inicial"])
            if self.nav_estado == "ESPERANDO_POSE" and len(pi) == 3 and self.ahora() - self.t_init_pub > 3.0:
                self.publicar_pose_inicial(pi)
            listo = pose is not None and self.nav_estado in ("LISTO",) + FINALES
            if not listo:
                self.t_listo = None
            elif self.t_listo is None:
                self.t_listo = self.ahora()
                if float(self.p["espera_inicial"]) > 0.0:
                    self.get_logger().info(
                        f"Localizacion lista; se espera {float(self.p['espera_inicial']):.0f} s quieto antes de arrancar")
            if listo and self.ahora() - self.t_listo >= float(self.p["espera_inicial"]):
                self.t_inicio = self.ahora()
                self.evento("inicio", x=pose[0], y=pose[1])
                if self.p["giro_inicial"]:
                    self.empezar_a_mirar(pose)
                else:
                    self.cambiar("EXPLORANDO")
            else:
                self.cambiar("INICIANDO")
            return
        if pose is None or self.estado == "TERMINADO":
            return
        if self.ahora() - self.t_inicio > float(self.p["tiempo_max"]):
            self.terminar("tiempo maximo de mision")
            return

        if self.estado in ("EXPLORANDO", "YENDO_A_PUNTO", "MIRANDO") and self.elegir_cono(pose):
            return

        res = self.tomar_resultado()
        if self.estado == "MIRANDO":
            self.paso_mirar(pose, res)
        elif self.estado == "EXPLORANDO":
            self.elegir_punto(pose)
        elif self.estado == "YENDO_A_PUNTO":
            if res == "OBJETIVO_ALCANZADO":
                self.empezar_a_mirar(pose)
            elif res == "OBJETIVO_INALCANZABLE":
                self.exp.descartar(self.vp[2])
                self.cambiar("EXPLORANDO", "punto de observacion inalcanzable")
            elif self.ahora() - self.t_reval > 3.0:
                # Si en el camino ya se vio lo que habia para ver, cambiar de punto.
                self.t_reval = self.ahora()
                if self.exp.ganancia(self.vp[0], self.vp[1]) < self.exp.ganancia_min:
                    self.exp.descartar(self.vp[2])
                    self.cambiar("EXPLORANDO", "el punto ya no aporta cobertura")
        elif self.estado == "YENDO_A_CONO":
            self.paso_cono(pose, res)
        elif self.estado == "EN_CONO":
            if self.ahora() - self.t_estado > float(self.p["pausa_en_cono"]):
                if self.p["buscar_todos"]:
                    self.cambiar("EXPLORANDO", "se sigue buscando otros conos rojos")
                else:
                    self.terminar("cono rojo alcanzado")

    def publicar_pose_inicial(self, pi):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(pi[0]), float(pi[1])
        msg.pose.pose.orientation.z = math.sin(pi[2] / 2)
        msg.pose.pose.orientation.w = math.cos(pi[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[35] = 0.01
        msg.pose.covariance = cov
        self.init_pub.publish(msg)
        self.t_init_pub = self.ahora()
        self.get_logger().info(f"Pose inicial publicada: {pi}")

    def terminar(self, motivo):
        self.cambiar("TERMINADO", motivo)
        conos = [(h.id, h.estado, round(h.x, 2), round(h.y, 2), h.n) for h in self.rast.hipotesis]
        res = dict(motivo=motivo, cobertura=round(self.exp.fraccion_vista(), 3),
                   duracion=round(self.ahora() - self.t_inicio, 1), conos=conos, **self.stats)
        self.evento("fin", **res)
        self.get_logger().info(f"MISION TERMINADA: {json.dumps(res)}")

    def empezar_a_mirar(self, pose):
        self.sectores = self.exp.sectores_a_mirar(
            pose[0], pose[1], pose[2], float(self.p["fov_h"]), int(self.p["sectores"]))
        self.goal = None
        self.iniciar_pausa()            # primero mirar sin girar
        self.cambiar("MIRANDO", f"{len(self.sectores)} sectores con algo por ver")

    def paso_mirar(self, pose, res):
        if self.goal is not None:           # girando hacia un sector
            if res in FINALES:
                self.goal = None
                self.iniciar_pausa()
            return
        if not self.pausa_terminada():
            return
        umbral = 0.3 / self.mapa.resolucion ** 2
        while self.sectores:
            yaw = self.sectores.pop(0)
            if self.exp.ganancia(pose[0], pose[1], yaw, float(self.p["fov_h"])) >= umbral:
                self.enviar_goal(pose[0], pose[1], yaw)
                return
        self.cambiar("EXPLORANDO", "fin del barrido")

    def iniciar_pausa(self):
        self.t_pausa = self.ahora()
        self.cuadros_pausa = 0
        self.ids_pausa = set()

    def en_ventana(self):
        """Dentro de una pausa: True en los tramos con la camara abierta."""
        if self.t_pausa is None:
            return False
        abierta = float(self.p["ventana_camara"])
        ciclo = abierta + float(self.p["descanso_camara"])
        return (self.ahora() - self.t_pausa) % ciclo < abierta

    def pausa_terminada(self):
        dt = self.ahora() - self.t_pausa
        if dt < float(self.p["pausa_mirar"]):
            return False
        if not self.p["camara_bajo_demanda"]:
            return True
        candidato = any(h.estado == "candidato" and h.id in self.ids_pausa
                        for h in self.rast.hipotesis)
        faltan = self.cuadros_pausa < int(self.p["cuadros_min_pausa"])
        if (faltan or candidato) and dt < float(self.p["pausa_max"]):
            return False
        self.stats["pausas"].append(self.cuadros_pausa)
        self.evento("pausa", duracion=round(dt, 1), cuadros=self.cuadros_pausa,
                    candidato_sin_confirmar=candidato)
        if self.cuadros_pausa == 0:
            self.get_logger().warn(f"Pausa de mirar de {dt:.0f} s sin ningun cuadro de camara")
        return True

    def elegir_punto(self, pose):
        vp = self.exp.siguiente_punto(pose[0], pose[1])
        if vp is None:
            self.terminar("exploracion completa: no quedan zonas sin ver alcanzables")
            return
        self.vp = vp
        yaw = math.atan2(vp[1] - pose[1], vp[0] - pose[0])
        self.enviar_goal(vp[0], vp[1], yaw)
        self.t_reval = self.ahora()
        self.evento("punto", x=round(vp[0], 2), y=round(vp[1], 2),
                    cobertura=round(self.exp.fraccion_vista(), 3))
        self.cambiar("YENDO_A_PUNTO", f"punto de observacion ({vp[0]:.1f}, {vp[1]:.1f})")

    def elegir_cono(self, pose):
        pend = self.rast.pendientes()
        if not pend:
            return False
        dist = self.exp.distancias(pose[0], pose[1])
        mejor = None
        for h in pend:
            pts = self.exp.puntos_de_aproximacion(
                h.x, h.y, pose[0], pose[1], (float(self.p["standoff"]), 0.75, 1.0), dist=dist)
            if not pts:
                h.estado = "inaccesible"
                self.evento("inaccesible", id=h.id, x=round(h.x, 2), y=round(h.y, 2),
                            motivo="sin punto de aproximacion alcanzable")
                self.get_logger().warn(f"Cono #{h.id} sin punto de aproximacion alcanzable")
                continue
            f, c = self.mapa.mundo_a_celda(pts[0][0], pts[0][1])
            costo = dist[int(f), int(c)]
            if mejor is None or costo < mejor[0]:
                mejor = (costo, h, pts)
        if mejor is None:
            return False
        _, h, pts = mejor
        self.cono, self.intentos = h, pts[1:]
        self.reaproximaciones = 0
        self.cono_plan = (h.x, h.y)
        recta = math.hypot(h.x - pose[0], h.y - pose[1])
        # Visto por un hueco: la camara lo ve, pero el camino da la vuelta.
        rodea = bool(mejor[0] > 1.5 * recta + 0.5)
        self.enviar_goal(*pts[0])
        self.publicar_objetivo(h)
        self.evento("ir_a_cono", id=h.id, x=round(h.x, 3), y=round(h.y, 3),
                    goal=[round(v, 3) for v in pts[0]], camino_dist=round(float(mejor[0]), 2),
                    dist_recta=round(recta, 2), rodea=rodea)
        self.cambiar("YENDO_A_CONO",
                     f"cono #{h.id} en ({h.x:.2f}, {h.y:.2f}); aproximacion ({pts[0][0]:.2f}, "
                     f"{pts[0][1]:.2f}) a {mejor[0]:.1f} m de camino"
                     + (f"; en linea recta esta a {recta:.1f} m: se rodea la pared" if rodea else ""))
        return True

    def paso_cono(self, pose, res):
        h = self.cono
        d = math.hypot(h.x - pose[0], h.y - pose[1])
        cerca = float(self.p["llegada_cerca"])
        if res != "OBJETIVO_ALCANZADO" and cerca > 0.0 and d <= cerca:
            # Frenar a tpf_nav: objetivo en la pose actual (se da por alcanzado ahi mismo).
            self.enviar_goal(pose[0], pose[1], pose[2])
            self.llegar(h, pose, d, f"a {d:.2f} m del cono (llegada_cerca); tpf_nav en {self.nav_estado}")
            return
        atasco = float(self.p["llegada_atasco"])
        if atasco > 0.0 and d <= atasco and (
                self.nav_estado == "RECUPERANDO" or res == "OBJETIVO_INALCANZABLE"):
            self.enviar_goal(pose[0], pose[1], pose[2])
            self.llegar(h, pose, d, f"a {d:.2f} m del cono (llegada_atasco); tpf_nav en {self.nav_estado}")
            return
        if res == "OBJETIVO_ALCANZADO":
            if d > float(self.p["standoff"]) + float(self.p["margen_reaproximacion"]) and self.reaproximaciones < 2:
                # La estimacion del cono se refino durante la aproximacion y el
                # punto alcanzado quedo lejos: una aproximacion corta mas.
                pts = self.exp.puntos_de_aproximacion(
                    h.x, h.y, pose[0], pose[1], (float(self.p["standoff"]), 0.75))
                if pts:
                    self.reaproximaciones += 1
                    self.cono_plan = (h.x, h.y)
                    self.intentos = pts[1:]
                    self.enviar_goal(*pts[0])
                    self.publicar_objetivo(h)
                    self.evento("reaproximacion", id=h.id, dist=round(d, 3),
                                cono=[round(h.x, 3), round(h.y, 3)])
                    return
            self.llegar(h, pose, d, "tpf_nav: OBJETIVO_ALCANZADO")
            return
        if res == "OBJETIVO_INALCANZABLE":
            if self.intentos:
                self.enviar_goal(*self.intentos.pop(0))
                self.evento("reintento_aproximacion", id=h.id, goal=list(self.goal))
                return
            h.estado = "inaccesible"
            self.evento("inaccesible", id=h.id, motivo="tpf_nav no llego a ningun punto")
            self.cambiar("EXPLORANDO", f"cono #{h.id} inaccesible")
            return
        # La estimacion del cono se sigue refinando mientras se acerca.
        if math.hypot(h.x - self.cono_plan[0], h.y - self.cono_plan[1]) > 0.15 and \
                self.ahora() - self.goal_t > 2.0:
            pts = self.exp.puntos_de_aproximacion(
                h.x, h.y, pose[0], pose[1], (float(self.p["standoff"]), 0.75, 1.0))
            if pts:
                self.cono_plan = (h.x, h.y)
                self.intentos = pts[1:]
                self.enviar_goal(*pts[0])
                self.publicar_objetivo(h)
                self.evento("cono_actualizado", id=h.id, x=round(h.x, 3), y=round(h.y, 3))

    def llegar(self, h, pose, d, motivo):
        h.estado = "visitado"
        self.stats["llegadas"].append([h.id, round(h.x, 2), round(h.y, 2)])
        self.evento("llegada", id=h.id, cono=[round(h.x, 3), round(h.y, 3)],
                    pose=[round(v, 3) for v in pose], dist_estimada=round(d, 3), motivo=motivo)
        m = PointStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.point.x, m.point.y = h.x, h.y
        self.lleg_pub.publish(m)
        self.goal = None
        self.cambiar("EN_CONO", f"llegue al cono #{h.id} (a {d:.2f} m segun la estimacion; {motivo})")

    def publicar_objetivo(self, h):
        m = PointStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.point.x, m.point.y = h.x, h.y
        self.obj_pub.publish(m)

    # ------------------------------------------------------------ RViz
    def publicar_visual(self):
        if self.exp is None:
            return
        m = String()
        m.data = self.estado
        self.est_pub.publish(m)
        arr = MarkerArray()
        borrar = Marker()
        borrar.action = Marker.DELETEALL
        arr.markers.append(borrar)
        colores = {"candidato": (0.6, 0.6, 0.6), "confirmado": (1.0, 0.0, 0.0),
                   "visitado": (0.0, 0.8, 0.0), "inaccesible": (0.1, 0.1, 0.1)}
        stamp = self.get_clock().now().to_msg()
        for h in self.rast.hipotesis:
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = "map", stamp
            mk.ns, mk.id, mk.type = "conos", h.id, Marker.CYLINDER
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = h.x, h.y, 0.15
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 0.2
            mk.scale.z = 0.3
            r, g, b = colores.get(h.estado, (1.0, 1.0, 0.0))
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, g, b, 0.9
            arr.markers.append(mk)
            tx = Marker()
            tx.header = mk.header
            tx.ns, tx.id, tx.type = "etiquetas", h.id, Marker.TEXT_VIEW_FACING
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = h.x, h.y, 0.45
            tx.pose.orientation.w = 1.0
            tx.scale.z = 0.18
            tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
            tx.text = f"#{h.id} {h.estado} n={h.n}"
            arr.markers.append(tx)
        if self.vp is not None and self.estado == "YENDO_A_PUNTO":
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = "map", stamp
            mk.ns, mk.id, mk.type = "punto_obs", 0, Marker.SPHERE
            mk.pose.position.x, mk.pose.position.y = self.vp[0], self.vp[1]
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = 0.25
            mk.color.b, mk.color.a = 1.0, 0.8
            arr.markers.append(mk)
        self.mk_pub.publish(arr)

        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = "map", stamp
        g.info.resolution = self.mapa.resolucion
        g.info.width, g.info.height = self.mapa.ancho, self.mapa.alto
        g.info.origin.position.x, g.info.origin.position.y = self.mapa.origen_x, self.mapa.origen_y
        g.info.origin.orientation.w = 1.0
        datos = self.exp.vistos.astype("int8") * 100
        datos[~self.mapa.libre] = -1
        g.data = datos.ravel().tolist()
        self.cob_pub.publish(g)


def main(args=None):
    rclpy.init(args=args)
    nodo = Mision()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
