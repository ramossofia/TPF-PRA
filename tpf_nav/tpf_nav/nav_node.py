#!/usr/bin/env python3
"""Nodo ROS 2 de navegacion autonoma para el TP Final PRA - Parte B."""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import (PointStamped, PoseStamped, PoseWithCovarianceStamped,
                               TransformStamped, Twist)
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Float32MultiArray, String
from tf2_ros import TransformBroadcaster

from tpf_nav.nav_core import (Mapa, LocalizadorParticulas, DetectorAtasco,
                              MemoriaObstaculos, MonitorLocalizacion, componer,
                              distancia_frontal, inversa, limitar_covarianza_inicial,
                              motivo_falla_plan, planificar_astar, pure_pursuit,
                              puntos_no_mapeados, relativo, comando_giro_final,
                              en_zona_de_llegada, ruta_bloqueada, cargar_zonas,
                              mascara_poligonos)

ESTADOS = ("ESPERANDO_MAPA", "ESPERANDO_POSE", "LISTO", "PLANIFICANDO",
           "SIGUIENDO_RUTA", "EVADIENDO", "RECUPERANDO", "OBJETIVO_ALCANZADO",
           "OBJETIVO_INALCANZABLE", "LOCALIZACION_PERDIDA")


def yaw_cuaternio(q):
    return math.atan2(2.0*(q.w*q.z + q.x*q.y),
                      1.0 - 2.0*(q.y*q.y + q.z*q.z))


def pose_cuaternio(pose):
    return (pose.position.x, pose.position.y, yaw_cuaternio(pose.orientation))


class NavegacionNode(Node):
    def __init__(self):
        super().__init__("tpf_nav")

        defaults = {
            "map_topic": "/map", "odom_topic": "/calc_odom", "scan_topic": "/scan",
            "cmd_vel_topic": "/cmd_vel", "initial_pose_topic": "/initialpose",
            "goal_topic": "/goal_pose", "map_frame": "map", "base_frame": "base_link",
            "num_particles": 400, "sigma_hit": 0.18,
            "alpha_x": 0.03, "alpha_y": 0.03, "alpha_theta": 0.04,
            "robot_radius": 0.22, "safety_margin": 0.08,
            "max_linear_speed": 0.18, "max_angular_speed": 0.8,
            "linear_accel_limit": 0.25, "angular_accel_limit": 1.2,
            "lookahead": 0.35, "goal_tolerance": 0.16, "goal_tolerance_exit": 0.32,
            "yaw_tolerance": 0.06, "k_final_yaw": 1.8,
            "replan_period": 1.0, "control_period": 0.10,
            "laser_x": 0.043, "laser_y": 0.0, "laser_yaw": 3.141592653589793,
            "max_position_uncertainty": 0.8, "max_yaw_uncertainty": 0.7,
            "loc_grace_s": 5.0, "loc_lost_hold_s": 2.0,
            "init_max_std_xy": 0.35, "init_max_std_yaw": 0.30,
            "z_rand": 0.05, "likelihood_exponent": 0.5,
            "random_fraction": 0.05, "inject_std": 0.30,
            "min_move_xy": 0.03, "min_move_yaw": 0.03, "update_rate_hz": 0.0,
            "path_proximity_weight": 3.0, "path_proximity_dist": 0.6,
            "obstacle_map_tolerance": 0.25, "obstacle_ttl": 6.0,
            "emergency_stop_distance": 0.30, "evade_timeout": 20.0,
            "max_plan_failures": 3, "goal_timeout": 240.0,
            "stuck_window": 8.0, "stuck_min_progress": 0.08,
            "recovery_spin_time": 5.0, "max_recoveries": 3,
            # Robot real: si /scan deja de llegar (cortes de Wi-Fi) el robot se
            # frena hasta que vuelva. 0 = desactivado (simulacion).
            "scan_timeout": 0.0,
            # YAML con poligonos donde no se planifica (islas de mesas/sillas).
            "keepout_file": "",
            # Tramos rectos en vez de la escalera de 8 direcciones de A* (en el
            # aula el mapa quedo girado ~62 grados y la escalera hacia zigzag).
            "path_smoothing": False,
            # Objetivo que no cuenta como obstaculo (el cono que se esta buscando:
            # el LIDAR lo ve como obstaculo no mapeado y no deja acercarse).
            # "" = desactivado. Solo se aplica mientras el objetivo de navegacion
            # esta a menos de ignorar_dist_goal del punto y por ignorar_ttl s.
            "ignorar_topic": "", "ignorar_radio": 0.35, "ignorar_dist_goal": 1.2,
            "ignorar_ttl": 120.0,
            # Con los puntos ignorados se sigue frenando, pero mas cerca.
            "ignorar_emergencia": 0.20,
        }
        for nombre, valor in defaults.items():
            self.declare_parameter(nombre, valor)
        self.p = {k: self.get_parameter(k).value for k in defaults}
        self.estado = "ESPERANDO_MAPA"
        self.mapa = None
        self.localizador = LocalizadorParticulas(
            cantidad=int(self.p["num_particles"]),
            sigma_hit=float(self.p["sigma_hit"]),
            alpha=(float(self.p["alpha_x"]), float(self.p["alpha_y"]),
                   float(self.p["alpha_theta"])),
            z_rand=float(self.p["z_rand"]),
            exponente_verosimilitud=float(self.p["likelihood_exponent"]),
            fraccion_aleatoria=float(self.p["random_fraction"]),
            std_inyeccion=float(self.p["inject_std"]),
            min_mov_xy=float(self.p["min_move_xy"]),
            min_mov_yaw=float(self.p["min_move_yaw"]))
        self.monitor = MonitorLocalizacion(
            float(self.p["max_position_uncertainty"]),
            float(self.p["max_yaw_uncertainty"]),
            float(self.p["loc_grace_s"]), float(self.p["loc_lost_hold_s"]))
        self.memoria = MemoriaObstaculos(float(self.p["obstacle_ttl"]))
        self.atasco = DetectorAtasco(float(self.p["stuck_window"]),
                                     float(self.p["stuck_min_progress"]))
        self.fallas_plan = 0
        self.recuperaciones = 0
        self.en_giro_final = False
        self.t_goal = 0.0
        self.t_evade = 0.0
        self.t_recuperacion = 0.0
        self.t_ultimo_scan_filtro = None
        self.odom = None
        self.odom_anterior = None
        self.odom_frame = "odom"
        self.pose = None
        self.goal = None
        self.camino = []
        self.indice_camino = 0
        self.scan = None
        self.scan_angulos = None
        self.ultimo_replan = 0.0
        self.ultimo_log_estado = None
        self.motivo_estado = ""
        self.ultima_v = 0.0
        self.ultima_w = 0.0
        self.ultimo_comando_t = None
        self.t_scan_rx = None           # reloj del nodo al recibir el ultimo /scan
        self.t_corte_scan = None        # inicio del corte de /scan en curso
        self.zonas = None               # mascara de zonas prohibidas (inflada)
        self.poligonos_zonas, self.margen_zonas = cargar_zonas(self.p["keepout_file"])
        if self.poligonos_zonas:
            self.get_logger().info(
                f"{len(self.poligonos_zonas)} zonas prohibidas de {self.p['keepout_file']}")

        qos_mapa = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, self.p["cmd_vel_topic"], 10)
        self.path_pub = self.create_publisher(Path, "/nav_path", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/amcl_pose", 10)
        self.estado_pub = self.create_publisher(String, "/nav_state", 10)
        self.incertidumbre_pub = self.create_publisher(
            Float32MultiArray, "/nav_uncertainty", 10)
        self.tiempo_plan_pub = self.create_publisher(Float32, "/nav_plan_time", 10)
        self.tf_pub = TransformBroadcaster(self)

        self.create_subscription(OccupancyGrid, self.p["map_topic"], self.mapa_cb, qos_mapa)
        self.create_subscription(Odometry, self.p["odom_topic"], self.odom_cb, 50)
        self.create_subscription(LaserScan, self.p["scan_topic"], self.scan_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, self.p["initial_pose_topic"],
                                 self.initial_pose_cb, 10)
        self.create_subscription(PoseStamped, self.p["goal_topic"], self.goal_cb, 10)
        self.ignorar = None        # (x, y, t_recibido) en el marco del mapa
        self.pts_ignorados = np.empty((0, 2))
        if self.p["ignorar_topic"]:
            self.create_subscription(PointStamped, self.p["ignorar_topic"], self.ignorar_cb, 10)
        self.create_timer(float(self.p["control_period"]), self.control_cb)
        self.get_logger().info("tpf_nav iniciado. Estado: ESPERANDO_MAPA")

    def ahora(self):
        """Segundos del reloj del nodo (respeta use_sim_time)."""
        return self.get_clock().now().nanoseconds*1e-9

    def cambiar_estado(self, nuevo, motivo=""):
        if nuevo != self.estado:
            self.estado = nuevo
            self.motivo_estado = motivo
            self.get_logger().info(f"Estado: {nuevo}" + (f" ({motivo})" if motivo else ""))
        estado_msg = String()
        estado_msg.data = self.estado
        self.estado_pub.publish(estado_msg)

    def publicar_parada(self):
        self.cmd_pub.publish(Twist())
        self.ultima_v = 0.0
        self.ultima_w = 0.0
        self.ultimo_comando_t = self.ahora()

    def publicar_comando(self, v, w):
        ahora = self.ahora()
        dt = (float(self.p["control_period"]) if self.ultimo_comando_t is None
              else max(0.01, min(0.5, ahora-self.ultimo_comando_t)))
        dv = float(self.p["linear_accel_limit"])*dt
        dw = float(self.p["angular_accel_limit"])*dt
        v = max(self.ultima_v-dv, min(self.ultima_v+dv, float(v)))
        w = max(self.ultima_w-dw, min(self.ultima_w+dw, float(w)))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)
        self.ultima_v, self.ultima_w = v, w
        self.ultimo_comando_t = ahora

    def mapa_cb(self, msg):
        if abs(yaw_cuaternio(msg.info.origin.orientation)) > 1e-4:
            self.get_logger().error("El mapa debe tener origen alineado con los ejes XY")
            return
        try:
            self.mapa = Mapa(msg.data, msg.info.width, msg.info.height,
                             msg.info.resolution, msg.info.origin.position.x,
                             msg.info.origin.position.y)
            self.localizador.establecer_mapa(self.mapa)
            if self.poligonos_zonas:
                # Margen del archivo + radio del robot: la mascara extra de A*
                # no se infla sola, y el cuerpo no debe entrar a la zona.
                self.zonas = mascara_poligonos(
                    self.mapa, self.poligonos_zonas,
                    self.margen_zonas + self._radio_planificacion())
            if self.localizador.inicializado:
                self.cambiar_estado("LISTO", "mapa actualizado")
            else:
                self.cambiar_estado("ESPERANDO_POSE", "mapa recibido")
            self.get_logger().info(
                f"Mapa recibido: {self.mapa.ancho}x{self.mapa.alto}, "
                f"resolucion {self.mapa.resolucion:.3f} m")
        except Exception as exc:
            self.get_logger().error(f"No se pudo interpretar /map: {exc}")

    def odom_cb(self, msg):
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_cuaternio(msg.pose.pose.orientation))
        self.odom_frame = msg.header.frame_id or self.odom_frame

    def initial_pose_cb(self, msg):
        if self.mapa is None:
            self.get_logger().warn("Se recibio /initialpose antes que /map; espere el mapa")
            return
        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self.p["map_frame"]:
            self.get_logger().warn(
                f"/initialpose debe estar en {self.p['map_frame']}, recibido {frame}")
            return
        pose = pose_cuaternio(msg.pose.pose)
        cov = msg.pose.covariance
        varianzas = limitar_covarianza_inicial(
            [max(1e-4, float(cov[0])), max(1e-4, float(cov[7])),
             max(1e-4, float(cov[35]))],
            float(self.p["init_max_std_xy"]), float(self.p["init_max_std_yaw"]))
        self.localizador.inicializar(pose, varianzas)
        self.monitor.reiniciar(self.ahora())
        self.memoria.items = []
        self.fallas_plan = self.recuperaciones = 0
        self.pose = self.localizador.estimar()
        self.odom_anterior = self.odom
        self.camino = []
        self.indice_camino = 0
        self.publicar_parada()
        self.cambiar_estado("LISTO", "localizacion inicializada desde RViz")
        self.get_logger().info(
            f"Localizacion inicial alrededor de ({pose[0]:.2f}, {pose[1]:.2f}, "
            f"{pose[2]:.2f}) con {self.localizador.cantidad} particulas")

    def goal_cb(self, msg):
        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self.p["map_frame"]:
            self.get_logger().warn(
                f"/goal_pose debe estar en {self.p['map_frame']}, recibido {frame}")
            return
        self.goal = pose_cuaternio(msg.pose)
        self.camino = []
        self.indice_camino = 0
        self.fallas_plan = self.recuperaciones = 0
        self.en_giro_final = False
        self.t_goal = self.ahora()
        self.atasco.reiniciar()
        if self.mapa is None or not self.localizador.inicializado:
            self.cambiar_estado("ESPERANDO_POSE", "objetivo recibido; falta localizacion")
            self.publicar_parada()
            return
        self.cambiar_estado("PLANIFICANDO", "nuevo objetivo recibido")

    def scan_cb(self, msg):
        self.scan = msg
        self.t_scan_rx = self.ahora()
        self.scan_angulos = msg.angle_min + np.arange(len(msg.ranges))*msg.angle_increment
        if self.mapa is None or not self.localizador.inicializado or self.odom is None:
            return
        t_scan = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        hz = float(self.p["update_rate_hz"])
        if (hz > 0 and self.t_ultimo_scan_filtro is not None and
                0 <= t_scan - self.t_ultimo_scan_filtro < 1.0/hz):
            return   # el odom_anterior no avanza: el delta se acumula
        self.t_ultimo_scan_filtro = t_scan
        delta = (0.0, 0.0, 0.0)
        if self.odom_anterior is not None:
            delta = relativo(self.odom_anterior, self.odom)
        self.odom_anterior = self.odom
        inicio_filtro = time.perf_counter()
        pose = self.localizador.actualizar(
            delta, msg.ranges, self.scan_angulos, msg.range_min, msg.range_max,
            (float(self.p["laser_x"]), float(self.p["laser_y"]),
             float(self.p["laser_yaw"])))
        if pose is not None:
            self.pose = pose
            self.publicar_pose()
            self.publicar_tf()
            sx, sy, st = self.localizador.incertidumbre()
            diag = Float32MultiArray()
            diag.data = [float(sx), float(sy), float(st),
                         float(self.localizador.n_efectivo),
                         float(time.perf_counter() - inicio_filtro)]
            self.incertidumbre_pub.publish(diag)

    def publicar_pose(self):
        if self.pose is None:
            return
        msg = PoseStamped()
        msg.header.frame_id = self.p["map_frame"]
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(self.pose[0]), float(self.pose[1])
        msg.pose.orientation.z = math.sin(self.pose[2]/2.0)
        msg.pose.orientation.w = math.cos(self.pose[2]/2.0)
        self.pose_pub.publish(msg)

    def publicar_tf(self):
        if self.pose is None or self.odom is None:
            return
        map_odom = componer(self.pose, inversa(self.odom))
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.p["map_frame"]
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = float(map_odom[0])
        t.transform.translation.y = float(map_odom[1])
        t.transform.rotation.z = math.sin(map_odom[2]/2.0)
        t.transform.rotation.w = math.cos(map_odom[2]/2.0)
        self.tf_pub.sendTransform(t)

    def _laser_pose(self):
        return (float(self.p["laser_x"]), float(self.p["laser_y"]),
                float(self.p["laser_yaw"]))

    def _radio_planificacion(self):
        return float(self.p["robot_radius"]) + float(self.p["safety_margin"])

    def ignorar_cb(self, msg):
        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self.p["map_frame"]:
            return
        self.ignorar = (msg.point.x, msg.point.y, self.ahora())

    def _punto_ignorado(self, t):
        """Punto a ignorar si esta vigente y el objetivo actual es ir hacia el."""
        if self.ignorar is None or self.goal is None:
            return None
        x, y, t_rx = self.ignorar
        if t - t_rx > float(self.p["ignorar_ttl"]):
            return None
        if math.hypot(self.goal[0] - x, self.goal[1] - y) > float(self.p["ignorar_dist_goal"]):
            return None
        return x, y

    def _actualizar_obstaculos(self, t):
        """Detecta retornos del LIDAR que el mapa estatico NO explica y los
        guarda en memoria. Devuelve los puntos de este scan. Los que caen cerca
        del punto ignorado (el cono objetivo) quedan aparte en pts_ignorados."""
        if self.scan is None or self.pose is None or self.mapa is None:
            return np.empty((0, 2))
        pts = puntos_no_mapeados(
            self.mapa, self.pose, self.scan.ranges, self.scan_angulos,
            self.scan.range_min, self.scan.range_max, self._laser_pose(),
            umbral=float(self.p["obstacle_map_tolerance"]))
        self.pts_ignorados = np.empty((0, 2))
        ign = self._punto_ignorado(t)
        if ign is not None and len(pts):
            cerca = np.hypot(pts[:, 0] - ign[0], pts[:, 1] - ign[1]) < float(self.p["ignorar_radio"])
            self.pts_ignorados, pts = pts[cerca], pts[~cerca]
        if ign is not None:
            # Lo recordado de antes (cuando el cono todavia contaba) tambien se saca.
            r = float(self.p["ignorar_radio"])
            self.memoria.items = [(ti, p[np.hypot(p[:, 0] - ign[0], p[:, 1] - ign[1]) >= r])
                                  for ti, p in self.memoria.items]
        self.memoria.agregar(t, pts)
        return pts

    def planificar(self, dinamico=False):
        """Planifica con A* (con costo por cercania). Con dinamico=True se
        agregan los obstaculos no mapeados recordados. Devuelve True si hubo ruta."""
        if self.pose is None or self.goal is None or self.mapa is None:
            return False
        t = self.ahora()
        extra = self.zonas
        if dinamico:
            dinamicos = self.memoria.mascara(self.mapa, t, self._radio_planificacion())
            extra = dinamicos if extra is None else (extra | dinamicos)
        inicio_plan = time.perf_counter()
        ruta = planificar_astar(
            self.mapa, self.pose, self.goal,
            radio_robot=self._radio_planificacion(), mascara_extra=extra,
            peso_cercania=float(self.p["path_proximity_weight"]),
            distancia_cercania=float(self.p["path_proximity_dist"]),
            suavizar=bool(self.p["path_smoothing"]))
        tiempo = Float32()
        tiempo.data = float(time.perf_counter() - inicio_plan)
        self.tiempo_plan_pub.publish(tiempo)
        self.ultimo_replan = t
        if not ruta:
            self.camino = []
            self.fallas_plan += 1
            motivo = motivo_falla_plan(self.mapa, self.pose, self.goal,
                                       self._radio_planificacion())
            # Evadiendo, el limite lo pone evade_timeout (un obstaculo movil puede irse).
            if (self.fallas_plan >= int(self.p["max_plan_failures"]) and
                    self.estado != "EVADIENDO"):
                self.publicar_parada()
                self.cambiar_estado("OBJETIVO_INALCANZABLE",
                                    f"{motivo} ({self.fallas_plan} intentos)")
            else:
                self.cambiar_estado("EVADIENDO" if dinamico else "PLANIFICANDO",
                                    f"{motivo}; reintento {self.fallas_plan}")
            return False
        self.fallas_plan = 0
        self.camino = ruta
        self.indice_camino = 0
        self.en_giro_final = False
        self.atasco.reiniciar()
        self.publicar_camino()
        self.cambiar_estado("SIGUIENDO_RUTA", "ruta calculada con A*")
        return True

    def publicar_camino(self):
        msg = Path()
        msg.header.frame_id = self.p["map_frame"]
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.camino:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)

    def control_cb(self):
        t = self.ahora()
        if self.mapa is None:
            self.publicar_parada()
            self.cambiar_estado("ESPERANDO_MAPA")
            return
        if not self.localizador.inicializado:
            self.publicar_parada()
            self.cambiar_estado("ESPERANDO_POSE")
            return
        if self.pose is None:
            self.publicar_parada()
            return

        # Supervision de la localizacion (gracia inicial + histeresis).
        sx, sy, st = self.localizador.incertidumbre()
        if self.monitor.actualizar(t, math.hypot(sx, sy), st):
            self.publicar_parada()
            self.camino = []
            self.cambiar_estado(
                "LOCALIZACION_PERDIDA",
                f"incertidumbre alta ({math.hypot(sx, sy):.2f} m); "
                "se espera convergencia o un nuevo 2D Pose Estimate")
            return
        if self.estado == "LOCALIZACION_PERDIDA":
            self.cambiar_estado("PLANIFICANDO" if self.goal else "LISTO",
                                "localizacion recuperada")

        if self.goal is None:
            self.publicar_parada()
            if self.estado != "OBJETIVO_ALCANZADO":
                self.cambiar_estado("LISTO")
            return
        if self.estado in ("OBJETIVO_ALCANZADO", "OBJETIVO_INALCANZABLE"):
            self.publicar_parada()
            return
        if self.estado == "LISTO":
            self.cambiar_estado("PLANIFICANDO", "hay objetivo")
        if self._esperar_scan(t):
            return
        if t - self.t_goal > float(self.p["goal_timeout"]):
            self.publicar_parada()
            self.cambiar_estado("OBJETIVO_INALCANZABLE",
                                f"timeout de {self.p['goal_timeout']:.0f} s")
            return

        if self.estado == "PLANIFICANDO":
            if t - self.ultimo_replan < float(self.p["replan_period"]) and self.fallas_plan:
                self.publicar_parada()
                return
            self.planificar(dinamico=len(self.memoria.puntos(t)) > 0)
            return

        if self.estado == "RECUPERANDO":
            # Giro en el lugar para despejar el atasco y luego replanificar.
            if t - self.t_recuperacion < float(self.p["recovery_spin_time"]):
                self.publicar_comando(0.0, 0.5)
            else:
                self.publicar_parada()
                self.cambiar_estado("PLANIFICANDO", "fin de la recuperacion")
            return

        if self.estado in ("SIGUIENDO_RUTA", "EVADIENDO"):
            self._seguir_o_evadir(t)

    def _esperar_scan(self, t):
        """Watchdog de /scan. Si el ultimo scan llego hace mas de scan_timeout
        el robot se frena: seguir con un LIDAR viejo es avanzar a ciegas. No se
        cambia el estado (la mision lo lee); al volver el scan se descuenta el
        tiempo parado de los timeouts y se reinicia el detector de atasco."""
        limite = float(self.p["scan_timeout"])
        if limite <= 0.0:
            return False
        viejo = self.t_scan_rx is None or t - self.t_scan_rx > limite
        if viejo:
            self.publicar_parada()
            if self.t_corte_scan is None:
                self.t_corte_scan = t
                self.get_logger().warn(
                    f"/scan sin datos hace mas de {limite:.1f} s: robot frenado hasta que vuelva")
            return True
        if self.t_corte_scan is not None:
            parado = t - self.t_corte_scan
            self.t_corte_scan = None
            self.t_goal += parado
            self.t_evade += parado
            self.t_recuperacion += parado
            self.atasco.reiniciar()
            self.get_logger().info(f"/scan volvio despues de {parado:.1f} s; se sigue")
        return False

    def _seguir_o_evadir(self, t):
        pts = self._actualizar_obstaculos(t)
        radio = float(self.p["robot_radius"])
        recordados = self.memoria.puntos(t)
        d_front = distancia_frontal(self.pose, pts)
        bloquea = ruta_bloqueada(self.camino, self.indice_camino, recordados, radio)
        d_ign = distancia_frontal(self.pose, self.pts_ignorados)
        emergencia = (d_front < float(self.p["emergency_stop_distance"]) or
                      d_ign < float(self.p["ignorar_emergencia"]))
        d_front = min(d_front, d_ign)

        if self.estado == "SIGUIENDO_RUTA" and (bloquea or emergencia):
            self.publicar_parada()
            self.t_evade = t
            self.cambiar_estado(
                "EVADIENDO",
                "obstaculo no mapeado en la ruta" if bloquea else
                f"obstaculo no mapeado a {d_front:.2f} m")
            self.planificar(dinamico=True)   # replanifica ya, sin esperar
            return

        if self.estado == "EVADIENDO":
            if t - self.t_evade > float(self.p["evade_timeout"]):
                self.publicar_parada()
                self.cambiar_estado("OBJETIVO_INALCANZABLE",
                                    "no se logro evadir el obstaculo a tiempo")
                return
            if t - self.ultimo_replan >= float(self.p["replan_period"]):
                if not self.planificar(dinamico=True):
                    return
            else:
                # Mientras se espera el siguiente intento: girar despacio para
                # ver alrededor (no se queda congelado).
                self.publicar_comando(0.0, 0.3)
                return
            # Ruta nueva encontrada: se sigue en este mismo ciclo.

        if not self.camino:
            self.cambiar_estado("PLANIFICANDO", "ruta vacia")
            return
        distancia = math.hypot(self.goal[0]-self.pose[0], self.goal[1]-self.pose[1])
        self.en_giro_final = en_zona_de_llegada(
            distancia, float(self.p["goal_tolerance"]),
            float(self.p["goal_tolerance_exit"]), self.en_giro_final)
        if self.en_giro_final:
            w, listo = comando_giro_final(
                self.pose, self.goal, float(self.p["yaw_tolerance"]),
                float(self.p["k_final_yaw"]), float(self.p["max_angular_speed"]))
            if listo:
                self.publicar_parada()
                self.cambiar_estado("OBJETIVO_ALCANZADO", "posicion y orientacion alcanzadas")
            else:
                self.publicar_comando(0.0, w)
            return
        if self.atasco.actualizar(t, self.pose):
            self.publicar_parada()
            self.recuperaciones += 1
            if self.recuperaciones > int(self.p["max_recoveries"]):
                self.cambiar_estado("OBJETIVO_INALCANZABLE",
                                    "atasco persistente tras varias recuperaciones")
                return
            self.t_recuperacion = t
            self.atasco.reiniciar()
            self.cambiar_estado("RECUPERANDO",
                                f"sin progreso ({self.recuperaciones}/{self.p['max_recoveries']})")
            return
        v, w, self.indice_camino = pure_pursuit(
            self.pose, self.camino, self.indice_camino,
            float(self.p["lookahead"]), float(self.p["max_linear_speed"]),
            float(self.p["max_angular_speed"]))
        self.publicar_comando(v, w)


def main(args=None):
    # Sin el manejador de senales de rclpy: con el de por defecto, Ctrl+C invalida
    # el contexto antes del finally y la parada final no se publica (el robot
    # real seguiria con el ultimo /cmd_vel). Asi el Ctrl+C llega como
    # KeyboardInterrupt con el contexto todavia valido.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    nodo = NavegacionNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            try:
                nodo.publicar_parada()
            except Exception:
                break
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
