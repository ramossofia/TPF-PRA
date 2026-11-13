#!/usr/bin/env python3
import numpy as np
from scipy import ndimage
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from path_planning.theta_star_planner import run_theta_star


class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')

        self.map = None
        self.odom = None

        # Inflado y costo por cercania a obstaculos
        self.declare_parameter('robot_radius', 0.30)
        self.declare_parameter('safety_distance', 0.4)
        self.declare_parameter('safety_cost', 0.35)
        self.robot_radius = self.get_parameter('robot_radius').value
        self.safety_distance = self.get_parameter('safety_distance').value
        self.safety_cost = self.get_parameter('safety_cost').value

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/calc_odom', self.odom_callback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)

        self.path_pub = self.create_publisher(Path, '/plan', 10)

        self.get_logger().info('Planner iniciado.')

    def map_callback(self, msg):
        self.map = msg

    def odom_callback(self, msg):
        self.odom = msg

    def goal_callback(self, msg):
        if self.map is None:
            self.get_logger().warn('Todavía no se recibió /map.')
            return
        if self.odom is None:
            self.get_logger().warn('Todavía no se recibió /calc_odom.')
            return

        self.plan(msg)

    def world_to_map(self, x, y):
        ox = self.map.info.origin.position.x
        oy = self.map.info.origin.position.y
        res = self.map.info.resolution

        mx = int((x - ox) / res)
        my = int((y - oy) / res)

        if not (0 <= mx < self.map.info.width and
                0 <= my < self.map.info.height):
            return None

        return (mx, my)

    def map_to_world(self, mx, my):
        ox = self.map.info.origin.position.x
        oy = self.map.info.origin.position.y
        res = self.map.info.resolution

        return (
            ox + (mx + 0.5) * res,
            oy + (my + 0.5) * res
        )

    def occupancy_grid_to_array(self):
        """
        Convierte el mensaje OccupancyGrid (self.map) a un array de numpy
        occ_map[x, y] con valores de ocupacion en [0, 1], usando la misma
        convencion que en la Parte 2 (get_edge_cost, bresenham_line_of_sight, etc).
        """
        width = self.map.info.width
        height = self.map.info.height
        raw = np.array(self.map.data, dtype=np.float32).reshape((height, width))

        occ_map = np.where(raw < 0, 0.5, raw / 100.0)  # -1 (desconocido) -> 0.5

        # Distancia de cada celda al obstaculo/desconocido mas cercano
        obstacle = occ_map >= 0.4
        dist = ndimage.distance_transform_edt(~obstacle) * self.map.info.resolution
        # Inflado: bloqueo lo que esta a menos de robot_radius de un obstaculo
        occ_map = np.where(dist < self.robot_radius, 1.0, occ_map)
        # Costo de seguridad que decae con la distancia
        safety = self.safety_cost * np.exp(-(dist - self.robot_radius) / self.safety_distance)
        occ_map = np.where(dist >= self.robot_radius, np.maximum(occ_map, safety), occ_map)
        self.dist_to_obstacle = dist.T
        # Celdas bloqueadas solo por el inflado
        self.inflated = ((dist < self.robot_radius) & ~obstacle).T

        occ_map = occ_map.T

        return occ_map

    def plan(self, goal_msg):
        start = self.world_to_map(
            self.odom.pose.pose.position.x,
            self.odom.pose.pose.position.y
        )

        goal = self.world_to_map(
            goal_msg.pose.position.x,
            goal_msg.pose.position.y
        )

        if start is None:
            self.get_logger().warn('La posición actual está fuera del mapa.')
            return

        if goal is None:
            self.get_logger().warn('El objetivo está fuera del mapa.')
            return

        self.get_logger().info(f'Planificando de {start} a {goal}.')

        occ_map = self.occupancy_grid_to_array()

        # El objetivo no puede estar dentro de la zona inflada
        if self.dist_to_obstacle[goal] < self.robot_radius:
            self.get_logger().warn(
                f'El objetivo esta a {self.dist_to_obstacle[goal]:.2f} m de un obstaculo '
                f'(minimo {self.robot_radius:.2f} m). Elija un punto mas alejado.')
            return
        # Si el robot arranca dentro de la zona inflada, se libera su entorno para que pueda salir
        if self.dist_to_obstacle[start] < self.robot_radius:
            k = int(np.ceil(self.robot_radius / self.map.info.resolution))
            x0, y0 = start
            win = (slice(max(x0 - k, 0), x0 + k + 1), slice(max(y0 - k, 0), y0 + k + 1))
            sub = occ_map[win]
            # Solo se libera lo inflado, no las paredes
            sub[self.inflated[win]] = self.safety_cost
            self.get_logger().warn('El robot esta muy cerca de un obstaculo; se permite salir.')

        path = run_theta_star(occ_map, start, goal)

        if path is None:
            self.get_logger().warn('No se encontró un camino.')
            return

        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map.header.frame_id

        for mx, my in path:
            x, y = self.map_to_world(mx, my)

            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)

        self.get_logger().info(
            f'Camino publicado: {len(path)} puntos.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PathPlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()