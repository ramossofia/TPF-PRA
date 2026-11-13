import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path, Odometry
from visualization_msgs.msg import Marker

def get_yaw_from_quaternion(q):
    """Extrae el ángulo yaw (rotación Z) a partir del cuaternión."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class PurePursuitNode(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        # Parámetros del algoritmo
        self.lookahead_distance = 0.3   # Distancia de avance (m)
        self.target_speed = 0.2         # Velocidad lineal deseada (m/s)
        self.goal_tolerance = 0.15      # Radio de parada respecto a la meta (m)
        # Si el objetivo supera este angulo, primero gira en el lugar
        self.max_heading_error = math.radians(60.0)
        self.rotate_speed = 0.6         # Velocidad angular al girar en el lugar (rad/s)
        self.path_resolution = 0.05     # Separacion maxima entre puntos del camino densificado (m)

        # Variables de estado
        self.current_path = None
        self.current_pose = None
        self.path_frame_id = 'map'
        self.last_closest_idx = 0      # Índice para evitar retrocesos en la ruta

        # Suscriptores y Publicadores
        self.create_subscription(Path, '/plan', self.path_callback, 10)
        self.create_subscription(Odometry, '/calc_odom', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)

        # Bucle de control a 20 Hz
        self.timer = self.create_timer(0.05, self.control_loop)

    def densify_path(self, poses):
        """Interpola puntos cada path_resolution metros (Theta* devuelve solo vertices)."""
        if len(poses) < 2:
            return list(poses)
        dense = []
        for a, b in zip(poses[:-1], poses[1:]):
            ax, ay = a.pose.position.x, a.pose.position.y
            bx, by = b.pose.position.x, b.pose.position.y
            n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / self.path_resolution)))
            for k in range(n):
                p = PoseStamped()
                p.header = a.header
                p.pose.position.x = ax + (bx - ax) * k / n
                p.pose.position.y = ay + (by - ay) * k / n
                p.pose.orientation.w = 1.0
                dense.append(p)
        dense.append(poses[-1])
        return dense

    def path_callback(self, msg):
        self.current_path = self.densify_path(msg.poses)
        self.last_closest_idx = 0
        if msg.header.frame_id:
            self.path_frame_id = msg.header.frame_id

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose

    def get_lookahead_point(self, x, y):
        """
        Busca el punto del camino a usar como objetivo: primero encuentra el
        punto mas cercano al robot (buscando solo hacia adelante, para no
        retroceder), y luego avanza desde ahi hasta encontrar uno a distancia
        >= lookahead_distance. Si no hay ninguno (cerca del final del camino),
        devuelve el ultimo punto (la meta).
        """
        path = self.current_path
        n = len(path)

        # Encontrar el punto mas cercano, buscando solo hacia adelante
        best_idx = self.last_closest_idx
        best_dist = float('inf')
        for i in range(self.last_closest_idx, n):
            px = path[i].pose.position.x
            py = path[i].pose.position.y
            d = math.hypot(px - x, py - y)
            if d < best_dist:
                best_dist = d
                best_idx = i

        self.last_closest_idx = best_idx

        # Desde ahi, buscar el primer punto a distancia >= lookahead_distance
        for i in range(best_idx, n):
            px = path[i].pose.position.x
            py = path[i].pose.position.y
            d = math.hypot(px - x, py - y)
            if d >= self.lookahead_distance:
                return path[i].pose.position

        # No se encontro ninguno mas lejos que lookahead_distance: usar la meta
        return path[-1].pose.position

    def control_loop(self):
        if not self.current_path or self.current_pose is None:
            return

        x = self.current_pose.position.x
        y = self.current_pose.position.y
        yaw = get_yaw_from_quaternion(self.current_pose.orientation)

        # Chequear si ya llegamos a la meta
        goal = self.current_path[-1].pose.position
        dist_to_goal = math.hypot(goal.x - x, goal.y - y)

        if dist_to_goal < self.goal_tolerance:
            cmd = Twist()
            self.cmd_pub.publish(cmd)
            return

        # Buscar el punto objetivo
        target_point = self.get_lookahead_point(x, y)
        self.publish_lookahead_marker(target_point)

        # Transformar el punto objetivo al marco de referencia del robot
        dx = target_point.x - x
        dy = target_point.y - y

        x_r = math.cos(-yaw) * dx - math.sin(-yaw) * dy
        y_r = math.sin(-yaw) * dx + math.cos(-yaw) * dy

        L = math.hypot(x_r, y_r)
        if L < 1e-6:
            return

        # Objetivo de costado o detras: gira en el lugar
        alpha = math.atan2(y_r, x_r)
        if abs(alpha) > self.max_heading_error:
            cmd = Twist()
            cmd.angular.z = math.copysign(self.rotate_speed, alpha)
            self.cmd_pub.publish(cmd)
            return
        
        # Curvatura de Pure Pursuit y velocidad angular resultante
        curvature = 2.0 * y_r / (L ** 2)
        angular_velocity = self.target_speed * curvature

        cmd = Twist()
        cmd.linear.x = self.target_speed
        cmd.angular.z = angular_velocity
        self.cmd_pub.publish(cmd)

    def publish_lookahead_marker(self, target_point):
        marker = Marker()
        marker.header.frame_id = self.path_frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "lookahead_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = target_point.x
        marker.pose.position.y = target_point.y
        marker.pose.position.z = target_point.z
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime.nanosec = 200000000

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()