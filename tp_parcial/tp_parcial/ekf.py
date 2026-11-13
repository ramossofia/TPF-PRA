#!/usr/bin/env python3

import numpy as np


# Patch for deprecated numpy aliases
if not hasattr(np, 'float'):
    np.float = float
if not hasattr(np, 'int'):
    np.int = int
if not hasattr(np, 'bool'):
    np.bool = bool

    
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField, LaserScan
from scipy.spatial.transform import Rotation as R
from std_msgs.msg import Header
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, PoseArray
from geometry_msgs.msg import Quaternion
import math

def yaw_to_quaternion(yaw):
    """Convert a yaw angle (in radians) into a Quaternion message."""
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    return q

def normalize_angle(angle):
    """Lleva un angulo al intervalo [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi

def yaw_from_quaternion(q):
    return R.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]

class EKFNode(Node):
    def __init__(self):
        super().__init__("EKFNode")


        self.subscription_odom = self.create_subscription(
            Odometry, "/calc_odom", self.odom_callback, 10
        )

        self.last_odom = (0,0,0)  # Store previous odometry state
        self.read_odom = False

        self.declare_parameter("path_min_dist", 0.05)
        self.path_min_dist = self.get_parameter("path_min_dist").value
        self.last_calc_xy = None

        self.calc_path_pub = self.create_publisher(Path, "/calc_robot_path", 10)
        self.calc_path_msg = Path()
        self.calc_path_msg.header.frame_id = "map"

        self.ekf_path_pub = self.create_publisher(Path, "/ekf_robot_path", 10)
        self.ekf_path_msg = Path()
        self.ekf_path_msg.header.frame_id = "map"

        self.pub_pose_with_cov = self.create_publisher(
            PoseWithCovarianceStamped, "/pose_with_covariance", 10
        )
        self.mu = None
        self.Sigma = None

        self.declare_parameter("init_std_xy", 0.5)
        self.declare_parameter("init_std_theta", math.radians(10.0)) 
        self.init_std_xy = self.get_parameter("init_std_xy").value
        self.init_std_theta = self.get_parameter("init_std_theta").value

        self.declare_parameter("q_x", 0.02)
        self.declare_parameter("q_y", 0.02)
        self.declare_parameter("q_theta", 0.02)
        self.Q = np.diag([self.get_parameter("q_x").value,
                          self.get_parameter("q_y").value,
                          self.get_parameter("q_theta").value])

        self.subscription_initial_pose = self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self.initial_pose_callback, 10
        )
        self.create_timer(10.0, self.check_initial_pose)

        self.ekf_odom_pub = self.create_publisher(Odometry, "/ekf_odom", 10)
        self.last_ekf_xy = None


        self.declare_parameter("sigma_range", 0.06)
        self.declare_parameter("sigma_bearing", 0.07)
        self.R = np.diag([self.get_parameter("sigma_range").value ** 2,
                          self.get_parameter("sigma_bearing").value ** 2])
        self.declare_parameter("gate_chi2", 9.21)
        self.gate_chi2 = self.get_parameter("gate_chi2").value

        self.landmarks = None
        landmarks_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                                   reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseArray, "/landmarks", self.landmarks_callback, landmarks_qos)
        # Observaciones en la terna del robot, las no vistas vienen en (0, 0)
        self.create_subscription(PoseArray, "/observed_landmarks", self.observation_callback, 10)
        self.n_asociados = 0
        self.n_descartados = 0

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        """Crea el belief inicial: media = pose de RVIZ, covarianza = Sigma0."""
        p = msg.pose.pose
        self.mu = np.array([p.position.x, p.position.y, yaw_from_quaternion(p.orientation)])
        self.Sigma = np.diag([self.init_std_xy ** 2, self.init_std_xy ** 2, self.init_std_theta ** 2])
        self.ekf_path_msg.poses = []
        self.last_ekf_xy = None
        self.get_logger().info(
            f"Belief inicializado en x={self.mu[0]:.2f}, y={self.mu[1]:.2f}, "
            f"theta={math.degrees(self.mu[2]):.1f} grados")
        self.publish_belief()

    def check_initial_pose(self):
        if self.mu is None:
            self.get_logger().warn(
                "Todavia no hay belief: marque la pose inicial en RVIZ con '2D Pose Estimate'")

    def predict(self, odom_prev, odom_now):
        """Paso de prediccion del EKF con el modelo de movimiento por odometria."""
        x0, y0, th0 = odom_prev
        x1, y1, th1 = odom_now
        dx, dy = x1 - x0, y1 - y0
        trans = math.hypot(dx, dy)
        d_theta = normalize_angle(th1 - th0)

        # Robot quieto: no hay prediccion
        if trans < 1e-4 and abs(d_theta) < 1e-4:
            return

        if trans < 1e-3:
            rot1 = 0.0  # giro en el lugar
        else:
            rot1 = normalize_angle(math.atan2(dy, dx) - th0)
            if abs(rot1) > math.pi / 2:  # marcha atras: traslacion negativa
                rot1 = normalize_angle(rot1 - math.pi)
                trans = -trans
        rot2 = normalize_angle(d_theta - rot1)

        x, y, th = self.mu
        G = np.array([[1.0, 0.0, -trans * math.sin(th + rot1)],
                      [0.0, 1.0,  trans * math.cos(th + rot1)],
                      [0.0, 0.0,  1.0]])
        self.mu = np.array([x + trans * math.cos(th + rot1),
                            y + trans * math.sin(th + rot1),
                            normalize_angle(th + rot1 + rot2)])
        self.Sigma = G @ self.Sigma @ G.T + self.Q

    def landmarks_callback(self, msg: PoseArray):
        self.landmarks = np.array([[p.position.x, p.position.y] for p in msg.poses])
        self.get_logger().info(f"Recibidos {len(self.landmarks)} landmarks del mapa")

    def expected_measurement(self, landmark):
        """Medicion esperada h(mu, m) = [rango, angulo] del landmark visto desde mu, y su jacobiano. """
        x, y, th = self.mu
        dx, dy = landmark[0] - x, landmark[1] - y
        q = dx * dx + dy * dy
        sq = math.sqrt(q)
        z_hat = np.array([sq, normalize_angle(math.atan2(dy, dx) - th)])
        H = np.array([[-dx / sq, -dy / sq, 0.0],
                      [dy / q, -dx / q, -1.0]])
        return z_hat, H

    def innovation(self, z, j):
        """Innovacion (z - h), su jacobiano H, covarianza S = H Sigma H^T + R y Mahalanobis^2."""
        z_hat, H = self.expected_measurement(self.landmarks[j])
        nu = z - z_hat
        nu[1] = normalize_angle(nu[1])
        S = H @ self.Sigma @ H.T + self.R
        d2 = float(nu @ np.linalg.solve(S, nu))
        return nu, H, S, d2

    def observation_callback(self, msg: PoseArray):
        """Paso de correccion del EKF con los landmarks observados."""
        if self.mu is None or self.landmarks is None or len(self.landmarks) == 0:
            return

        # Observaciones validas (las no vistas vienen en (0, 0)) en polares: z = [rango, angulo]
        zs = [np.array([math.hypot(p.position.x, p.position.y),
                        math.atan2(p.position.y, p.position.x)])
              for p in msg.poses if abs(p.position.x) > 1e-9 or abs(p.position.y) > 1e-9]
        if not zs:
            return

        # Asociacion: landmark con menor distancia de Mahalanobis, cada uno usado una sola vez
        candidatos = []
        for i, z in enumerate(zs):
            d2 = [self.innovation(z, j)[3] for j in range(len(self.landmarks))]
            j = int(np.argmin(d2))
            candidatos.append((d2[j], i, j))
        candidatos.sort()
        usados_obs, usados_lm, pares = set(), set(), []
        for d2, i, j in candidatos:
            if i in usados_obs or j in usados_lm:
                continue
            if d2 > self.gate_chi2:
                self.n_descartados += 1
                continue
            usados_obs.add(i)
            usados_lm.add(j)
            pares.append((i, j))

        # Correccion secuencial, una por landmark asociado
        for i, j in pares:
            nu, H, S, _ = self.innovation(zs[i], j)
            K = self.Sigma @ H.T @ np.linalg.inv(S)
            self.mu = self.mu + K @ nu
            self.mu[2] = normalize_angle(self.mu[2])
            I_KH = np.eye(3) - K @ H
            # Forma de Joseph (mas estable numericamente que (I - KH) Sigma)
            self.Sigma = I_KH @ self.Sigma @ I_KH.T + K @ self.R @ K.T
            self.n_asociados += 1

        if pares:
            self.publish_belief()

    def publish_belief(self):
        """Publica el belief: pose con covarianza (RVIZ), Odometry (/ekf_odom) y camino."""
        x, y, th = self.mu
        stamp = self.get_clock().now().to_msg()
        # Covarianza de ROS: 6x6 (x, y, z, roll, pitch, yaw)
        cov = np.zeros((6, 6))
        idx = [0, 1, 5]
        cov[np.ix_(idx, idx)] = self.Sigma

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = stamp
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation = yaw_to_quaternion(th)
        msg.pose.covariance = cov.flatten().tolist()
        self.pub_pose_with_cov.publish(msg)

        odom = Odometry()
        odom.header = msg.header
        odom.child_frame_id = "base_footprint"
        odom.pose = msg.pose
        self.ekf_odom_pub.publish(odom)

        if self.last_ekf_xy is None or math.dist((x, y), self.last_ekf_xy) >= self.path_min_dist:
            self.last_ekf_xy = (x, y)
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose = msg.pose.pose
            self.ekf_path_msg.poses.append(ps)
            self.ekf_path_msg.header.stamp = stamp
            self.ekf_path_pub.publish(self.ekf_path_msg)

    def odom_callback(self, data: Odometry):
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = "map"
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = data.pose.pose   # geometry_msgs/Pose

        # Un punto cada `path_min_dist` metros. Sin este filtro el Path crece a
        # 50 Hz y se republica entero en cada mensaje: se midieron 2.68 MB/s y
        # 12486 poses en dos minutos, con lo que RViz se arrastra y parece culpa
        # del filtro del alumno.
        xy = (data.pose.pose.position.x, data.pose.pose.position.y)
        if self.last_calc_xy is None or math.dist(xy, self.last_calc_xy) >= self.path_min_dist:
            self.last_calc_xy = xy
            self.calc_path_msg.poses.append(pose_stamped)
            self.calc_path_msg.header.stamp = self.get_clock().now().to_msg()
            self.calc_path_pub.publish(self.calc_path_msg)

        # PREDICCION EKF ##################################
        odom_now = (data.pose.pose.position.x, data.pose.pose.position.y,
                    yaw_from_quaternion(data.pose.pose.orientation))
        if self.mu is not None and self.read_odom:
            self.predict(self.last_odom, odom_now)
            self.publish_belief()
        self.last_odom = odom_now
        self.read_odom = True


def main(args=None):
    rclpy.init(args=args)
    node = EKFNode()
    
    try:
        rclpy.spin(node)  # Keep ROS 2 running
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()