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
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import PoseWithCovarianceStamped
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
    """Lleva un angulo (o array de angulos) a [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi

class Odom3Node(Node):
    def __init__(self):
        super().__init__("lidar_tf")

        # ATENCION: Se puede setear el numero de particulas desde el launch file
        # De esta manera podemos variar el numero de particulas sin tener que cambiar
        # el codigo cada vez. Por defecto se usan 1000.

        self.declare_parameter("num_particles", 1000)
        num_particles = self.get_parameter("num_particles").get_parameter_value().integer_value
        self.num_particles = num_particles

        # Desvio inicial de las particulas alrededor de la pose de RVIZ
        self.declare_parameter("init_std_xy", 0.5)
        self.declare_parameter("init_std_theta", math.radians(20.0))
        self.init_std_xy = self.get_parameter("init_std_xy").value
        self.init_std_theta = self.get_parameter("init_std_theta").value

        # Particulas (N, 3) con columnas [x, y, theta] y pesos (N,)
        self.particles = None
        self.weights = None

        # Ruido del modelo de movimiento holonomico (TP2): varianzas de x, y y theta locales
        alphas = (0.2300, 0.0012, 0.0044, 0.4300, 0.033, 0.6383)
        for i, a in enumerate(alphas, 1):
            self.declare_parameter(f"alpha{i}", a)
        self.alpha = [self.get_parameter(f"alpha{i}").value for i in range(1, 7)]
        # Ruido traslacional causado por el giro (termino del modelo de clase, desactivado por defecto)
        self.declare_parameter("alpha7", 0.0)
        self.alpha7 = self.get_parameter("alpha7").value
        self.last_particle_xy = None

        # Modelo de sensor: p(rayo) = z_hit * campo + z_rand, usando 1 de cada beam_step rayos
        self.declare_parameter("beam_step", 10)
        self.declare_parameter("z_hit", 0.9)
        self.declare_parameter("z_rand", 0.1)
        self.declare_parameter("resample_threshold", 0.5)
        self.beam_step = self.get_parameter("beam_step").value
        self.z_hit = self.get_parameter("z_hit").value
        self.z_rand = self.get_parameter("z_rand").value
        self.resample_threshold = self.get_parameter("resample_threshold").value
        # Peso = (prod p_rayo) ** likelihood_exponent
        self.declare_parameter("likelihood_exponent", 0.05)
        self.likelihood_exponent = self.get_parameter("likelihood_exponent").value

        # Terna del LIDAR respecto de base_link
        self.declare_parameter("laser_x", 0.043)
        self.declare_parameter("laser_y", 0.0)
        self.declare_parameter("laser_yaw", math.pi)
        self.laser_x = self.get_parameter("laser_x").value
        self.laser_y = self.get_parameter("laser_y").value
        self.laser_yaw = self.get_parameter("laser_yaw").value

        self.moved_since_scan = False

        self.subscription_odom = self.create_subscription(
            Odometry, "/calc_odom", self.odom_callback, 10
        )

        # QoS de sensor (BEST_EFFORT), no el perfil por defecto. El /scan del
        # rosbag del robot real (seccion 3) se grabo BEST_EFFORT, y un
        # subscriptor RELIABLE es incompatible con ese publicador: no recibe un
        # solo mensaje. ROS lo avisa una vez con un WARN de "incompatible QoS"
        # que se pierde entre la salida del launch. Este perfil recibe de los
        # dos: del bag y del /scan RELIABLE de Gazebo.
        self.subscription_scan = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data
        )

        map_qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, history=QoSHistoryPolicy.KEEP_LAST, depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.likelyhood_map = self.create_subscription(
            OccupancyGrid, "/likelihood_map", self.map_callback, map_qos)

        # Pose inicial marcada en RVIZ con el boton "2D Pose Estimate"
        self.subscription_initial_pose = self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self.initial_pose_callback, 10
        )
        self.create_timer(10.0, self.check_initial_pose)

        self.map_received = False
        self.odom_received = False
        self.last_odom = (0.0, 0.0, 0.0)  # x, y, theta

        # Create a publisher for PointCloud2
        self.pointcloud_pub = self.create_publisher(
            PointCloud2, "/particle_cloud", 10
        )

        self.declare_parameter("path_min_dist", 0.05)
        self.path_min_dist = self.get_parameter("path_min_dist").value
        self.last_calc_xy = None

        self.calc_path_pub = self.create_publisher(Path, "/calc_robot_path", 10)
        self.calc_path_msg = Path()
        self.calc_path_msg.header.frame_id = "map"

        self.particle_path_pub = self.create_publisher(Path, "/particle_robot_path", 10)
        self.particle_path_msg = Path()
        self.particle_path_msg.header.frame_id = "map"

        self.estimated_pose_pub = self.create_publisher(Odometry, "/particle_odom", 10)

    def map_callback(self, msg):
        if not self.map_received:
            self.map_data = msg
            self.map_received = True
            self.grid = np.array(self.map_data.data).reshape((self.map_data.info.height, self.map_data.info.width))
            # Campo normalizado a [0, 1]
            self.field = np.clip(self.grid, 0, 100) / 100.0
            self.map_res = self.map_data.info.resolution
            self.map_origin_x = self.map_data.info.origin.position.x
            self.map_origin_y = self.map_data.info.origin.position.y
            self.get_logger().info('Map and inflated map processed.')

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        """Crea las particulas alrededor de la pose marcada en RVIZ."""
        x0 = msg.pose.pose.position.x
        y0 = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta0 = R.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]

        N = self.num_particles
        self.particles = np.empty((N, 3))
        self.particles[:, 0] = np.random.normal(x0, self.init_std_xy, N)
        self.particles[:, 1] = np.random.normal(y0, self.init_std_xy, N)
        self.particles[:, 2] = np.random.normal(theta0, self.init_std_theta, N)
        self.particles[:, 2] = (self.particles[:, 2] + np.pi) % (2 * np.pi) - np.pi

        self.weights = np.full(N, 1.0 / N)

        self.particle_path_msg.poses = []
        self.last_particle_xy = None
        # Permite una correccion aunque el robot este quieto
        self.moved_since_scan = True

        self.get_logger().info(
            f"Particulas inicializadas: {N} en torno a x={x0:.2f}, y={y0:.2f}, "
            f"theta={math.degrees(theta0):.1f} grados")
        self.publish_particles()

    def publish_particles(self):
        """Publica la nube de particulas (intensidad = peso)."""
        if self.particles is None:
            return
        self.pointcloud_pub.publish(self.create_pointcloud2(self.particles[:, :2], self.weights))

    def check_initial_pose(self):
        if self.particles is None:
            self.get_logger().warn(
                "Todavia no hay particulas: marque la pose inicial en RVIZ con '2D Pose Estimate'")

    def estimate_pose(self):
        """Promedio pesado de las particulas (theta como promedio circular)."""
        w = self.weights / np.sum(self.weights)
        x = np.sum(w * self.particles[:, 0])
        y = np.sum(w * self.particles[:, 1])
        theta = math.atan2(np.sum(w * np.sin(self.particles[:, 2])),
                           np.sum(w * np.cos(self.particles[:, 2])))
        return x, y, theta

    def publish_estimated_pose(self):
        """Publica la pose estimada y su covarianza en /particle_odom."""
        x, y, theta = self.estimate_pose()
        w = self.weights / np.sum(self.weights)

        # Covarianza pesada de la nube
        dx = self.particles[:, 0] - x
        dy = self.particles[:, 1] - y
        dth = normalize_angle(self.particles[:, 2] - theta)
        cov = [0.0] * 36  # 6x6 (x, y, z, roll, pitch, yaw)
        cov[0] = float(np.sum(w * dx * dx))            # var(x)
        cov[1] = cov[6] = float(np.sum(w * dx * dy))   # cov(x, y)
        cov[7] = float(np.sum(w * dy * dy))            # var(y)
        cov[35] = float(np.sum(w * dth * dth))         # var(theta)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation = yaw_to_quaternion(theta)
        msg.pose.covariance = cov
        self.estimated_pose_pub.publish(msg)

    def publish_particle_path(self):
        """Agrega la pose estimada al camino rojo."""
        x, y, theta = self.estimate_pose()
        if self.last_particle_xy is not None and math.dist((x, y), self.last_particle_xy) < self.path_min_dist:
            return
        self.last_particle_xy = (x, y)

        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = "map"
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose.position.x = float(x)
        pose_stamped.pose.position.y = float(y)
        pose_stamped.pose.orientation = yaw_to_quaternion(theta)

        self.particle_path_msg.poses.append(pose_stamped)
        self.particle_path_msg.header.stamp = pose_stamped.header.stamp
        self.particle_path_pub.publish(self.particle_path_msg)

    def motion_update(self, odom_prev, odom_now):
        """Modelo de movimiento holonomico (robot mecanum) con ruido por particula."""
        x0, y0, th0 = odom_prev
        x1, y1, th1 = odom_now

        # Desplazamiento en la terna del robot
        c, s = math.cos(th0), math.sin(th0)
        dx = c * (x1 - x0) + s * (y1 - y0)
        dy = -s * (x1 - x0) + c * (y1 - y0)
        dth = normalize_angle(th1 - th0)

        # Robot quieto
        if abs(dx) < 1e-4 and abs(dy) < 1e-4 and abs(dth) < 1e-4:
            return

        a1, a2, a3, a4, a5, a6 = self.alpha
        var_x = a1 * dx ** 2 + a2 * dy ** 2 + self.alpha7 * dth ** 2
        var_y = a3 * dx ** 2 + a4 * dy ** 2 + self.alpha7 * dth ** 2
        var_th = a5 * dth ** 2 + a6 * (dx ** 2 + dy ** 2)

        N = self.particles.shape[0]
        dx_hat = dx + np.random.normal(0.0, math.sqrt(var_x), N)
        dy_hat = dy + np.random.normal(0.0, math.sqrt(var_y), N)
        dth_hat = dth + np.random.normal(0.0, math.sqrt(var_th), N)

        # Desplazamiento aplicado desde la orientacion de cada particula
        th = self.particles[:, 2]
        self.particles[:, 0] += np.cos(th) * dx_hat - np.sin(th) * dy_hat
        self.particles[:, 1] += np.sin(th) * dx_hat + np.cos(th) * dy_hat
        self.particles[:, 2] = normalize_angle(th + dth_hat)
        self.moved_since_scan = True

    def resample(self):
        """Resampleo de baja varianza."""
        N = self.particles.shape[0]
        positions = (np.random.uniform() + np.arange(N)) / N
        cumsum = np.cumsum(self.weights)
        cumsum[-1] = 1.0  # evita errores de redondeo
        idx = np.searchsorted(cumsum, positions)
        # Indexar con un array devuelve una copia (no hace falta deepcopy)
        self.particles = self.particles[idx]
        self.weights = np.full(N, 1.0 / N)


    def create_pointcloud2(self, points, intensities=None):
        """Create a PointCloud2 message from numpy array."""
        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"  # or whatever your frame is

        # points is a numpy array of shape (N, 2) for x, y
        # we must add the z coordinate (set to 0) and intensity (if provided)

        points = np.hstack([points, np.zeros((points.shape[0], 1))])  # Add z=0
        
        # `intensities != None` sobre un array de numpy devuelve otro array, y
        # el `and` que sigue lo evalua como booleano: ValueError. Con `is not
        # None` la comprobacion vuelve a ser sobre el objeto.
        if intensities is not None and np.max(intensities) > 0:
            # sin /= : el operador in-place modificaria el array del llamador
            intensities = intensities / np.max(intensities)
            intensities = intensities.reshape(-1, 1).astype(np.float32)
            points_with_intensity = np.hstack([points.astype(np.float32), intensities])
        else:
            points_with_intensity = np.hstack([points.astype(np.float32), np.zeros((points.shape[0], 1), dtype=np.float32)])

        msg.height = 1
        msg.width = points_with_intensity.shape[0]

        
        # Define the point fields (x, y, z)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1)
        ]
        
        msg.is_bigendian = False
        msg.point_step = 16  # 3 floats * 4 bytes each
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        
        # Convert points to bytes
        msg.data = points_with_intensity.tobytes()
        
        return msg


    def odom_callback(self, data: Odometry):
        if not self.odom_received:
            self.odom_received = True
            x = data.pose.pose.position.x
            y = data.pose.pose.position.y
    
            # Extract quaternion (w, x, y, z) format
            q_w = data.pose.pose.orientation.w
            q_x = data.pose.pose.orientation.x
            q_y = data.pose.pose.orientation.y
            q_z = data.pose.pose.orientation.z
            
            current_rotation = R.from_quat([q_x, q_y, q_z, q_w])
            theta = current_rotation.as_euler('xyz', degrees=False)[2]  # Extract yaw

            self.last_odom = (x, y, theta)
            return


        # Path publishing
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

        x = data.pose.pose.position.x
        y = data.pose.pose.position.y

        # Extract quaternion (w, x, y, z) format
        q_w = data.pose.pose.orientation.w
        q_x = data.pose.pose.orientation.x
        q_y = data.pose.pose.orientation.y
        q_z = data.pose.pose.orientation.z
        
        current_rotation = R.from_quat([q_x, q_y, q_z, q_w])
        theta = current_rotation.as_euler('xyz', degrees=False)[2]  # Extract yaw

        # Modelo de movimiento
        odom_now = (x, y, theta)
        if self.particles is not None:
            self.motion_update(self.last_odom, odom_now)
            self.publish_particles()
            self.publish_particle_path()
            self.publish_estimated_pose()
        self.last_odom = odom_now


    def scan_callback(self, data: LaserScan):
        """Modelo de sensor por campo de verosimilitud y resampleo."""
        if self.particles is None or not self.map_received:
            return

        if not self.moved_since_scan:
            return
        self.moved_since_scan = False

        # Rayos validos
        ranges = np.asarray(data.ranges, dtype=float)
        angles = data.angle_min + np.arange(ranges.size) * data.angle_increment
        ranges = ranges[::self.beam_step]
        angles = angles[::self.beam_step]
        valid = np.isfinite(ranges) & (ranges > data.range_min) & (ranges < data.range_max)
        ranges = ranges[valid]
        angles = angles[valid]
        if ranges.size == 0:
            return

        # Punto final de cada rayo en la terna del robot
        beam_angles = angles + self.laser_yaw
        bx = self.laser_x + ranges * np.cos(beam_angles)
        by = self.laser_y + ranges * np.sin(beam_angles)

        # Puntos en la terna del mapa para cada particula (N, B)
        px = self.particles[:, 0:1]
        py = self.particles[:, 1:2]
        c = np.cos(self.particles[:, 2:3])
        s = np.sin(self.particles[:, 2:3])
        wx = px + c * bx - s * by
        wy = py + s * bx + c * by

        # Celda de cada punto (grid[fila, columna])
        col = np.floor((wx - self.map_origin_x) / self.map_res).astype(int)
        row = np.floor((wy - self.map_origin_y) / self.map_res).astype(int)
        height, width = self.field.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        field_values = np.zeros(wx.shape)
        field_values[inside] = self.field[row[inside], col[inside]]

        # Peso en escala logaritmica para evitar underflow
        p_beams = self.z_hit * field_values + self.z_rand
        log_w = (self.likelihood_exponent * np.sum(np.log(p_beams), axis=1)
                 + np.log(self.weights + 1e-300))
        log_w -= np.max(log_w)
        w = np.exp(log_w)
        self.weights = w / np.sum(w)

        # Resampleo si N_eff es bajo
        N = self.particles.shape[0]
        n_eff = 1.0 / np.sum(self.weights ** 2)
        if n_eff < self.resample_threshold * N:
            self.resample()

        self.publish_particles()
        self.publish_particle_path()
        self.publish_estimated_pose()
        

def main(args=None):
    rclpy.init(args=args)
    node = Odom3Node()
    
    try:
        rclpy.spin(node)  # Keep ROS 2 running
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()