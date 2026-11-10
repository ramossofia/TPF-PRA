#!/usr/bin/env python3
"""
Nodo ROS 2 del FastSLAM con grilla.

Entradas:  /scan (LaserScan, BEST_EFFORT), odometria (Odometry, parametro odom_topic)
Salidas:   /map (OccupancyGrid, TRANSIENT_LOCAL), TF map -> odom,
           /slam_pose (PoseStamped), /slam_path (Path), /slam_particles (PointCloud2)

Se actualiza solo cuando el robot se movio mas de linear_update o angular_update
(como GMapping): asi cada scan aporta informacion nueva y el costo por segundo
queda acotado.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import TransformBroadcaster

from tpf_slam.slam_core import FastSlam, SlamParams, normalize_angle


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a (+) b para poses 2D."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            normalize_angle(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def relative(a, b):
    """Desplazamiento de a hacia b expresado en la terna de a."""
    return compose(inverse(a), b)


# Nombre del parametro ROS -> atributo de SlamParams
PARAMS = [
    'num_particles', 'resample_threshold', 'resolution', 'map_size', 'l_occ',
    'l_free', 'occ_thresh', 'free_thresh', 'max_map_range', 'map_beam_step',
    'match_beam_step', 'sigma_hit', 'z_hit', 'z_rand', 'likelihood_exponent',
    'match_window', 'match_step_xy', 'match_step_theta', 'match_refinements',
    'min_match_beams', 'laser_x', 'laser_y', 'laser_yaw',
]


class SlamNode(Node):

    def __init__(self):
        super().__init__('tpf_slam')
        defaults = SlamParams()
        for name in PARAMS:
            self.declare_parameter(name, getattr(defaults, name))
        for i, a in enumerate(defaults.alpha, 1):
            self.declare_parameter(f'alpha{i}', a)
        self.declare_parameter('odom_topic', '/calc_odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', '')   # vacio: el del mensaje de odometria
        self.declare_parameter('linear_update', 0.10)
        self.declare_parameter('angular_update', 0.10)
        self.declare_parameter('map_publish_period', 1.0)
        self.declare_parameter('tf_publish_period', 0.05)
        self.declare_parameter('transform_tolerance', 0.1)

        kw = {n: self.get_parameter(n).value for n in PARAMS}
        kw['alpha'] = tuple(self.get_parameter(f'alpha{i}').value for i in range(1, 7))
        self.params = SlamParams(**kw)
        self.slam = None

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.lin_update = self.get_parameter('linear_update').value
        self.ang_update = self.get_parameter('angular_update').value
        self.tf_tol = self.get_parameter('transform_tolerance').value

        self.odom = None            # ultima odometria (x, y, th)
        self.odom_at_update = None  # odometria del ultimo paso del filtro
        self.map_to_odom = (0.0, 0.0, 0.0)
        self.busy = False
        self.update_times = []

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.pose_pub = self.create_publisher(PoseStamped, '/slam_pose', 10)
        self.path_pub = self.create_publisher(Path, '/slam_path', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/slam_particles', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = self.map_frame

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.odom_cb, 50)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.scan_cb, qos_profile_sensor_data)
        self.create_timer(self.get_parameter('map_publish_period').value, self.publish_map)
        self.create_timer(self.get_parameter('tf_publish_period').value, self.publish_tf)

        self.get_logger().info(
            f'FastSLAM: {self.params.num_particles} particulas, grilla '
            f'{self.params.resolution} m, odometria en '
            f'{self.get_parameter("odom_topic").value}')

    # ----------------------------------------------------------- callbacks
    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        if not self.odom_frame:
            self.odom_frame = msg.header.frame_id or 'odom'

    def scan_cb(self, msg: LaserScan):
        if self.odom is None or self.busy:
            return
        odom_now = self.odom

        if self.slam is None:
            # El mapa arranca alineado con la odometria: map -> odom = identidad
            self.slam = FastSlam(self.params, start_pose=odom_now)
            delta = (0.0, 0.0, 0.0)
        else:
            delta = relative(self.odom_at_update, odom_now)
            if (math.hypot(delta[0], delta[1]) < self.lin_update
                    and abs(delta[2]) < self.ang_update):
                return

        self.busy = True
        t0 = time.time()
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        resampled = self.slam.update(delta, ranges, angles, msg.range_min, msg.range_max)
        self.odom_at_update = odom_now
        dt = time.time() - t0
        self.busy = False

        best = tuple(self.slam.poses[self.slam.best_index()])
        self.map_to_odom = compose(best, inverse(odom_now))
        self.publish_pose(best, msg.header.stamp)
        self.publish_particles(msg.header.stamp)

        self.update_times.append(dt)
        if len(self.update_times) >= 20:
            self.get_logger().info(
                f'update medio {1000 * np.mean(self.update_times):.0f} ms, '
                f'N_eff {self.slam.n_eff:.1f}, '
                f'ganancia scan matching {self.slam.last_match_gain:.1f}'
                f'{", resampleo" if resampled else ""}')
            self.update_times = []

    # ---------------------------------------------------------- publicacion
    def publish_tf(self):
        if self.slam is None or not self.odom_frame:
            return
        x, y, th = self.map_to_odom
        t = TransformStamped()
        stamp = self.get_clock().now() + rclpy.duration.Duration(seconds=self.tf_tol)
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.rotation.z = math.sin(th / 2.0)
        t.transform.rotation.w = math.cos(th / 2.0)
        self.tf_pub.sendTransform(t)

    def publish_pose(self, pose, stamp):
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = stamp
        ps.pose.position.x = float(pose[0])
        ps.pose.position.y = float(pose[1])
        ps.pose.orientation.z = math.sin(pose[2] / 2.0)
        ps.pose.orientation.w = math.cos(pose[2] / 2.0)
        self.pose_pub.publish(ps)
        self.path.poses.append(ps)
        self.path.header.stamp = stamp
        self.path_pub.publish(self.path)

    def publish_particles(self, stamp):
        pts = np.zeros((self.slam.poses.shape[0], 4), dtype=np.float32)
        pts[:, :2] = self.slam.poses[:, :2]
        w = self.slam.weights()
        pts[:, 3] = w / w.max()
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp
        msg.height, msg.width = 1, pts.shape[0]
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        msg.point_step, msg.row_step = 16, 16 * pts.shape[0]
        msg.is_dense = True
        msg.data = pts.tobytes()
        self.cloud_pub.publish(msg)

    def publish_map(self):
        if self.slam is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(self.params.resolution)
        msg.info.width = self.slam.width
        msg.info.height = self.slam.height
        msg.info.origin.position.x = float(self.slam.origin_x)
        msg.info.origin.position.y = float(self.slam.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = self.slam.occupancy().reshape(-1).tolist()
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
