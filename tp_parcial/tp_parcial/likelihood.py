import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
import numpy as np
from scipy import ndimage


class LikelihoodMapPublisher(Node):
    def __init__(self):
        super().__init__('likelihood_map_publisher')
        qos = rclpy.qos.QoSProfile(depth=1)
        qos.durability = rclpy.qos.QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.pub = self.create_publisher(OccupancyGrid, '/likelihood_map', qos)
        self.sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            qos
        )

        self.declare_parameter("sigma", 1.0)
        self.sigma = self.get_parameter("sigma").get_parameter_value().double_value
    
    def map_callback(self, msg):
        prob_msg = OccupancyGrid()
        prob_msg.header = msg.header
        prob_msg.info = msg.info

        width = msg.info.width
        height = msg.info.height
        grid = np.array(msg.data, dtype=np.int16).reshape((height, width))

        occupied = (grid >= 50) # mascara de obstaculos: true donde la celda esta (probablemente) ocupada

        if np.any(occupied): # le paso la mascara invertida porque quiero distancia a los obstaculos
            dist_px = ndimage.distance_transform_edt(~occupied)
        else:
            dist_px = np.full((height, width), np.inf) # mapa sin obstaculos conocidos, distancia infinita para todos

        dist_m = dist_px * msg.info.resolution # paso de pixeles a metros

        likelihood = np.exp(-(dist_m ** 2) / (2 * self.sigma ** 2)) # campo de verosimilitud gaussiano
        prob = np.round(likelihood * 100).astype(np.int8)

        prob_msg.data = prob.flatten().tolist()

        self.pub.publish(prob_msg)
        self.get_logger().info("Published likelihood map")

def main(args=None):
    rclpy.init(args=args)
    node = LikelihoodMapPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
