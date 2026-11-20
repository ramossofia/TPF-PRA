#!/usr/bin/env python3
"""Plan B si el detector no puede correr en el robot (por ejemplo, falta OpenCV).

Corre EN EL ROBOT y solo necesita rclpy. Reenvia la camara a pocos cuadros por
segundo en otro topico, para que por el Wi-Fi viaje ~10 veces menos imagen y
el /scan no se corte:

    python3 ~/tpf_conos/docs/relay_camara.py          # 2 cuadros/s
    python3 ~/tpf_conos/docs/relay_camara.py 1.0      # 1 cuadro/s

En la compu del labo:
    ros2 launch tpf_conos mision_real.launch.py image_topic:=/cam_1/color/image_lento log:=...

La suscripcion a /cam_1/color/image_raw queda dentro del robot (no cruza el Wi-Fi).
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

ENTRADA = "/cam_1/color/image_raw"
SALIDA = "/cam_1/color/image_lento"


class Relay(Node):
    def __init__(self, hz):
        super().__init__("relay_camara")
        self.periodo = 1.0 / hz
        self.t_ult = None
        self.n = 0
        self.pub = self.create_publisher(Image, SALIDA, qos_profile_sensor_data)
        self.create_subscription(Image, ENTRADA, self.cb, qos_profile_sensor_data)
        self.create_timer(10.0, lambda: self.get_logger().info(f"{self.n} cuadros reenviados"))
        self.get_logger().info(f"{ENTRADA} -> {SALIDA} a {hz:.1f} cuadros/s")

    def cb(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t_ult is not None and t - self.t_ult < self.periodo:
            return
        self.t_ult = t
        self.n += 1
        self.pub.publish(msg)


def main():
    hz = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    rclpy.init()
    n = Relay(hz)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
