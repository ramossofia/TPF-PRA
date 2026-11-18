"""Dice en qué ángulo (crudo del LIDAR) está el objeto más cercano.

Uso: poner una caja a ~30 cm ADELANTE del robot y correr
    python3 tpf_nav/scripts/ver_lidar.py
"""
import math
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
n = rclpy.create_node("ver_lidar")
msg_ok = []
n.create_subscription(LaserScan, "/scan", lambda m: msg_ok.append(m), qos_profile_sensor_data)
while not msg_ok:
    rclpy.spin_once(n, timeout_sec=0.5)
    if not msg_ok:
        print("esperando /scan... (¿ROS_DOMAIN_ID=11?)")
m = msg_ok[0]

validos = [(r, m.angle_min + i * m.angle_increment) for i, r in enumerate(m.ranges)
           if math.isfinite(r) and m.range_min < r < m.range_max]
r, a = min(validos)
grados = math.degrees(math.atan2(math.sin(a), math.cos(a)))
print(f"Objeto más cercano: {r*100:.0f} cm, a {grados:.0f} grados del cero del LIDAR")
if abs(grados) < 45:
    print("=> el cero del LIDAR apunta ADELANTE  -> laser_yaw: 0.0")
elif abs(grados) > 135:
    print("=> el cero del LIDAR apunta ATRÁS     -> laser_yaw: 3.14159 (lo que ya está)")
else:
    print("=> está de costado: ¿la caja está bien adelante y es lo más cercano?")
n.destroy_node()
rclpy.shutdown()
