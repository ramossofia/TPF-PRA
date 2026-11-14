#!/usr/bin/env python3
"""Extrae imagenes de color de un rosbag2 a PNG (para ajustar el detector
sin el robot).

Uso:
  ros2 run tpf_conos extraer_imagenes <carpeta_bag> <carpeta_salida> \
      [--topic /cam_1/color/image_raw] [--cada 5]

Soporta sensor_msgs/Image (rgb8/bgr8) y CompressedImage. Necesita rosbag2_py
(viene con ros2 bag).
"""
import argparse
import os

import cv2
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image

from tpf_conos.detector_node import imagen_a_bgr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("salida")
    ap.add_argument("--topic", default="/cam_1/color/image_raw")
    ap.add_argument("--cada", type=int, default=5, help="guardar 1 de cada N cuadros")
    a = ap.parse_args()
    import rosbag2_py
    lector = rosbag2_py.SequentialReader()
    lector.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    tipos = {t.name: t.type for t in lector.get_all_topics_and_types()}
    if a.topic not in tipos:
        raise SystemExit(f"{a.topic} no esta en el bag. Topicos: {sorted(tipos)}")
    cls = CompressedImage if tipos[a.topic].endswith("CompressedImage") else Image
    lector.set_filter(rosbag2_py.StorageFilter(topics=[a.topic]))
    os.makedirs(a.salida, exist_ok=True)
    n = guardadas = 0
    while lector.has_next():
        _, datos, t = lector.read_next()
        if n % a.cada == 0:
            img = imagen_a_bgr(deserialize_message(datos, cls))
            cv2.imwrite(os.path.join(a.salida, f"{t}.png"), img)
            guardadas += 1
        n += 1
    print(f"{guardadas} imagenes guardadas de {n} en {a.salida}")


if __name__ == "__main__":
    main()
