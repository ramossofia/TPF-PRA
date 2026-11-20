#!/usr/bin/env bash
# Corre el detector de conos EN EL ROBOT (por ssh), para que la imagen de la
# camara no cruce el Wi-Fi. Con el detector en la compu del labo, la imagen
# sin comprimir (~4,6 MB/s) tapaba el /scan apenas se lanzaba la mision y
# tpf_nav quedaba frenado con "/scan sin datos".
#
# 1) Desde la compu del labo, copiar el paquete al robot (una vez por version):
#      scp -r ~/ws_tpf2/src/TPF-PRA/tpf_conos <usuario>@<ip_robot>:~/
# 2) En el robot (ssh <usuario>@<ip_robot>):
#      bash ~/tpf_conos/docs/detector_en_robot.sh
#    Tiene que tener el mismo ROS_DOMAIN_ID que la compu. Si el robot usa otro,
#    pasarlo como argumento: bash ~/tpf_conos/docs/detector_en_robot.sh 23
# 3) En la compu: ros2 launch tpf_conos mision_real.launch.py detector:=false log:=...
#
# No hace falta compilar nada en el robot: se corre el modulo de Python directo
# (solo usa rclpy, numpy y OpenCV).

PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # carpeta tpf_conos copiada

if [ -n "${1:-}" ]; then
    export ROS_DOMAIN_ID="$1"
fi

# ROS del robot: si la terminal no lo tiene cargado, buscar una instalacion.
if ! python3 -c "import rclpy" 2>/dev/null; then
    for d in humble foxy galactic iron jazzy; do
        if [ -f "/opt/ros/$d/setup.bash" ]; then
            source "/opt/ros/$d/setup.bash"
            break
        fi
    done
fi

if ! python3 -c "import rclpy, numpy, cv2" 2>/dev/null; then
    echo "ERROR: falta rclpy, numpy u OpenCV en este entorno."
    echo "Si el ROS del robot esta en un contenedor docker, correr este script adentro del contenedor."
    python3 -c "import rclpy" 2>/dev/null || echo "  - falta rclpy (source del setup.bash de ROS)"
    python3 -c "import numpy" 2>/dev/null || echo "  - falta numpy"
    python3 -c "import cv2" 2>/dev/null || echo "  - falta cv2 (OpenCV)"
    exit 1
fi

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} (tiene que ser el mismo que en la compu del labo)"
ros2 topic list 2>/dev/null | grep -q "/cam_1/color/image_raw" \
    || echo "OJO: no se ve /cam_1/color/image_raw desde aca; revisar dominio y camara"

export PYTHONPATH="$PKG:${PYTHONPATH:-}"
exec python3 -m tpf_conos.detector_node --ros-args \
    --params-file "$PKG/config/conos_real.yaml" \
    -p publicar_debug:=false
