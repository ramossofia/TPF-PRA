# Entorno para la compu del labo (ROS 2 Humble del sistema, sin pixi).
# Uso, en CADA terminal nueva (el numero es el ROS_DOMAIN_ID del robot; sin
# numero usa 11, el del robot del 17/11):
#     source ~/ws_tpf2/src/TPF-PRA/tpf_conos/docs/entorno_lab.sh 23
# (es "source", no "bash": tiene que quedar cargado en la terminal)
# Todas las terminales (launch, RViz, bag, teleop) tienen que tener el MISMO numero.

WS="${WS:-$HOME/ws_tpf2}"
TPF_ID="${1:-${ROS_DOMAIN_ID_ROBOT:-11}}"
set --    # que el numero no les llegue como argumento a los setup.bash de ROS

source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
else
    echo "OJO: no existe $WS/install; primero compilar (colcon build --symlink-install en $WS)"
fi

# El .bashrc de la compu deja el dominio en 0.
export ROS_DOMAIN_ID="$TPF_ID"
# Reinicia el daemon si quedo con otro dominio (si no, ros2 topic list sale vacio).
if [ "${TPF_DAEMON_OK:-}" != "$ROS_DOMAIN_ID" ]; then
    ros2 daemon stop >/dev/null 2>&1
    ros2 daemon start >/dev/null 2>&1
    export TPF_DAEMON_OK="$ROS_DOMAIN_ID"
fi

cd "$WS"
echo "Listo: ROS_DOMAIN_ID=$ROS_DOMAIN_ID, workspace $WS"
