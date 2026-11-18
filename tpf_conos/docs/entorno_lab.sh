# Entorno para la compu del labo (ROS 2 Humble del sistema, sin pixi).
# Uso, en CADA terminal nueva:
#     source ~/ws_tpf2/src/TPF-PRA/tpf_conos/docs/entorno_lab.sh
# (es "source", no "bash": tiene que quedar cargado en la terminal)

WS="${WS:-$HOME/ws_tpf2}"

source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
else
    echo "OJO: no existe $WS/install; primero compilar (ver guia_lab_2.md, paso 1)"
fi

# El robot esta en el dominio 11; el .bashrc de la compu deja 0.
export ROS_DOMAIN_ID=11
# Reinicia el daemon solo si quedo con otro dominio (ros2 topic list vacio si no).
if [ "${TPF_DAEMON_OK:-}" != "11" ]; then
    ros2 daemon stop >/dev/null 2>&1
    ros2 daemon start >/dev/null 2>&1
    export TPF_DAEMON_OK=11
fi

cd "$WS"
echo "Listo: ROS_DOMAIN_ID=$ROS_DOMAIN_ID, workspace $WS"
