#!/bin/bash
# Uso: correr_escenario.sh <nombre> '<json>'   (dentro de pixi classic, desde ~/Gits_robotica)
SP=/private/tmp/claude-501/-Users-luciadefrancesco-Desktop-Rob-tica-TPF-PRA/7dbc6b7b-b3da-4de3-8706-76869f6a24fb/scratchpad
MAP="/Users/luciadefrancesco/Desktop/Robótica/TPF-PRA/tpf_slam/maps/mapa_cafe.yaml"
LIMPIAR='tpf_nav|registrar_evaluacion|map_server|lifecycle_manager|calculated_odometry|robot_state_publisher|ground_truth_path|ros2 launch|cmd_vel_watchdog|escenario.py'
if pgrep -f "gzserver|tpf_nav|map_server" >/dev/null; then echo "SUCIO: hay procesos previos"; exit 1; fi
ros2 launch tpf_nav nav_sim.launch.py map:="$MAP" backend:=classic gui:=false rviz:=false ${EXTRA_ARGS} > $SP/esc_$1.launch.log 2>&1 &
timeout_secs=0; until grep -q "ESPERANDO_POSE" $SP/esc_$1.launch.log || [ $timeout_secs -ge 120 ]; do sleep 1; timeout_secs=$((timeout_secs+1)); done
sleep 6
python $SP/escenario.py "$1" "$2"
grep -E "Traceback|Error" $SP/esc_$1.launch.log | grep -v gzserver | head -5
bash scripts/stop_sim.sh >/dev/null 2>&1
pkill -f "$LIMPIAR"; sleep 3
