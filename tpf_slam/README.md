# tpf_slam — Parte A: FastSLAM con grilla de ocupación

Filtro de partículas Rao-Blackwellizado. Cada partícula tiene su propia pose y su
propio mapa de log-odds. En cada paso:

1. **Movimiento**: se muestrea la pose con el modelo holonómico (mecanum) del TP parcial.
2. **Propuesta mejorada (scan matching)**: desde la pose muestreada, un hill climbing
   sobre (x, y, θ) maximiza la verosimilitud del scan contra un campo de verosimilitud
   local construido a partir del mapa de la propia partícula.
3. **Peso**: es la verosimilitud del scan en la pose corregida, elevada a `likelihood_exponent`.
4. **Resampleo** de baja varianza cuando `N_eff < resample_threshold · N`.
5. **Mapa**: se aplica el modelo inverso del sensor en log-odds. Los rayos largos o infinitos
   solo marcan celdas libres hasta `max_map_range`.

El filtro solo se actualiza cuando el robot se movió más de `linear_update` m o
`angular_update` rad.

| Tópico | Tipo | |
|---|---|---|
| `/scan` | LaserScan (BEST_EFFORT) | entrada |
| `/calc_odom` (sim) o `/odom` (real) | Odometry | entrada |
| `/map` | OccupancyGrid (TRANSIENT_LOCAL) | mapa de la mejor partícula, publicado a 1 Hz |
| TF `map → odom` | | corrección de la odometría |
| `/slam_pose`, `/slam_path` | PoseStamped, Path | pose estimada |
| `/slam_particles` | PointCloud2 | partículas (intensidad = peso) |

## Compilar (macOS)

Desde la raíz de `yahboom_rosmaster` (donde está el symlink `tpf_slam`):

```bash
pixi run -e classic colcon build --symlink-install \
  --build-base build_classic --install-base install_classic \
  --packages-select tpf_slam
```

## Correr

```bash
# Simulación (Gazebo Classic en Mac, Fortress en Ubuntu)
pixi run -e classic ros2 launch tpf_slam slam_sim.launch.py
pixi run -e classic ros2 run teleop_twist_keyboard teleop_twist_keyboard   # en otra terminal

# Rosbag
pixi run -e classic ros2 launch tpf_slam slam_real.launch.py use_sim_time:=true
pixi run -e classic ros2 bag play <bag> --clock

# Guardar el mapa (cuando el recorrido está completo)
pixi run -e classic ros2 run nav2_map_server map_saver_cli -f maps/mapa_cafe \
  --ros-args -p map_subscribe_transient_local:=true
```

En RViz, el camino verde (`/real_robot_path`) es la pose real y el rojo (`/slam_path`)
es la estimación del SLAM.

Consejos de manejo: andar despacio (≤ 0.2 m/s), girar suave y volver a pasar por zonas
ya mapeadas para cerrar lazos.

## Prueba offline sin ROS

```bash
pixi run -e classic python test/sim_sintetico.py --particles 30 --drift 0.03
```

Usa un laberinto sintético con odometría que deriva. Es útil para estudiar la
sensibilidad a los hiperparámetros (pregunta 1) y el costo de cómputo (pregunta 7).
Primer resultado: el error final de la odometría es 0.78 m y el del SLAM 0.04 m,
con unos 80 ms por actualización usando 30 partículas.
