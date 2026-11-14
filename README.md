# TPF-PRA — Partes A, B y C

Contenido del repositorio:

| Carpeta | Para qué sirve |
|---|---|
| `tpf_slam/` | **Parte A.** FastSLAM con grilla de ocupación. Mapa final: `tpf_slam/maps/mapa_cafe.{yaml,pgm}` (café completo, generado en vivo). `mapa_bag_sim_2` es el mapa anterior, incompleto. |
| `tpf_nav/` | **Parte B.** Localización Monte Carlo, A*, Pure Pursuit, evasión de obstáculos y máquina de estados. |
| `tpf_conos/` | **Parte C.** Detector de conos rojos, exploración por cobertura de cámara y navegación al cono sobre `tpf_nav`. Checklist del lab en `tpf_conos/docs/checklist_lab.md`. |
| `custom_map/` | Mundo del café, modelos y launch del simulador (lo usan los launch de A y B). |
| `tp_parcial/` | Paquete del TP parcial. En A y B solo se usa su nodo `ground_truth_path` (camino real en RViz). No lanzar su filtro de partículas ni su EKF junto con `tpf_nav`. |
| `RESULTADOS_EXPERIMENTOS.md` | Experimentos del 14/11 (G7/G8, calidad de `mapa_cafe`, todas las preguntas de la B medidas con `tpf_nav`). Datos en `resultados_experimentos/`. |
| `Resumen_Experimentos_TPF_PRA.pdf` | Todos los experimentos, resultados, bitácora y notas para el informe. |

## Dependencias que NO vienen en el repositorio

Tienen que estar en el workspace de la materia: `yahboom_rosmaster_gazebo`, `yahboom_robostack_M_silycon`
(bring-up de Gazebo Classic) y el entorno ROS 2 (pixi en macOS). Además: `numpy`, `scipy`, `nav2_map_server`,
`nav2_lifecycle_manager`, `rviz2`, `tf2_ros`, `teleop_twist_keyboard`.

## Compilar

Desde la raíz del workspace (en el entorno pixi del proyecto, usar los mismos `build_*`/`install_*`):

```bash
colcon build --symlink-install --packages-select custom_map tp_parcial tpf_slam tpf_nav tpf_conos
source install/setup.bash
```

## Parte A — SLAM

```bash
ros2 launch tpf_slam slam_sim.launch.py                    # Gazebo + FastSLAM + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard       # en otra terminal: recorrer TODO el entorno
ros2 run nav2_map_server map_saver_cli --free 0.196 -f maps/mapa_cafe \
  --ros-args -p map_subscribe_transient_local:=true        # guardar el mapa al terminar
```

Con un rosbag propio o el robot real: `ros2 launch tpf_slam slam_real.launch.py use_sim_time:=true` y
`ros2 bag play <bag> --clock` (sin `use_sim_time` para el robot en vivo). Más detalles en `tpf_slam/README.md`.

## Parte B — Localización y navegación

1. Detener el nodo `tpf_slam` (no puede haber dos publicadores de `/map` ni dos TF `map -> odom`).
2. Lanzar con el mapa de la Parte A (ruta absoluta al `.yaml`):

```bash
ros2 launch tpf_nav nav_sim.launch.py map:=/ruta/absoluta/mapa_cafe.yaml backend:=auto
```

Con el simulador ya iniciado: `ros2 launch tpf_nav nav.launch.py map:=/ruta/absoluta/mapa_cafe.yaml use_sim_time:=true odom_topic:=/calc_odom scan_topic:=/scan`.

3. En RViz2: **2D Pose Estimate** y luego **2D Goal Pose**. Detalles, tópicos y parámetros en `tpf_nav/README.md`.
4. Para medir una corrida: `ros2 run tpf_nav registrar_evaluacion ...` y `ros2 run tpf_nav analizar_evaluacion ...` (ver `tpf_nav/README.md`, sección 10).

## Parte C — Conos rojos

```bash
# Simulación (macOS no renderiza la cámara: se usa un detector simulado con la pose real)
ros2 launch tpf_conos mision_sim.launch.py escenario:=huecos        # cono detrás de una pared con hueco
# Robot real, con el mapa del aula
ros2 launch tpf_conos mision_real.launch.py map:=$HOME/mapa_aula.yaml log:=$HOME/mision.jsonl
```

Detalles en `tpf_conos/README.md`. Corridas de simulación en `resultados_experimentos/parteC/sim/`
(resumen: `python3 tpf_conos/tpf_conos/tools/evaluar_mision.py <log.jsonl> tpf_conos/escenarios/<esc>.yaml`).

## Advertencias

- No lanzar `custom_map/launch/cafe.launch.py` junto con `tpf_nav`: publica una TF estática `map -> odom` que choca con la TF estimada.
- `custom_map/maps/my_map.yaml` y `my_map3.yaml` son mapas de referencia del TP parcial; no son el mapa exportado de la Parte A.
- El mapa `tpf_slam/maps/mapa_bag_sim_2` sale de un bag que no recorrió todo el café (falta el muro sur y parte del este). El mapa de entrega es `mapa_cafe`; resultados de ambos en `RESULTADOS_EXPERIMENTOS.md`.
- `tpf_nav` solo se probó sin ROS (32 pruebas) y los launch de `tpf_slam` y `tpf_nav` no se probaron en ROS 2/Gazebo.

## Pruebas sin ROS

```bash
python3 tpf_nav/test/test_nav_core.py
python3 tpf_nav/test/test_mejoras.py
python3 tpf_nav/test/test_nodo_lazo_cerrado.py
```
