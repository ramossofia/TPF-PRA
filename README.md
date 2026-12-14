# SLAM, navegación y búsqueda visual en un robot real

Trabajo Práctico Final de Principios de la Robótica Autónoma, Universidad de San Andrés, 2026. Equipo: María Saráchaga, Lucía De Francesco y Sofía Ramos.

Un robot Yahboom ROSMASTER mapea un entorno, se localiza en el mapa, navega hasta un objetivo evitando obstáculos y busca conos rojos con la cámara. Todo corre en ROS 2 y se probó en simulación (Gazebo) y en el robot real.

**Qué se implementó**
- **Parte A, SLAM:** FastSLAM con grilla de ocupación. En simulación bajó el error medio de posición de 0,62 m (solo odometría) a 0,12 m.
- **Parte B, navegación:** localización Monte Carlo, planificación A*, seguimiento Pure Pursuit, re-planificación, evasión de obstáculos y máquina de estados.
- **Parte C, conos rojos:** detector con distractores, exploración por cobertura de cámara y navegación hasta el cono en el robot real. La cámara se activa bajo demanda porque la imagen sin comprimir por Wi-Fi cortaba los datos del láser.
- Herramientas para registrar y evaluar corridas, y 59 pruebas automatizadas que corren sin ROS.

Informe final: [Informe_Saráchaga_DeFrancesco_Ramos.pdf](Informe_Saráchaga_DeFrancesco_Ramos.pdf) · Videos del robot real: [carpeta de Drive](https://drive.google.com/drive/folders/105K3T7dQTfZUjLglShZKsYe-Iq9eZnZX)

---

## Guía del repositorio

Contenido del repositorio:

| Carpeta | Para qué sirve |
|---|---|
| `tpf_slam/` | **Parte A.** FastSLAM con grilla de ocupación. Mapa final: `tpf_slam/maps/mapa_cafe.{yaml,pgm}` (café completo, generado en vivo). `mapa_bag_sim_2` es el mapa anterior, incompleto. |
| `tpf_nav/` | **Parte B.** Localización Monte Carlo, A*, Pure Pursuit, evasión de obstáculos y máquina de estados. |
| `tpf_conos/` | **Parte C.** Detector de conos rojos, exploración por cobertura de cámara y navegación al cono sobre `tpf_nav`. Cómo correr en el robot real y datos del aula en `tpf_conos/README.md`. |
| `custom_map/` | Mundo del café, modelos y launch del simulador (lo usan los launch de A y B). |
| `tp_parcial/` | Paquete del TP parcial. En A y B solo se usa su nodo `ground_truth_path` (camino real en RViz). No lanzar su filtro de partículas ni su EKF junto con `tpf_nav`. |
| `Informe_Saráchaga_DeFrancesco_Ramos.pdf` | Informe final: desarrollo, experimentos, resultados y preguntas de las partes A, B y C. |

### Dependencias que NO vienen en el repositorio

Tienen que estar en el workspace de la materia: `yahboom_rosmaster_gazebo`, `yahboom_robostack_M_silycon`
(bring-up de Gazebo Classic) y el entorno ROS 2 (pixi en macOS). Además: `numpy`, `scipy`, `nav2_map_server`,
`nav2_lifecycle_manager`, `rviz2`, `tf2_ros`, `teleop_twist_keyboard`.

### Compilar

Desde la raíz del workspace (en el entorno pixi del proyecto, usar los mismos `build_*`/`install_*`):

```bash
colcon build --symlink-install --packages-select custom_map tp_parcial tpf_slam tpf_nav tpf_conos
source install/setup.bash
```

### Parte A — SLAM

```bash
ros2 launch tpf_slam slam_sim.launch.py                    # Gazebo + FastSLAM + RViz
ros2 run teleop_twist_keyboard teleop_twist_keyboard       # en otra terminal: recorrer TODO el entorno
ros2 run nav2_map_server map_saver_cli --free 0.196 -f maps/mapa_cafe \
  --ros-args -p map_subscribe_transient_local:=true        # guardar el mapa al terminar
```

Con un rosbag propio o el robot real: `ros2 launch tpf_slam slam_real.launch.py use_sim_time:=true` y
`ros2 bag play <bag> --clock` (sin `use_sim_time` para el robot en vivo). Más detalles en `tpf_slam/README.md`.

### Parte B — Localización y navegación

1. Detener el nodo `tpf_slam` (no puede haber dos publicadores de `/map` ni dos TF `map -> odom`).
2. Lanzar con el mapa de la Parte A (ruta absoluta al `.yaml`):

```bash
ros2 launch tpf_nav nav_sim.launch.py map:=/ruta/absoluta/mapa_cafe.yaml backend:=auto
```

Con el simulador ya iniciado: `ros2 launch tpf_nav nav.launch.py map:=/ruta/absoluta/mapa_cafe.yaml use_sim_time:=true odom_topic:=/calc_odom scan_topic:=/scan`.

3. En RViz2: **2D Pose Estimate** y luego **2D Goal Pose**. Detalles, tópicos y parámetros en `tpf_nav/README.md`.
4. Para medir una corrida: `ros2 run tpf_nav registrar_evaluacion ...` y `ros2 run tpf_nav analizar_evaluacion ...` (ver `tpf_nav/README.md`, sección 10).

### Parte C — Conos rojos

```bash
# Simulación (macOS no renderiza la cámara: se usa un detector simulado con la pose real)
ros2 launch tpf_conos mision_sim.launch.py escenario:=huecos        # cono detrás de una pared con hueco
# Robot real (mapa del aula, zonas prohibidas y cámara bajo demanda por defecto)
ros2 launch tpf_conos mision_real.launch.py log:=$HOME/mision.jsonl
# Red que aguanta la imagen sin cortar el /scan: cámara siempre abierta y seguir buscando conos
ros2 launch tpf_conos mision_real.launch.py camara_bajo_demanda:=false buscar_todos:=true log:=$HOME/mision.jsonl
```
En el robot real: dar "2D Pose Estimate" en RViz y la misión arranca sola. Entorno de la compu del labo
(`ROS_DOMAIN_ID`), links a los bags y origen de los valores medidos en `tpf_conos/README.md`. Los resultados están en el informe.

Detalles en `tpf_conos/README.md`. Resumen de una corrida de simulación: `python3 tpf_conos/tpf_conos/tools/evaluar_mision.py <log.jsonl> tpf_conos/escenarios/<esc>.yaml`.

### Advertencias

- No lanzar `custom_map/launch/cafe.launch.py` junto con `tpf_nav`: publica una TF estática `map -> odom` que choca con la TF estimada.
- `custom_map/maps/my_map.yaml` y `my_map3.yaml` son mapas de referencia del TP parcial. No son el mapa exportado de la Parte A.
- El mapa `tpf_slam/maps/mapa_bag_sim_2` sale de un bag que no recorrió todo el café (falta el muro sur y parte del este). El mapa de entrega es `mapa_cafe`. La comparación está en el informe (Parte A).
- No entrar al robot por ssh: todo corre en la compu. En el real la imagen sin comprimir por Wi-Fi corta el
  `/scan`. Por eso `camara_bajo_demanda` está activado por defecto en `mision_real.launch.py`.
- Las zonas prohibidas (`tpf_conos/maps/mapa_aula_v2_zonas.yaml`) son del mapa v2 del aula: con otro mapa usar `zonas:=""`.

### Pruebas sin ROS

```bash
python3 tpf_nav/test/test_nav_core.py
python3 tpf_nav/test/test_mejoras.py
python3 tpf_nav/test/test_nodo_lazo_cerrado.py
python3 tpf_conos/test/test_vision.py
python3 tpf_conos/test/test_mision_core.py
python3 tpf_slam/test/sim_sintetico.py
```
Necesitan `numpy`, `scipy`, `opencv-python` y `pyyaml`. Al 24/11 pasan todas (41 de `tpf_nav`, 12 de visión,
6 de misión). El SLAM sintético baja el error medio de 0,62 m con odometría a 0,12 m.

### Qué pide cada consigna y dónde está

| Consigna | Entregable | Dónde |
|---|---|---|
| A | Paquete de SLAM + launch + doc | `tpf_slam/` (`slam_sim.launch.py`, `slam_real.launch.py`, `README.md`) |
| A | Mapa exportado | `tpf_slam/maps/mapa_cafe.*` (sim), `tpf_conos/maps/mapa_aula_v2_limpio.*` (aula real) |
| B | Localización, A*, seguimiento, ángulo final, re-planificación, evasión, máquina de estados | `tpf_nav/` (`docs/arquitectura.md`, `README.md`) |
| C | Mapeo, localización y navegación en el robot real | `slam_real.launch.py`, `tpf_conos/launch/nav_real.launch.py`, `tpf_nav/config/nav_real.yaml` |
| C | Detección de conos rojos con distractores, cono visto por un hueco | `tpf_conos/` (detector, `mision_core.py`, escenarios `huecos`/`hueco_frente` en sim) |
| C | Video del robot buscando y llegando a un cono | [carpeta de Drive](https://drive.google.com/drive/folders/105K3T7dQTfZUjLglShZKsYe-Iq9eZnZX) (link también en el informe, sección C) |
| A, B, C | Informe con desarrollo y preguntas | `Informe_Saráchaga_DeFrancesco_Ramos.pdf` |
