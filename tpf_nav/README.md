# tpf_nav — Parte B: localizacion y navegacion autonoma

Paquete ROS 2 independiente de `tpf_slam`. No modifica el codigo de Parte A.
Implementa localizacion Monte Carlo sobre el mapa guardado, planificacion A*,
seguimiento Pure Pursuit, deteccion reactiva de obstaculos y una maquina de estados.

## 1. Estado de implementacion

- Logica principal desacoplada de ROS en `tpf_nav/nav_core.py`.
- Nodo ROS 2 en `tpf_nav/nav_node.py`.
- Launch de mapa + navegacion: `launch/nav.launch.py`.
- Launch de simulacion + mapa + navegacion: `launch/nav_sim.launch.py`.
- Pruebas sinteticas ejecutables sin ROS: `test/test_nav_core.py`, `test/test_mejoras.py` y `test/test_nodo_lazo_cerrado.py` (41 pruebas en total).
- Probado en Gazebo Classic (14/11, escenarios S1–S6 de `RESULTADOS_EXPERIMENTOS.md`) y en el robot real del
  aula (18/11 y 20/11, con `config/nav_real.yaml`; ver `tpf_conos/docs/notas_lab.md`). Depende del paquete externo
  `yahboom_rosmaster_gazebo` y del bring-up Classic instalado en el workspace para la simulacion.

## 2. Dependencias

ROS 2 del entorno del proyecto, `rclpy`, `numpy`, `scipy`, `geometry_msgs`,
`nav_msgs`, `sensor_msgs`, `std_msgs`, `tf2_ros`, `nav2_map_server`,
`nav2_lifecycle_manager` y `rviz2`.

El paquete supone un robot diferencial/holonomico que acepte `Twist` en
`/cmd_vel`, odometria `nav_msgs/Odometry` y LIDAR `sensor_msgs/LaserScan`.
La interfaz de velocidad lineal/angular es diferencial; validar en el RosMaster
si su controlador interpreta esos dos campos como se espera.

## 3. Preparar el mapa de Parte A

Primero generar y guardar el mapa de la Parte A. Con SLAM activo y el mapa
publicado en `/map`:

```bash
ros2 run nav2_map_server map_saver_cli --free 0.196 -f /ruta/absoluta/mapa_parte_a \
  --ros-args -p map_subscribe_transient_local:=true
```

Deben quedar `mapa_parte_a.yaml` y `mapa_parte_a.pgm` (o el formato que el
map_saver haya elegido). Verificar visualmente que el mapa cubra todo el entorno,
que las puertas/pasillos esten abiertos y que no haya paredes fantasma.

Para navegar se usa el mapa fijo guardado, no el mapa cambiante de SLAM. Detener
el nodo `tpf_slam`/su publicacion de `/map` antes de iniciar el map_server, para
evitar dos publicadores distintos en el mismo topico. El simulador debe seguir
activo. Si se necesita mantener ambos, remapear el mapa fijo y `map_topic` a un
topico separado de manera consistente.

## 4. Compilar

Desde la raiz del workspace ROS 2 donde se encuentran los paquetes:

```bash
colcon build --symlink-install --packages-select tpf_nav
source install/setup.bash
```

En el entorno pixi del repositorio, usar el mismo entorno que contiene ROS 2 y
ejecutar `colcon build` con los directorios `build_*` e `install_*` que utilice
el proyecto. No mezclar instalaciones de ROS de distintos backends.

## 5. Ejecutar

### Opcion A: robot/simulador ya iniciado

```bash
ros2 launch tpf_nav nav.launch.py \
  map:=/ruta/absoluta/mapa_parte_a.yaml \
  use_sim_time:=true \
  odom_topic:=/calc_odom \
  scan_topic:=/scan \
  cmd_vel_topic:=/cmd_vel
```

Para tiempo real, indicar `use_sim_time:=false`. En Ubuntu/Fortress, el topico
de odometria puede ser `/ground_truth/odom` segun el bring-up instalado.

### Opcion B: lanzar Gazebo y navegacion juntos

```bash
ros2 launch tpf_nav nav_sim.launch.py \
  map:=/ruta/absoluta/mapa_parte_a.yaml backend:=auto
```

`auto` elige Gazebo Classic en macOS y Fortress en Linux. Para forzar:
`backend:=classic` o `backend:=fortress`. Esta opcion requiere los paquetes
externos `custom_map` y `yahboom_rosmaster_gazebo` y el bring-up Classic del
workspace, que no vienen dentro del ZIP de entrega.

## 6. Operacion desde RViz2

1. Esperar a que `/map` este publicado y el estado sea `ESPERANDO_POSE`.
2. Seleccionar **2D Pose Estimate** y marcar la posicion/orientacion aproximada
   del robot. El nodo toma `/initialpose` y genera particulas alrededor de esa
   pose usando la covarianza publicada.
3. Esperar a que la pose estimada `/amcl_pose` se estabilice.
4. Seleccionar **2D Goal Pose** y marcar destino + orientacion final. El nodo
   toma `/goal_pose`, calcula A* y sigue la ruta.
5. Se pueden enviar nuevos objetivos durante el movimiento o al llegar; cada
   objetivo nuevo invalida el camino anterior y dispara una nueva planificacion.
6. Si la incertidumbre supera los umbrales, el robot se detiene y pasa a
   `LOCALIZACION_PERDIDA`. Volver a usar **2D Pose Estimate**.

Visualizaciones: `/nav_path` (ruta), `/amcl_pose` (pose estimada), `/nav_state`
(estado textual), `/map`, `/scan` y TF `map -> odom`.

## 7. Topicos

| Topico | Tipo | Uso |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | Mapa estatico guardado de Parte A |
| `/calc_odom` | `nav_msgs/Odometry` | Odometria de entrada (configurable) |
| `/scan` | `sensor_msgs/LaserScan` | LIDAR de entrada |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Inicializacion/reinicializacion |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Objetivo y orientacion final |
| `/cmd_vel` | `geometry_msgs/Twist` | Comandos de movimiento |
| `/amcl_pose` | `geometry_msgs/PoseStamped` | Estimacion de pose |
| `/nav_path` | `nav_msgs/Path` | Ruta global calculada |
| `/nav_state` | `std_msgs/String` | Estado de la maquina |
| `/nav_uncertainty` | `Float32MultiArray` | sigma X, sigma Y, sigma yaw, N efectivo, tiempo de la actualizacion del filtro (s) |
| `/nav_plan_time` | `Float32` | Tiempo de A* de la ultima planificacion |

El nodo publica TF `map -> odom`. Debe existir una unica autoridad para ese
transform y el robot debe publicar el TF `odom -> base_link` correspondiente.

## 8. Parametros para ajustar en el entorno real

Los parametros se encuentran en `config/nav.yaml`. No se deben presentar como
valores optimos hasta realizar pruebas:

- `num_particles`: cantidad de hipotesis de localizacion.
- `sigma_hit`: dispersion del modelo de medicion.
- `alpha_x`, `alpha_y`, `alpha_theta`: ruido del modelo odometrico.
- `robot_radius` y `safety_margin`: inflado de obstaculos del planificador.
- `max_linear_speed`, `max_angular_speed`, `lookahead`: dinamica y seguimiento.
- `linear_accel_limit`, `angular_accel_limit`: rampas de aceleracion para suavizar comandos.
- `goal_tolerance`, `yaw_tolerance`: tolerancias de llegada.
- `obstacle_stop_distance`, `obstacle_sector`: disparo de evasion.
- `laser_x`, `laser_y`, `laser_yaw`: extrinsecos del LIDAR en base_link.
- `scan_timeout`: si el `/scan` deja de llegar mas de esto, el robot frena hasta que vuelva (real: el Wi-Fi
  lo corta cuando viaja la imagen de la camara).
- `path_smoothing`: tramos rectos en vez de la escalera de 8 direcciones de A* (mapa del aula girado ~62 grados).
- `keepout_file`: poligonos prohibidos (islas de mesas) que A* no cruza.
- `ignorar_topic`, `ignorar_radio`, `ignorar_emergencia`, `ignorar_dist_goal`, `ignorar_ttl`: punto que no
  cuenta como obstaculo no mapeado (el cono que busca la Parte C, publicado en `/conos/objetivo`). Solo se
  aplica si el objetivo de navegacion esta a menos de `ignorar_dist_goal` del punto; con esos retornos
  igual se frena a `ignorar_emergencia` m.

Los valores del robot real estan en `config/nav_real.yaml`, con el motivo de cada cambio.

Comenzar con velocidades bajas. Medir el radio real del robot, revisar la
orientacion del LIDAR y verificar el sentido de `/cmd_vel` antes de habilitar
movimiento autonomo.

## 9. Pruebas sin ROS

Desde la raiz del repositorio (un archivo por vez, no hace falta pytest):

```bash
python3 tpf_nav/test/test_nav_core.py            # 11 pruebas: A*, filtro, Pure Pursuit, angulo final, zonas
python3 tpf_nav/test/test_mejoras.py             # 20 pruebas: convergencia, obstaculos, atasco, metricas
python3 tpf_nav/test/test_nodo_lazo_cerrado.py   # 10 pruebas: nodo con ROS simulado (stubs) y robot cinematico
                                                 # (corte de /scan, zonas prohibidas, cono objetivo ignorado)
```

Verifican la logica de `nav_core.py` y la maquina de estados con un LIDAR sintetico. No prueban la integracion
ROS real, la simulacion en Gazebo, el modelo del robot real ni el comportamiento fisico de la evasion.

## 10. Evaluacion reproducible y CSV

Con navegacion y ground truth activos, registrar una corrida:

```bash
ros2 run tpf_nav registrar_evaluacion --output corrida_01.csv --ros-args \\
  -p ground_truth_topic:=/ground_truth/odom
```

Para Gazebo Classic, usar el topico de ground truth disponible en ese bring-up
(por ejemplo `/odom`, luego de comprobarlo con `ros2 topic list`).
Finalizada la corrida, calcular metricas:

```bash
ros2 run tpf_nav analizar_evaluacion -- corrida_01.csv
```

El registrador muestrea en cada `/amcl_pose` y asocia la ultima muestra recibida
de ground truth, comando, estado y LIDAR; no es sincronizacion temporal exacta.
Para resultados finales, conservar el CSV original, YAML de parametros, mapa,
backend y version del codigo. Comparar corridas con el mismo protocolo.

## 11. Limitaciones conocidas que deben validarse

- La localizacion Monte Carlo es local: requiere una aproximacion inicial
  razonable de RViz; no realiza global localization desde una pose completamente
  desconocida.
- El filtro utiliza likelihood field 2D y odometria; su calidad depende del mapa,
  del extrinseco del LIDAR y de la tasa/ruido de sensores.
- A* considera celdas desconocidas como no transitables y aplica inflado
  conservador. Si el mapa no tiene pasillos suficientemente anchos, no habra ruta.
- La evasion de obstaculos no mapeados es reactiva: frena, incorpora retornos
  LIDAR recientes como obstaculos temporales y vuelve a planificar. No es un
  planificador dinamico de obstaculos complejos ni garantiza resolver bloqueos
  persistentes.
- El controlador usa `Twist.linear.x` y `Twist.angular.z`. Confirmar que el
  driver del RosMaster acepte esta interfaz.
- La pose inicial, el mapa y las lecturas deben estar expresados en el mismo
  frame `map`; el mapa debe tener origen sin rotacion.
- No se integra point cloud ni camara de profundidad. Esto deja abierta una
  extension futura para Parte C sin implementarla en Parte B.

## 12. Trazabilidad con los requisitos

| Requisito | Implementacion |
|---|---|
| R1.1 mapa previo | Suscripcion a `OccupancyGrid` del map_server |
| R1.2 pose inicial RViz | `/initialpose` -> particulas gaussianas |
| R1.3 objetivo RViz | `/goal_pose` |
| R1.4 filtro probabilistico continuo | MCL: prediccion odometrica + likelihood field LIDAR + remuestreo |
| R1.5 ruta segura | A* 8-conexo sobre mapa con inflado por radio + margen |
| R1.6 seguimiento | Pure Pursuit con saturacion de velocidades |
| R1.7 angulo final | Giro in situ al yaw del objetivo |
| R1.8 objetivos sucesivos | Cada nuevo `/goal_pose` invalida y recalcula la ruta |
| R1.9 obstaculos nuevos | Parada reactiva + mascara temporal LIDAR + replanificacion |
| R1.10 maquina de estados | Estados documentados en `docs/arquitectura.md` |
