# Checklist del día de lab (Parte C)

> **Primer día (17/11), ya hecho.** Para el segundo día usar [guia_lab_2.md](guia_lab_2.md).
> Resultados en [notas_lab.md](notas_lab.md).

El orden importa: **primero se graba lo que no se puede recuperar en casa**
(rosbag con cámara + LIDAR + odometría) y recién después se prueba la misión.

Todo se corre desde la compu conectada al Wi‑Fi del robot, con el mismo
`ROS_DOMAIN_ID` que el robot y el entorno de la materia:

```bash
cd ~/Gits_robotica && pixi shell -e classic
source install_classic/setup.bash
export ROS_DOMAIN_ID=<el del robot>
```

## 0. Antes de salir de casa
- [ ] `git pull` de la rama y build: `colcon build --symlink-install --build-base build_classic --install-base install_classic --packages-select tpf_nav tpf_slam tpf_conos`
- [ ] Tests: `python3 tpf_conos/test/test_vision.py`, `python3 tpf_conos/test/test_mision_core.py`
- [ ] Llevar cinta métrica y celular para filmar.

## 1. Reconocimiento (10 min)
```bash
ros2 topic list
ros2 topic list | grep -iE "cam|image|depth"
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /cam_1/color/image_raw          # o el nombre que aparezca
ros2 topic info -v /cam_1/color/image_raw     # tipo y QoS
ros2 topic echo /cam_1/color/camera_info --once
ros2 run tf2_ros tf2_echo base_link cam_1_link   # posición de la cámara, si hay TF
```
Anotar: nombres reales, frecuencias y resolución. (No se usa la cámara de profundidad.)
Si los nombres no son `/cam_1/...`, cambiarlos en `tpf_conos/config/conos_real.yaml`.

Si la imagen no llega o llega cortada por Wi‑Fi: probar el tópico
`.../image_raw/compressed` (el detector lo acepta si el nombre termina en
`/compressed`). Si tampoco, grabar el bag **en el robot** por ssh y copiarlo.

## 2. Medidas (5 min) → `conos_real.yaml` y `nav_real.yaml`
- [ ] Altura de los conos (`v_altura_cono`) y de la lente al piso (`v_altura_camara`).
- [ ] Posición de la cámara respecto del centro del robot (`cam_x`, `cam_y`).
- [ ] Radio del robot (mitad de la diagonal del chasis) → `robot_radius`.
- [ ] Orientación del LIDAR: poner una caja adelante del robot y ver en RViz
      (`/scan`, fixed frame `base_link`) que aparezca adelante. Si aparece atrás,
      `laser_yaw: 0.0` en `nav_real.yaml`.

## 3. Rosbag para ajustar el detector (15 min) — **lo más importante**
Con conos rojos, naranjas y de otros colores repartidos, y algún objeto rojo que no sea cono (mochila, buzo, silla), mover el robot con
teleop: acercarse y alejarse (0,5 a 4 m), girar en el lugar, ver conos contra
fondos distintos, con luz de ventana y sin ella, y ver un cono a través de un
hueco de pared.
```bash
ros2 bag record -o bag_conos_aula /cam_1/color/image_raw /cam_1/color/camera_info \
  /scan /odom /tf /tf_static
```
(Si la imagen raw es muy pesada por Wi‑Fi, grabar `/cam_1/color/image_raw/compressed`.)

Para tener la verdad: poner un cono rojo a 1,0 m, 2,0 m y 3,0 m medidos con
cinta delante del robot, quieto 5 s en cada uno (sirve para calibrar
`v_pitch_camara` y medir el error de distancia).

## 4. Mapear el aula (20 min)
```bash
ros2 launch tpf_slam slam_real.launch.py
# teleop en otra terminal; recorrer el aula despacio, cerrar el lazo
ros2 run nav2_map_server map_saver_cli -f ~/mapa_aula --free 0.196
```
Mapear **sin conos** en el piso (si no, quedan como obstáculos del mapa).

## 5. Ajuste rápido del detector (en el lab, con el bag del paso 3)
```bash
ros2 run tpf_conos extraer_imagenes bag_conos_aula ~/imgs_aula --topic /cam_1/color/image_raw
ros2 run tpf_conos ajustar_hsv ~/imgs_aula --ventana --params <ruta>/conos_real.yaml
```
Mover sliders hasta que los rojos queden verdes y los naranjas grises; `q`
imprime los valores para pegar en `conos_real.yaml`. En vivo:
```bash
ros2 launch tpf_conos detector.launch.py
ros2 run rqt_image_view rqt_image_view /conos/debug
```

## 6. Navegación sola (10 min)
```bash
ros2 launch tpf_nav nav.launch.py map:=$HOME/mapa_aula.yaml use_sim_time:=false \
  odom_topic:=/odom params_file:=<ruta>/tpf_nav/config/nav_real.yaml
```
2D Pose Estimate + un par de 2D Goal Pose. Si se pierde o choca, bajar
velocidades / subir `robot_radius` antes de seguir.

## 7. Misión y video
```bash
ros2 launch tpf_conos mision_real.launch.py map:=$HOME/mapa_aula.yaml log:=$HOME/mision1.jsonl
```
Dar 2D Pose Estimate → la misión arranca sola. Filmar a la vez la pantalla
(RViz con la cobertura y los conos) y el robot.
Escenarios para el video: (a) cono rojo a la vista + uno naranja de
distractor; (b) cono rojo visto por un hueco de una pared.

## 8. Antes de irse
- [ ] Copiar `mapa_aula.*`, los bags y los `.jsonl` a la compu y subirlos.
- [ ] Anotar qué falló y en qué componente (para la pregunta 2).
