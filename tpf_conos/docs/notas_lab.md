# Notas del día de lab (Parte C)

Resultados del checklist ([checklist_lab.md](checklist_lab.md)) en la compu del labo.

## Conexión
- La compu del labo usa ROS 2 Humble del sistema, sin pixi:
  `cd ~/ws_tpf && source install/setup.bash`
- El robot está en **`ROS_DOMAIN_ID=11`** (multicast normal, sin `turtlebot_mode`).
  El `.bashrc` de la compu deja el dominio en 0, así que en cada terminal hay que hacer:
  ```bash
  export ROS_DOMAIN_ID=11
  ros2 daemon stop; ros2 daemon start
  ```
- No es un TurtleBot 4. Publica `/Buzzer`, `/RGBLight` y `/voltage`, que parecen de un Yahboom.
  La cámara es una Orbbec Astra (nodo `astra_sensor_adapter`).

## Paso 1: Reconocimiento

### Tópicos (los nombres coinciden con `conos_real.yaml` y `nav_real.yaml`)
| Tópico | Tipo | Frecuencia | Notas |
|---|---|---|---|
| `/cam_1/color/image_raw` | Image | ~20 Hz, **con cortes de hasta 28 s** | 320x240, rgb8, QoS BEST_EFFORT |
| `/cam_1/color/camera_info` | CameraInfo | ~20 Hz | |
| `/scan` | LaserScan | 7,4 Hz, estable | frame `laser_link`, 360° (−π a π), 1080 rayos, rango de 0,05 a 12 m |
| `/odom` | Odometry | 10 Hz, estable | `odom` → `base_footprint` |
| `/cmd_vel` | Twist | | |

Otros: `/scan_filtered`, `/imu/data`, `/cam_1/depth/*` (no se usa), `/tf`, `/tf_static`.
**No hay tópicos `compressed`.**

### Cámara (`camera_info`)
- Resolución: 320 x 240
- fx = fy = 271,81 · cx = 158,72 · cy = 120,09
- Distorsión: plumb_bob, todo ceros
- Frame: `cam_1_color_optical_frame`

El detector lee estos valores del tópico, así que no hay que copiarlos a la config.

### TF
- Árbol: `odom` → `base_footprint` → `base_link` → {`cam_1_link`, `laser_link`, `imu_link`}
- `base_link` → `cam_1_link`: x = 0,057 m, y = 0,000 m, z = 0,038 m, sin rotación
  → `cam_x = 0.057`, `cam_y = 0.0`. La z es relativa a `base_link`, no al piso.
  Medir con cinta la altura de la lente al piso (`v_altura_camara`).

### Problema: la imagen se corta por Wi‑Fi
La imagen va sin comprimir (~230 KB por imagen, ~4,6 MB/s). `ros2 topic hz` mostró
cortes de hasta 28 s. El LIDAR y la odometría llegan bien.
- Para el bag no se usa ssh. Se graba desde esta compu, solo con el bag
  escuchando la cámara (sin rviz ni rqt abiertos), moviendo el robot despacio
  y quedándose ~5 s quieto en cada posición.
- Revisar con `ros2 bag info` cuántas imágenes quedaron.

## Paso 2: Medidas
- [x] Altura de los conos: 28 cm → `v_altura_cono: 0.28`
- [x] Altura de la lente al piso: 11 cm → `v_altura_camara: 0.11`
- [x] Posición de la cámara: de la TF → `cam_x: 0.057`, `cam_y: 0.0` (antes estaba 0.105, puesto a ojo)
- [x] Chasis 24 (largo) x 20 (ancho) x 20 (alto) cm → media diagonal 15,6 cm → `robot_radius: 0.17` (con margen)
- [x] Campo de visión de la cámara: 2·atan(160 / 271,8) = 61° → `fov_h: 1.06` (antes 1.2, el de una D435)
- [x] Orientación del LIDAR: cono adelante del robot → se ve a −179° del cero del LIDAR.
      El LIDAR está montado girado 180° (también lo dice la TF `base_link` → `laser_link`: yaw = π,
      x = 0,043, z = 0,110). → `laser_yaw: 3.14159` queda como estaba.
      Script de prueba sin RViz: `python3 tpf_nav/scripts/ver_lidar.py` (en el labo estaba en `~/ws_tpf/ver_lidar.py`)

Valores cargados en `tpf_conos/config/conos_real.yaml` y `tpf_nav/config/nav_real.yaml`.

## Paso 3: Rosbag
- Bag: `bag_conos_aula` (245 MiB, 22 min, 11:18–11:40). Grabado desde la compu del labo por Wi‑Fi.
  **No está en el repo** (GitHub no acepta archivos de más de 100 MB): [Drive](https://drive.google.com/drive/folders/1wGdsl7XL0n9Xe1OIdc2aBS3OEytSudfA?usp=drive_link) (carpeta `bag_conos_aula` con el `.db3` y el `metadata.yaml`)
  Las imágenes extraídas del bag están en `resultados_experimentos/parteC/real/imgs_aula/`.
- Contenido: conos rojos y azules, más cajas rojas como distractores (revisando las 189 imágenes extraídas el 27/11: no hubo conos naranjas). Al final, un cono rojo a
  ~1, 2 y 3 m **medidos a ojo** (no había cinta); la distancia real se puede sacar del `/scan` del bag.
- Cantidades: 941 imágenes (~0,7 Hz promedio), 548 scans, 13274 odom (10 Hz, perfecto).
- **Patrón de cortes:** imagen y `/scan` se cortan **juntos ~28 s, más de 40 veces**, y llegan entre medio.
  Hay datos en todos los minutos (20–68 imágenes por minuto). El `/odom` (mensajes chicos) no se corta.
  Con solo `/scan` (sin la cámara) llegaba estable a 7,4 Hz → la imagen raw por Wi‑Fi traba todo.
  Riesgo para la misión real (usa cámara + LIDAR a la vez).

## Paso 4: Mapa
- Mapa original del SLAM: `tpf_conos/maps/mapa_aula.yaml` / `.pgm` (resolución 0,05 m, 600x600 px).
- Problema: paredes cortadas, y el LIDAR marcó como libre todo lo de afuera (~25 x 23 m de "libre").
- **Mapa para usar: `tpf_conos/maps/mapa_aula_limpio.yaml`.** Se recortó al rectángulo que encierra las paredes
  (`cv2.minAreaRect` de las celdas ocupadas): aula de ~11,9 x 11,0 m, girada ~62°. Lo de afuera quedó
  desconocido y el borde quedó como pared cerrada de 10 cm. Celdas libres: 159.037 → 49.979.
- Ojo: el rectángulo incluye un poco de espacio que en realidad está detrás de la pared izquierda
  y de la esquina de abajo a la izquierda (el entrante en L). Si el robot intenta ir ahí, es por eso.

### Mapa v2 (remapeo con SLAM ajustado)
- El primer mapa casi no mostraba los bancos: el LIDAR mide en un plano a 11 cm del piso y solo ve las
  patas; las patas finitas se borraban (pocos rayos les pegan y muchos pasan al lado marcando libre).
  El robot pasa por debajo de los bancos, así que lo que importa son las patas.
- Se creó `tpf_slam/config/slam_real.yaml` (copia de `slam_sim.yaml`) y `slam_real.launch.py` ahora la usa:
  - `l_free`: −0,40 → −0,15 (hacen falta ~6 pasadas al lado por cada impacto para borrar una pata)
  - `max_map_range`: 6,0 → 3,5 (solo los rayos cercanos marcan el mapa)
  - `odom_topic`: `/odom`
- Remapeo: despacio, a 1–1,5 m de cada isla de bancos, girando 360° en el lugar, sin la cámara abierta.
- Resultado `tpf_conos/maps/mapa_aula_v2.yaml`: paredes casi continuas, se ve la forma real del aula (con entrantes)
  y las islas de bancos como nubes de patas. Celdas ocupadas: 1101 → 3105.
- **Mapa para usar: `tpf_conos/maps/mapa_aula_v2_limpio.yaml`.** Se dejó solo el espacio libre conectado al interior
  del aula (los huecos de pared de hasta ~25 cm se cierran solo para decidir qué es "adentro"); lo de
  afuera quedó desconocido. Celdas libres: 79.697 → 45.666.

---

# Día 2 (18/11): navegación en el robot real

Instalación desde el bundle en `~/ws_tpf2` según [guia_lab_2.md](guia_lab_2.md). La misión no llegó a
correr (ver abajo); la navegación sí. No quedaron bags ni logs (el `mision1.jsonl` quedó vacío porque
la misión nunca recibió la pose inicial). Lo que sigue son observaciones del grupo y una foto de la
terminal.

## Navegación (`nav_real.launch.py`)
- **Funcionó**: se localizó con "2D Pose Estimate" sobre `mapa_aula_v2_limpio` y llegó a los objetivos.
- **Obstáculo nuevo (persona parada adelante del robot):** frenó, giró y la esquivó bien.
- **Zigzag en un tramo recto.** Causa: A* se mueve en 8 direcciones (0°/45°) y el mapa del aula quedó
  girado ~62° respecto de la grilla, así que cualquier tramo "derecho" del aula sale como escalera. En la
  sim no pasaba porque el mapa del café está alineado con la grilla. En el lab se subió `lookahead`
  0.35 → 0.6 (el robot corta las esquinas) y después se agregó el suavizado de ruta (`path_smoothing`).
- **Con varias personas moviéndose:** detectaba una, replanificaba para rodearla, aparecía otra y
  volvía a replanificar, a veces de vuelta hacia la ruta original (los obstáculos se recuerdan 6 s). El
  sistema reacciona a lo que ve pero no predice el movimiento de la gente → con obstáculos móviles el
  replanificador oscila (pregunta 2: limitación de planificación con percepción reactiva).

## Cámara por Wi-Fi
Foto de la terminal: [lab2_detector_cuadros.jpg](../../resultados_experimentos/parteC/real/lab2_detector_cuadros.jpg).
El detector imprime cada 10 s el total acumulado de cuadros recibidos:

| t (s) | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 |
|---|---|---|---|---|---|---|---|---|---|
| cuadros (acum.) | 26 | 27 | 27 | 41 | 42 | 42 | 55 | 57 | 57 |

→ 31 cuadros en 80 s = **~0,4 cuadros/s** (la cámara publica a ~20 Hz), en ráfagas: hay intervalos de
10 a 20 s con 0 o 1 cuadro. Es el mismo problema de ancho de banda del día 1 (imagen sin comprimir,
~230 KB por cuadro). Con esa tasa el detector puede confirmar un cono (3 detecciones en ≥0,8 s) solo si
llega una ráfaga mientras el cono está en el campo de visión.

## Problemas del robot y del entorno
- **Los tópicos del robot desaparecían** aunque la compu estaba conectada; hubo que reiniciar el robot
  varias veces (posiblemente batería).
- **`ROS_DOMAIN_ID`:** confusión entre terminales con distinto dominio (RViz o el launch no veían al robot).
  Ahora `entorno_lab.sh <ID>` lo fija en cada terminal.

## Por qué la misión no arrancó
- `mision_real.launch.py` **no abría RViz** y no mostraba ningún error. Sin RViz no se podía dar la pose
  inicial, así que la misión quedó en `ESPERANDO_POSE`.
- Causa (encontrada después, en casa): los argumentos que el launch le pasa a `nav.launch.py`
  (`rviz:=false`, `params_file:=nav_real.yaml`) son configuraciones globales de launch y pisaban las de la
  misión. Por eso RViz no se lanzaba y, además, **el detector y la misión corrían con `nav_real.yaml` en vez de
  `conos_real.yaml`** (ignoraban la posición y el campo de visión de la cámara medidos el día 1). Arreglado
  con un `GroupAction` de alcance propio (commit `5b28055`).

## Para el informe (sim-to-real)
- Lo que en sim no existe y en el real fue limitante: ancho de banda de la imagen por Wi-Fi, robot que
  pierde los tópicos, gente que se mueve, mapa girado respecto de la grilla.
- Lo que anduvo igual que en sim: localización con el mapa del SLAM propio, evasión de un obstáculo nuevo.

---

# Día 3 (20/11): misión completa en el robot real

Cambios del día (venían sin commitear en `~/ws_tpf2`, ahora en el repo): cámara bajo demanda, llegada
al cono con `llegada_cerca` / `llegada_atasco`, `tpf_nav` ignora el cono objetivo como obstáculo,
`standoff` 0.40, `espera_inicial` 5 s. Logs, tabla por corrida y trayectorias en
[`resultados_experimentos/parteC/real/lab3_20nov/`](../../resultados_experimentos/parteC/real/lab3_20nov/)
(`resumen.md`, generado con `resumen_real.py`). Los bags (sin imágenes, 3–31 MB cada uno) no están en el repo: están en [Drive](https://drive.google.com/drive/folders/1WjSl8MsUh36K7LK7ZLw6sQLlCBld7vE0?usp=drive_link) (carpeta `bags_mision20nov`, archivo `tpf_lab_20nov_v3.tar.gz` con los bags de las dos redes y los 17 logs).

## Conos en el aula
Según el experimento hubo **1 o 2 conos rojos**, y siempre **entre 3 y 5 conos azules** como distractores.
A la mañana alcanzaba con uno (`buscar_todos: false`, termina en el primer cono rojo); a la tarde se buscaron
todos (`buscar_todos:=true`). No se anotó cuántos rojos hubo en cada corrida.

## Mañana: red del labo, cámara bajo demanda (`mision1`–`mision10`)
- Con el detector escuchando la imagen todo el tiempo llegaban **~0,3 cuadros/s** y el `/scan` se cortaba
  (una suscripción nueva a `/scan` no recibió nada en 30 s). Al cortar el detector, volvía a ~7,6 Hz.
  Entrar al robot por ssh no está permitido, y bajar `color_fps` en caliente no tiene efecto: el driver lo
  lee solo al arrancar.
- Arreglo: **cámara bajo demanda**. El detector se suscribe a la imagen solo en las pausas de mirar, con
  el robot quieto, de a ventanas de 2 s abiertas y 3 s cerradas. En `mision1`: abierta 1,6 s llegaron
  8 cuadros y el `/scan` siguió bien; abierta 30 s llegaron 4 y el `/scan` tardó ~26 s en volver.
- Aun así, en los bags de la mañana el `/scan` promedió **3,9–6,6 Hz**, con 8–9 cortes de más de 2 s por
  corrida (de hasta 29 s). Las pausas juntaron 3,7–5,2 cuadros en promedio.
- `mision2`, `mision9` y `mision10`: **cono rojo alcanzado** (`TERMINADO`). `mision2` lo vio en el giro
  inicial y llegó en 58 s. `mision9` y `mision10` no lo veían desde el inicio: barrido, ir al punto de
  observación (5,7; −4,9), verlo y llegar (193 s y 252 s).
- `mision8`: confirmó el cono pero **nunca llegó**. Estuvo 2,5 min a 0,55–0,6 m del cono, con 8
  reintentos de aproximación y 222 entradas a `EVADIENDO` (bag `mision_bag_7`): el LIDAR ve el cono
  como obstáculo no mapeado y `tpf_nav` no deja acercarse. De ahí salieron `ignorar_topic` en
  `nav_real.yaml` y `llegada_cerca` en la misión.
- `standoff`: 0.55 quedaba lejos; con 0.35 quedaba tan cerca que después no podía esquivar el cono → 0.40.
- `espera_inicial: 5`: el primer tramo iba a tirones porque arrancaba antes de que convergiera el filtro.
- `mision3`, `6` y `7` quedaron vacíos (no arrancaron); `mision1`, `4` y `5` se cortaron a mano.

## Tarde: otra red Wi-Fi (`mision_red2_*`), cámara siempre abierta
- Con otra red el `/scan` siguió a **~7,5 Hz con la cámara abierta, sin cortes de más de 2 s**. Se lanzó
  con `camara_bajo_demanda:=false buscar_todos:=true`. La misión fue a dos conos en cada corrida que llegó lejos.
- `red2_3`, `red2_4`, `red2_6` y `red2_7`: **los dos conos alcanzados**. El primero, a los 21–75 s; el
  segundo, a los 50–168 s. `red2_1`: un cono (183 s) y después se cortó. `red2_5` se cortó a los 26 s.
- `red2_1` quedó trabado a 0,56 m del cono (según la estimación) en `RECUPERANDO` → `llegada_atasco: 0.8`.
  Se usó en 2 llegadas (`red2_6` y `red2_7`).
- Distancia de llegada al cono **estimado**: 0,45–0,69 m (el cono real no se midió). La estimación del
  cono se fue corrigiendo mientras se acercaba (eventos `cono_actualizado`, saltos de 0,1–0,2 m).

## Para el informe
- **Pregunta 2:** a la mañana, con el mismo código, el limitante fue el ancho de banda: la imagen sin
  comprimir por Wi-Fi corta el `/scan`, y sin `/scan` el robot frena. Con otra red, la misma misión llegó
  a los conos en una fracción del tiempo (primer cono: mediana 46 s a la tarde y 190 s a la mañana). La
  otra traba fue la aproximación final: el cono es un obstáculo para la evasión.
- **Pregunta 1:** con 3–5 conos azules de distractores, la misión **siempre fue a un cono rojo**: ninguna
  llegada a un azul (visto en el lab; los logs no guardan el color). Con pocos cuadros, el criterio de 3
  observaciones en ≥0,8 s obliga a pausas más largas.
- Bags del 20/11 en [Drive](https://drive.google.com/drive/folders/1WjSl8MsUh36K7LK7ZLw6sQLlCBld7vE0?usp=drive_link). Videos: ver el link en el informe (Parte C) y en el README.
