# Guía para el segundo día de lab (Parte C): navegación, misión y video

Reemplaza a [checklist_lab.md](checklist_lab.md), que fue la del primer día (reconocimiento, medidas,
bag y mapa: ya está hecho, ver [notas_lab.md](notas_lab.md)).

Lo que falta y **solo se puede hacer con el robot**:
1. Navegación sola: que se localice en el mapa del aula y llegue a objetivos sin chocar.
2. Misión completa con video: explora, ve un cono rojo y navega hasta él (entregable de la consigna 2.1).
3. Anotar qué falló y en qué componente (pregunta 2 del informe).

Qué cambió en el código desde el primer día:
- Mapa y zonas por defecto: los launch usan `tpf_conos/maps/mapa_aula_v2_limpio.yaml` sin pasar rutas.
- **Zonas prohibidas** (`maps/mapa_aula_v2_zonas.yaml`): las dos islas de mesas con sillas. El LIDAR
  solo ve las patas, entonces sin esto A* cruzaba por debajo de las mesas. Ahora la ruta las rodea y la
  misión no elige puntos ahí. Un "2D Goal Pose" dentro de una isla da `OBJETIVO_INALCANZABLE` (está bien).
- **Freno por corte de `/scan`**: si el LIDAR no llega en 0,6 s (`scan_timeout` en `nav_real.yaml`), el
  robot se frena y espera. En el log: `/scan sin datos ... robot frenado` y después `/scan volvio`. El
  tiempo parado no cuenta para los timeouts.
- Al hacer Ctrl+C, `tpf_nav` ahora sí manda velocidad cero antes de cerrarse.

Arreglos después del intento del 18/11:
- `mision_real.launch.py` no abría RViz y el detector y la misión arrancaban con `nav_real.yaml` en vez
  de `conos_real.yaml` (los argumentos que se le pasan a la navegación pisaban los de la misión). Ahora
  abre RViz y cada nodo lee su archivo.
- Ruta suavizada (`path_smoothing` en `nav_real.yaml`): ya no hace zigzag. `lookahead: 0.6`.
- `entorno_lab.sh` acepta el ID del robot: `source .../entorno_lab.sh 23`.
- En la misión **la pose inicial la dan ustedes** ("2D Pose Estimate" en el RViz que abre la misión);
  los objetivos los manda la misión sola.

---

## 0. Esta noche
- [ ] Generar el bundle del repo (el repo es privado y en la compu del labo no hay credenciales):
      ```bash
      cd ~/Desktop/Robótica/TPF-PRA && git pull
      git bundle create ~/Desktop/Robótica/tpf.bundle --all
      ```
      Subir `tpf.bundle` a la carpeta de Drive (o llevarlo en un pendrive).
- [ ] Cargar el celular (video) y llevar cinta métrica.

## 1. Instalar en la compu del labo (10 min)
Workspace nuevo `~/ws_tpf2`, para no mezclar con la copia vieja de `~/ws_tpf` (colcon se queja si
encuentra dos paquetes con el mismo nombre).
```bash
mkdir -p ~/ws_tpf2/src && cd ~/ws_tpf2/src
git clone ~/Descargas/tpf.bundle TPF-PRA        # o ~/Downloads/tpf.bundle
cd ~/ws_tpf2
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source src/TPF-PRA/tpf_conos/docs/entorno_lab.sh
```
(Alternativa con internet y cuenta de GitHub: `git clone https://github.com/ramossofia-f/TPF-PRA.git`
con un token de solo lectura, y borrar el token después.)

Tests rápidos, sin robot (tienen que decir OK):
```bash
cd ~/ws_tpf2/src/TPF-PRA
python3 tpf_nav/test/test_nav_core.py && python3 tpf_nav/test/test_nodo_lazo_cerrado.py
python3 tpf_conos/test/test_mision_core.py && python3 tpf_conos/test/test_vision.py
```

**En cada terminal nueva:** `source ~/ws_tpf2/src/TPF-PRA/tpf_conos/docs/entorno_lab.sh <ID>`, con
`<ID>` = el `ROS_DOMAIN_ID` del robot de ese día (preguntarlo; sin número usa 11). **Todas las terminales
con el mismo número**, incluida la de RViz.

Si ya estaba instalado de otro día, para actualizar desde un bundle nuevo:
```bash
cd ~/ws_tpf2/src/TPF-PRA && git pull ~/Descargas/tpf.bundle main && cd ~/ws_tpf2 && colcon build --symlink-install
```

## 2. Chequeos antes de soltar el robot (5 min)
Si `ros2 topic list` no muestra los tópicos del robot (o desaparecen de golpe):
1. `echo $ROS_DOMAIN_ID` en esa terminal: ¿es el del robot?
2. `ros2 daemon stop; ros2 topic list --no-daemon` (el daemon a veces muestra una lista vieja).
3. Si sigue vacío: el robot. El 18/11 se le iban los tópicos y lo tuvieron que reiniciar (batería o el
   robot mismo). Revisar batería, reiniciarlo y esperar 1–2 min a que levante los nodos.

```bash
ros2 topic hz /scan        # ~7,4 Hz
ros2 topic hz /odom        # ~10 Hz
```
- [ ] **¿La base frena sola si dejan de llegar comandos?** Teleop
      (`ros2 run teleop_twist_keyboard teleop_twist_keyboard`), avanzar despacio y cerrar el teleop con
      Ctrl+C **sin soltar la tecla de parar**. Si el robot sigue andando, la base no tiene timeout: tener
      siempre a mano el teleop (tecla `k` = parar) o el botón de apagado mientras corre la misión.
- [ ] ¿Movieron mesas o sillas de lugar desde el martes? Si cambió mucho, ver el paso 6.

## 3. Navegación sola (15 min)
```bash
ros2 launch tpf_conos nav_real.launch.py
```
En RViz:
1. Esperar que se vea el mapa. "2D Pose Estimate" donde está el robot, con la flecha hacia donde mira.
2. Ver que el scan (puntos) coincida con las paredes del mapa. Si no coincide, repetir la pose.
3. Dos o tres "2D Goal Pose": uno en el pasillo entre las islas, uno lejos y uno del otro lado de una isla
   (tiene que rodearla).

Si choca o pasa muy cerca: subir `safety_margin` en `tpf_nav/config/nav_real.yaml` (0.08 → 0.12) o bajar
`max_linear_speed`. Con `--symlink-install` alcanza con editar el yaml y relanzar.

Anotar (para la pregunta 2): ¿se perdió la localización (`LOCALIZACION_PERDIDA`)? ¿Cuántas veces frenó
por corte de scan? ¿Se trabó (`RECUPERANDO`)? ¿Pasó cerca de algo que el LIDAR no ve?

## 4. Misión y video (lo central)
Para el video, dejar `buscar_todos: false` (ya está así en `conos_real.yaml`): termina en el primer cono rojo.

Terminal 1, un bag liviano **sin imágenes** para analizar después (no carga el Wi-Fi):
```bash
ros2 bag record -o ~/mision_bag_1 /scan /odom /tf /tf_static /amcl_pose /nav_state /nav_path \
  /cmd_vel /conos/observaciones /conos/estado_mision /conos/objetivo /conos/marcadores
```
### 4.0 Detector en el robot (arreglo del 19/11)
El 19/11 el `/scan` andaba bien hasta lanzar la misión y ahí aparecía `/scan sin datos`. Causa: el
detector corría en la compu del labo y se traía la imagen sin comprimir por Wi-Fi (~4,6 MB/s), que tapa
el `/scan` (lo mismo que se vio en el bag del día 1). Desactivar la imagen en RViz **no** cambia nada:
el que se suscribe a la cámara es el nodo del detector, no RViz. Ahora el detector corre **en el robot**
y por el Wi-Fi solo viajan las detecciones.

Una vez por versión, desde la compu del labo:
```bash
scp -r ~/ws_tpf2/src/TPF-PRA/tpf_conos <usuario>@<ip_robot>:~/
```
Terminal 3, en el robot (dejarla abierta durante la misión):
```bash
ssh <usuario>@<ip_robot>
bash ~/tpf_conos/docs/detector_en_robot.sh <ID>      # el mismo ROS_DOMAIN_ID que la compu
```
Cada 10 s tiene que imprimir `N cuadros procesados` con N subiendo de a ~50 (5 Hz). Si dice que falta
rclpy/OpenCV y el ROS del robot está en un docker, entrar al contenedor (`docker ps`, `docker exec -it
<nombre> bash`) y correrlo ahí.

Chequeo en la compu, con el detector del robot andando: `ros2 topic hz /scan` tiene que seguir en ~7,4 Hz
y `ros2 topic hz /conos/observaciones` en ~5 Hz.

Terminal 2 (en la compu), **con `detector:=false`**:
```bash
ros2 launch tpf_conos mision_real.launch.py detector:=false log:=$HOME/mision1.jsonl
```
**No volver a lanzar con el detector en la compu y la imagen sin comprimir** (`detector:=true` sin más):
es lo del 19/11, el robot casi no se mueve (el giro inicial no terminó en una hora).

Plan B, si el detector no puede correr en el robot (por ejemplo, falta OpenCV) pero `rclpy` sí está:
en el robot, un relay que reenvía la cámara a 2 cuadros/s (unas 10 veces menos tráfico):
```bash
python3 ~/tpf_conos/docs/relay_camara.py          # en el robot; "1.0" = 1 cuadro/s si sigue cortando
```
y en la compu el detector lee ese tópico:
```bash
ros2 launch tpf_conos mision_real.launch.py image_topic:=/cam_1/color/image_lento log:=$HOME/mision1.jsonl
```
Antes de lanzar, con el relay andando: `ros2 topic hz /scan` (~7,4 Hz) y
`ros2 topic hz /cam_1/color/image_lento` (~2 Hz). Si el scan se corta, bajar a 1 cuadro/s.
Dar "2D Pose Estimate": la misión arranca sola (gira para mirar, explora, va al cono).

Escenarios (filmar el robot con el celular y, si se puede, la pantalla con RViz):
- (a) Cono rojo a la vista + conos naranja/azul de distractores (cosa que no vaya a los otros).
- (b) Cono rojo que solo se ve por un hueco o por entre las mesas: tiene que dar la vuelta.
- (c) Cono rojo que no se ve desde el inicio: tiene que explorar hasta encontrarlo.

Entre corridas, cambiar `log:=` y `-o` del bag (`mision2.jsonl`, `mision_bag_2`, ...).

Si el detector corre en la compu (plan B) y la imagen se corta mucho (`0 cuadros procesados` o la
misión gira sin ver nada): cerrar todo lo que reciba la cámara además del detector (en RViz no agregar
la imagen ni `rqt_image_view`). El robot igual frena solo cuando se corta el `/scan`. Con el detector en
el robot, en RViz no se ve `/conos/debug` (a propósito: sería otra imagen por Wi-Fi).

## 5. Antes de irse
- [ ] Copiar a una carpeta y subir a Drive: `~/mision*.jsonl`, `~/mision_bag_*`, los videos y los
      yaml que se hayan tocado.
- [ ] Si se cambió código o configuración, traerlo como bundle para mergearlo en casa:
      ```bash
      cd ~/ws_tpf2/src/TPF-PRA && git add -A
      git -c user.name="TPF lab" -c user.email="lab@localhost" commit -m "Lab 2: ajustes"
      git bundle create ~/tpf_lab2.bundle --all
      ```
      En casa: `git pull ~/Downloads/tpf_lab2.bundle main`.
- [ ] Anotar en `notas_lab.md` (o en papel) qué funcionó, qué falló y en qué componente.

## 6. Si el aula cambió mucho y hay que remapear (20 min)
```bash
ros2 launch tpf_slam slam_real.launch.py      # teleop despacio, sin conos en el piso
ros2 run nav2_map_server map_saver_cli -f ~/mapa_aula_v3 --free 0.196
```
Luego usar `map:=$HOME/mapa_aula_v3.yaml zonas:=""` en los launch: las zonas prohibidas son del mapa v2 y
**no sirven para otro mapa**. Sin zonas, la ruta puede cruzar por debajo de las mesas: poner goals lejos
de las islas y vigilar el robot.
