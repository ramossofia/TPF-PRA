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
### 4.0 Cámara bajo demanda (arreglo del 20/11)
El 19/11 y el 20/11 el `/scan` andaba bien hasta lanzar el detector en la compu. Ahí se cortaban el
`/scan` y la `/odom`: el detector se trae la imagen sin comprimir por Wi-Fi (la cámara está a 30 fps,
~7 MB/s) y tapa todo lo demás. El 20/11, con solo el detector andando, llegaban **~0,3 cuadros/s** y una
suscripción nueva a `/scan` no recibió nada en 30 s. Al cortar el detector, el `/scan` volvió a ~7,6 Hz.

No se puede correr nada en el robot por ssh. Bajar `color_fps` con `set_parameters` responde
`successful=True` pero la cámara sigue en 30 fps: el driver lo lee solo al arrancar.

Arreglo (`camara_bajo_demanda: true` en `conos_real.yaml`): el detector corre en la compu pero
**solo se suscribe a la imagen en las pausas de mirar, con el robot quieto**. La misión lo pide por
`/conos/camara` (`Bool`). Sin suscriptor el robot no manda la imagen, así que mientras el robot anda o gira
el Wi-Fi queda libre para el `/scan`. Mientras mira quieto, el `/scan` se corta: no importa, porque no se
mueve (tpf_nav frena solo y sigue cuando el scan vuelve).

Dentro de cada pausa la cámara se abre de a ratos cortos: `ventana_camara` (2 s) abierta y
`descanso_camara` (3 s) cerrada, y así hasta juntar `cuadros_min_pausa` (4) cuadros. También sigue
mientras haya un cono candidato visto en esa pausa sin confirmar, con un tope de `pausa_max` (30 s).
Motivo, de la primera misión del 20/11: abierta 1,6 s llegaron 8 cuadros y el `/scan` siguió bien;
abierta 30 s llegaron solo 4 y el `/scan` tardó ~26 s en volver después de cerrarla. La imagen se
acumula en el Wi-Fi, así que aperturas largas no traen más cuadros y empeoran el corte.

Terminal 2 (en la compu), el detector va incluido:
```bash
ros2 launch tpf_conos mision_real.launch.py log:=$HOME/mision1.jsonl
```
Qué mirar en la salida:
- `detector_conos`: `Camara ABIERTA` / `Camara cerrada` al empezar y terminar cada pausa. Cada 10 s
  imprime `N cuadros procesados ... camara cerrada (K aperturas)`.
- `mision_conos`: `Pausa de mirar de 30 s sin ningun cuadro de camara` = esa pausa no recibió imagen.
  Si pasa en todas, subir `pausa_max` en `conos_real.yaml` (recompilar no hace falta con `--symlink-install`,
  sí relanzar).
- En otra terminal, `ros2 topic echo /conos/camara` muestra cuándo se pide la cámara, y
  `ros2 topic hz /scan` tiene que volver a ~7,6 Hz cada vez que la cámara se cierra.

En el log (`mision1.jsonl`) cada pausa queda como evento `pausa` con su duración y cuántos cuadros
llegaron; al final, `pausas` lista los cuadros por pausa (sirve para la pregunta del ancho de banda).

Si la red aguanta la imagen sin comprimir (la tarde del 20/11, con otra red, el `/scan` siguió a ~7,5 Hz
con la cámara abierta), se puede dejar la cámara siempre abierta y seguir buscando después del primer cono:
```bash
ros2 launch tpf_conos mision_real.launch.py camara_bajo_demanda:=false buscar_todos:=true log:=$HOME/mision_red2_1.jsonl
```
Antes de lanzar así, comprobar con el detector andando que `ros2 topic hz /scan` no baja de ~7 Hz.

Los scripts para correr el detector o un relay de la cámara en el robot por ssh se sacaron del repo
(no está permitido entrar al robot); quedan en el historial de git (commit `684adef`).

Dar "2D Pose Estimate": la misión arranca sola (gira para mirar, explora, va al cono).

Escenarios (filmar el robot con el celular y, si se puede, la pantalla con RViz):
- (a) Cono rojo a la vista + conos naranja/azul de distractores (cosa que no vaya a los otros).
- (b) Cono rojo que solo se ve por un hueco o por entre las mesas: tiene que dar la vuelta.
- (c) Cono rojo que no se ve desde el inicio: tiene que explorar hasta encontrarlo.

Entre corridas, cambiar `log:=` y `-o` del bag (`mision2.jsonl`, `mision_bag_2`, ...).

Con la cámara bajo demanda no abrir nada más que reciba la cámara del robot (en RViz no agregar
`/cam_1/color/image_raw`, ni `rqt_image_view`): esa suscripción quedaría abierta todo el tiempo y vuelve
a tapar el `/scan` aunque el robot esté andando. `/conos/debug` en RViz sí se puede ver: la publica el
detector en la misma compu (no cruza el Wi-Fi) y solo se actualiza durante las pausas.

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
