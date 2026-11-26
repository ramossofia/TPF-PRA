# Guía para el tercer día de lab (Parte C): cono visto por un hueco

Sigue a [guia_lab_2.md](guia_lab_2.md). La instalación, los chequeos y los detalles de la cámara bajo
demanda están ahí; acá va solo lo nuevo.

**Objetivo del día:** dejar constancia (log + video) de la consigna 1.2, "paredes con huecos": el robot
ve un cono rojo a través de una madera con huecos y llega al cono **rodeando** la madera, sin intentar
atravesarla.

**Tope de tiempo:** 1 h 30 min en total, como máximo 3 corridas de la misión. Si no sale, el log y el
video del intento sirven igual para el informe.

## Cómo debería funcionar (y qué no está probado)
La madera **no está en el mapa** (es un obstáculo agregado; no se remapea).
1. El detector ve el cono por un hueco y la misión manda a `tpf_nav` un punto a 0,40 m del cono.
   Para la misión el camino es recto, porque en su mapa no hay madera.
2. `tpf_nav` sale derecho. El LIDAR ve la madera: los retornos a más de 0,25 m de las paredes del mapa
   se guardan como obstáculos (6 s). Si alguno cae sobre la ruta, frena, pasa a `EVADIENDO` y A*
   replanifica rodeando la madera.
3. Llega al cono por detrás de la madera.

En simulación solo está probado **con la pared dibujada en el mapa** (`mapa_cafe_huecos`). El caso
de la pared fuera del mapa en el robot real **no está probado**. El 18/11 sí esquivó obstáculos nuevos
(cajas, gente) navegando a un goal.

## Por qué importa cómo se ve la madera
El LIDAR mide en **un solo plano horizontal**, a la altura donde está montado. A* agranda cada obstáculo
0,25 m por lado (`robot_radius` 0.17 + `safety_margin` 0.08): **un hueco de menos de ~50 cm queda
cerrado** para el planificador.

| A la altura del LIDAR la madera tiene… | Qué hace el robot |
|---|---|
| Madera sólida (huecos más arriba) | La rodea. **Caso ideal**: la cámara ve por los huecos, el LIDAR ve pared. |
| Huecos de menos de ~50 cm | La rodea. |
| Un hueco de más de ~50 cm que llega al piso | Pasa por el hueco (entra: es una puerta, no sirve para la prueba). |
| Un hueco de más de ~50 cm que **no** llega al piso | **Choca**: el LIDAR ve libre y abajo hay madera. |
| Madera **más baja** que el LIDAR | **Choca**: el LIDAR no la ve. |

## Armado

```
        cono rojo
           ▲   ≥ 0,8 m
 ══════════╪══════════   madera (≤ 1,5 m de largo, lugar libre a los dos costados)
           │  hueco frente al cono
           │  1,5–2,5 m
         robot (mirando al cono)
```

- **Cono a 0,8 m o más detrás de la madera**, centrado detrás de un hueco. Si queda más cerca:
  - la misión da el cono por alcanzado a menos de 0,43 m (`llegada_cerca`), **aunque esté del otro lado**;
  - `tpf_nav` ignora los retornos a menos de 0,35 m del cono (`ignorar_radio`), y ahí entra la madera.
- **El cono tiene que verse entero por el hueco.** Si solo se asoma un borde, el filtro de forma
  cónica lo descarta. Además, si el rayo del LIDAR hacia el cono pega en la madera, la distancia
  estimada queda sobre la madera.
- **Madera corta y con lugar a los costados**: el rodeo tiene que ser corto. Los obstáculos del LIDAR
  duran 6 s (`obstacle_ttl`) y la evasión tiene 20 s (`evade_timeout`). Si la madera queda pegada a una
  pared del aula, solo hay un lado para rodear.
- **Lejos de las islas de mesas** (zonas prohibidas), para que el rodeo no tenga que pasar por ahí.
- **Distractores** (azules o naranjas) del lado del robot. Son opcionales, pero suman al video.

## 0. Esta noche
- [ ] `git pull` y bundle nuevo (la compu del labo tiene el código del 20/11; igual conviene
      actualizar):
      ```bash
      cd ~/UDESA/PRA/TPF-PRA && git switch main && git pull
      git bundle create ~/tpf.bundle --all
      ```
      Subirlo a Drive o llevarlo en un pendrive.
- [ ] (Opcional, si hay ROS a mano) Probar el caso real en simulación: pared en Gazebo, mapa sin pared.
      ```bash
      ros2 launch tpf_conos mision_sim.launch.py escenario:=hueco_frente \
        map:=$(ros2 pkg prefix tpf_slam)/share/tpf_slam/maps/mapa_cafe.yaml log:=$HOME/hueco_sin_mapa.jsonl
      ```
      En el log: `ir_a_cono` con `camino_dist` parecido a `dist_recta` (la misión no sabe de la pared),
      después `EVADIENDO` en la salida de `tpf_nav`, y al final `llegada`.
- [ ] Celular cargado, cinta métrica, cinta de papel para marcar la posición del robot y del cono.

## 1. Instalar y chequeos (15 min)
Igual que en [guia_lab_2.md](guia_lab_2.md), secciones 1 y 2. Si `~/ws_tpf2` ya existe:
```bash
cd ~/ws_tpf2/src/TPF-PRA && git pull ~/Descargas/tpf.bundle main && cd ~/ws_tpf2 && colcon build --symlink-install
source ~/ws_tpf2/src/TPF-PRA/tpf_conos/docs/entorno_lab.sh <ID>
```
- [ ] `ros2 topic hz /scan` ≈ 7,4 Hz, `ros2 topic hz /odom` ≈ 10 Hz.
- [ ] Teleop a mano (`k` = parar) durante todas las corridas.

## 2. ¿El LIDAR ve la madera? (5 min). Si falla, no seguir
Con el robot quieto y la madera ~1 m adelante:
```bash
ros2 launch tpf_conos nav_real.launch.py
```
En RViz, mirar `/scan`:
- [ ] La madera aparece como una **línea de puntos**, adelante del robot.
- [ ] Sin cortes de más de ~40 cm. Si hay un corte grande, girar la madera, taparlo con una caja abajo
      o bajar/subir la madera para que la parte sólida quede a la altura del LIDAR.
- [ ] Anotar (o fotografiar) a qué altura está el LIDAR y a qué altura están los huecos.

## 3. Evasión sola, sin cono ni misión (10 min)
Con el mismo `nav_real.launch.py`:
1. "2D Pose Estimate" donde está el robot. Ver que el scan coincida con las paredes del mapa.
2. "2D Goal Pose" **detrás de la madera**, a ~1 m, en línea recta con el robot.
3. Tiene que: salir derecho → frenar al ver la madera en la ruta (`EVADIENDO`) → rodearla → llegar.

Repetir 2 veces, una desde cada lado. Si la rodea, la parte difícil está resuelta.

| Si pasa esto | Probar |
|---|---|
| Llega a la madera y se queda girando, o da `OBJETIVO_INALCANZABLE` por timeout | Madera más corta o más lugar a los costados. Subir `evade_timeout` (20 → 40) en `tpf_nav/config/nav_real.yaml`. |
| Rodea y a mitad de camino vuelve a apuntar a la madera | Subir `obstacle_ttl` (6 → 15). |
| Intenta pasar por un hueco | Ver la sección 2: ese hueco es demasiado ancho a la altura del LIDAR. |

Con `--symlink-install` alcanza con editar el yaml y relanzar.

## 4. Misión con video (lo central, máx. 3 corridas)
Terminal 1, bag liviano sin imágenes:
```bash
ros2 bag record -o ~/mision_bag_hueco_1 /scan /odom /tf /tf_static /amcl_pose /nav_state /nav_path \
  /cmd_vel /conos/observaciones /conos/estado_mision /conos/objetivo /conos/marcadores
```
Terminal 2. Comprobar antes qué red hay:
- **Si con el detector andando el `/scan` sigue a ~7 Hz** (red de la tarde del 20/11):
  ```bash
  ros2 launch tpf_conos mision_real.launch.py camara_bajo_demanda:=false log:=$HOME/mision_hueco_1.jsonl
  ```
- **Si el `/scan` se corta** (red de la mañana del 20/11), dejar la cámara bajo demanda (por defecto):
  ```bash
  ros2 launch tpf_conos mision_real.launch.py log:=$HOME/mision_hueco_1.jsonl
  ```

`buscar_todos` queda en `false`: termina en el primer cono rojo.

Arranque: robot **mirando al cono a través del hueco**, así lo ve en el giro inicial sin explorar.
"2D Pose Estimate" y empezar a filmar. Si se puede, filmar también la pantalla con RViz: se ve la ruta
recta, cómo aparece la madera y la ruta nueva.

Qué tiene que pasar:
- [ ] `confirmado` del cono (mirar que sea el rojo y no un distractor).
- [ ] `YENDO_A_CONO` → en `tpf_nav`, `EVADIENDO` cerca de la madera.
- [ ] Rodea la madera **sin tocarla** y llega del lado del cono: `llegada` y `TERMINADO`.

Entre corridas cambiar `log:=` y `-o` (`mision_hueco_2.jsonl`, `mision_bag_hueco_2`, …).

Si en una corrida no anda, anotar **dónde** falló, que es lo que sirve para el informe:
- no vio el cono por el hueco (percepción);
- lo vio pero lo ubicó sobre la madera o muy lejos (estimación de distancia);
- intentó atravesar la madera o se trabó rodeándola (evasión/planificación).

## 5. Antes de irse
- [ ] Subir a Drive: `~/mision_hueco_*.jsonl`, `~/mision_bag_hueco_*`, videos y una **foto del armado**
      con la cinta métrica (distancias madera–cono y robot–madera, alto de los huecos y del LIDAR).
- [ ] Si se tocó algún yaml, traerlo como bundle (ver [guia_lab_2.md](guia_lab_2.md), sección 5).
- [ ] Anotar en `notas_lab.md` (día 4): qué se armó, cuántas corridas y cómo terminó cada una.

## Para el informe
- Parte C, "Validación geométrica de la ruta": la madera no estaba en el mapa; quien rodea es la evasión
  de `tpf_nav` con el LIDAR, no la misión. Decirlo tal cual: en simulación la pared estaba en el mapa.
- Si anduvo: tiempo hasta ver el cono, tiempo hasta llegar, distancia final y link al video.
- Si no anduvo: en qué componente falló (sirve para la pregunta 2).
