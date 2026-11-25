# tpf_conos — Parte C: búsqueda de conos rojos

Explora el ambiente, detecta conos **rojos** con la cámara (ignorando los de
otros colores), los ubica en el mapa y navega hasta ellos con `tpf_nav`. Si
un cono se ve a través de un hueco de una pared, la coordenada se le pasa al
planificador y el robot **rodea** la pared en vez de ir en línea recta.

```
 cámara ──► detector ──► /conos/observaciones ──► mision ──► /goal_pose ──► tpf_nav ──► /cmd_vel
 (o detector_falso en sim)  (PoseArray base_link)   │  ▲                      │
                                                     │  └──── /nav_state ◄─────┘
                                     /map, odometría, /amcl_pose
```

`tpf_nav` es el único que publica `/cmd_vel`. La misión solo le manda
objetivos, incluidos los giros en el lugar para mirar alrededor (objetivo en
la misma posición con otro ángulo).

## Nodos

| Nodo | Qué hace |
|---|---|
| `detector` | Imagen → conos rojos en `base_link`. Usa umbral HSV en las dos bandas del rojo, morfología y filtros de forma (relación alto/ancho y llenado del bbox). Exige que el pie del cono esté debajo del horizonte y que el blob se angoste hacia arriba (forma cónica: descarta mochilas, sillas o cajas rojas del mismo alto), y rechaza el naranja contando píxeles naranjas alrededor del blob. La distancia sale de la profundidad si el cuadro es reciente (`max_edad_profundidad`); si no, de la intersección del pie con el piso combinada con el tamaño aparente. Después se corrige con el retorno del LIDAR en esa dirección. |
| `detector_falso` | Lo mismo en simulación, porque en macOS Gazebo no renderiza la cámara. Toma la pose real y los conos del escenario. Simula el campo de visión, la oclusión por paredes, una probabilidad de detección menor a 1, ruido, confusión con el naranja, falsos positivos y descarte de cuadros movidos al girar. |
| `mision` | Rastreo, exploración, aproximación y máquina de estados (ver abajo). |
| `spawn_escenario` | Pone en Gazebo los conos y paredes de un escenario. |

### Misión
- **Rastreo:** las observaciones se llevan al mapa con la odometría interpolada al instante de la imagen, corregida con la pose del filtro. Se agrupan en hipótesis y una hipótesis se **confirma** con ≥3 observaciones repartidas en ≥0,8 s. Las candidatas que deberían verse y no se ven pierden puntos y se borran (evidencia negativa). Se descartan las observaciones que caen dentro de una pared y los cuadros tomados girando rápido.
- **Exploración (antes de ver un cono):** next-best-view por cobertura de cámara. Se lleva una grilla de "piso ya mirado". Cada candidato (grilla de 1 m sobre lo libre alcanzable) se puntúa como `m² sin mirar visibles / (distancia por camino + costo de giro)`. En el punto elegido el robot gira solo hacia los sectores que todavía tienen algo sin ver, con una pausa en cada uno. La exploración termina cuando no queda zona sin mirar alcanzable.
- **Aproximación:** se generan puntos a `standoff` (0,55 m en sim, 0,40 m en el real), 0,75 y 1,0 m alrededor del cono, libres y con línea de vista al cono. Se ordenan por **distancia por camino** (BFS sobre el mapa), no en línea recta. Por eso, si el cono se vio por un hueco, el punto elegido queda del lado del cono y A* da la vuelta. Si `tpf_nav` responde inalcanzable, se prueba el siguiente punto.

- **Llegada (robot real):** el LIDAR ve el cono como obstáculo no mapeado. La misión publica el cono en
  `/conos/objetivo` y `tpf_nav` ignora los retornos a menos de `ignorar_radio` de él (sigue frenando a
  `ignorar_emergencia`). Además la misión da por alcanzado el cono si queda a menos de `llegada_cerca`
  aunque `tpf_nav` no lo diga, o a menos de `llegada_atasco` si `tpf_nav` se traba (`RECUPERANDO`/inalcanzable).
  Si llega más lejos que `standoff + margen_reaproximacion`, hace hasta 2 aproximaciones cortas más.
- **Cámara bajo demanda (robot real):** la imagen sin comprimir por Wi-Fi corta el `/scan`. Con
  `camara_bajo_demanda: true` el detector se suscribe a la imagen solo cuando la misión publica `True` en
  `/conos/camara`: en las pausas de mirar, con el robot quieto, de a ventanas de `ventana_camara` s.
  La pausa sigue hasta juntar `cuadros_min_pausa` cuadros o `pausa_max` s.

Estados: `INICIANDO → MIRANDO → EXPLORANDO → YENDO_A_PUNTO → MIRANDO …`. Desde
cualquiera de esos pasa a `YENDO_A_CONO → EN_CONO`, y de ahí a `EXPLORANDO`
(si `buscar_todos`) o a `TERMINADO`.

## Uso

Simulación (cafe, escenario con pared con hueco de 0,30 m):
```bash
ros2 launch tpf_conos mision_sim.launch.py escenario:=huecos
ros2 launch tpf_conos mision_sim.launch.py escenario:=abierto gui:=false log:=/tmp/m.jsonl
```

Robot real (ver `docs/guia_lab_2.md`; mapa del aula y zonas prohibidas por defecto):
```bash
ros2 launch tpf_conos nav_real.launch.py                          # solo navegacion
ros2 launch tpf_conos mision_real.launch.py log:=$HOME/mision.jsonl
# red que aguanta la imagen: camara siempre abierta y seguir buscando otros conos
ros2 launch tpf_conos mision_real.launch.py camara_bajo_demanda:=false buscar_todos:=true log:=$HOME/mision.jsonl
```
Corridas en el aula del 20/11 (logs, tabla y trayectorias): `resultados_experimentos/parteC/real/lab3_20nov/`.

Ajuste del detector sobre un rosbag:
```bash
ros2 run tpf_conos extraer_imagenes <bag> <carpeta> --topic /cam_1/color/image_raw
ros2 run tpf_conos ajustar_hsv <carpeta> --ventana --params config/conos_real.yaml
ros2 run tpf_conos ajustar_hsv <carpeta> --evaluar etiquetas.csv     # VP/FP/FN
```

## Tópicos

| Tópico | Tipo | |
|---|---|---|
| `/conos/observaciones` | PoseArray (`base_link`) | Un mensaje por cuadro; vacío = no hay rojos. `position.z` es la incertidumbre radial (m). |
| `/conos/objetivo` | PointStamped (`map`) | Coordenada estimada del cono al que se va. |
| `/conos/llegada` | PointStamped | Se publica al llegar a un cono. |
| `/conos/estado_mision` | String | Estado de la máquina. |
| `/conos/marcadores` | MarkerArray | Hipótesis: gris = candidata, rojo = confirmada, verde = visitada, negro = inaccesible. |
| `/conos/cobertura` | OccupancyGrid | Piso ya mirado por la cámara. |
| `/conos/camara` | Bool | Solo con `camara_bajo_demanda`: `True` = el detector puede escuchar la imagen. |
| `/conos/debug` | Image | Detecciones sobre la imagen (solo si alguien se suscribe). |

## Archivos
- `config/conos_sim.yaml`, `config/conos_real.yaml`: parámetros (lo marcado VERIFICAR se mide en el lab).
- `../tpf_nav/config/nav_real.yaml`: `tpf_nav` para el robot real.
- Mapas del aula (se conservan los originales y los modificados): `maps/mapa_aula.*` y `maps/mapa_aula_v2.*` son
  los que salieron de `tpf_slam` tal cual; `maps/mapa_aula_limpio.*` y `maps/mapa_aula_v2_limpio.*` son los
  modificados después (recortado lo de afuera del aula, ver `docs/notas_lab.md`, paso 4).
- `maps/mapa_aula_v2_limpio.*`: mapa del aula real que usan los launch; `maps/mapa_aula_v2_zonas.yaml`: zonas prohibidas (islas de mesas con sillas) que usan `tpf_nav` y la mision.
- `escenarios/*.yaml`: conos y paredes de prueba. `maps/mapa_cafe_huecos.*` es `mapa_cafe` con las paredes del escenario dibujadas (`tools/mapa_escenario.py`).
- `test/`: `python3 test/test_vision.py` (imágenes sintéticas: rojo a varias distancias, sombra, naranja, azul, rojo en la pared, ruido, objetos rojos no cónicos) y `test/probar_detector_ros.py` (el nodo dentro de ROS) y `python3 test/test_mision_core.py` (rastreo, línea de vista por el hueco, aproximación rodeando, exploración completa).
