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
- **Aproximación:** se generan puntos a 0,55, 0,75 y 1,0 m alrededor del cono, libres y con línea de vista al cono. Se ordenan por **distancia por camino** (BFS sobre el mapa), no en línea recta. Por eso, si el cono se vio por un hueco, el punto elegido queda del lado del cono y A* da la vuelta. Si `tpf_nav` responde inalcanzable, se prueba el siguiente punto.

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
```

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
| `/conos/debug` | Image | Detecciones sobre la imagen (solo si alguien se suscribe). |

## Archivos
- `config/conos_sim.yaml`, `config/conos_real.yaml`: parámetros (lo marcado VERIFICAR se mide en el lab).
- `../tpf_nav/config/nav_real.yaml`: `tpf_nav` para el robot real.
- `maps/mapa_aula_v2_limpio.*`: mapa del aula real; `maps/mapa_aula_v2_zonas.yaml`: zonas prohibidas (islas de mesas con sillas) que usan `tpf_nav` y la mision.
- `escenarios/*.yaml`: conos y paredes de prueba. `maps/mapa_cafe_huecos.*` es `mapa_cafe` con las paredes del escenario dibujadas (`tools/mapa_escenario.py`).
- `test/`: `python3 test/test_vision.py` (imágenes sintéticas: rojo a varias distancias, sombra, naranja, azul, rojo en la pared, ruido, objetos rojos no cónicos) y `test/probar_detector_ros.py` (el nodo dentro de ROS) y `python3 test/test_mision_core.py` (rastreo, línea de vista por el hueco, aproximación rodeando, exploración completa).
