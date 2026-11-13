# Arquitectura de navegacion — Parte B

## Componentes

```text
                         /map (map_server)
                               |
                               v
/initialpose ---> [MCL / likelihood field] <--- /scan
                         ^       |
                         |       +----> /amcl_pose
                      /odom      +----> TF map -> odom
                         |
                         v
/goal_pose ---> [A* + inflado] ---> /nav_path
                         |
                         v
                  [Pure Pursuit]
                         |
                         v
                     /cmd_vel

/scan ---> [detector reactivo] ---> [mascara dinamica] ---> replanificacion A*
```

`nav_core.py` contiene la logica matematica y no importa ROS. `nav_node.py`
adapta mensajes ROS, administra callbacks, TF, publicaciones y estados.

## Localizacion elegida

Filtro Monte Carlo (MCL) de pose 2D sobre mapa conocido. Cada particula es
`(x, y, theta)` y tiene un peso. La prediccion usa el desplazamiento relativo de
odometria con ruido; la correccion usa un likelihood field calculado a partir de
celdas ocupadas conocidas y los extremos de los rayos LIDAR. Se remuestrea por
muestreo sistematico cuando el tamano efectivo cae por debajo de 55% de N.

La herramienta 2D Pose Estimate proporciona la media inicial y su covarianza.
Las particulas se distribuyen gaussianamente alrededor de esa estimacion. Una
nueva publicacion de `/initialpose` reinicia el conjunto de particulas.

## Planificacion

A* sobre grilla de 8 vecinos. Celdas ocupadas y desconocidas se consideran no
transitables. Se inflan obstaculos por `robot_radius + safety_margin`, para
aproximar la huella del robot y conservar distancia a paredes. No se atraviesan
diagonales si alguna de las dos celdas ortogonales adyacentes esta bloqueada.

La ruta se expresa en metros y se reduce agrupando segmentos colineales. El
objetivo se aproxima al centro de la celda libre correspondiente; la tolerancia
de llegada absorbe el error de discretizacion.

## Seguimiento y orientacion final

Pure Pursuit selecciona un punto de la ruta a distancia de lookahead, calcula
el error angular y produce velocidad lineal/angular acotada. Se reduce la
velocidad si el objetivo de seguimiento queda muy fuera del frente del robot.
Al entrar en `goal_tolerance`, se detiene la traslacion y se gira en el lugar
hasta cumplir `yaw_tolerance`.

## Obstaculos no mapeados

Si el sector frontal detecta un retorno por debajo de
`obstacle_stop_distance`, se publica velocidad cero. Los extremos LIDAR que
caen en espacio libre del mapa estatico se agregan a una mascara temporal,
inflada por el radio del robot. A* intenta una nueva ruta. La mascara se
reconstruye con cada scan/replanificacion; no altera el mapa guardado.

## Maquina de estados

| Estado | Significado | Transiciones principales |
|---|---|---|
| `ESPERANDO_MAPA` | No se recibio un OccupancyGrid valido | mapa -> `ESPERANDO_POSE` |
| `ESPERANDO_POSE` | Hay mapa, falta 2D Pose Estimate | initialpose -> `LISTO` |
| `LISTO` | Localizado y sin objetivo | goal -> `PLANIFICANDO` |
| `PLANIFICANDO` | Calcula ruta A* (con costo por cercania a paredes) | ruta -> `SIGUIENDO_RUTA`; sin ruta -> reintento; `max_plan_failures` fallos -> `OBJETIVO_INALCANZABLE` |
| `SIGUIENDO_RUTA` | Pure Pursuit con lookahead sobre la ruta | obstaculo no mapeado en la ruta -> `EVADIENDO`; sin progreso `stuck_window` s -> `RECUPERANDO`; llegada -> `OBJETIVO_ALCANZADO` |
| `EVADIENDO` | Replanifica con los obstaculos no mapeados recordados (`obstacle_ttl`); gira despacio mientras no hay ruta | ruta alternativa -> `SIGUIENDO_RUTA` (se mueve); `evade_timeout` -> `OBJETIVO_INALCANZABLE` |
| `RECUPERANDO` | Giro en el lugar `recovery_spin_time` s tras un atasco | -> `PLANIFICANDO`; mas de `max_recoveries` -> `OBJETIVO_INALCANZABLE` |
| `OBJETIVO_ALCANZADO` | Posicion y yaw dentro de tolerancias | nuevo goal -> `PLANIFICANDO` |
| `OBJETIVO_INALCANZABLE` | Objetivo en pared/zona inflada/fuera del mapa, sin ruta, evasion o `goal_timeout` agotados; el log da el motivo | nuevo goal -> `PLANIFICANDO` |
| `LOCALIZACION_PERDIDA` | Incertidumbre > umbral sostenida `loc_lost_hold_s` s (fuera de la gracia inicial `loc_grace_s`); robot detenido | se recupera sola si baja a 0.6x el umbral, o con nueva initialpose |

En cualquier estado, un nuevo `/goal_pose` reemplaza el objetivo anterior,
limpia la ruta vieja y solicita planificacion. Una nueva `/initialpose`
reinicializa las particulas, detiene el robot y descarta la ruta activa.

## Seguridad y limites

- No hay movimiento si falta mapa, localizacion o ruta.
- Velocidades lineal y angular estan saturadas por parametros.
- Obstaculos conocidos/desconocidos se inflan en el planificador.
- Solo los retornos del LIDAR que el mapa NO explica (a mas de `obstacle_map_tolerance` de toda pared, ampliado 5 cm por metro de rango) cuentan como obstaculo; las paredes mapeadas no frenan al robot.
- Parada de emergencia a `emergency_stop_distance` frente a un obstaculo nuevo; luego se replanifica y el robot sigue la ruta alternativa.
- La covarianza de `/initialpose` se acota (`init_max_std_*`) porque la de RViz por defecto (sigma 0.5 m) superaba el umbral de perdida.
- Si la localizacion se dispersa de forma sostenida, el sistema se detiene hasta que converja o se reciba nueva pose.
- No existe garantia formal de seguridad ante latencia, frenado fisico,
  obstaculos fuera del campo del LIDAR o robot con geometria mal configurada.
