# Bitacora de dificultades — Parte B

Esta bitacora registra problemas detectados durante la implementacion y las
pruebas locales del paquete. No representa pruebas en Gazebo ni en el robot.

## B-D01 — Error de sintaxis en el calculo de incertidumbre

- **Sintoma:** el primer lanzamiento de las pruebas unitarias no podia importar `nav_core.py`.
- **Causa:** faltaba cerrar un parentesis en la tupla devuelta por `incertidumbre()`.
- **Arreglo:** se corrigio la expresion y se volvio a ejecutar la suite completa.
- **Estado:** resuelto; las siete pruebas sinteticas pasan.

## B-D02 — Fixture de prueba A* permitia rodear la barrera

- **Sintoma:** la prueba que debia verificar que no existia ruta encontraba un camino.
- **Causa:** la barrera sintetica no cerraba el mapa y el planificador podia rodearla por el borde.
- **Arreglo:** se cerraron los cuatro bordes del mapa de prueba y se oriento la barrera entre inicio y objetivo.
- **Estado:** resuelto; la prueba ahora verifica que A* devuelve ruta vacia.

## B-D03 — Sector frontal del LIDAR dependia del frame del sensor

- **Sintoma:** la deteccion del obstaculo frontal podia inspeccionar el sector trasero si el LIDAR estaba montado con yaw de 180 grados.
- **Causa:** el angulo del scan se comparaba directamente con el frente del robot, sin sumar el extrinseco `laser_yaw`.
- **Arreglo:** se transforma el angulo del rayo al frame base antes de evaluar el sector frontal.
- **Estado:** corregido en codigo; falta verificar con el LIDAR real/simulado.

## B-D04 — Replanificacion despues de alcanzar el objetivo

- **Sintoma:** el ciclo de control podia volver a planificar el mismo objetivo despues de entrar en `OBJETIVO_ALCANZADO`.
- **Causa:** el estado de llegada compartia la rama de planificacion.
- **Arreglo:** `OBJETIVO_ALCANZADO` ahora mantiene el robot detenido; solo un nuevo `/goal_pose` inicia otra planificacion.
- **Estado:** corregido en codigo; falta prueba de integracion ROS.

## B-D05 — Diferenciar obstaculo conocido de espacio desconocido en la localizacion

- **Sintoma:** el campo de distancia de la localizacion podia tratar celdas desconocidas como si fueran impactos conocidos.
- **Causa:** se habia usado la union de celdas ocupadas y desconocidas para el campo de likelihood.
- **Arreglo:** el likelihood field se calcula solo sobre celdas ocupadas conocidas; el planificador sigue tratando desconocido como no transitable.
- **Estado:** corregido en codigo.

## Pendientes de entorno (no son bugs confirmados)

- Verificar la existencia y version de `custom_map`, `tp_parcial`,
  `yahboom_rosmaster_gazebo` y el bring-up de Gazebo Classic/Fortress.
- Exportar un mapa real de Parte A y validar su orientacion, resolucion y
  convencion de frames.
- Confirmar el topico de odometria, el frame base, los extrinsecos del LIDAR y
  la semantica de `/cmd_vel`.
- Medir localizacion, tiempo de planificacion, tasa de llegada y distancia a
  obstaculos en corridas reproducibles. Guardar los datos en CSV antes de
  escribir numeros en el informe.


## B-D06 — Autoridad duplicada para TF map -> odom en el launch de entorno

- **Sintoma:** al iniciar el launch de entorno `custom_map/cafe.launch.py` junto con el localizador integrado, dos nodos publicaban `map -> odom`.
- **Causa:** el launch de entorno publica una transformacion estatica identidad para visualizar la odometria sin corregir; `tpf_nav` publica la transformacion dinamica estimada por MCL.
- **Arreglo:** `tpf_nav/launch/nav_sim.launch.py` inicia el bring-up del simulador directamente y no ejecuta el publicador estatico de `custom_map`. Para navegar, no combinar `cafe.launch.py` con `tpf_nav` sin desactivar esa TF estatica.
- **Estado:** corregido en el launch integrado; verificar en el entorno ROS con `tf2_echo map odom`.

## B-D07 — Falso atasco al llegar al objetivo (sin histeresis en la tolerancia)

- **Sintoma:** en Gazebo (mapa `mapa_bag_sim_2`, pose inicial (0, 0, 0), objetivo (1.5, 0, 90°)) el robot llegaba a ~0.15 m del objetivo y entraba en `RECUPERANDO (sin progreso)`. En 1 de 5 corridas limpias paso 3 veces seguidas, a una de declarar `OBJETIVO_INALCANZABLE`, y tardo 55.6 s en llegar.
- **Causa:** la distancia estimada al objetivo quedaba justo en el borde de `goal_tolerance` (0.16 m). Al girar en el lugar para el angulo final, el ruido de la estimacion la movia entre 0.14 y 0.19 m; cada vez que salia de la tolerancia volvia a Pure Pursuit, que giraba hacia el final de la ruta en sentido contrario casi sin avanzar (v ~ 0.01 m/s). Alternaba entre los dos modos sin trasladarse, y a los `stuck_window` = 8 s saltaba el detector de atasco, que solo mide traslacion.
- **Arreglo:** histeresis de llegada (`en_zona_de_llegada` en `nav_core.py`, parametro `goal_tolerance_exit` = 0.32 m). Se entra al giro final con distancia <= `goal_tolerance` y solo se sale si se aleja mas que `goal_tolerance_exit`. Prueba sin ROS `test_histeresis_de_llegada` con la secuencia de distancias medida.
- **Estado:** resuelto y verificado en Gazebo. Antes: 2 de 5 corridas con recuperacion, tiempo a la meta 13.4-55.6 s. Despues: 0 de 5, tiempo 12.8-13.8 s, error de la estimacion al final 1-10 cm.

## B-D08 — Nodos huerfanos entre corridas de prueba

- **Sintoma:** en una tanda de corridas automaticas el CSV tenia cada instante repetido tres veces y el robot se comportaba distinto.
- **Causa:** `scripts/stop_sim.sh` del workspace cierra Gazebo pero no los nodos de `tpf_nav`, `map_server` ni `lifecycle_manager`; quedaban tres nodos de navegacion publicando `/amcl_pose` y `/cmd_vel` a la vez.
- **Arreglo:** al terminar cada corrida, cerrar tambien esos procesos (`pkill -f "tpf_nav|map_server|lifecycle_manager|..."`) y comprobar que no queden antes de lanzar la siguiente. Las corridas contaminadas se descartaron.
- **Estado:** resuelto en el procedimiento de prueba (no es un bug del paquete).

## B-D09 — El mapa guardado cargaba lo desconocido como libre

- **Sintoma:** con `mapa_cafe` (guardado con `map_saver_cli` por defecto), un objetivo fuera del cafe, en (-8, 0), en zona nunca vista, no daba `OBJETIVO_INALCANZABLE`: A* encontraba ruta y el robot salia hacia la puerta sur. El mismo A* fuera de ROS, leyendo el `.pgm`, devolvia "sin ruta".
- **Causa:** `map_saver_cli` escribe lo desconocido con gris 205 y `free_thresh: 0.25` en el YAML. Al cargarlo, `map_server` convierte 205 en ocupacion (255-205)/255 = 0.196, que es menor que 0.25, y lo toma como libre. Medido con `map_server`: 0 celdas desconocidas con 0.25 contra 276 924 con 0.196. El planificador trata lo desconocido como no transitable, pero nunca lo recibia como desconocido.
- **Arreglo:** `free_thresh: 0.196` en `tpf_slam/maps/mapa_cafe.yaml` (el mismo valor que tenia `mapa_bag_sim_2.yaml`). Los README indican guardar con `map_saver_cli --free 0.196`.
- **Estado:** resuelto. Importante para la Parte C: guardar el mapa del aula con `--free 0.196` o corregir el YAML antes de navegar.
