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
