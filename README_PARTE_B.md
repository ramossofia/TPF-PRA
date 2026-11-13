# Integracion del TP Final PRA — Parte B

Este ZIP integra el repositorio original de Parte A con los paquetes y materiales del TP parcial y el paquete integrado `tpf_nav` para la Parte B.

## Estructura agregada

- `tpf_nav/`: stack integrado para la Parte B. Es el paquete que se debe ejecutar para localizacion y navegacion autonomas.
- `custom_map/`: mundo del cafe, modelos, mapas y launch de simulacion del TP parcial.
- `tp_parcial/`: filtro de particulas y EKF del TP parcial, doctor de entorno y sus launch files. Se conserva como implementacion de referencia/experimentos; no lanzar su localizador junto con `tpf_nav`.
- `path_planning/` y `path_following/`: implementaciones modulares previas de Theta* y Pure Pursuit. Se conservan para trazabilidad y comparacion; no lanzar sus nodos junto con `tpf_nav` porque duplicarian planificador/controlador.
- `experimentos/`: scripts, CSV, rosbag y resultados previos entregados. No se modificaron los resultados originales.
- `Informe_TP_Parcial_PRA___Sofia_Ramos.pdf`: informe del TP parcial entregado.
- `tpf_slam/`: Parte A original. No se modifico su codigo.

## Ejecucion recomendada de Parte B

1. Compilar `tpf_nav` y `custom_map` junto con los paquetes externos ROS/Yahboom disponibles en el workspace.
2. Exportar el mapa de la Parte A con `map_saver_cli` y guardar juntos el `.yaml` y `.pgm`.
3. Detener el nodo `tpf_slam` antes de arrancar el mapa estatico. No debe haber dos publicadores de `/map` ni dos autoridades de TF `map -> odom`.
4. Lanzar el stack integrado:

```bash
ros2 launch tpf_nav nav_sim.launch.py \\
  map:=/ruta/absoluta/mapa_parte_a.yaml backend:=auto
```

Para un simulador ya iniciado:

```bash
ros2 launch tpf_nav nav.launch.py \\
  map:=/ruta/absoluta/mapa_parte_a.yaml use_sim_time:=true \\
  odom_topic:=/calc_odom scan_topic:=/scan
```

5. En RViz2, publicar `2D Pose Estimate` y luego `2D Goal Pose`.

## Advertencias de integracion

- `custom_map/maps/my_map.yaml` y `my_map3.yaml` son mapas de referencia incluidos con el TP parcial. No se deben presentar como el mapa exportado de Parte A sin comprobar que corresponden a la misma corrida/entorno. Para la entrega final, usar el mapa real exportado desde `tpf_slam`.
- `custom_map/launch/cafe.launch.py` publica una TF estatica identidad `map -> odom`. No lanzarlo simultaneamente con `tpf_nav`, que publica la TF dinamica estimada. `tpf_nav/launch/nav_sim.launch.py` evita ese conflicto al lanzar el bring-up del simulador directamente.
- El paquete externo `yahboom_rosmaster_gazebo` y el launch de simulacion de la materia no forman parte de estos ZIP y deben estar instalados en el workspace.
- No ejecutar simultaneamente `tp_parcial` (particle filter/EKF), `path_planning`, `path_following` y `tpf_nav` como stacks activos de navegacion. Los tres primeros se conservan como implementaciones previas/experimentos; `tpf_nav` integra la navegacion de Parte B.
- Los resultados en `experimentos/resultados_*.md` son resultados entregados en el ZIP del TP parcial. Mantener su contexto y scripts/rosbags asociados; no atribuirlos automaticamente a una corrida del nuevo paquete `tpf_nav`.
- Las pruebas locales sin ROS del paquete `tpf_nav` no validan la integracion ROS ni el movimiento real. Antes de la defensa hay que ejecutar las pruebas en el entorno instalado y guardar CSV reproducibles de las corridas de Parte B.

## Pruebas sin ROS

Desde `TPF-PRA/tpf_nav`:

```bash
python3 test/test_nav_core.py
```

La suite local contiene siete pruebas. La compilacion ROS, los frames, el QoS, la navegacion Gazebo y la evasion fisica quedan pendientes de verificar en el entorno de ejecucion.
