# Fase 0 — Verificacion del ZIP recibido

Inspeccion realizada sobre `TPF-PRA.zip` antes de crear el paquete de Parte B.

## Contenido encontrado

- `PRA_TPFinal_Parte_A.pdf`, `PRA_TPFinal_Parte_B.pdf`, `PRA_TPFinal_Parte_C.pdf`.
- `point_cloud_quickstart.pdf`.
- Paquete `tpf_slam` con su codigo Python, configuracion, launch, RViz y prueba
  sintetica.
- Directorio `tpf_slam/maps/` con `.gitkeep`, sin mapa exportado.
- Metadatos Git del repositorio.

## No encontrado en el ZIP

- Mapa de ocupacion exportado de Parte A (`.yaml` + `.pgm`/`.png`).
- Paquete `custom_map`, mundos y modelos del simulador.
- Paquete `tp_parcial`.
- Paquetes/bring-up de Yahboom, incluyendo `yahboom_rosmaster_gazebo` y
  `yahboom_robostack_M_silycon`.
- Archivo de entorno `pixi.toml` o workspace completo con dependencias.
- Corridas ROS/Gazebo, rosbag o ground truth de una evaluacion de Parte B.

## Consecuencias

1. El paquete `tpf_nav` se entrega como carpeta nueva al mismo nivel que
   `tpf_slam`; no se altera el contenido existente de `tpf_slam`.
2. Para ejecutar navegacion se debe exportar un mapa con `map_saver_cli` y
   proporcionar su YAML al launch.
3. La compilacion ROS y las pruebas en Gazebo quedan pendientes de ejecutarse
   en el workspace original del usuario, donde deben estar instaladas las
   dependencias externas.
4. No se informan metricas de localizacion, planificacion ni seguridad porque
   no se recibieron datos de una corrida de Parte B.
