# Resultados de experimentos — Partes A y B

Material de base para escribir los informes. Todo lo que figura acá fue medido; las
interpretaciones están marcadas como tales. Los datos crudos y los scripts están en
[`resultados_experimentos/`](resultados_experimentos/).

- `resultados_experimentos/parteA/`: `resultados_g7g8.jsonl` (G7 y G8, mismo formato que el
  `resultados.jsonl` del Resumen), logs, `eval_mapa_vs_mundo.py` (A.1) y `hacer_cache.py`. Los
  scripts de G1–G8 (`run_all.py`, `runner.py`, `exp_lib.py`, `metricas.py`) y el bag están en
  el historial de git (`git show cfe4d23^:experimentos/parteA/run_all.py`). Para correrlos sin la
  librería `rosbags`, `hacer_cache.py` arma `cache_bag_sim_2.pkl` desde el `.db3` con rclpy.
- `resultados_experimentos/parteB/`: `resultados_parteB.jsonl` (una línea por corrida, con la
  secuencia de estados), `escenarios_S1_S6.txt`, y los scripts (`correr_tanda.py` lanza cada
  corrida, `medir.py` la mide, `hacer_mapas.py` genera los mapas con errores, `tablas.py` arma
  las tablas). Las rutas dentro de los scripts son absolutas a esta máquina.

- Fecha de las corridas: 14/11/2026, commit `9041ae3` + cambios de este mismo commit
  (`params_file` en los launch y tiempo del filtro en `/nav_uncertainty`).
- Máquina: Apple M4 Pro, 12 núcleos, 24 GB. Gazebo Classic headless (`gui:=false`).
- Mundo: café de la cátedra (`custom_map/worlds/cafe_classic.world`).

---

## Parte A — SLAM

### A.1 Calidad del mapa final (`tpf_slam/maps/mapa_cafe`)

El mapa entregable ya no es `mapa_bag_sim_2` (incompleto: el recorrido del bag no baja de
y ≈ −4,5 m) sino `mapa_cafe`, generado en vivo con `slam_sim.launch.py` (mismo `tpf_slam`,
mismos parámetros de `config/slam_sim.yaml`) recorriendo todo el café.

Se comparó contra la geometría real del mundo: las 51 cajas de colisión del modelo del café y
de las 5 mesas, cortadas a 0,15 m de altura (la base de las mesas, de 4 cm, queda por debajo;
el poste sí entra). Tolerancia 10 cm, igual que en el Resumen.

- **precisión**: % de celdas ocupadas del mapa que caen a ≤ 10 cm de un muro real.
- **recall**: % del muro real *visible desde el interior del café* que tiene una celda ocupada
  del mapa a ≤ 10 cm.
- **fantasma**: celdas ocupadas a más de 10 cm de cualquier muro real.
- **interior cubierto**: % del interior transitable del café que el mapa marca como libre.

| Mapa | celdas ocupadas | precisión [%] | recall [%] | celdas fantasma | blobs fantasma (≥8) | dist. mediana a muro [cm] | p95 [cm] | interior cubierto [%] |
|---|---|---|---|---|---|---|---|---|
| **mapa_cafe** (final) | 2394 | **100,0** | **91,8** | **0** | 0 | 0,0 | 5,0 | **96,1** |
| mapa_bag_sim_2 (anterior) | 1179 | 100,0 | 43,1 | 0 | 0 | 0,0 | 5,0 | 80,7 |
| my_map (custom_map) | 2875 | 97,4 | 83,6 | 75 | 4 | 0,0 | 10,0 | 93,9 |

Lo que falta en `mapa_cafe` (el 8 % de recall) está todo en el cuarto del fondo detrás de la
barra (x ∈ [−5, −2,7], y ∈ [7,5, 11,4]), donde el robot no entró. El salón principal está
completo. Otros chequeos sobre el mismo mapa: alineado con el mundo dentro de ~3 cm (postes de
las mesas en su lugar), A* encuentra ruta en 60/60 pares al azar (~30 ms por ruta).

### A.2 G7 — sensibilidad, una variable por vez (preguntas 1 y 2)

Mismo protocolo que G1–G6 del Resumen: FastSLAM offline sobre `bag_sim_2`, semilla 0, métricas
contra la verdad de terreno y el mapa de referencia del bag. Chequeo de reproducibilidad: la
base con semilla 0 dio ATE 4,0 cm y precisión 95,4 % (Resumen: 3,9 ± 0,4 cm, 95 %).
`sigma_hit=0,03` reprodujo exactamente el valor del Resumen (1,9 cm); `sigma_hit=0,05` dio
2,4 cm (Resumen: 3,1 cm), así que con una sola semilla diferencias de ~1 cm no son significativas.

Valores base (`config/slam_sim.yaml`): 30 partículas, `sigma_hit` 0,08, `likelihood_exponent`
0,15, alphas ×1, `linear/angular_update` 0,10, `match_window` 7 m, `match_refinements` 4,
`resample_threshold` 0,5, `l_occ/l_free` 0,85/−0,40, `max_map_range` 6 m.

| Parámetro | Valor | ATE medio [cm] | precisión [%] | recall [%] | celdas fantasma | ms/update | tiempo total [s] |
|---|---|---|---|---|---|---|---|
| **base** (G1, 3 semillas) | — | 3,9 ± 0,4 | 91,2 ± 5,7 | 92,5 ± 5,7 | 99 ± 61 | 237* | 52* |
| sigma_hit | 0,03 | **1,9** | 95,1 | 99,1 | 53 | 246 | 54 |
| | 0,05 | 2,4 | 95,0 | 99,0 | 58 | 245 | 54 |
| | 0,15 | 5,3 | 95,2 | 94,7 | 54 | 240 | 53 |
| | 0,30 | 5,6 | 84,5 | 84,3 | 183 | 233 | 51 |
| likelihood_exponent | 0,05 | 5,2 | 94,8 | 98,3 | 63 | 228 | 50 |
| | 0,5 | 3,5 | 95,4 | 98,0 | 53 | 226 | 50 |
| | 1,0 (sin templado) | 3,5 | 88,5 | 89,5 | 131 | 223 | 49 |
| alphas (escala) | ×0 | 4,9 | 95,7 | 94,2 | 60 | 219 | 48 |
| | ×0,5 | 3,9 | 92,0 | 94,8 | 96 | 221 | 49 |
| | ×2 | 3,1 | 95,3 | 98,3 | 53 | 222 | 49 |
| | ×4 | 3,6 | 95,0 | 94,4 | 56 | 222 | 49 |
| linear/angular_update | 0,05 | 3,5 | 94,8 | 98,2 | 60 | 232 | 82 |
| | 0,2 | 4,3 | 94,8 | 94,6 | 55 | 256 | 34 |
| | 0,4 | 4,2 | 95,6 | 93,7 | 50 | 243 | 18 |
| match_window | 3,0 m | **234,2** (diverge) | 71,5 | 37,8 | 185 | 196 | 43 |
| | 4,5 m | 5,3 | 88,8 | 90,9 | 164 | 212 | 47 |
| match_refinements | 2 | 4,3 | 94,2 | 94,9 | 125 | 223 | 49 |
| resample_threshold | 0,1 | 4,9 | 93,3 | 98,2 | 81 | 225 | 49 |
| | 0,9 | 3,9 | 94,4 | 98,1 | 63 | 227 | 50 |
| l_occ / l_free | 0,4 / −0,2 | 4,1 | 95,1 | 93,8 | 51 | 223 | 49 |
| | 1,2 / −0,7 | 3,4 | 95,8 | 98,2 | 53 | 220 | 48 |
| max_map_range | 3 m | **136,2** (diverge) | 10,1 | 1,7 | 302 | 94 | 21 |
| | 12 m | 2,1 | 91,6 | 99,1 | 208 | 355 | 78 |

\* ms/update y tiempo de la base medidos en esta máquina (semilla 0, confirmados corriendo sola:
236 ms/update); en el Resumen figuran 423 ms/update porque se midió en otra computadora. Las corridas de G7 se hicieron en paralelo
con Gazebo, así que sus ms/update son orientativos; los tiempos limpios están en G8.

**Lectura (pregunta 1, sensibilidad):**
- Los parámetros **geométricos** son los críticos: con `match_window` = 3 m o
  `max_map_range` = 3 m el filtro **diverge** (ATE de 1,4 a 2,3 m). El salón del café mide
  ~9 m de ancho: con ventanas o rangos de 3 m el scan matching se queda sin paredes con que
  alinear en buena parte del recorrido (interpretación).
- `sigma_hit` es el siguiente en importancia: el ATE crece de forma monótona de 1,9 cm (0,03)
  a 5,6 cm (0,30), y con 0,30 aparecen fantasmas (183 celdas) y cae la precisión a 84,5 %.
- `likelihood_exponent` muy bajo (0,05) aplana demasiado los pesos (5,2 cm); 1,0 (sin
  templado) mantiene el ATE pero ensucia el mapa (131 fantasmas).
- Es **robusto** a la escala de alphas (3,1–4,9 cm entre ×0 y ×4), `resample_threshold`,
  `l_occ/l_free` y `match_refinements` (todo dentro de ~1 cm de la base).
- `linear/angular_update` regula el costo casi sin afectar el error: con 0,4 m el bag se
  procesa en 18 s en lugar de 52 s con ATE 4,2 cm.

**Lectura (pregunta 2, tuning):** el valor final de `sigma_hit` (0,08) no es el óptimo medido:
0,03–0,05 da 1,9–2,4 cm. `max_map_range` 12 m baja el ATE a 2,1 cm pero agrega fantasmas
(208) y cuesta 50 % más por update, así que 6 m es un compromiso razonable.

### A.3 G8 — cómputo (pregunta 7)

Corridas solas (sin Gazebo ni otros procesos), semilla 0, mismo bag (199 s de recorrido, 220
actualizaciones del filtro). La base se volvió a medir en las mismas condiciones.

| Configuración | ATE [cm] | precisión [%] | recall [%] | ms/update (media) | p95 [ms] | tiempo total [s] | factor tiempo real | memoria de grillas [MB] |
|---|---|---|---|---|---|---|---|---|
| 5 partículas | 3,6 | 95,0 | 94,5 | 40 | 44 | 9 | 0,05 | 7,2 |
| 10 partículas | 3,6 | 95,5 | 97,7 | 79 | 87 | 17 | 0,09 | 14,4 |
| **30 partículas (base)** | 4,0 | 95,4 | 98,1 | 236 | 260 | 52 | 0,26 | 43,2 |
| 60 partículas | 4,0 | 95,2 | 97,9 | 462 | 503 | 102 | 0,51 | 86,4 |
| 100 partículas | 3,5 | 95,0 | 94,4 | 753 | 828 | 166 | 0,83 | 144,0 |
| base, map_beam_step 2 | 3,5 | 94,8 | 94,2 | 179 | 198 | 39 | 0,20 | 43,2 |
| base, map_beam_step 3 | 4,0 | 95,4 | 98,1 | 145 | 160 | 32 | 0,16 | 43,2 |

Perfil de la base (segundos de los 52 totales): `integrate_scan` 41,2 (79 %), `_local_field`
8,8 (17 %), `_hill_climb` 1,9 (4 %); movimiento y remuestreo despreciables.

**Lectura (pregunta 7, cómputo):**
- El costo es **lineal en la cantidad de partículas**: ~7,5–8 ms por partícula por update, y
  ~1,44 MB de grilla por partícula (cada partícula lleva su mapa completo de 30 × 30 m a 5 cm).
- El 79 % del tiempo es integrar el scan en el mapa de cada partícula. `map_beam_step` (usar 1
  de cada k rayos para el mapa) baja el costo 24–39 % sin cambiar el ATE.
- El factor de tiempo real es tiempo de cómputo / duración del bag. Las 220 actualizaciones
  llegan en 199 s (~1,1 por segundo), así que el presupuesto es de ~900 ms por update. En
  esta máquina hasta 100 partículas entra en tiempo real (0,83). La base se midió a 423
  ms/update en la computadora del Resumen (~1,8 veces más lenta): ahí 60 partículas ya
  quedaría cerca del límite (~830 ms). **En una computadora de menor capacidad, como la del
  robot, conviene bajar partículas o usar `map_beam_step` 2–3 y subir `linear/angular_update`
  (G7: con 0,4 m el bag se procesa en 18 s sin perder precisión).**
- Más partículas **no mejoran** el resultado: el ATE queda en 3,5–4,0 cm de 5 a 100
  partículas. Con la propuesta mejorada (scan matching), pocas partículas alcanzan. Esto
  contrasta con el FastSLAM vainilla de G3, que con 30 partículas da 47,6 cm. También responde
  parte de la pregunta 1.
- Memoria: el pico del proceso fue ~316 MB en la base. Las corridas de G8 se hicieron en un
  solo proceso, así que el pico de memoria acumulado no sirve para comparar entre
  configuraciones; por eso la tabla usa la memoria de grillas, que se calcula exacta.

---

## Parte B — Localización y navegación (`tpf_nav`)

### B.1 Protocolo

- Gazebo Classic headless + `nav_sim.launch.py` sobre `mapa_cafe` (salvo los experimentos de
  mapa). Pose inicial publicada desde la pose real (o con el error indicado).
- **Ruta fija** de dos objetivos (~14 m): (0, 0) → (2,4, −7,25, 180°) → (−3,5, −8,0, 90°).
- Se cambia **un parámetro por vez** desde `config/nav.yaml` (archivo de parámetros por
  corrida vía el nuevo argumento `params_file`). Una corrida por configuración.
- Métricas contra la verdad de terreno de Gazebo (`/odom`), muestreadas en cada `/amcl_pose`:
  - **RMSE xy** = √(media(‖p̂ − p‖²)), además p95 y máximo; **RMSE yaw** en grados.
  - **σ filtro**: desvío de las partículas, √(σx² + σy²), promedio de la corrida.
  - **N_eff**: tamaño efectivo de muestra promedio. **t filtro**: tiempo de una
    actualización del filtro (predicción + corrección), medido en el nodo.
  - **corr/s**: correcciones con LIDAR por segundo (el LIDAR publica ~5 Hz; el filtro no
    corrige si el robot se movió < 3 cm / 0,03 rad).
  - **mín mesa**: distancia mínima del centro del robot al poste de una mesa.
  - eventos de la máquina de estados: evasiones, recuperaciones, localización perdida.
- **Variabilidad entre repeticiones** (3 corridas de la base): RMSE xy 2,5 / 3,0 / 4,0 cm,
  máximo 4 / 9 / 21 cm. Diferencias de RMSE menores a ~1,5 cm **no son significativas**.

### B.2 Requisitos de la consigna (escenarios S1–S6, con `mapa_cafe` corregido)

| Escenario | Requisito | Resultado |
|---|---|---|
| S1: 3 objetivos sucesivos (28,7 m en 231 s) | llegar a objetivos, ángulo final | 3/3 alcanzados (54, 46 y 89 s). Error de localización medio 4,0 cm, máx 7,9 cm. Final a 0,20 m / 6° del objetivo |
| S2: cambio de objetivo a los 8 s | re-objetivo | replanifica en 0,1 s y llega (final a 0,21 m / 6°) |
| S3a: objetivo afuera del café (−8, 0) | objetivo inalcanzable | `OBJETIVO_INALCANZABLE` en 2,1 s sin moverse |
| S3b: objetivo sobre el poste de una mesa | objetivo inalcanzable | `OBJETIVO_INALCANZABLE` en 2,1 s sin moverse |
| S4: caja de 0,4 m aparece en la ruta | obstáculos | `EVADIENDO` → replanifica → llega en 30 s |
| S5: objetivo a 0,7 m de una mesa | seguridad | llega; mín. 0,60 m al poste, inclinación 0,1° |
| S6: pose inicial errada 0,5 m y 15° | pose inicial | converge (error medio 7 cm, máx 9 cm) y llega |

Precisión de llegada en todos los casos: **0,16–0,24 m y 4–6°** respecto del objetivo real
(tolerancia `goal_tolerance` = 0,16 m más el error de estimación).

### B.3 Base de referencia

| Corrida | Llegó | Tiempo [s] | RMSE xy [m] | p95 xy [m] | máx xy [m] | RMSE yaw [°] | σ filtro [m] | N_eff | t filtro [ms] | corr/s | mín mesa [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base_1 | 2/2 | 95,9 | 0,030 | 0,045 | 0,086 | 0,56 | 0,056 | 245 | 1,79 | 4,78 | 0,598 |
| base_2 | 2/2 | 96,7 | 0,025 | 0,036 | 0,044 | 0,57 | 0,056 | 243 | 1,85 | 4,85 | 0,597 |
| base_3 | 2/2 | 96,3 | 0,040 | 0,080 | 0,206 | 0,49 | 0,056 | 245 | 1,80 | 4,72 | 0,613 |

### B.4 Preguntas 1 y 2 — sensibilidad y tuning

| Corrida | Llegó | RMSE xy [m] | p95 [m] | máx [m] | RMSE yaw [°] | σ filtro [m] | N_eff | t filtro [ms] |
|---|---|---|---|---|---|---|---|---|
| partículas 50 | 2/2 | 0,051 | 0,103 | 0,171 | 0,62 | 0,051 | 31 | 0,86 |
| partículas 100 | 2/2 | 0,043 | 0,093 | 0,154 | 0,60 | 0,053 | 60 | 1,22 |
| partículas 200 | 2/2 | 0,056 | 0,132 | 0,142 | 0,49 | 0,054 | 122 | 1,33 |
| **partículas 400 (base, media de 3)** | 6/6 | 0,032 | 0,054 | 0,206 | 0,54 | 0,056 | 244 | 1,81 |
| partículas 1000 | 2/2 | 0,029 | 0,038 | 0,050 | 0,52 | 0,059 | 608 | 3,44 |
| partículas 5000 | 2/2 | 0,024 | 0,033 | 0,049 | 0,49 | 0,060 | 3057 | 15,56 |
| sigma_hit 0,05 | 2/2 | 0,033 | 0,048 | 0,131 | 0,22 | 0,096 | 144 | 2,10 |
| sigma_hit 0,10 | 2/2 | 0,028 | 0,044 | 0,131 | 0,54 | 0,065 | 189 | 2,60 |
| **sigma_hit 0,18 (base)** | | 0,032 | 0,054 | 0,206 | 0,54 | 0,056 | 244 | 1,81 |
| sigma_hit 0,35 | 2/2 | 0,054 | 0,094 | 0,164 | 0,99 | 0,060 | 268 | 1,71 |
| sigma_hit 0,60 | 2/2 | 0,067 | 0,102 | 0,110 | 1,44 | 0,066 | 285 | 1,80 |
| alphas ×0,2 | 2/2 | **0,074** | 0,147 | 0,184 | 0,88 | 0,051 | 238 | 2,63 |
| alphas ×5 | 2/2 | 0,025 | 0,036 | 0,061 | 0,42 | 0,075 | 217 | 1,84 |
| sin templado (exponente 1,0) | 2/2 | 0,023 | 0,036 | 0,111 | 0,41 | 0,063 | 220 | 2,06 |

**Lectura:**
- **Partículas:** con 50–200 el error sube a 4–6 cm (máx 14–17 cm); de 400 en adelante se
  estabiliza en 2,4–3,2 cm. El costo crece lineal (~3 µs por partícula): 5000 partículas
  cuestan 15,6 ms por actualización, que a 5 Hz es menos del 8 % de un núcleo. En este
  entorno el número de partículas no es un problema de cómputo. (Con 50 partículas, corr/s
  aparece en 2,5 porque varias actualizaciones duran menos de 0,5 ms y el script las cuenta
  como "sin corrección": es un artefacto de la medición.)
- **sigma_hit:** entre 0,05 y 0,18 el resultado es equivalente (~3 cm); con 0,35–0,60 el error
  se duplica (5,4–6,7 cm) y el yaw empeora (1,0–1,4°). Un `sigma_hit` chico concentra los pesos
  (N_eff baja a 144) y mejora el yaw (0,22°).
- **Modelo de movimiento:** subestimar el ruido odométrico (alphas ×0,2) es lo que más daña:
  7,4 cm, el doble de la base, porque las partículas no cubren el error real de la odometría.
  Sobreestimarlo (×5) no daña el error (2,5 cm) pero agranda la nube (σ 7,5 cm).
- **Templado:** en simulación no hace diferencia (2,3 cm con exponente 1,0).
- **Tuning (pregunta 2):** la configuración de `nav.yaml` está en la zona estable de todos los
  barridos. Lo único que conviene evitar es achicar las alphas o agrandar `sigma_hit` por
  encima de ~0,3. Ver también B-D07 en la bitácora (histéresis de llegada).

### B.5 Pregunta 3 — estimación inicial

| Corrida | Error inicial | Llegó | RMSE xy [m] | máx xy [m] | RMSE yaw [°] |
|---|---|---|---|---|---|
| base | 0 | 2/2 | 0,032 | 0,206 | 0,54 |
| init 0,5 m + 30° | (0,35, 0,35) m, 30° | 2/2 | 0,036 | 0,157 | 0,86 |
| init 45° | 45° | 2/2 | 0,047 | 0,180 | 0,47 |
| init 1 m | 1,0 m en x | 2/2 | 0,060 | **0,492** | 0,75 |
| S6 | 0,5 m, 15° | 1/1 | 0,070 (media) | 0,090 | — |

Con errores de hasta 1 m o 45° el filtro converge durante los primeros metros y el robot llega.
El máximo de error (0,49 m con 1 m de error inicial) aparece al arrancar y desaparece. El filtro
es local: inicializa las partículas alrededor de la pose dada, con desvío acotado a 0,35 m y
0,30 rad (`init_max_std_*`). Errores bastante mayores que eso quedan fuera de la nube y no hay
relocalización global (no se probó; es lo esperable por diseño).

### B.6 Pregunta 4 — zona mal representada en el mapa

Con `mapa_bag_sim_2` (el mapa viejo, que no cubre el sur del café) sobre la misma ruta:

- 1er objetivo (zona norte/centro, bien mapeada): llega a 0,17 m del objetivo real.
- 2º objetivo (zona sur, mal representada): el robot **cree** que llega (`OBJETIVO_ALCANZADO`),
  pero termina a **4,16 m** del objetivo real. Error de localización máximo 4,47 m, RMSE de la
  corrida 2,04 m, con 4 evasiones por obstáculos "nuevos" (paredes reales que el mapa no tiene).

Ver también "pared borrada" en B.9: el mismo efecto, provocado a propósito.

### B.7 Pregunta 5 — odometría contra sensor

| Corrida | Qué se hizo | Resultado |
|---|---|---|
| base | odometría + LIDAR | RMSE 3,2 cm, σ 5,6 cm |
| solo odometría | `sigma_hit` = 1000 (la corrección LIDAR no discrimina entre partículas) | a los 19 s y 3 m, error real 0,20 m; la nube crece hasta σ > 0,8 m y el monitor declara `LOCALIZACION_PERDIDA` (frena el robot) |
| alphas ×0,2 | se confía de más en la odometría | RMSE 7,4 cm |
| alphas ×5 | se confía de menos en la odometría | RMSE 2,5 cm, nube más ancha |

Con buen mapa, el LIDAR es la fuente que mantiene acotado el error. La odometría sola deriva
~7 cm por metro recorrido en este tramo y, sobre todo, deja que la incertidumbre crezca sin
límite. La parte A tiene el complemento (G2): solo odometría da ATE 248,6 cm en el bag.
Nota: una primera versión de este experimento (umbral de movimiento infinito) congelaba la
pose en vez de seguir la odometría; se descartó y no figura en los datos.

### B.8 Pregunta 6 — velocidad

| Velocidad máx. [m/s] | Tiempo [s] | RMSE xy [m] | máx [m] | RMSE yaw [°] | σ filtro [m] | N_eff | corr/s |
|---|---|---|---|---|---|---|---|
| 0,10 | 173 | 0,064 | 0,142 | 0,59 | 0,059 | 234 | 2,83 |
| **0,18 (base)** | 96 | 0,032 | 0,206 | 0,54 | 0,056 | 244 | 4,78 |
| 0,30 | 62 | 0,030 | 0,083 | 0,48 | 0,069 | 224 | 4,71 |
| 0,45 | 46 | 0,036 | 0,152 | 1,10 | 0,086 | 183 | 4,78 |

- Entre 0,18 y 0,45 m/s el error de posición casi no cambia, pero a 0,45 m/s la nube se abre
  (σ +54 %), N_eff baja y el error de yaw se duplica: hay más movimiento sin observar entre
  scans (el LIDAR sigue a ~5 Hz).
- A 0,10 m/s el error **sube** (6,4 cm). Interpretación: a esa velocidad el robot avanza
  ~2 cm entre scans, menos que el umbral de 3 cm, así que el filtro corrige en uno de cada dos
  scans (2,8 corr/s contra 4,8). No es un efecto de la velocidad en sí sino de la interacción
  con `min_move_xy`.
- Una corrida por velocidad: tomar estas tendencias con la variabilidad de B.1.

### B.9 Preguntas 7 y 12 — errores y calidad del mapa

Variantes de `mapa_cafe` con un error controlado cada una (las genera
`resultados_experimentos/hacer_mapas.py`). La calidad de cada mapa contra el mundo real está en
la tabla de abajo (mismas métricas de A.1).

| Mapa | precisión [%] | recall [%] | fantasma | Llegó | RMSE xy [m] | máx [m] | Qué pasó |
|---|---|---|---|---|---|---|---|
| mapa_cafe (base) | 100 | 91,8 | 0 | 2/2 | 0,032 | 0,206 | — |
| obstáculo fantasma 1×1 m | 85,7 | 91,8 | 400 | 2/2 | 0,033 | 0,066 | A* lo rodea; la localización no se entera |
| ruido: 60 puntos ocupados sueltos | 97,8 | 91,8 | 55 | **1/2** | 0,027 | 0,110 | localiza bien, pero el inflado de los puntos **bloquea la ruta** al 2º objetivo → `OBJETIVO_INALCANZABLE` |
| rotado 2° | 67,2 | 48,4 | 785 | 2/2 | **0,205** | 0,294 | el robot "llega" en el marco del mapa pero queda a 20–30 cm en el mundo: error sistemático que crece con la distancia al origen |
| pared este borrada (y ∈ [−10,6, −2]) | 100 | 85,3 | 0 | **1/2** | **5,46** | 8,15 | el filtro se pierde y **no lo detecta** (σ promedio 8 cm); 22 evasiones, timeout |
| pared este borrada (repetición) | | | | 1/2 | 4,87 | 6,73 | se reproduce (σ promedio 12 cm); además el robot **se sube a la base de una mesa** (inclinación 35°) |
| resolución 10 cm | 100 | 93,3 | 1 | 2/2 | 0,038 | 0,074 | sin efecto apreciable |
| resolución 20 cm | 88,3 | 93,8 | 1135 | 2/2 | 0,043 | 0,093 | leve; paredes más gruesas (p95 de distancia 15 cm) |

**Lectura:**
- **Cómo se propagan los errores (pregunta 7):** depende del tipo de error.
  - *Algo de más* (fantasmas, ruido): casi no afecta la localización, porque un rayo que no
    pega donde el mapa espera solo pierde peso. Pero afecta la **planificación**: el inflado
    transforma puntos sueltos en zonas prohibidas y puede cerrar pasillos.
  - *Algo de menos* (pared omitida): es lo peor. El LIDAR ve una pared que el mapa no tiene, la
    corrección empuja las partículas hacia una pose equivocada y el filtro queda **seguro y
    equivocado**: el monitor de incertidumbre no lo detecta porque la nube sigue concentrada.
  - *Deformación global* (rotación): el filtro sigue siendo consistente con el mapa, así que
    el error se traslada entero a la pose real (20–30 cm con 2°).
- **Calidad (pregunta 12):** la resolución (5 → 20 cm) casi no cambia la precisión de
  localización en este entorno; lo que importa es la **completitud y la geometría** (B.6 y
  pared borrada: errores de metros). Esto refuerza el criterio de la parte A: un mapa sin
  paredes faltantes vale más que uno más fino.

### B.10 Pregunta 8 — métrica

Las de B.1: RMSE de posición xy (penaliza los errores grandes y queda en metros), p95 y máximo
(para no esconder picos en el promedio), RMSE de yaw en grados, y además las internas del filtro
(σ, N_eff) para ver si la incertidumbre que reporta el filtro es coherente con el error real.
Contraejemplo de por qué hace falta la verdad de terreno: en "pared borrada" σ ≈ 8–12 cm mientras
el error real es de ~5 m.

### B.11 Pregunta 9 — frecuencia de actualización

| Frecuencia | corr/s | Tiempo [s] | RMSE xy [m] | máx [m] | σ filtro [m] | N_eff | t filtro [ms] | evasiones |
|---|---|---|---|---|---|---|---|---|
| 0,5 Hz | 0,48 | 124 | 0,026 | 0,051 | 0,113 | 54 | 2,88 | 4 |
| 1 Hz | 0,93 | 107 | 0,028 | 0,053 | 0,110 | 125 | 2,37 | 1 |
| 2 Hz | 1,62 | 96 | 0,040 | 0,094 | 0,086 | 178 | 1,96 | 0 |
| todos los scans (~5 Hz) | 4,88 | 97 | 0,034 | 0,058 | 0,055 | 248 | 1,92 | 0 |
| base (~5 Hz con umbral de 3 cm) | 4,78 | 96 | 0,032 | 0,206 | 0,056 | 244 | 1,81 | 0 |

- El error medido casi no cambia (2,6–4,0 cm): con buen mapa y odometría razonable, una
  corrección por segundo alcanza para no perder la pose.
- Lo que sí empeora al bajar la frecuencia: la **incertidumbre** se duplica (σ 11 cm contra
  5,5 cm), N_eff cae y aparecen **evasiones falsas** (4 a 0,5 Hz): la detección de obstáculos
  compara el scan contra el mapa con una pose desactualizada, entonces paredes conocidas parecen
  obstáculos nuevos. El recorrido tarda hasta un 30 % más.
- El costo por actualización sube un poco (2,9 contra 1,9 ms) porque se acumula más
  movimiento entre correcciones, pero el costo total baja ~6 veces (1,4 contra 8,7 ms de cómputo por segundo). Con este costo (2 ms a
  5 Hz = 1 % de un núcleo) no hay motivo para bajar la frecuencia.
- No se puede subir por encima de ~5 Hz: es la frecuencia del LIDAR.

### B.12 Pregunta 10 — mapa de otro SLAM / otra corrida

| Mapa | Llegó | RMSE xy [m] | máx [m] | Calidad contra el mundo |
|---|---|---|---|---|
| mapa_cafe (tpf_slam en vivo) | 2/2 | 0,032 | 0,206 | precisión 100 %, recall 91,8 %, 0 fantasmas |
| my_map (`custom_map/maps`, no generado por tpf_slam) | 2/2 | 0,114 | 0,207 | precisión 97,4 %, recall 83,6 %, 75 fantasmas |
| mapa_bag_sim_2 (tpf_slam offline, incompleto) | 2/2* | 2,04 | 4,47 | recall 43 %, cubre 81 % del interior |

\* el segundo objetivo se "alcanza" a 4,16 m del real (ver B.6).

Funciona con cualquier `OccupancyGrid` exportado con `map_saver` siempre que: (1) represente el
mismo entorno completo, (2) esté en el mismo marco que la pose inicial que se le da, (3) se
cargue con los umbrales correctos (ver B-D09: con `free_thresh` 0,25 lo desconocido se carga
como libre). `my_map` navega bien pero con error 3–4 veces mayor, coherente con sus fantasmas y
su menor recall.

### B.13 Pregunta 11 — simulación contra robot real

Pendiente: sale de la Parte C en el laboratorio.

### B.14 Hallazgos para la sección de dificultades / limitaciones

1. **Filtro seguro y equivocado** (pared borrada): el monitor solo mira σ. Mejora posible: vigilar
   también qué fracción de rayos del LIDAR explica el mapa y declarar pérdida si cae.
2. **Bases de las mesas**: el LIDAR no ve la placa de 0,56 × 0,56 m. En condiciones normales el
   robot pasa a ≥ 0,57 m del poste sin problemas, pero con localización mala se sube (35° en la
   repetición de pared borrada). Mejora posible: inflado extra alrededor de obstáculos chicos
   aislados.
3. **Precisión de llegada** de 0,16–0,24 m: dominada por `goal_tolerance` = 0,16 m.
4. **Interacción velocidad–umbral de corrección** (B.8): a baja velocidad conviene bajar
   `min_move_xy` o el filtro corrige menos.
