# Pruebas offline de navegacion (15 pares inicio/meta al azar, semilla 0)


## Planner: original vs inflado (robot_radius)

El robot mide ~0.21 m de radio (chasis + ruedas): un camino a menos de eso de una pared implica choque.

| robot_radius (m) | caminos encontrados | distancia minima a pared: media (m) | peor caso (m) | caminos a < 0.21 m (choque) | largo relativo | tiempo (s) |
|---|---|---|---|---|---|---|
| 0.0 (original) | 15/15 | 0.44 | 0.05 | 7 | 1.000 | 0.24 |
| 0.2 | 15/15 | 0.49 | 0.18 | 4 | 1.006 | 0.38 |
| 0.25 | 15/15 | 0.51 | 0.21 | 0 | 1.007 | 0.39 |
| 0.3 | 15/15 | 0.54 | 0.30 | 0 | 1.010 | 0.40 |
| 0.35 | 15/15 | 0.56 | 0.35 | 0 | 1.011 | 0.40 |
| 0.4 | 15/15 | 0.59 | 0.38 | 0 | 1.015 | 0.41 |

## Pure pursuit: codigo del TP2 vs arreglos

Simulacion cinematica con pose perfecta (aisla el controlador del filtro). Orientacion inicial al azar. Por defecto: lookahead 0.3 m, velocidad 0.2 m/s, tolerancia 0.15 m.

| version | llego | tiempo medio (s) | error final medio (cm) | desvio max. del camino (cm) | distancia minima a pared (m) |
|---|---|---|---|---|---|
| TP2 original | 10/15 | 83.5 | 14.4 | 1122.3 | 0.00 |
| con giro en el lugar + camino densificado | 15/15 | 39.5 | 14.6 | 12.2 | 0.25 |

## Pure pursuit: lookahead_distance

Simulacion cinematica con pose perfecta (aisla el controlador del filtro). Orientacion inicial al azar. Por defecto: lookahead 0.3 m, velocidad 0.2 m/s, tolerancia 0.15 m.

| lookahead (m) | llego | tiempo medio (s) | error final medio (cm) | desvio max. del camino (cm) | distancia minima a pared (m) |
|---|---|---|---|---|---|
| 0.15 | 15/15 | 39.5 | 14.4 | 10.0 | 0.28 |
| 0.3 | 15/15 | 39.5 | 14.6 | 12.2 | 0.25 |
| 0.5 | 15/15 | 39.6 | 14.6 | 16.6 | 0.18 |
| 0.8 | 15/15 | 39.7 | 14.6 | 24.0 | 0.05 |
| 1.2 | 15/15 | 39.8 | 14.5 | 34.6 | 0.00 |

## Pure pursuit: target_speed

Simulacion cinematica con pose perfecta (aisla el controlador del filtro). Orientacion inicial al azar. Por defecto: lookahead 0.3 m, velocidad 0.2 m/s, tolerancia 0.15 m. OJO: la simulacion cinematica no modela la dinamica (en Gazebo el robot volco a 0.5 m/s, y a mas velocidad crece el error de /calc_odom).

| velocidad (m/s) | llego | tiempo medio (s) | error final medio (cm) | desvio max. del camino (cm) | distancia minima a pared (m) |
|---|---|---|---|---|---|
| 0.1 | 15/15 | 77.9 | 14.8 | 12.2 | 0.25 |
| 0.2 | 15/15 | 39.5 | 14.6 | 12.2 | 0.25 |
| 0.3 | 15/15 | 26.7 | 14.3 | 12.2 | 0.25 |
| 0.5 | 15/15 | 16.5 | 13.7 | 12.3 | 0.27 |

## Pure pursuit: goal_tolerance

Simulacion cinematica con pose perfecta (aisla el controlador del filtro). Orientacion inicial al azar. Por defecto: lookahead 0.3 m, velocidad 0.2 m/s, tolerancia 0.15 m.

| tolerancia (m) | llego | tiempo medio (s) | error final medio (cm) | desvio max. del camino (cm) | distancia minima a pared (m) |
|---|---|---|---|---|---|
| 0.02 | 15/15 | 40.2 | 1.6 | 12.2 | 0.25 |
| 0.05 | 15/15 | 40.0 | 4.6 | 12.2 | 0.25 |
| 0.15 | 15/15 | 39.5 | 14.6 | 12.2 | 0.25 |
| 0.3 | 15/15 | 38.8 | 29.6 | 12.2 | 0.25 |
