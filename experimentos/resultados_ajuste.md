# Ajuste de parametros del filtro (bag_sim_2, 4 semillas por fila)

## Error de la odometria cruda (/calc_odom) contra la verdad (/odom), tramos de ~1 s

| medida | valor |
|---|---|
| recorrido real | 27.1 m, 578 grados de giro |
| error de traslacion por tramo (media) | 8% del avance |
| error de rotacion por tramo (media) | 16% del giro |
| deriva acumulada al final | 10.57 m, 90 grados |

## Ruido de movimiento (alpha x escala) y templado del sensor (likelihood_exponent)

alpha x1 = valores del modelo holonomico del TP2 (0.23, 0.0012, 0.0044, 0.43, 0.033, 0.6383).

| configuracion | init exacta: error medio (cm) | p95 (cm) | perdidas | desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |
|---|---|---|---|---|---|---|---|---|
| alpha x0.25, exponente 1.0 | 8.6 | 17.5 | 0/4 | 1.7 | 8.6 | 15.3 | 0/4 | 1.0 |
| alpha x0.25, exponente 0.5 | 8.8 | 16.8 | 0/4 | 2.2 | 8.9 | 15.7 | 0/4 | 1.0 |
| alpha x0.25, exponente 0.2 | 8.6 | 15.4 | 0/4 | 3.5 | 9.1 | 15.7 | 0/4 | 1.1 |
| alpha x0.25, exponente 0.1 | 8.7 | 13.2 | 0/4 | 4.8 | 8.9 | 14.6 | 0/4 | 0.9 |
| alpha x0.25, exponente 0.05 | 9.2 | 13.3 | 0/4 | 6.8 | 8.6 | 13.4 | 0/4 | 0.9 |
| alpha x0.25, exponente 0.02 | 9.1 | 15.7 | 0/4 | 10.7 | 14.4 | 35.3 | 0/4 | 0.9 |
| alpha x0.5, exponente 1.0 | 8.2 | 17.4 | 0/4 | 1.9 | 8.1 | 15.3 | 0/4 | 0.9 |
| alpha x0.5, exponente 0.5 | 8.1 | 16.4 | 0/4 | 2.4 | 8.2 | 15.2 | 0/4 | 1.0 |
| alpha x0.5, exponente 0.2 | 8.0 | 14.5 | 0/4 | 3.8 | 8.3 | 14.9 | 0/4 | 1.0 |
| alpha x0.5, exponente 0.1 | 8.0 | 13.0 | 0/4 | 5.1 | 8.2 | 14.1 | 0/4 | 1.0 |
| alpha x0.5, exponente 0.05 | 8.2 | 11.8 | 0/4 | 7.2 | 7.9 | 13.0 | 0/4 | 1.0 |
| alpha x0.5, exponente 0.02 | 8.0 | 14.4 | 0/4 | 11.3 | 13.1 | 35.3 | 0/4 | 1.0 |
| alpha x1, exponente 1.0 | 7.8 | 17.3 | 0/4 | 2.1 | 7.7 | 15.3 | 0/4 | 1.0 |
| alpha x1, exponente 0.5 | 7.7 | 16.3 | 0/4 | 2.7 | 7.8 | 15.2 | 0/4 | 1.1 |
| alpha x1, exponente 0.2 | 7.5 | 14.0 | 0/4 | 4.1 | 8.0 | 14.7 | 0/4 | 1.1 |
| alpha x1, exponente 0.1 | 7.5 | 12.2 | 0/4 | 5.5 | 7.7 | 13.4 | 0/4 | 1.1 |
| alpha x1, exponente 0.05 | 7.8 | 11.7 | 0/4 | 7.6 | 7.5 | 12.6 | 0/4 | 1.1 |
| alpha x1, exponente 0.02 | 7.4 | 13.1 | 0/4 | 11.9 | 12.8 | 35.3 | 0/4 | 1.2 |
| alpha x2, exponente 1.0 | 7.7 | 17.2 | 0/4 | 2.3 | 7.7 | 15.3 | 0/4 | 1.1 |
| alpha x2, exponente 0.5 | 7.6 | 16.2 | 0/4 | 3.0 | 7.7 | 15.2 | 0/4 | 1.1 |
| alpha x2, exponente 0.2 | 7.4 | 13.7 | 0/4 | 4.4 | 7.8 | 14.6 | 0/4 | 1.1 |
| alpha x2, exponente 0.1 | 7.3 | 11.9 | 0/4 | 5.8 | 7.6 | 13.3 | 0/4 | 1.1 |
| alpha x2, exponente 0.05 | 7.7 | 11.9 | 0/4 | 8.2 | 7.5 | 12.0 | 0/4 | 1.1 |
| alpha x2, exponente 0.02 | 7.3 | 12.4 | 0/4 | 12.6 | 12.8 | 35.3 | 0/4 | 1.1 |
| alpha x4, exponente 1.0 | 7.7 | 17.1 | 0/4 | 2.5 | 7.6 | 15.3 | 0/4 | 1.1 |
| alpha x4, exponente 0.5 | 7.6 | 16.0 | 0/4 | 3.2 | 7.6 | 15.2 | 0/4 | 1.1 |
| alpha x4, exponente 0.2 | 7.4 | 13.2 | 0/4 | 4.9 | 7.9 | 14.6 | 0/4 | 1.1 |
| alpha x4, exponente 0.1 | 7.4 | 11.7 | 0/4 | 6.4 | 7.7 | 13.2 | 0/4 | 1.1 |
| alpha x4, exponente 0.05 | 7.5 | 11.2 | 0/4 | 8.7 | 7.5 | 11.9 | 0/4 | 1.1 |
| alpha x4, exponente 0.02 | 7.2 | 11.5 | 0/4 | 13.5 | 12.6 | 35.3 | 0/4 | 1.1 |

## Ruido traslacional por giro (alpha7, termino del modelo de clase)

Se suma alpha7 * dtheta^2 a las varianzas de x e y. Elegido: 0 (desactivado).

| alpha7 | init exacta: error medio (cm) | p95 (cm) | perdidas | desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |
|---|---|---|---|---|---|---|---|---|
| 0.0 | 7.8 | 11.7 | 0/4 | 7.6 | 7.5 | 12.6 | 0/4 | 1.1 |
| 0.001 | 7.7 | 11.8 | 0/4 | 7.6 | 7.5 | 12.3 | 0/4 | 1.1 |
| 0.01 | 7.6 | 11.6 | 0/4 | 7.7 | 7.4 | 12.1 | 0/4 | 1.1 |
| 0.05 | 7.4 | 11.7 | 0/4 | 7.8 | 7.2 | 12.0 | 0/4 | 1.1 |

## Rayos usados (beam_step)

El LIDAR da 1080 rayos; se usa 1 de cada beam_step. Elegido: 10.

| beam_step | init exacta: error medio (cm) | p95 (cm) | perdidas | desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |
|---|---|---|---|---|---|---|---|---|
| 1 (1080 rayos) | 7.8 | 16.0 | 0/4 | 2.7 | 7.7 | 15.3 | 0/4 | 14.9 |
| 3 (360 rayos) | 7.6 | 14.0 | 0/4 | 4.4 | 7.8 | 14.5 | 0/4 | 5.4 |
| 10 (108 rayos) | 7.8 | 11.7 | 0/4 | 7.6 | 7.5 | 12.6 | 0/4 | 1.4 |
| 30 (36 rayos) | 7.4 | 13.8 | 0/4 | 12.7 | 14.0 | 39.8 | 0/4 | 0.5 |
| 90 (12 rayos) | 8.8 | 15.8 | 0/4 | 15.6 | 16.8 | 47.7 | 0/4 | 0.3 |

## Probabilidad de lectura aleatoria (z_rand, con z_hit = 1 - z_rand)

Elegido: 0.1.

| z_rand | init exacta: error medio (cm) | p95 (cm) | perdidas | desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |
|---|---|---|---|---|---|---|---|---|
| 0.01 | 8.2 | 13.3 | 0/4 | 5.8 | 8.0 | 13.6 | 0/4 | 1.5 |
| 0.05 | 8.0 | 12.6 | 0/4 | 6.8 | 7.7 | 12.5 | 0/4 | 1.3 |
| 0.1 | 7.8 | 11.7 | 0/4 | 7.6 | 7.5 | 12.6 | 0/4 | 1.2 |
| 0.2 | 7.1 | 11.9 | 0/4 | 9.3 | 9.3 | 18.7 | 0/4 | 1.2 |
| 0.4 | 6.8 | 13.2 | 0/4 | 11.6 | 13.0 | 38.2 | 0/4 | 1.1 |

## Umbral de resampleo (se resamplea si N_eff < umbral * N)

1.0 equivale a resamplear en cada scan. Elegido: 0.5.

| resample_threshold | init exacta: error medio (cm) | p95 (cm) | perdidas | desvio nube (cm) | init con error: error medio (cm) | p95 (cm) | perdidas | ms/scan |
|---|---|---|---|---|---|---|---|---|
| 0.1 | 7.7 | 11.6 | 0/4 | 7.9 | 7.8 | 12.1 | 0/4 | 1.1 |
| 0.3 | 7.9 | 11.8 | 0/4 | 7.7 | 7.6 | 12.3 | 0/4 | 1.0 |
| 0.5 | 7.8 | 11.7 | 0/4 | 7.6 | 7.5 | 12.6 | 0/4 | 1.0 |
| 0.8 | 7.9 | 12.0 | 0/4 | 7.5 | 7.6 | 12.0 | 0/4 | 1.1 |
| 1.0 | 7.8 | 12.1 | 0/4 | 7.5 | 7.5 | 12.4 | 0/4 | 1.1 |
