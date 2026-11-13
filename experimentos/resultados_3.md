# Resultados de la seccion 3 (rosbag2_2026_09_07-08_51_02, 3 semillas por fila)

Sin pose verdadera. Cierre = distancia entre la pose final y la inicial (el robot vuelve cerca del inicio). Ajuste al mapa = fraccion de puntos del LIDAR que caen sobre una pared del mapa con la pose estimada.


## Referencia: odometria cruda

Cierre 17.85 m, ajuste al mapa 28%.

## Configuracion de la simulacion (sin cambios)

| configuracion | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| por defecto | 0.93 | 98% | 95% | 8 | 25 |

## Sigma del campo de verosimilitud

| sigma (m) | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| 0.05 | 0.86 | 99% | 97% | 5 | 23 |
| 0.1 | 0.89 | 99% | 97% | 6 | 21 |
| 0.2 | 0.93 | 98% | 95% | 8 | 25 |
| 0.35 | 0.95 | 96% | 89% | 10 | 30 |
| 0.5 | 0.92 | 91% | 78% | 13 | 34 |
| 1.0 | 0.80 | 72% | 47% | 19 | 50 |

## Cantidad de particulas

| particulas | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| 50 | 0.94 | 96% | 90% | 7 | 23 |
| 100 | 0.93 | 97% | 93% | 7 | 24 |
| 250 | 0.93 | 98% | 94% | 8 | 23 |
| 500 | 0.93 | 98% | 95% | 8 | 24 |
| 1000 | 0.93 | 98% | 95% | 8 | 25 |
| 2000 | 0.92 | 98% | 95% | 8 | 24 |

## Ruido de movimiento (alpha del TP2 x escala)

| escala | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| x0.1 | 16.84 | 36% | 3% | 21 | 121 |
| x0.25 | 3.12 | 70% | 38% | 7 | 26 |
| x1 | 0.93 | 98% | 95% | 8 | 25 |
| x4 | 0.89 | 99% | 97% | 10 | 25 |

## Templado del sensor

| likelihood_exponent | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| 0.02 | 0.94 | 95% | 86% | 12 | 45 |
| 0.05 | 0.93 | 98% | 95% | 8 | 25 |
| 0.2 | 0.88 | 99% | 98% | 5 | 13 |
| 1.0 | 0.85 | 99% | 98% | 3 | 6 |

## Pose inicial marcada con error (dispersion inicial 0.5 m y 20 grados)

| pose inicial (x, y, theta) | cierre (m) | ajuste al mapa | ajuste, peor 10% | desvio nube (cm) | desvio max (cm) |
|---|---|---|---|---|---|
| (0.3, -0.3, 10 grados) | 0.94 | 98% | 95% | 8 | 24 |
| (0.5, 0.5, 20 grados) | 0.92 | 98% | 94% | 8 | 25 |
| (1.0, 0.0, 30 grados) | 0.93 | 97% | 88% | 8 | 31 |
