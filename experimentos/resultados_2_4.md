# Resultados del punto 2.4 (bag_ekf_1, FOV 180 salvo que se indique)


## Pregunta 1: covarianza inicial (pose inicial exacta)

Desvio en theta proporcional (10 grados cada 0.5 m).

| desvio inicial xy (m) | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | desvio (cm) | NEES | descartadas |
|---|---|---|---|---|---|---|---|---|
| 0.01 | 4.2 | 13.5 | 47.6 | no | 0.0 | 6.5 | 1.14 | 74 |
| 0.05 | 4.3 | 13.5 | 47.6 | no | 0.0 | 6.5 | 1.17 | 73 |
| 0.2 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |
| 0.5 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |
| 1.0 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |
| 3.0 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |

## Pregunta 1: covarianza inicial (pose inicial con error de 50 cm y 15 grados)

Desvio en theta proporcional (10 grados cada 0.5 m).

| desvio inicial xy (m) | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | desvio (cm) | NEES | descartadas |
|---|---|---|---|---|---|---|---|---|
| 0.01 | 8.2 | 48.4 | 50.2 | no | 19.2 | 6.5 | 1.18 | 709 |
| 0.05 | 7.9 | 44.7 | 52.4 | no | 19.2 | 6.6 | 1.18 | 702 |
| 0.2 | 7.8 | 43.2 | 50.3 | no | 19.2 | 6.6 | 1.18 | 701 |
| 0.5 | 7.6 | 41.7 | 67.0 | no | 19.8 | 6.5 | 1.18 | 221 |
| 1.0 | 7.9 | 44.3 | 67.1 | no | 19.8 | 6.5 | 1.18 | 189 |
| 3.0 | 8.0 | 45.5 | 67.2 | no | 19.8 | 6.5 | 1.18 | 188 |

## Pregunta 1: covarianza inicial (pose inicial con error de 1.5 m y 30 grados)

Desvio en theta proporcional (10 grados cada 0.5 m).

| desvio inicial xy (m) | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | desvio (cm) | NEES | descartadas |
|---|---|---|---|---|---|---|---|---|
| 0.01 | 19.9 | 149.4 | 201.1 | no | 25.6 | 6.6 | 1.19 | 1049 |
| 0.05 | 20.0 | 150.2 | 201.1 | no | 25.6 | 6.8 | 1.19 | 1000 |
| 0.2 | 18.2 | 130.7 | 201.1 | no | 25.6 | 6.7 | 1.19 | 895 |
| 0.5 | 15.1 | 89.5 | 201.1 | no | 25.6 | 6.7 | 1.19 | 807 |
| 1.0 | 14.9 | 88.6 | 201.1 | no | 25.6 | 6.7 | 1.19 | 718 |
| 3.0 | 14.8 | 87.8 | 201.1 | no | 25.6 | 6.7 | 1.19 | 723 |

## Pregunta 2: ruido del modelo de movimiento Q = diag(q, q, q)

Pose inicial exacta. La consigna usa q = 0.02.

| q | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | desvio (cm) | NEES | descartadas |
|---|---|---|---|---|---|---|---|---|
| 1e-05 | 2.3 | 5.5 | 16.7 | no | 0.0 | 1.3 | 4.44 | 130 |
| 0.0001 | 1.8 | 4.5 | 16.7 | no | 0.0 | 2.2 | 1.09 | 109 |
| 0.001 | 2.9 | 8.5 | 24.1 | no | 0.0 | 3.6 | 1.02 | 86 |
| 0.005 | 3.7 | 12.0 | 30.8 | no | 0.0 | 4.9 | 1.10 | 74 |
| 0.02 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |
| 0.1 | 4.8 | 14.7 | 74.3 | no | 0.0 | 9.5 | 1.23 | 73 |
| 0.5 | 5.0 | 16.1 | 86.9 | no | 0.0 | 15.2 | 1.23 | 73 |

## Pregunta 3: campo de vision (FOV) del sensor de landmarks

Pose inicial exacta.

| FOV (grados) | error medio (cm) | p95 (cm) | max (cm) | perdido | convergencia (s) | desvio (cm) | NEES | descartadas |
|---|---|---|---|---|---|---|---|---|
| 30 | 13.6 | 53.7 | 94.7 | no | 0.0 | 53.9 | 0.28 | 16 |
| 60 | 7.1 | 27.0 | 75.9 | no | 0.0 | 35.1 | 0.56 | 20 |
| 90 | 5.8 | 19.0 | 66.4 | no | 0.0 | 27.3 | 0.57 | 30 |
| 120 | 6.1 | 20.1 | 56.3 | no | 4.1 | 15.0 | 1.20 | 37 |
| 180 | 4.3 | 13.8 | 47.6 | no | 0.0 | 6.5 | 1.18 | 73 |
| 270 | 2.9 | 8.1 | 29.5 | no | 0.0 | 3.4 | 1.25 | 105 |
| 360 | 2.3 | 6.4 | 12.7 | no | 0.0 | 2.5 | 1.20 | 119 |

## Pregunta 5: error segun la cantidad de landmarks visibles (FOV 180)

| landmarks visibles | % del tiempo | error medio (cm) | p95 (cm) | desvio medio (cm) |
|---|---|---|---|---|
| 0 | 1 | 6.6 | 9.4 | 36.0 |
| 1 | 8 | 5.4 | 14.6 | 25.6 |
| 2 a 3 | 33 | 4.8 | 14.5 | 6.3 |
| 4 a 6 | 42 | 4.2 | 14.1 | 4.1 |
| 7 o mas | 16 | 2.8 | 10.5 | 1.5 |

Tramos de al menos 2 s con menos de 2 landmarks visibles:

| desde (s) | hasta (s) | zona (x, y) real | error max (cm) | desvio max (cm) |
|---|---|---|---|---|
| 168.0 | 172.8 | (0.2, 10.0) | 9.4 | 49.8 |
| 175.4 | 178.8 | (1.2, 9.9) | 22.8 | 51.5 |
