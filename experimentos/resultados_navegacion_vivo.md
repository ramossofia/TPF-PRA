
## Navegacion en vivo usando /particle_odom (filtro de particulas, modelo de movimiento diferencial anterior, reemplazado)

| objetivo | resultado | error real a la meta (cm) | distancia minima a pared (m) | error de la pose usada: medio (cm) | maximo (cm) | duracion |
|---|---|---|---|---|---|---|
| (2.5, -1.8) | llego | 23 | 0.87 | 7 | 9 | 16 s, 2.9 m |
| (3.0, -3.5) | llego | 21 | 1.35 | 9 | 12 | 10 s, 1.8 m |
| (-1.1, -2.4) | llego | 16 | 1.19 | 6 | 12 | 23 s, 4.0 m |
| (1.5, 2.9) | llego | 26 | 0.96 | 9 | 12 | 33 s, 5.8 m |
| (-2.5, 5.9) | llego | 23 | 0.34 | 7 | 12 | 34 s, 6.0 m |
| (0.0, 0.0) | llego | 23 | 0.41 | 12 | 18 | 38 s, 6.2 m |

## Navegacion en vivo usando /calc_odom (odometria cruda)

| objetivo | resultado | error real a la meta (cm) | distancia minima a pared (m) | error de la pose usada: medio (cm) | maximo (cm) | duracion |
|---|---|---|---|---|---|---|
| (2.5, -1.8) | creyo llegar (no llego) | 607 | 0.50 | 252 | 593 | 23 s, 3.7 m |
| (3.0, -3.5) | creyo llegar (no llego) | 757 | 0.05 | 684 | 748 | 9 s, 0.5 m |
| (-1.1, -2.4) | creyo llegar (no llego) | 358 | 0.05 | 574 | 748 | 23 s, 0.2 m |
| (1.5, 2.9) | creyo llegar (no llego) | 599 | 0.05 | 419 | 584 | 31 s, 0.1 m |
| (-2.5, 5.9) | creyo llegar (no llego) | 604 | 0.05 | 471 | 589 | 33 s, 0.1 m |
| (0.0, 0.0) | creyo llegar (no llego) | 562 | 0.05 | 329 | 591 | 35 s, 5.9 m |

## Navegacion en vivo usando /ekf_odom (EKF)

| objetivo | resultado | error real a la meta (cm) | distancia minima a pared (m) | error de la pose usada: medio (cm) | maximo (cm) | duracion |
|---|---|---|---|---|---|---|
| (2.5, -1.8) | llego | 12 | 0.83 | 5 | 21 | 16 s, 3.0 m |
| (3.0, -3.5) | llego | 15 | 1.25 | 4 | 10 | 9 s, 1.7 m |
| (-1.1, -2.4) | llego | 12 | 1.15 | 4 | 13 | 25 s, 4.1 m |
| (1.5, 2.9) | llego | 15 | 0.97 | 16 | 131 | 35 s, 6.0 m |
| (-2.5, 5.9) | llego | 32 | 0.27 | 9 | 25 | 35 s, 6.0 m |
| (0.0, 0.0) | llego | 9 | 0.30 | 9 | 33 | 39 s, 6.2 m |

## Navegacion en vivo usando /particle_odom (filtro de particulas, modelo holonomico)

| objetivo | resultado | error real a la meta (cm) | distancia minima a pared (m) | error de la pose usada: medio (cm) | maximo (cm) | duracion |
|---|---|---|---|---|---|---|
| (2.5, -1.8) | llego | 21 | 0.83 | 9 | 14 | 16 s, 2.9 m |
| (3.0, -3.5) | llego | 20 | 1.35 | 9 | 10 | 9 s, 1.7 m |
| (-1.1, -2.4) | llego | 16 | 1.22 | 8 | 11 | 24 s, 4.0 m |
| (1.5, 2.9) | llego | 23 | 1.01 | 10 | 11 | 33 s, 5.9 m |
| (-2.5, 5.9) | llego | 22 | 0.35 | 8 | 13 | 34 s, 6.0 m |
| (0.0, 0.0) | llego | 20 | 0.40 | 9 | 12 | 38 s, 6.2 m |
