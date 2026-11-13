# Resultados del punto 1.7 (bag_sim_2, 5 semillas por fila)


## Pregunta 1: sigma del campo (pose inicial exacta)

Resto de los parametros por defecto.

| sigma (m) | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 0.05 | 7.0 | 13.4 | 0/5 | 0.0 | 0/5 | 7.5 | 1.0 |
| 0.1 | 6.4 | 11.6 | 0/5 | 0.0 | 0/5 | 7.1 | 1.0 |
| 0.2 | 7.6 | 11.6 | 0/5 | 0.0 | 0/5 | 7.5 | 0.9 |
| 0.5 | 10.7 | 13.7 | 0/5 | 0.0 | 0/5 | 10.0 | 0.9 |
| 1.0 | 15.2 | 23.1 | 0/5 | 0.4 | 0/5 | 12.0 | 0.9 |
| 2.0 | 18.8 | 32.0 | 0/5 | 0.0 | 0/5 | 13.1 | 0.9 |

## Pregunta 1: sigma del campo (pose inicial con error de 50 cm y 20 grados)

Resto de los parametros por defecto.

| sigma (m) | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 0.05 | 9.0 | 20.3 | 0/5 | 0.0 | 0/5 | 7.7 | 1.0 |
| 0.1 | 6.7 | 11.4 | 0/5 | 0.0 | 0/5 | 6.6 | 1.0 |
| 0.2 | 7.5 | 12.1 | 0/5 | 0.0 | 0/5 | 7.1 | 0.9 |
| 0.5 | 10.5 | 13.0 | 0/5 | 0.0 | 0/5 | 9.7 | 0.9 |
| 1.0 | 15.5 | 22.6 | 0/5 | 0.1 | 0/5 | 12.0 | 0.9 |
| 2.0 | 20.4 | 32.4 | 0/5 | 0.4 | 0/5 | 13.6 | 0.9 |

## Pregunta 2: dispersion inicial con 100 particulas

Pose inicial con error de 50 cm y 20 grados. Dispersion en theta proporcional (20 grados cada 0.5 m).

| desvio inicial xy (m) | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 0.05 | 17.5 | 49.7 | 0/5 | 12.4 | 0/5 | 3.9 | 0.1 |
| 0.1 | 16.8 | 49.3 | 0/5 | 11.6 | 0/5 | 4.8 | 0.1 |
| 0.25 | 13.3 | 34.8 | 0/5 | 3.5 | 0/5 | 6.9 | 0.1 |
| 0.5 | 11.4 | 24.9 | 0/5 | 6.1 | 0/5 | 7.0 | 0.1 |
| 1.0 | 32.9 | 51.1 | 1/5 | 3.3 | 1/5 | 10.7 | 0.1 |
| 2.0 | 101.4 | 209.7 | 1/5 | 17.6 | 1/5 | 35.0 | 0.1 |

## Pregunta 2: dispersion inicial con 1000 particulas

Pose inicial con error de 50 cm y 20 grados. Dispersion en theta proporcional (20 grados cada 0.5 m).

| desvio inicial xy (m) | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 0.05 | 16.3 | 50.0 | 0/5 | 11.7 | 0/5 | 4.1 | 0.9 |
| 0.1 | 15.9 | 49.6 | 0/5 | 7.2 | 0/5 | 5.0 | 0.9 |
| 0.25 | 9.6 | 20.5 | 0/5 | 0.0 | 0/5 | 6.1 | 0.9 |
| 0.5 | 7.5 | 12.1 | 0/5 | 0.0 | 0/5 | 7.1 | 0.9 |
| 1.0 | 8.2 | 12.8 | 0/5 | 0.0 | 0/5 | 10.0 | 0.9 |
| 2.0 | 82.2 | 123.8 | 1/5 | 4.4 | 1/5 | 28.5 | 0.9 |

## Pregunta 3: cantidad de particulas

Pose inicial con error de 50 cm y 20 grados, dispersion inicial 0.5 m / 20 grados.

| particulas | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 5 | 118.9 | 236.6 | 2/5 | 60.5 | 3/5 | 10.5 | 0.0 |
| 10 | 21.4 | 41.3 | 0/5 | 10.8 | 0/5 | 5.5 | 0.1 |
| 25 | 23.4 | 56.4 | 0/5 | 22.6 | 0/5 | 8.4 | 0.1 |
| 50 | 13.4 | 30.1 | 0/5 | 7.0 | 0/5 | 7.4 | 0.1 |
| 100 | 11.4 | 24.9 | 0/5 | 6.1 | 0/5 | 7.0 | 0.1 |
| 250 | 10.6 | 22.6 | 0/5 | 3.9 | 0/5 | 8.1 | 0.3 |
| 500 | 8.7 | 14.6 | 0/5 | 0.0 | 0/5 | 7.0 | 0.5 |
| 1000 | 7.5 | 12.1 | 0/5 | 0.0 | 0/5 | 7.1 | 1.0 |
| 2000 | 7.3 | 11.6 | 0/5 | 0.0 | 0/5 | 7.5 | 2.1 |

## Pregunta 3: cantidad de particulas, caso dificil

Pose inicial con error de 1 m y 40 grados, dispersion inicial 1 m / 40 grados (la nube tiene que cubrir un area 4 veces mayor).

| particulas | error medio (cm) | p95 (cm) | perdidas | convergencia (s) | no conv. | desvio nube (cm) | ms/scan |
|---|---|---|---|---|---|---|---|
| 25 | 71.6 | 120.2 | 1/5 | 5.0 | 3/5 | 19.3 | 0.1 |
| 50 | 37.9 | 77.7 | 0/5 | 25.8 | 1/5 | 15.6 | 0.1 |
| 100 | 50.3 | 83.8 | 1/5 | 24.6 | 1/5 | 16.3 | 0.1 |
| 250 | 34.3 | 77.0 | 0/5 | 27.3 | 1/5 | 17.0 | 0.3 |
| 500 | 13.4 | 34.3 | 0/5 | 8.0 | 0/5 | 12.2 | 0.5 |
| 1000 | 10.3 | 23.1 | 0/5 | 0.8 | 0/5 | 13.5 | 0.9 |
| 2000 | 9.8 | 22.8 | 0/5 | 0.3 | 0/5 | 13.5 | 2.0 |
| 4000 | 10.0 | 23.8 | 0/5 | 0.1 | 0/5 | 13.2 | 4.7 |
