# Tablas de resultados (generadas por analizar.py)


### G1 – configuración base (config/slam_sim.yaml)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |


### G2 – atribución de error (Q4)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| solo_odom | 1 | 248.6 | 1056.5 | 44.1 | 9.7 | 5.1 | 1152 | 76 | 12 |
| odom_perfecta | 2 | 4.3 ± 0.3 | 12.8 ± 1.8 | 0.1 ± 0.0 | 95.4 ± 0.0 | 98.8 ± 0.1 | 53 ± 2 | 14 ± 2 | 527 ± 15 |
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |
| ruido_rango_0.03 | 2 | 6.8 ± 0.9 | 15.8 ± 2.8 | 0.4 ± 0.1 | 91.9 ± 4.0 | 94.2 ± 2.7 | 190 ± 91 | 12 ± 2 | 549 ± 8 |
| ruido_rango_0.10 | 2 | 32.6 ± 4.8 | 130.0 ± 52.5 | 2.3 ± 0.0 | 68.8 ± 3.7 | 66.9 ± 4.9 | 668 ± 75 | 69 ± 5 | 549 ± 7 |
| odom_ruidosa | 2 | 3.6 ± 0.8 | 11.2 ± 0.3 | 0.1 ± 0.0 | 95.8 ± 0.0 | 98.5 ± 0.3 | 52 ± 2 | 11 ± 1 | 578 ± 3 |


### G3 – ablación de modificaciones

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |
| vainilla_N30 | 2 | 47.6 ± 22.3 | 85.0 ± 35.7 | 0.8 ± 0.0 | 79.7 ± 5.5 | 71.4 ± 5.9 | 414 ± 100 | 22 ± 4 | 500 ± 2 |
| sin_matching | 2 | 40.0 ± 8.5 | 88.5 ± 14.2 | 2.2 ± 0.2 | 61.9 ± 1.7 | 49.9 ± 1.5 | 682 ± 17 | 18 ± 2 | 502 ± 7 |
| sin_templado | 2 | 3.8 ± 0.2 | 10.2 ± 0.3 | 0.1 ± 0.0 | 88.1 ± 0.5 | 89.1 ± 0.4 | 134 ± 2 | 11 ± 1 | 505 ± 1 |
| actualiza_cada_scan | 1 | 3.3 | 14.9 | 0.1 | 93.7 | 98.2 | 86 | 14 | 468 |


### G4 – tamaño de grilla (Q6)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| res_0.025 | 1 | 4.6 | 12.3 | 0.1 | 94.2 | 86.7 | 47 | 47 | 2028 |
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |
| res_0.10 | 2 | 5.6 ± 0.4 | 14.4 ± 0.0 | 0.2 ± 0.0 | 91.2 ± 3.8 | 96.7 ± 2.4 | 201 ± 86 | 4 ± 0 | 184 ± 7 |
| res_0.20 | 2 | 8.9 ± 0.9 | 24.1 ± 1.5 | 0.4 ± 0.0 | 70.4 ± 1.6 | 98.5 ± 0.4 | 1092 ± 56 | 0 ± 0 | 86 ± 2 |


### G5 – velocidad (Q3)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |


### G6 – revisita con deriva extra (Q5)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |


### G7/G8 – sensibilidad una variable por vez (Q1, Q2) y cómputo (Q7)

| configuración | n | ATE medio (cm) | ATE max (cm) | yaw medio (°) | precisión (%) | recall muros (%) | celdas fantasma | blobs chicos | ms/update |
|---|---|---|---|---|---|---|---|---|---|
| base | 3 | 3.9 ± 0.4 | 9.5 ± 0.3 | 0.1 ± 0.0 | 91.2 ± 5.7 | 92.5 ± 5.7 | 99 ± 61 | 11 ± 0 | 423 ± 13 |
