# Corridas de la misión en el robot real (20/11)

Generado por `resumen_real.py`. Distancias de llegada = robot al cono **estimado** (en el aula no hay ground truth). Criterio de llegada: `OBJETIVO_ALCANZADO` de tpf_nav, `llegada_cerca` o `llegada_atasco` (ver `conos_real.yaml`).

| Corrida | Red / cámara | Bag | Dur. (s) | Conos alcanzados (t s, dist. m, criterio) | Pausas (cuadros/pausa) | Reintentos | Recorrido (m) | /scan Hz | Cortes >2 s (máx s) | Resultado |
|---|---|---|---|---|---|---|---|---|---|---|
| mision1 | mañana / bajo demanda | — | 114.4 | — | 4 (5.2) | 0 | — | — | — | cortada a mano sin llegar a un cono |
| mision2 | mañana / bajo demanda | — | 58.6 | 55.4, 0.622, OBJETIVO_ALCANZADO | 1 (7.0) | 0 | — | — | — | cono rojo alcanzado |
| mision3 | mañana / bajo demanda | mision_bag_3 | — | — | — | — | — | 7.61 | 0 (0.0) | no arranco (log vacio) |
| mision4 | mañana / bajo demanda | mision_bag_4 | 63.8 | — | 2 (6.0) | 0 | 0.76 | 6.58 | 2 (11.9) | cortada a mano sin llegar a un cono |
| mision5 | mañana / bajo demanda | mision_bag_5 | 185.0 | — | 8 (4.9) | 0 | 3.29 | 3.9 | 8 (28.6) | cortada a mano sin llegar a un cono |
| mision6 | mañana / bajo demanda | mision_bag_6 | — | — | — | — | — | 7.35 | 0 (0.0) | no arranco (log vacio) |
| mision7 | mañana / bajo demanda | — | — | — | — | — | — | — | — | no arranco (log vacio) |
| mision8 | mañana / bajo demanda | mision_bag_7 | 412.4 | — | 6 (3.7) | 8 | 11.49 | 5.7 | 8 (29.0) | cortada a mano sin llegar a un cono |
| mision9 | mañana / bajo demanda | mision_bag_9 | 192.8 | 189.6, 0.679, llegada_cerca | 8 (4.5) | 0 | 8.09 | 4.96 | 8 (25.5) | cono rojo alcanzado |
| mision10 | mañana / bajo demanda | mision_bag_10 | 252.2 | 249.0, 0.528, llegada_cerca | 7 (4.3) | 2 | 9.51 | 4.19 | 9 (25.4) | cono rojo alcanzado |
| mision_red2_1 | tarde / abierta | — | 187.04 | 183.6, 0.45, llegada_cerca | — | 2 | — | — | — | 1 cono(s) alcanzado(s); cortada a mano |
| mision_red2_2 | tarde / abierta | — | — | — | — | — | — | — | — | no arranco (log vacio) |
| mision_red2_3 | tarde / abierta | — | 69.67 | 46.2, 0.674, OBJETIVO_ALCANZADO; 66.2, 0.508, OBJETIVO_ALCANZADO | — | 0 | — | — | — | 2 cono(s) alcanzado(s); cortada a mano |
| mision_red2_4 | tarde / abierta | mision_bag_red2_4 | 58.67 | 23.6, 0.486, OBJETIVO_ALCANZADO; 50.2, 0.691, OBJETIVO_ALCANZADO | — | 0 | 6.34 | 7.51 | 0 (0.0) | 2 cono(s) alcanzado(s); cortada a mano |
| mision_red2_5 | tarde / abierta | mision_bag_red2_5 | 26.04 | — | — | 0 | 1.11 | 7.53 | 0 (0.0) | cortada a mano sin llegar a un cono |
| mision_red2_6 | tarde / abierta | mision_bag_red2_6 | 93.8 | 21.2, 0.468, OBJETIVO_ALCANZADO; 93.8, 0.534, llegada_atasco | — | 0 | 5.52 | 7.51 | 0 (0.0) | 2 cono(s) alcanzado(s); cortada a mano |
| mision_red2_7 | tarde / abierta | mision_bag_red2_7 | 176.67 | 75.0, 0.528, llegada_atasco; 168.2, 0.505, OBJETIVO_ALCANZADO | — | 0 | 8.68 | 7.52 | 0 (0.0) | 2 cono(s) alcanzado(s); cortada a mano |

- Corridas que arrancaron: 13 de 17; con al menos un cono alcanzado: 8.
- Mañana: 3 corridas con cono; tiempo hasta el primer cono 55–249 s (mediana 190 s).
- Mañana: `/scan` a 3.9–6.6 Hz en los bags con movimiento (sin la cámara: ~7,4–7,6 Hz).
- Tarde: 5 corridas con cono; tiempo hasta el primer cono 21–184 s (mediana 46 s).
- Tarde: `/scan` a 7.5–7.5 Hz en los bags con movimiento (sin la cámara: ~7,4–7,6 Hz).
