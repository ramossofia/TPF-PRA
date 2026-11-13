# Estado de la Parte A (avance 2)

Ver también: documento de traspaso original (secciones 0–6) y `resultados/tabla_completa_resultados.md`, `resultados/tablas.md`, `resultados/extra.md`.

## Hecho (medido, 24 corridas en resultados/resultados.jsonl)
G1 base s0-2; G2 solo_odom, odom_perfecta s0-1, ruido_rango_0.03 s0-1, ruido_rango_0.10 s0-1, odom_ruidosa s0-1;
G3 vainilla_N30 s0-1, sin_matching s0-1, sin_templado s0-1, actualiza_cada_scan s0;
G4 res_0.10 s0-1, res_0.20 s0-1, res_0.025 s0.
Scripts nuevos: run_extra.py, seleccion_mapa.py (NO ejecutado), analisis_extra.py (ejecutado: Q3, Q5 parcial, Q7, A* multi; sens/figuras sin datos G7).
run_all.py ya modificado: G7/G8 usan 1 semilla.

## Falta
1. `python3 run_all.py` (reanudable). Pendiente: G4 res_0.20_sigma0.20; G5 velocidad_x2,x3,x5,x8 (s0,s1); G6 revisita_deriva0.02/0.05 con y sin vainilla (s0,s1); G7 sensibilidad (s0); G8 num_particles 5,10,60,100 y map_beam_step 2,3 (s0).
   Un proceso en segundo plano se murió dos veces: lanzar con `setsid nohup python3 -u run_all.py > log 2>&1 < /dev/null &` y revisar con `ps`; un comando de shell no puede durar >300 s.
2. `python3 run_extra.py` (semillas 3-7 de base) y luego `python3 seleccion_mapa.py`.
3. `python3 analizar.py` y `python3 analisis_extra.py`.
4. Elegir mapa final sin verdad de terreno y reexportar: `python3 exportar_mapa.py --desde-grilla grillas/base_sK.npz`.
5. Informe (Markdown, español) con preguntas 1-7; README de tpf_slam (reproducción offline); probar launch en ROS 2 (no se pudo).
