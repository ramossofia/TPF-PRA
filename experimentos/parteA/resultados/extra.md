# Análisis adicionales (generado por analisis_extra.py)

## Q3 – error en giros vs tramos rectos (robot a velocidad nominal)

```json
{
 "n_tramos_giro": 23,
 "n_tramos_recto": 98,
 "odom_err_trasl_cm_giro": 1.4072435466403121,
 "odom_err_trasl_cm_recto": 1.4891175512895725,
 "odom_err_yaw_deg_giro": 1.6336380404333355,
 "odom_err_yaw_deg_recto": 0.5747088704312887,
 "slam_base_err_cm_giro": 4.444940476190476,
 "slam_base_err_cm_recto": 3.740347648261759
}
```

## Q5 – revisitas detectadas con la trayectoria verdadera (|Δ|<0,5 m, >20 s después, robot en movimiento)

63.4–67.9 s, 78.9–97.4 s, 186.9–187.9 s

### Revisita: error y localización de fantasmas

```json
{
 "tabla": [
  {
   "config": "base",
   "seed": 0,
   "ate_cm": 4.013725957776459,
   "err_final_cm": 3.7600000000000002,
   "precision": 95.41984732824427,
   "recall": 98.12206572769952,
   "fantasmas": 54,
   "err_ini_ventana0_cm": 5.2,
   "err_fin_ventana0_cm": 4.256666666666667,
   "err_ini_ventana1_cm": 5.693333333333333,
   "err_fin_ventana1_cm": 2.9766666666666666
  }
 ],
 "fantasmas": [
  {
   "config": "base",
   "fantasmas": 54,
   "fantasmas_a_menos_de_2m_de_la_revisita": 0,
   "fantasmas_a_mas_de_2m": 54
  }
 ]
}
```

## Q7 – cómputo (base)

```json
{
 "q7_perfil_base_pct": {
  "motion_update": 0.011393775361078693,
  "_local_field": 11.605711480932934,
  "_hill_climb": 3.383088007817096,
  "maybe_resample": 0.025207599830916763,
  "integrate_scan": 84.97459913605799
 },
 "q7_base": {
  "ms_por_update": [
   423.2748183337125,
   12.53077706338648,
   3
  ],
  "tiempo_total_s": [
   93.14880704879761,
   2.761261930142536,
   3
  ],
  "duracion_bag_s": 199.0,
  "factor_tiempo_real": 0.4680844575316463,
  "mem_grillas_MB": 43.2,
  "rss_pico_MB": 228.18359375,
  "n_updates": 220
 }
}
```

## 3.3 – A* (100 pares, radio inflado 0,30 m) sobre mapas de distintas configuraciones

| mapa | res | celdas_libres_inflado | componentes | tasa_exito_pct | largo_ruta_sobre_recta_medio | despeje_minimo_real_m_medio | rutas_con_choque_real | t_plan_ms_medio | navegable_ref_recuperado_pct | navegable_slam_fuera_de_ref_pct |
|---|---|---|---|---|---|---|---|---|---|---|
| base_s0 | 0.05 | 55465 | 1 | 100 | 1.08 | 0.61 | 9 | 30.8 | 96.7 | 1.42 |
| base_s1 | 0.05 | 55509 | 1 | 100 | 1.07 | 0.624 | 11 | 29.7 | 96.6 | 1.43 |
| base_s2 | 0.05 | 55418 | 1 | 100 | 1.08 | 0.603 | 15 | 33 | 96.4 | 1.45 |
| res_0.025_s0 | 0.025 | 219110 | 1 | 100 | 1.07 | 0.59 | 11 | 134 | 95.8 | 1.16 |
| res_0.10_s0 | 0.1 | 14001 | 1 | 100 | 1.07 | 0.661 | 9 | 6.61 | 96.7 | 1.72 |
| res_0.10_s1 | 0.1 | 14026 | 1 | 100 | 1.09 | 0.633 | 9 | 6.17 | 97.2 | 1.82 |
| res_0.20_s0 | 0.2 | 3410 | 1 | 100 | 1.08 | 0.606 | 14 | 1.72 | 94.8 | 1.9 |
| res_0.20_s1 | 0.2 | 3413 | 1 | 100 | 1.07 | 0.64 | 6 | 1.57 | 94.5 | 1.63 |
| vainilla_N30_s0 | 0.05 | 54087 | 2 | 100 | 1.06 | 0.515 | 35 | 27.6 | 94.7 | 6.72 |
| sin_matching_s0 | 0.05 | 54378 | 1 | 100 | 1.1 | 0.473 | 31 | 29.3 | 95 | 6.34 |
| solo_odom_s0 | 0.05 | 68484 | 3 | 100 | 1.08 | 0.272 | 66 | 31.4 | 86.8 | 13.8 |
