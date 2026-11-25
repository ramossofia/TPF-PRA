# Misiones en el robot real, 20/11

- `mision*.jsonl`: log de cada corrida de `mision_real.launch.py` (eventos de la máquina de estados). Los
  vacíos son corridas que no llegaron a arrancar.
- `resumen.md`: tabla por corrida (duración, conos alcanzados, pausas de cámara, `/scan`, recorrido).
- `bags_resumen.json`: lo que sale de los bags (frecuencia y cortes del `/scan`, distancia recorrida según
  `/amcl_pose`, estados de `tpf_nav`).
- `trayectorias.png`: trayectoria estimada sobre `mapa_aula_v2_limpio` en las corridas con bag que llegaron
  a un cono. Copia en `informe/figuras/parteC/trayectorias_real.png`.

Regenerar (desde la raíz del repo; sin ROS, necesita numpy, matplotlib, pyyaml y pillow para la figura):
```bash
python3 resultados_experimentos/parteC/real/resumen_real.py              # solo logs (+ bags_resumen.json)
python3 resultados_experimentos/parteC/real/resumen_real.py <carpeta_bags>   # relee los bags
```
Los bags (`mision_bag_3` … `mision_bag_10`, `mision_bag_red2_4` … `_7`, sin imágenes) no están en el repo.
La correspondencia log ↔ bag está en `CORRIDAS`, dentro del script (`mision8` ↔ `mision_bag_7`).
Contexto de cada corrida: `tpf_conos/docs/notas_lab.md`, "Día 3".
