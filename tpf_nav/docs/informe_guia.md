# Guia para el informe y las 12 preguntas — Parte B

Este documento separa lo que se puede justificar por diseno de lo que requiere
una corrida real. No completar valores ni afirmar observaciones hasta ejecutar
la simulacion y guardar los CSV correspondientes.

## Desarrollo

### Metodo de localizacion elegido

Se implemento un filtro Monte Carlo de localizacion (MCL) sobre el mapa de
ocupacion exportado en la Parte A. La odometria propaga las particulas y el
LIDAR corrige sus pesos mediante un likelihood field. Se eligio porque la pose
del robot es no lineal, la incertidumbre puede ser multimodal y el metodo se
integra directamente con la inicializacion probabilistica de RViz.

### Cambios respecto del filtro base

- Inicializacion de particulas alrededor de `/initialpose`, utilizando la
  covarianza de `PoseWithCovarianceStamped`.
- Modelo de movimiento con ruido separado para desplazamientos y rotacion.
- Modelo de medicion likelihood-field, que compara extremos LIDAR con la
  distancia a obstaculos conocidos del mapa.
- Muestreo sistematico y remuestreo solo cuando el tamano efectivo de muestra
  cae por debajo del umbral.
- Desconocido se excluye del campo de likelihood, pero se considera bloqueado
  para planificar rutas seguras.
- Umbrales de incertidumbre para detener el robot y solicitar relocalizacion.

### Resultados que deben medirse

Registrar por corrida: timestamp, pose estimada, pose ground truth, error XY,
error angular, incertidumbre, N efectivo, tiempo de planificacion, estado,
velocidades, distancia minima frontal y resultado de llegada. Guardar CSV por
corrida y conservar configuracion YAML, mapa y semilla. No hay resultados
numericos incluidos porque el ZIP no contiene una corrida de Parte B.

## Preguntas de la catedra

### 1. ¿Que tan sensible a hiperparametros es el metodo elegido? ¿Por que?

MCL es sensible a la cantidad de particulas, al ruido del modelo odometrico, a
`sigma_hit`, a la frecuencia de actualizacion y a la covarianza inicial. Muy
pocas particulas pueden no representar la pose correcta; ruido demasiado bajo
hace que el filtro no cubra el error real y ruido demasiado alto dispersa la
distribucion. `sigma_hit` controla cuan estricta es la coincidencia entre los
extremos LIDAR y el mapa.

### 2. ¿Tuvieron que hacer tuning de parametros?

La configuracion inicial esta en `config/nav.yaml`, pero debe considerarse
provisional. Para responder con evidencia, variar un parametro por vez y
comparar error XY/yaw, tiempo de calculo, N efectivo, distancia minima a
obstaculos y tasa de llegada. Completar aqui los parametros probados y el
criterio que dio el mejor resultado despues de ejecutar corridas reales.

### 3. ¿Que tan importante es la estimacion inicial? ¿Que ocurre si es incorrecta?

Es importante porque el filtro implementado es local: distribuye particulas
alrededor de la pose indicada, no realiza una busqueda global por todo el mapa.
Si la pose real queda fuera del soporte de particulas, las mediciones pueden no
recuperar la hipotesis correcta y la localizacion puede divergir. En ese caso
se debe volver a publicar 2D Pose Estimate.

### 4. ¿Que sucede al desplazarse a una zona que no esta correctamente representada?

Las mediciones LIDAR dejan de coincidir con los obstaculos del mapa y la
correccion pierde capacidad discriminativa. Los pesos pueden volverse poco
informativos o concentrarse en una pose equivocada. La incertidumbre y el error
pueden crecer; el planificador, por seguridad, trata celdas desconocidas como
no transitables.

### 5. ¿Que fuente es mas importante: odometria o sensor? ¿Como cambia?

La odometria aporta continuidad y predice el movimiento entre scans, pero
acumula deriva. El LIDAR contra el mapa corrige esa deriva cuando observa
geometria distintiva y el mapa es correcto. En pasillos largos o entornos
geometricamente repetitivos el LIDAR puede ser ambiguo; durante movimientos
rapidos o con lecturas ruidosas, la prediccion odometrica y el modelo de ruido
cobran mas importancia.

### 6. ¿Como afecta la velocidad a la precision?

A mayor velocidad, el desplazamiento entre actualizaciones aumenta y la
aproximacion del movimiento puede ser menos precisa. Tambien puede haber
distorsion del scan si el robot se mueve durante su adquisicion, mas distancia
de frenado y menos margen para reaccionar. Se debe medir error y seguridad a
distintas velocidades, sin asumir una relacion numerica antes de probar.

### 7. ¿Que pasa si el mapa contiene errores? ¿Como se propagan?

El likelihood field puede atraer particulas hacia paredes mal ubicadas o
inexistentes. Un obstaculo omitido puede hacer que el filtro acepte poses
inconsistentes y que A* planifique una ruta peligrosa. Un mapa con zonas
desconocidas o paredes desplazadas reduce la calidad de localizacion y
planificacion; por eso la calidad del mapa de Parte A condiciona la Parte B.

### 8. ¿Como evaluaron cuantitativamente la localizacion? ¿Que metrica usaron?

No se debe afirmar una evaluacion hasta registrar ground truth. En simulacion,
usar RMSE de posicion XY:
`sqrt(mean((x_estimado-x_gt)^2 + (y_estimado-y_gt)^2))`, y error angular
circular medio/RMSE. Reportar tambien percentiles, no solo el promedio. Elegir
RMSE permite penalizar errores grandes y expresar el error en metros; el error
angular se informa en radianes o grados.

### 9. ¿Que pasa al aumentar/disminuir la frecuencia de actualizacion?

Actualizar mas frecuentemente puede reducir el desplazamiento no observado y
mejorar la respuesta, pero aumenta el costo computacional y puede procesar
scans muy similares. Actualizar menos reduce carga, pero deja acumular deriva
entre correcciones y puede retrasar la deteccion de obstaculos. Medir frecuencia
efectiva, latencia, error y uso de CPU para el entorno concreto.

### 10. ¿Funcionaria con un mapa generado por otro SLAM? ¿Condiciones?

Si. MCL no depende de que el mapa lo haya generado `tpf_slam`, siempre que se
convierta a `OccupancyGrid`, tenga resolucion/origen correctos, represente el
mismo entorno y use la misma convencion de frames. Tambien deben calibrarse
los extrinsecos del LIDAR y comprobar que el mapa no este rotado de una forma
que el nodo no soporte actualmente.

### 11. ¿Que diferencias observaron entre simulacion y robot real?

Pendiente de prueba en robot real. No inventar diferencias observadas. Como
hipotesis a contrastar: ruido y deslizamiento de ruedas, latencia, vibraciones,
calibracion del LIDAR, reflexiones, cambios del entorno y diferencias entre
el modelo de Gazebo y la plataforma fisica. Completar con evidencia real.

### 12. ¿Como afecta la calidad del mapa a la precision?

Un mapa consistente y bien alineado proporciona referencias geometricas
estables para el likelihood field y rutas transitables. Paredes omitidas,
duplicadas o desplazadas sesgan la correccion de particulas y pueden producir
rutas inseguras. La resolucion tambien importa: una grilla muy gruesa pierde
detalles de pasillos y una excesivamente fina puede aumentar el costo y
representar ruido. Evaluar con el mismo recorrido y diferentes mapas/resoluciones.
