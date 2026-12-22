# Predicción local por progreso en ROS 2 Humble

En RQT puedes marcar **Use Predictive Local Planner** junto a **Optimize whole trajectory** para activar la predicción en un objetivo. El campo de la acción es `use_predictive_local_planner: true`. Con el launch en su valor por defecto, la casilla decide por objetivo. El argumento `predictive_local_planner:=true` activa la predicción para todos los objetivos con optimización de trayectoria completa.

El modo predictivo se aplica a PlanCartesianTrajectory con backend pose, use_stpik y optimize_trajectory_nominal activados. El progreso geométrico va de 0 a 1. El resultado de preparación asocia nominal_progress a los nudos de base y brazos. La referencia cartesiana usa traslación lineal y el arco SLERP del plan original. Un segmento local tiene tiempos propios y un progreso por nudo, que puede disminuir o repetirse.

El ejecutor usa la acción cancelable CheckCartesianTrajectory. Un goal con prediction.global_progress solicita búsqueda local. Un goal ordinario conserva el checker anterior. El worker captura las tareas efectivas, actualiza cinemática y resuelve el prefijo anterior a robot_nominal. Los candidatos usan la velocidad particular y el espacio nulo en coordenadas escaladas. El ganador se reproduce con la jerarquía completa, los holds sincronizados y la interpolación de ejecución. El resultado incluye estados por paso, rango, márgenes, coste y duración de cálculo. El token liga el resultado a la configuración capturada. El ejecutor verifica el empalme, la medida de punta y el estado del controlador antes de adoptar las referencias. La predicción local usa el modelo cinemático, los límites y las tareas activas del controlador STPIK. La tarea de autocolisión comprueba sus pares de cápsulas y planos configurados. La predicción local no consulta la escena de MoveIt ni los obstáculos del mundo. La planificación y validación globales conservan sus comprobaciones con MoveIt.

## Simulación

Desde la raíz del workspace, compile y cargue ambos paquetes. Reinicie los consumidores de las acciones al regenerar sus tipos.

```bash
cd /home/salva/sura_ws_new_new
colcon build --symlink-install --packages-select sura_manipulation_actions task_priority_kinematic_control
source install/setup.bash
ros2 launch cirtesub_stonefish cirtesub_cirtesu_zip_tie_pbd.launch.py
```

Con el bringup dual de simulación, el controlador de prioridad y MoveIt disponibles, lance el servidor cartesiano. El relay lleva la pose relativa publicada por Stonefish a la entrada de offset de right_pose.

```bash
ros2 launch sura_manipulation_actions manipulation_actions.launch.py execution_backend:=pose predictive_local_planner:=true zip_tie_tip_offset:=true launch_joint:=false launch_bimanual_joint:=false launch_bimanual_cartesian:=false launch_planning_markers:=true
```

Active right_pose y robot_nominal en la jerarquía. Con la pose de la brida ya disponible, active tasks.right_pose.use_offset en el controlador. Configure y active el nodo plan_cartesian_trajectory_lifecycle_action_server. Envíe un goal para alpha_right con el objetivo expresado para la punta y con optimize_trajectory_nominal y use_stpik activados. La ejecución publica referencias en las tareas existentes. local_replan_required en el feedback y el resultado fallido indican que el supervisor debe intervenir.

El perfil single_arm_cartesian_planner.yaml contiene los parámetros local_planner. horizon y period están en segundos, retreat_window es una fracción geométrica. position_scale y angle_scale normalizan metros y radianes. progress_rate_scale igual a cero congela la referencia. explore igual a false ejecuta la misma predicción nominal sin la búsqueda adicional. La comparación de coste usa el mismo horizonte. El cuarto peso penaliza los déficits cuadráticos de los márgenes preventivos de las tareas y la proximidad según la distancia mínima de la tarea de autocolisión. Sin una distancia de autocolisión, ese término de proximidad es cero. El presupuesto vencido se distingue del agotamiento de candidatos.

## Métodos de comparación

Active el planificador predictivo y use los parámetros del prefijo `local_planner.` de la tabla.

| Método | `progress_policy` | `baseline` | `explore` |
| --- | --- | --- | --- |
| full | `full` | `none` | `true` |
| monotone | `monotone` | `none` | `true` |
| hold | `hold` | `none` | `true` |
| nominal_wt | `full` | `nominal_wt` | `false` |
| slowed | `full` | `slowed` | `false` |
| stop_and_recover | `full` | `stop_and_recover` | `false` |

`full` permite avanzar, pausar y retroceder. `monotone` descarta las tasas negativas y usa una ventana de retroceso efectiva de cero. `hold` mantiene fijo el progreso durante la recuperación y permite que la búsqueda ajuste la configuración a ese progreso.

Los tres modos de `baseline` desactivan la búsqueda automáticamente. `nominal_wt` usa la continuación STPIK nominal. `slowed` multiplica la tasa nominal por `slowed.rate_scale` (0,5) cuando la norma J1 de `e_g` supera `slowed.error_threshold` (0,15). `stop_and_recover` mantiene la referencia al progreso actual hasta que las normas J1 de `e_g` y `e_H` sean menores o iguales a `stop_and_recover.nominal_tolerance` (0,15) y `stop_and_recover.operational_tolerance` (0,05), respectivamente. El ejecutor actualiza la tasa con los diagnósticos revalidados de cada predicción y usa la misma tasa en la referencia que envía al predictor.

Durante la recuperación, `nominal_wt` evalúa la continuación WT con el solver jerárquico habitual (`local_prediction.cpp:269–288`). En su prioridad configurada, `robot_nominal` usa sus ganancias por fila, errores de posición/RPY/articulaciones y feedforward (`robot_nominal_task.cpp:93–133`), con incremento $N_H(J_g N_H)^\#_W(v_{g,ff}+K_g e_g^{task}-J_g\dot{\xi}_H)$ y límites (`hierarchy_solver.cpp:114–150,182–199`); $k_g N_H e_g$ es un caso ideal. `local_planner.gain` interviene en la exploración (`local_prediction.cpp:1237–1255`), y el supervisor puede congelar la referencia si la continuación es inadmisible (`predictive_execution.cpp:1096–1107`). Para explorar direcciones gaussianas del espacio nulo use `local_planner.strategies: [free_random]`, `local_planner.baseline: none`, `local_planner.explore: true` (`local_prediction.cpp:141–145,531–533`; `exploration_strategy.cpp:71–83`). El supervisor evalúa también el nominal, las muestras siguen el progreso de la continuación con reproyección por paso y la selección exige replay factible y mejora de coste, incluida la penalización de progreso perdido (`local_prediction.cpp:284–288,514–519,1250–1255,1380–1383,1450–1461`).

Cada intento de predicción completado en la época de ejecución vigente publica feedback `local_diagnostics`, tanto en modo nominal como en recuperación. El mensaje es un objeto JSON de una línea con `time` (reloj de ejecución sin las pausas de perturbación), `s` (progreso proyectado de la decisión), `mode`, `disturbance_id` (cero antes del disparo), `selected_strategy`, `outcome` (0 éxito, 1 fallo, 2 no disponible, 3 cancelado), `validated`, `recovery_required`, costes y tiempo de cálculo. `first` contiene los diagnósticos J1 (`e_h_norm`, `e_g_norm`, `e_t_norm`, `e_n_norm`, `operational_coupling`, `progress_predictor`, `d_rec`, `rho`, `r_g`, `sigma_min`) del estado de decisión. `last` contiene los del último punto de la simulación disponible, o los de la decisión si no hay traza. Los valores no disponibles se codifican como `null`. Los intentos fallidos también publican los diagnósticos que hayan calculado. El feedback reutiliza el resultado del predictor, sin depender de la visualización ni de la aceptación de un segmento local.

## Perturbaciones controladas

Configure `disturbance.enabled: true` en los parámetros de arranque del controlador. El valor por defecto es `false`. Use una ejecución predictiva con el mismo nominal global para las seis variantes. En P1 se usan las coordenadas activas de base y brazo de la jerarquía cartesiana con sus holds. En P2, facing, se excluyen todas las coordenadas de base. Mantenga libres las direcciones tangentes que quiera ensayar. En P1 conserve el hold del brazo inactivo y desactive el nominal articular del brazo que sigue el objetivo cartesiano. En P2 desactive los holds nominales de ambos brazos por encima de `robot_nominal`, ya que juntos fijan todas las coordenadas disponibles.

El servicio privado `~/inject_disturbance` arma una sola solicitud y devuelve su `id`. El disparo ocurre cuando la referencia de ejecución alcanza `trigger_progress` en `[0, 1]`. Con un valor negativo se usa el siguiente ciclo, y si la ejecución ya ha superado el umbral se usa el progreso actual. El ejecutor congela el progreso y las referencias operativas durante la comprobación y aplicación. Al terminar descarta las predicciones anteriores al disparo y continúa con el método seleccionado.

```bash
node=/cirtesub/alpha/controller/task_priority_controller
type=sura_manipulation_actions/srv/InjectDisturbance
ros2 service call "$node/inject_disturbance" "$type" "{mode: in_manifold, tangent_norm: 0.05, duration: 1.0, trigger_progress: 0.4, seed: 7, relative_to_current: true}"
ros2 service call "$node/inject_disturbance" "$type" "{mode: off_manifold, normal_norm: 0.05, trigger_progress: 0.4, seed: 7, relative_to_current: true}"
ros2 service call "$node/inject_disturbance" "$type" "{mode: combined, tangent_norm: 0.05, normal_norm: 0.05, trigger_progress: -1.0, seed: 7, relative_to_current: true}"
ros2 service call "$node/inject_disturbance" "$type" "{mode: cancel}"
ros2 topic echo --qos-durability transient_local "$node/disturbance_result"
```

Ejecute un ejemplo por ensayo. Las normas usan `local_planner.position_scale` y `local_planner.angle_scale` del ejecutor. `in_manifold` integra la dirección proyectada con el Jacobiano actualizado durante `duration` segundos de reloj ROS (máximo 20). `off_manifold` recorre una dirección normal del proyector al disparo. `combined` suma una dirección tangente y una normal de ese mismo proyector. Las dos referencias tienen una rampa de al menos 0,25 s. Para las tres, el resultado mide los errores respecto al nominal global usando el proyector en la configuración final. Incluye la diferencia escalada aplicada, los nombres de las articulaciones, las seis componentes de base en ejes mundo, el progreso real y el motivo de un rechazo. Si se rechaza en la comprobación previa, el desplazamiento medido es cero.

La comprobación cinemática evalúa los límites de posición y la separación mínima configurada en los pasos de la trayectoria, con una resolución de hasta 0,01 en coordenadas escaladas. En el modo absoluto, la tolerancia de las normas finales es 0,002 en coordenadas escaladas. Para `in_manifold` en este modo, la norma del error operacional debe quedar dentro de 0,002 en las unidades de las filas de la jerarquía. Una configuración inicial fuera de tolerancia, una dirección que no alcanza la norma pedida, o la curvatura que provoca un error normal excesivo pueden dar `infeasible`. La comprobación de colisión abarca la geometría configurada en el controlador.

Con `relative_to_current: true`, las normas solicitadas corresponden al desplazamiento escalado respecto al estado medido, proyectado sobre el espacio nulo y su complemento en la captura. El estado inicial puede tener error respecto al nominal. Al comenzar se traslada la trayectoria al estado medido actual y se comprueban de nuevo los límites, la separación y las velocidades. Se rechazan cambios de estado durante la comprobación mayores que dos veces la mayor norma solicitada. Antes de capturar se espera a que las velocidades medidas de articulaciones, traslación y rotación de base queden por debajo de `disturbance.settle_speed` (0,01) durante `disturbance.settle_window` (0,3 s). Las velocidades se calculan entre muestras consecutivas. Si transcurre `disturbance.settle_timeout` (10 s de reloj de pared), se captura igualmente. El progreso permanece congelado y el ejecutor amplía su plazo de espera. En modo relativo, la planificación asíncrona tolera una pérdida transitoria de disponibilidad. Se comprueba de nuevo la disponibilidad antes de revalidar y se inicia la aplicación en una actualización válida del controlador. Si tras la planificación o la revalidación no se recupera la disponibilidad o no llega una actualización válida en 2 s, se rechaza la aplicación. Los rechazos indican las condiciones de disponibilidad que fallaron. Los parámetros de arranque `disturbance.hierarchy_ratio` (0,3) y `disturbance.norm_ratio` (0,05) ajustan las tolerancias. La tolerancia operacional es el error inicial más el producto del primer ratio por la mayor norma solicitada. La tolerancia de cada componente es su norma solicitada multiplicada por el segundo ratio. Ambas tienen un mínimo de 0,002. Con el valor predeterminado `relative_to_current: false` se conservan las normas finales y las tolerancias absolutas originales.

El resultado incluye `applied_tangent_norm` y `applied_normal_norm` del desplazamiento planificado, `achieved_tangent_norm` y `achieved_normal_norm` del desplazamiento medido desde el inicio de la aplicación con el proyector de ese estado, `release_residual_norm` de la distancia escalada a la referencia al liberar el control, `reference_reached`, `settled_before_capture`, `settle_wait_seconds`, `plan_seconds` (tiempo de pared de la planificación asíncrona), `initial_tangent_norm`, `initial_normal_norm` e `initial_hierarchy_error_norm` de la captura, y `relative_to_current`. Los campos `tangent_norm`, `normal_norm` y `hierarchy_error_norm` siguen describiendo el estado final respecto al nominal global.

En Stonefish el controlador sigue temporalmente una referencia cinemática de posición para el vehículo y los brazos, expresada mediante sus interfaces de velocidad acotadas. Esto permite el movimiento normal a las tareas operativas. La separación, las paradas de seguridad y, en `in_manifold`, el error operacional se vigilan con el estado medido. En modo relativo, después de `duration` se espera a que la distancia escalada a la referencia sea menor o igual a `disturbance.norm_ratio` por la mayor norma solicitada y las velocidades sean suficientemente bajas, o a que transcurran otros 3 s. En ambos casos se devuelve el control a la jerarquía con una perturbación viable si se respetaron las restricciones de seguridad y de jerarquía. Si se agota el plazo, `reference_reached` es falso y las normas alcanzadas describen el desplazamiento parcial. El modo absoluto conserva sus tolerancias y su rechazo por tiempo agotado. La exactitud depende de que el simulador siga la referencia validada. No se inyectan fuerzas.

Para un runtime aislado, configure también `disturbance.kinematic: true` en `task_priority_runtime`. Durante la aplicación se modifica su estado simulado. Después integra sus comandos normales desde el punto perturbado mientras sigue recibiendo muestras de entrada válidas. `reset_solver` devuelve el estado a las entradas externas. El replay activa estos parámetros e inicia una trayectoria geométrica estacionaria con un reloj de progreso reproducible. Guarda el resultado en `disturbance.json` y, tras una aplicación viable, guarda el chequeo de recuperación en `disturbance_recovery.json`.

```bash
python3 src/task_priority_kinematic_control/test/replay_local_prediction.py /tmp/local_replay_j3 \
  --disturbance in_manifold --tangent-norm 0.05 --duration 1.0 --trigger-progress 0.4 --seed 7
```

Añada `--profile facing` al comando de replay para usar el perfil P2 con base bloqueada. Las posturas Stonefish incluidas en el replay pueden producir un rechazo inicial por separación. Use `--sample` con otra captura en el mismo formato JSON para ensayar desde una postura válida.

## Pruebas y reproducción

```bash
cd /home/salva/sura_ws_new_new
source install/setup.bash
colcon test --packages-select sura_manipulation_actions task_priority_kinematic_control
colcon test-result --verbose
SURA_LOCAL_PLANNER_CSV=/tmp/local_steps.csv build/task_priority_kinematic_control/test_stpik_check --gtest_filter='StpikTest.Local*'
python3 src_new_new/src/task_priority_kinematic_control/test/replay_local_prediction.py /tmp/local_replay
```

El ensayo C++ contrasta las mismas perturbaciones sobre copias independientes de la misma captura. El script inicia un runtime aislado con el modelo dual de SURA y reproduce cinco observaciones de la punta procedentes de Stonefish. trials.csv recoge resultado y coste temporal, steps.csv contiene las muestras cinemáticas y timing.json resume el periodo observado en la salida del runtime con y sin peticiones concurrentes. Los ensayos usan escenas congeladas por predicción. Su alcance es cinemático.

## Mediciones de esta revisión

Los ensayos emparejados con KDL conservaron el segmento nominal en el caso factible. Con una perturbación de 0,06 m en la articulación prismática del banco y progreso fijo en 0,40, el error normalizado tras 0,2 s fue 0,600 con STPIK nominal y 0,335 con exploración. El rango pasó de 6 en el caso libre a 7 con evitación activa. Ambas estrategias rechazaron el caso que comenzaba debajo de la separación mínima. [Muestras cinemáticas](local_planner_results/kinematic_steps.csv)

La reproducción de 14 DoF utilizó cinco offsets reales del simulador en dos regímenes de progreso y con ambas estrategias. La postura capturada violó el plano body_guard desde el primer estado. La separación calculada fue −0,1886 m para el brazo izquierdo con un mínimo configurado de 0,05 m. Las veinte solicitudes se rechazaron antes de integrar. La comparación con la postura nominal del YAML también detectó una violación inicial. Estos tiempos corresponden a ese rechazo temprano. [Ensayos con postura capturada](local_planner_results/captured_trials.csv) · [Tiempos](local_planner_results/captured_timing.json) · [Ensayos con postura nominal](local_planner_results/nominal_trials.csv)

El simulador proporcionó las observaciones. La reproducción del runtime se hizo con salidas aisladas y estado de entrada fijado para cada pareja. Queda por medir la recuperación con el simulador en lazo cerrado partiendo de una postura que cumpla la separación.

## Visualización en RViz

Usa el marco de planificación como **Fixed Frame** o uno conectado mediante TF. Configura los displays con durabilidad **Transient Local**.

- **MarkerArray** en `/cirtesub/manipulation/local_path` muestra los candidatos de la última búsqueda. Cada línea usa las poses calculadas por cinemática directa desde el estado capturado hasta el empalme con el global. El cian indica que la pose alcanzó la referencia dentro de las tolerancias de empalme del controlador, `stpik.rejoin_position_tolerance` (0,005 m por defecto) y `stpik.rejoin_orientation_tolerance` (0,01 rad por defecto). El naranja indica un tramo parcial, por ejemplo si la simulación se rechaza o se agota el presupuesto de recuperación. En pose cartesiana, un candidato que permanece dentro de las tolerancias se muestra como un punto.
- **Path** en `/cirtesub/manipulation/local_predicted_path` muestra las muestras del segmento aceptado. En facing, este tema y `/cirtesub/manipulation/local_predicted_right_path` muestran las trayectorias emparejadas de ambas herramientas y su continuación hasta el empalme, cuando es factible. En cada muestra se aplica el offset si está activo.
- **Path** en `/cirtesub/manipulation/local_base_path` muestra la referencia de base del segmento aceptado.

La simulación de recuperación usa `local_planner.visualization_budget` en segundos de reloj. El valor cero hereda `local_planner.budget`. En facing se extiende primero el segmento seleccionado. El empalme exige que ambas herramientas alcancen sus poses nominales globales al mismo progreso, con la base bloqueada y dentro de las tolerancias de empalme. Las visualizaciones se limpian al iniciar otra ejecución.

Cuando cambia el estado o la configuración del controlador, el ejecutor predictivo solicita una nueva simulación. Sigue el segmento ya aceptado y, si se agota, mantiene la última referencia segura. Cada reintento emite `local_prediction_retry` con su número y motivo. `local_planner.stale_retry_timeout` (5 s de reloj desde el primer rechazo transitorio) y `local_planner.stale_retries` (10 reintentos) acotan la espera antes de emitir `local_replan_required`. El valor cero de `stale_retries` deshabilita los reintentos.

`facing.start_joint_tolerance` (0,02 rad para revolutas y 0,02 m para prismáticas) se aplica al inicio de la ejecución de facing y al empalme de sus segmentos predictivos. `facing.transition_joint_tolerance` regula la convergencia durante la transición de postura.

## Reenganche tras una perturbación grande

Un tramo local puede terminar en una postura distinta de la nominal global. El ejecutor vuelve a la trayectoria global con una mezcla que elimina esa diferencia. Estos parámetros la regulan. El valor cero, por defecto, conserva las tolerancias de inicio, `blend_time` y `pose.stpik_timeout`.

- `local_planner.rejoin_joint_tolerance` (rad), `rejoin_base_position_tolerance` (m) y `rejoin_base_orientation_tolerance` (rad) fijan la mayor diferencia que se puede mezclar.
- `local_planner.rejoin_joint_speed`, `rejoin_linear_speed` y `rejoin_angular_speed` limitan la velocidad que la mezcla añade a la referencia. La mezcla se alarga lo necesario, con `blend_time` como mínimo.
- `local_planner.recovery_timeout` (s) limita la recuperación sin progreso nuevo.

La aceptación de tramos locales sigue usando las tolerancias de inicio de la ejecución.

`local_planner.allow_region_recovery` (`false` por defecto) admite predicciones que empiezan fuera de la región de una tarea set-based prioritaria, por ejemplo el hold del otro brazo. La predicción no puede alejarse más que al empezar y, una vez dentro, no puede volver a salir. No afecta a los límites articulares ni a la autocolisión.

El ejecutor no considera detenida una herramienta que está dentro de la tolerancia de empalme de su referencia.

En `inject_disturbance`, `tool_displacement` (m) pide la distancia que se desplaza la herramienta en lugar de `normal_norm`. Requiere `off_manifold` y `relative_to_current: true`. El resultado incluye `applied_tool_displacement` y `achieved_tool_displacement`.
