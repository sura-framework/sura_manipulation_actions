# Planificación bimanual de *facing*

`PlanBimanualCartesianTrajectory` acerca y orienta las dos herramientas a partir
del estado medido. El backend `facing` genera por defecto un camino geométrico y
el controlador aplica su jerarquía al seguirlo. Los backends articulares
`controller` y `task` calculan una trayectoria conjunta con IK y comprobaciones
de colisión. La acción deja el plan pendiente por defecto y el operador activa
las tareas y los controladores.

## Lanzamiento y lifecycle

Primero debe estar disponible el modelo del robot, su TF, sus estados articulares y la escena con los obstáculos actuales. La lectura requiere estados recientes de todas las articulaciones independientes de una variable del modelo, también las pasivas, incluidas las que no se mueven en este plan, porque también afectan a las colisiones. El estado de la base se mantiene fijo durante el cálculo.

```bash
ros2 launch sura_manipulation_actions manipulation_actions.launch.py \
  execution_backend:=controller use_rviz:=true
ros2 lifecycle set /plan_bimanual_cartesian_trajectory_lifecycle_action_server configure
ros2 lifecycle set /plan_bimanual_cartesian_trajectory_lifecycle_action_server activate
```

El launch no realiza estas transiciones ni activa ningún backend. `configure` crea la acción y los servicios, como en el servidor joint; `activate` habilita los intentos de ejecución; estando inactivo se puede preparar un plan, pero no despacharlo. `deactivate`, `cleanup` y `shutdown` cancelan el trabajo actual y descartan el plan pendiente. Para recargar configuración, usa `cleanup` y vuelve a configurar.

El launch común reúne las acciones articulares y cartesianas, incluyendo la
acción cartesiana de un brazo. El launch `manipulation_cartesian_actions.launch.py`
se conserva como entrada independiente para la acción bimanual; utiliza uno u
otro para evitar servidores duplicados.

La acción por defecto es `/cirtesub/manipulation/plan_bimanual_cartesian_trajectory`, de tipo `sura_manipulation_actions/action/PlanBimanualCartesianTrajectory`.

## Offsets de la punta y la ranura

Con el backend `facing`, el servidor lee `use_left_offset` y
`use_right_offset` de las tareas de seguimiento y de seguridad del par.
La primera tarea de seguimiento (`Facing_pointing` por defecto) define la
geometría del plan, de los marcadores y del seguimiento.
Cada pose controlada es la pose de la herramienta multiplicada por su offset local.

`zip_tie_facing_offsets:=true` reenvía `brida/head_insertion_pose` al
`left_offset` de las cuatro tareas. Reenvía `brida/tip_pose` al `right_offset`
de `Facing_max_distance` y desplaza ese punto 0.11 m a lo largo de su Z negativa
para `Facing_pointing`, `Facing_roll` y `Facing_distance`. Los mensajes son
`PoseStamped` en el frame local de la herramienta. El parámetro de launch
`facing_insertion_shift` ajusta ese desplazamiento.
Se pueden configurar los tópicos del planificador con
`arms.<arm>.facing_offset_topic`. Los relays están desactivados por defecto y
los flags se configuran en el controlador. `zip_tie_tip_offset` sigue
configurando el relay de la acción cartesiana de un brazo.

En ambos offsets de la brida, Z sigue la dirección de inserción y X cruza la
tira. Para insertar con los dos offsets activos, usa
`left_pointing_axis = [0, 0, -1]` y `right_pointing_axis = [0, 0, 1]`.
Mantén la publicación de los offsets durante la planificación y la ejecución.
`facing.offset_max_age` limita el tiempo desde la última recepción válida
(`0.5` s por defecto). El plan conserva los offsets usados para calcular la
trayectoria y el seguimiento mide los puntos con los offsets recientes. Un
offset activo ausente o caducado impide continuar. Si cambia un flag entre
la planificación y la ejecución, envía un nuevo goal.
En un plan aprobado por STPIK durante la búsqueda de postura inicial, el
servidor también comprueba cuánto ha cambiado cada offset antes de publicar
referencias. `facing.offset_replan_tolerance` admite por defecto 0.002 m de
traslación y 0.02 rad de rotación. Si se supera alguno de esos valores,
envía un nuevo goal.

## Goal y restricciones

| Campo | Significado |
| --- | --- |
| `left_pointing_axis`, `right_pointing_axis` | Eje puro con signo (±x, ±y, ±z) de cada herramienta, en su propio frame, que apunta a la otra. |
| `roll_angle` | Roll relativo alrededor de la línea izquierda → derecha [rad]. `NaN` mantiene el medido. |
| `distance` | Distancia entre herramientas [m], no menor que `planning.facing_min_distance`. |
| `pointing_tolerance` | Ángulo admitido entre cada eje y su referencia [rad] en el planificador articular. |
| `roll_tolerance`, `distance_tolerance` | Tolerancias de roll [rad] y distancia [m] para el planificador articular. Cero es estricto (`1e-6`). |
| `cartesian_step`, `planning_time` | Resolución de muestreo lineal y presupuesto de cálculo del planificador articular. Valores no positivos usan el YAML. |
| `velocity_scaling`, `acceleration_scaling` | Factores de los límites geométricos o articulares en `(0, 1]`; cero usa el YAML. |
| `execute` | `false`: publicar y esperar el servicio de ejecución. |
| `execution_backend` | `controller`, `task` o `facing`; vacío usa el parámetro del servidor. |
| `use_stpik` | Simula el seguimiento antes de ejecutar con el backend `facing`. Obligatorio con cualquiera de las dos opciones de optimización. |
| `optimize_initial_posture` | Busca una postura inicial de los brazos y planifica desde ella. Por defecto, `false`. Requiere `facing` y `use_stpik`. Excluye `optimize_trajectory_nominal`. |

El goal no elige brazos: son `pairs.<active_pair>.arms`, en orden `[izquierdo, derecho]`; `active_pair` es por defecto el primero de `pair_names`.

El cero del roll usa un eje de referencia cíclico de cada herramienta, con el signo de su eje de apuntado: ±x → ±y, ±y → ±z, ±z → ±x. El roll es el ángulo con signo, alrededor de la línea, desde la referencia izquierda hasta la derecha, ambas proyectadas en el plano normal. Es la misma geometría que usa `EndEffectorsFacingTask` (`facing_geometry.hpp`).

La referencia empieza en la geometría medida. Cada eje de apuntado sigue el
arco corto desde la dirección medida hasta el eje pedido. El camino geométrico
elige un arco determinista cuando los ejes son antipodales y usa roll cero si el
roll inicial está indefinido. La distancia mínima sigue siendo necesaria para
medir la línea entre ambas herramientas.

## Plan geométrico

Con ambas opciones de optimización desactivadas, una vez capturada la geometría
el servidor construye `facing_path` sin resolver IK ni buscar colisiones. El
primer tramo cambia el apuntado y el roll hasta el objetivo, manteniendo la
distancia medida salvo que se especifique `orientation_phase_distance`. El
segundo tramo solo cambia la distancia. La frontera de progreso se toma de
`facing_orientation_fraction` o de `planning.facing_orientation_fraction`
(0.4 por defecto). Los cambios menores que `planning.angular_step` en ángulo o
2 mm en distancia pueden compartir un tramo, salvo con una distancia de fase
explícita. Con fracción cero todos los cambios comparten un tramo y
`orientation_phase_distance` se ignora.

Cada fase tiene un perfil trapezoidal independiente de reposo a reposo. El
mayor cambio de apuntado o roll y el cambio de distancia determinan su duración.
`facing.angular_velocity` y `facing.angular_acceleration` valen 0.2 rad/s y
0.2 rad/s² por defecto. `facing.linear_velocity` y `facing.linear_acceleration`
valen 0.02 m/s y 0.02 m/s². Los factores del goal escalan los límites
correspondientes. STPIK y el ejecutor usan ese mismo perfil y su derivada.

El resultado contiene `facing_path`, `left_path` y `right_path`, con un
valor de `nominal_progress` por pose de la previsualización y una
`joint_trajectory` vacía. La previsualización fija la pose medida del punto
controlado izquierdo. Coloca el punto derecho a la distancia de referencia
sobre el eje de apuntado izquierdo de cada muestra y orienta la herramienta
derecha para cumplir su apuntado y su roll. Si el roll está indefinido, usa
la rotación mínima desde la orientación medida para alinear el eje derecho.
Los paths están expresados en `relative_reference_frame` (por ejemplo,
`cirtesub/base_link`). Son poses deseadas. El movimiento de ambos brazos lo
determina la jerarquía del controlador.

## Plan con IK

El planificador articular conserva la configuración medida en el primer
punto y valida colisiones, límites articulares y tolerancias. Con una
fracción positiva puede omitir la división en dos fases si el cambio angular
es menor que `planning.angular_step` (0.05 rad) o el de distancia menor que
2 mm, salvo cuando se pide una distancia de fase explícita. El mismo planner
se usa en la búsqueda opcional de postura inicial.

**Primera fase en espacio articular** (`planning.facing_joint_orientation_phase: true`). La primera fase no sigue una referencia impuesta: se busca una postura en `s = a` que cumpla el objetivo de orientación a esa distancia y desde la que la fase de distancia sea completable, y se une con la postura inicial en articulaciones (recta o RRT-Connect). En todo ese tramo se respetan límites articulares, colisiones y: distancia dentro de `facing_phase_distance_margin` de [inicial, fase] y nunca por encima de `facing_phase_max_distance` (0 = sin máximo); cada apuntado y el roll dentro de `facing_phase_pointing_margin` / `facing_phase_roll_margin` de su recorrido de inicio a objetivo. `facing_path` se calcula en ese tramo por cinemática directa sobre la trayectoria temporizada, así que facing, STPIK y la ejecución lo siguen igual que antes. El objeto que une las herramientas no se modela: estos límites son su única protección.

**Rampa de tolerancias por distancia.** El campo `tolerance_ramp` del goal (0 a 1, por defecto 0) afloja las tolerancias de apuntado y roll cuando las herramientas están cerca: `tol = min(base · (1 + 99 · rampa · w), max_tolerance)`, nunca menor que la base, con `w = (lejos - d) / (lejos - cerca)` recortado a [0, 1] y `d` la distancia de la referencia en ese punto. En el último `facing_ramp_final_window` del progreso `w` se desvanece, así que el final exige la tolerancia base. La distancia no cambia. Parámetros: `planning.facing_ramp_near_distance` (0.03), `far_distance` (0.3), `max_tolerance` (0.5 rad) y `final_window` (0.1; 0 lo desactiva). Viaja en `facing_path`, de modo que planner punto a punto, optimizador, STPIK y ejecución usan la misma, cada uno sobre su tolerancia base.

## Optimización de toda la trayectoria (`optimize_trajectory_nominal`)

Las tareas separadas rechazan este campo antes de planificar. En una jerarquía
con un único plugin `EndEffectorsFacingTask`, esta opción (casilla **Optimize whole trajectory (robot_nominal)** en RQT), el servidor usa el planificador local como semilla del optimizador global del controlador (`task_priority/prepare_cartesian_posture`).

1. El servidor envía el camino de facing del plan local, sus fases y las posiciones articulares en función del progreso. Usa la mayor duración entre la del plan local y la estimada con `facing.max_linear_velocity` y `facing.max_angular_velocity` multiplicadas por `velocity_scaling`. Si falla el plan local, avisa por feedback y el controlador proyecta la semilla sobre la referencia por tramos.
2. El controlador interpola la semilla por progreso con un perfil quíntico de reposo a reposo y optimiza la trayectoria completa con SQP. Si falla, recurre a la búsqueda por capas con programación dinámica. El coste secundario `posture.nominal.phase_weight` penaliza los excesos sobre los límites de la primera fase y sobre las tolerancias de orientación durante la fase de distancia.
3. La base no se planifica: la máscara de `robot_nominal` anula sus filas y el optimizador congela esas coordenadas. La postura inicial es siempre la medida.
4. En la primera fase articular, el optimizador impone sus límites en los nudos y reconstruye ese tramo de `facing_path` por cinemática directa. STPIK valida la misma referencia que se usa al ejecutar. Si el plan se rechaza por velocidad, el servidor reintenta con el doble de duración, hasta tres intentos en total.

Requisitos: backend `facing` y `use_stpik` activo (el goal se rechaza sin él). El optimizador usa una copia de la jerarquía con facing y `robot_nominal` habilitadas, `robot_nominal` por debajo de facing y las tareas de `pairs.<nombre>.disabled_tasks` deshabilitadas. La jerarquía del backend `facing` (abajo) sigue siendo obligatoria para ejecutar. Las tolerancias del goal se aplican al plan local. El optimizador usa las de ejecución (`execution.facing_path_tolerance` y `execution.facing_goal_tolerance`) y mantiene cada fila en un cuarto de la tolerancia de camino en los tramos que siguen la referencia. La revalidación antes de ejecutar comprueba el estado inicial y repite STPIK. `facing.prepare_timeout` (120 s) limita la espera por intento del controlador.

## Límites de seguridad de Task Priority

`planning.self_collision_model` selecciona las comprobaciones del planificador local de facing. `controller` (por defecto) usa las cápsulas y los planos acotados del controlador para la colisión propia y FCL para los objetos de la escena. `both` añade la comprobación completa de MoveIt. `moveit` usa las comprobaciones de MoveIt y los límites articulares del planificador.

En `controller` y `both`, el servidor lee la geometría y los límites del nodo de Task Priority con cada goal. Si la lectura falla, el goal termina con un diagnóstico. `planning.tp_activation_buffer` (0.005) se suma a la distancia de activación en metros y a `alpha` en las unidades de cada articulación. Los límites de la tarea se asignan por nombre y se intersectan con los límites del planificador. Las comprobaciones cubren el reposicionamiento, la fase de orientación, la de distancia y la interpolación temporizada.

## Optimización de la postura inicial (`optimize_initial_posture`)

Selecciona el backend `facing` y marca **Optimize initial posture** en RQT o **Optimizar postura inicial** en la web. La casilla activa y bloquea **Use STPIK** y desmarca la optimización de toda la trayectoria. Para revisar la propuesta en RViz, deja desmarcada **Execute after planning**.

1. El planificador evalúa primero la postura medida. Prueba también desplazamientos hacia el interior de los límites, muestras deterministas y posturas obtenidas del final de la fase de orientación. Cada candidata debe poder alcanzarse mediante un tramo articular y completar desde ahí el recorrido de facing con el planificador local.
2. El tramo articular usa una conexión directa o RRT-Connect. En todo el tramo se comprueban los límites articulares, las colisiones y los límites de la fase de orientación. La banda de distancia se calcula a partir de la distancia medida y la solicitada para esa fase, con `planning.facing_phase_distance_margin` y el máximo `planning.facing_phase_max_distance`. Los márgenes de apuntamiento y roll se calculan desde la configuración medida hacia el objetivo. Estas restricciones se aplican al reposicionamiento aunque se haya desactivado la fase de orientación de la trayectoria de facing. Son la protección de un objeto entre las herramientas que no esté modelado.
3. El coste suma el desplazamiento cuadrático de la postura candidata, normalizado por el rango de cada articulación, y dos penalizaciones cuadráticas por entrar en los márgenes de seguridad. Se usan los márgenes mínimos de ambos tramos, incluido el inicio medido. En los modos de Task Priority, las penalizaciones se miden desde los umbrales de activación de la geometría y los límites articulares. La propuesta y el resultado indican el coste medido, el coste seleccionado, el mayor desplazamiento articular y los márgenes mínimos. Un coste medido infinito indica que no se obtuvo un plan completo desde esa postura. A igualdad de coste se conserva la postura medida.
4. Antes de publicar, STPIK comprueba las candidatas en orden de coste con el reposicionamiento y el recorrido de facing unidos en una trayectoria. La simulación habilita facing y `robot_nominal` en su copia de la jerarquía y conserva los offsets capturados. RViz muestra la primera trayectoria aprobada. Si fallan todas, el resultado incluye el diagnóstico de cada una.
5. Al ejecutar, el servidor comprueba la jerarquía activa, el inicio medido, la escena y los offsets. Si cambia el inicio o se supera la tolerancia de offsets, pide un nuevo goal. Con esas comprobaciones superadas, publica la trayectoria ya aprobada como un flujo continuo de referencias de facing y `robot_nominal` con máscara de brazos. El reposicionamiento usa la cinemática directa de los puntos controlados, las tolerancias de seguimiento base y los límites de la fase de orientación. El servidor comprueba los límites de fase, los límites articulares y las colisiones de la postura observada durante este tramo. La tolerancia de llegada se aplica al final del recorrido de facing. Con `execute: true` las comprobaciones de ejecución empiezan al publicar la propuesta. Ante cancelación o fallo, ambas referencias quedan en reposo.

Los parámetros están en los YAML de simulación y robot real. `planning.initial_posture.candidates` (24) incluye la postura medida. `planning.initial_posture.budget` (30 s) limita toda la búsqueda y `planning_time` acota el cálculo de cada plan de facing. Los pesos `movement_weight`, `joint_weight` y `clearance_weight` son 0.05, 1.0 y 1.0. Los márgenes `joint_buffer` y `clearance_buffer` son 0.20 en las unidades de la articulación y 0.06 m, respectivamente. Todos se configuran bajo `planning.initial_posture`.

`planning.initial_posture.stpik_candidates` (3) limita cuántas candidatas se conservan para STPIK, con la postura medida si es factible y hay espacio. `planning.initial_posture.stpik_budget` (60 s) limita el tiempo total de estas comprobaciones. Si se omiten los márgenes de coste en un modo de Task Priority, `joint_buffer` toma `delta - alpha + tp_activation_buffer` y `clearance_buffer` toma `release_distance - activation_distance + tp_activation_buffer`.

## Pesos articulares

El servidor carga `planning.weights` al configurar su lifecycle. Cada valor añade
el coste `w_i · (q_i - q_inicial_i)²`: cuanto mayor sea, más se penaliza mover esa
articulación respecto a su posición medida al iniciar el plan. Un cero elimina
solo esta penalización adicional; no bloquea la articulación. Los costes generales
de continuidad, postura nominal y suavizado siguen aplicándose.

```yaml
# Orden: alpha_left axis_e,d,c,b; alpha_right axis_e,d,c,b
planning.weights: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

La configuración Alpha usa cero en todas: el facing necesita casi todos los grados
de libertad. Para penalizar una articulación, sube su posición. Los pesos se
asocian al orden de variables activas del grupo MoveIt conjunto, no a
`planning.limit_joint_names`. En Alpha son las ocho articulaciones
indicadas arriba. Al configurar se registra cada índice, nombre y peso para
comprobar la correspondencia con el modelo cargado.

Un vector omitido o vacío equivale a pesos cero. Un vector no vacío debe tener
un valor por articulación activa, todos finitos y no negativos; una longitud
incorrecta, NaN, infinito o un valor negativo impiden configurar el servidor.
El planner también valida esos requisitos cuando se utiliza directamente.
Los pesos se conservan con el plan pendiente. Para modificarlos, edita el YAML,
reinicia el servidor para cargarlo y realiza `configure` otra vez. También puedes
hacer `cleanup`, actualizar el parámetro `planning.weights` y hacer `configure`;
`cleanup` descarta cualquier plan pendiente. Los goals nuevos usarán los pesos
cargados.

Los clientes de la interfaz relativa anterior deben actualizarse y regenerar los
mensajes de la acción.

## Ejemplo Alpha y plan pendiente

Los efectores son `cirtesub/alpha_left/standard_jaws_tool` y `cirtesub/alpha_right/standard_jaws_tool`. El cliente de ejemplo toma por defecto la distancia actual de TF y mantiene el roll:

```bash
ros2 run sura_manipulation_actions plan_bimanual_cartesian_example.py
# Encararse 2 cm más cerca, al 5 % de velocidad y aceleración:
ros2 run sura_manipulation_actions plan_bimanual_cartesian_example.py \
  --delta -0.02 --velocity-scaling 0.05 --acceleration-scaling 0.05
# Distancia, roll y ejes explícitos:
ros2 run sura_manipulation_actions plan_bimanual_cartesian_example.py \
  --distance 0.30 --roll 0.0 --left-axis=+x --right-axis=+x
```

El feedback pasa a `waiting_for_execute` después de publicar el plan. El goal sigue abierto hasta ejecutar, cancelar o reemplazar el plan; la trayectoria ya puede consultarse en su tópico y en RViz. Desde otra terminal:

```bash
ros2 service call \
  /plan_bimanual_cartesian_trajectory_lifecycle_action_server/execute_pending_trajectory \
  std_srvs/srv/Trigger '{}'
ros2 service call \
  /plan_bimanual_cartesian_trajectory_lifecycle_action_server/cancel_pending_trajectory \
  std_srvs/srv/Trigger '{}'
```

La respuesta positiva del servicio de ejecución confirma que se solicitó el intento; el feedback y el resultado de la acción informan de la ejecución real. Si el backend está desactivado o no disponible, el plan permanece pendiente. Activar el backend no ejecuta nada: hay que llamar otra vez al servicio. `--execute` del ejemplo hace el intento inicial automáticamente tras planificar, con la misma política de activación manual.

Antes de despachar se comprueban nuevamente el estado inicial, la base y la escena. Los defaults admiten `0.001 rad` en joints revolute, `0.0001 m` en prismatic y desplazamientos de base de `0.005 m / 0.01 rad`. También se revalida la curva completa con las posiciones actuales de las articulaciones no comandadas y los obstáculos actuales. Un plan que ya no cumple estas condiciones se rechaza y exige nueva planificación. Cancelar una ejecución, un rechazo parcial o un fallo después del despacho cancela todos sus goals, incluidas las aceptaciones tardías.

La coherencia de las referencias guardadas se comprueba contra el estado inicial del propio plan. El facing depende solo de la geometría entre herramientas, por lo que una deriva de base dentro de las tolerancias no cambia la referencia; colisiones y tolerancias se comprueban en la escena actual.

## Activación manual de los backends

Para `controller`, el operador debe cargar y activar ambos `JointTrajectoryController` y desactivar los controladores incompatibles que reclamen esas interfaces. Consulta primero el estado real:

```bash
ros2 control list_controllers -c /cirtesub/alpha/controller/controller_manager
```

Por ejemplo, si los dos controladores forward de velocidad son los que están activos:

```bash
ros2 control switch_controllers -c /cirtesub/alpha/controller/controller_manager \
  --deactivate alpha_left_forward_velocity_controller alpha_right_forward_velocity_controller \
  --activate alpha_left_joint_trajectory_controller alpha_right_joint_trajectory_controller
```

Adapta la lista de desactivación a los controladores activos. El YAML define los nombres, servicios `list_controllers` y actions de cada brazo. El servidor solo consulta su estado. Divide la trayectoria por nombres articulares, conservando posiciones, velocidades, aceleraciones y tiempos. Envía ambos goals antes de esperar respuestas, con una fecha de inicio común tres segundos en el futuro y dos segundos de plazo de aceptación. Solo informa éxito cuando ambos resultados lo confirman. El backend debe respetar los stamps y la interpolación quíntica especificada por posiciones, velocidades y aceleraciones.

Para `task`:

```bash
ros2 launch sura_manipulation_actions manipulation_cartesian_actions.launch.py \
  execution_backend:=task use_rviz:=true
```

El bringup carga `task_priority_controller` sin activarlo. Si `list_controllers` muestra `unconfigured`, configúralo primero:

```bash
ros2 control set_controller_state task_priority_controller inactive \
  -c /cirtesub/alpha/controller/controller_manager
```

Prepara la selección de tareas mientras el controlador está inactivo.

Selecciona `bimanual_joint_trajectory`. Esa tarea está añadida a `ros2_control_params_dual_alpha.yaml`, inicialmente deshabilitada, con los ocho joints del grupo `bimanual` y `interpolation_method: quintic`. Desactiva las tareas incompatibles antes de habilitarla. El ejemplo Alpha también tiene `left_pose` y `right_pose` activos con prioridad mayor: pueden bloquear el seguimiento aunque las otras tareas de trayectoria estén desactivadas. Por ejemplo:

```bash
ros2 service call /set_task_enabled task_priority_kinematic_control/srv/SetTaskEnabled \
  '{task_id: left_joint_trajectory, enabled: false}'
ros2 service call /set_task_enabled task_priority_kinematic_control/srv/SetTaskEnabled \
  '{task_id: right_joint_trajectory, enabled: false}'
ros2 service call /set_task_enabled task_priority_kinematic_control/srv/SetTaskEnabled \
  '{task_id: left_pose, enabled: false}'
ros2 service call /set_task_enabled task_priority_kinematic_control/srv/SetTaskEnabled \
  '{task_id: right_pose, enabled: false}'
ros2 service call /set_task_enabled task_priority_kinematic_control/srv/SetTaskEnabled \
  '{task_id: bimanual_joint_trajectory, enabled: true}'
```

Cuando esté configurado, activa manualmente `task_priority_controller` desactivando los controladores incompatibles. Por ejemplo, para pasar desde los dos JTC activos:

```bash
ros2 control switch_controllers -c /cirtesub/alpha/controller/controller_manager \
  --deactivate alpha_left_joint_trajectory_controller alpha_right_joint_trajectory_controller \
  --activate task_priority_controller
```

También puedes hacerlo desde el panel de tareas. El nombre del servicio anterior corresponde al plugin de controlador del workspace; si usas el runtime independiente, consulta su namespace. La ruta del backend conjunto es `/cirtesub/alpha/controller/task_priority/tasks/bimanual_joint_trajectory/follow_joint_trajectory`, remapeada por el bringup a partir de `task_ids`.

Se envía una única trayectoria completa a esa tarea, con stamp cero: los dos brazos comparten el reloj y el avance de la misma tarea. `JointTrajectoryTask` usa el reloj monotónico existente; con simulación, su avance sigue tiempo real. No reproduce fechas futuras de ROS como los JTC. La tarea rechaza goals estando deshabilitada, y el plugin los rechaza si el controlador no está activo. Cada tarea admite un único goal simultáneo; cancelar, deshabilitar o desactivar el controlador borra la trayectoria almacenada. Reactivar no reanuda nada. `hold_last_point=true` mantiene la postura después del éxito hasta cancelar, deshabilitar, desactivar o reemplazar la trayectoria. El éxito libera el goal para admitir otro. Las tareas existentes conservan interpolación `linear` por defecto.

## Configurar otros brazos

Usa una copia de `config/bimanual_cartesian_planner.yaml`. Cada brazo requiere un grupo MoveIt de cadena serial, un tip afectado por ese grupo y su endpoint `FollowJointTrajectory`. El grupo de cada pareja debe contener exactamente la unión de las articulaciones activas de sus dos brazos, sin joints compartidos. Se admiten distintos números de articulaciones actuables revolute y prismatic de una variable; los joints pasivos dentro del grupo comandado se rechazan; las cadenas con articulaciones mimic que afecten al tip se rechazan. La configuración se valida al cargar el modelo y al planificar.

Ejemplo de estructura, dentro de `/**: ros__parameters:`:

```yaml
arm_names: [arm_a, arm_b]
relative_reference_frame: robot_base
pair_names: [pair_ab]
arms.arm_a.group: group_a
arms.arm_a.tip_frame: tool_a
arms.arm_a.controller_action: /a/follow_joint_trajectory
arms.arm_a.controller_name: a_controller
arms.arm_a.manager_service: /controller_manager/list_controllers
arms.arm_b.group: group_b
arms.arm_b.tip_frame: tool_b
arms.arm_b.controller_action: /b/follow_joint_trajectory
arms.arm_b.controller_name: b_controller
arms.arm_b.manager_service: /controller_manager/list_controllers
pairs.pair_ab.arms: [arm_a, arm_b]
pairs.pair_ab.group: both_groups
pairs.pair_ab.task_action: /tasks/combined/follow_joint_trajectory
pairs.pair_ab.task_controller_name: task_priority_controller
pairs.pair_ab.task_manager_service: /controller_manager/list_controllers
planning.limit_joint_names: []
planning.lower_limits: []
planning.upper_limits: []
```

Configura también `joint_states_topic`, `relative_reference_frame`, los efectores y los límites de velocidad y aceleración del nuevo modelo. La referencia debe ser un link independiente de los brazos. Para el backend task, configura una única `JointTrajectoryTask` con todos esos joints e interpolación quíntica en su propio paquete de robot. No hay tamaños articulares fijos en el algoritmo.

El launch admite `planner_config_file`, `robot_description_package/file`, `robot_description_semantic_package/file`, `xacro_arguments`, `srdf_xacro_arguments`, `moveit_config_package`, `joint_limits_file`, `kinematics_file`, `joint_states_topic`, `planning_scene_input_topic`, `relative_reference_frame`, `fixed_frame` y `rviz_config_file`. Los paths pueden ser absolutos o relativos al paquete correspondiente. Cambia conjuntamente URDF, SRDF, límites, configuración y RViz:

```bash
ros2 launch sura_manipulation_actions manipulation_cartesian_actions.launch.py \
  robot_namespace:=my_robot planner_config_file:=/ruta/planner.yaml \
  robot_description_package:=my_description robot_description_file:=urdf/robot.urdf.xacro \
  robot_description_semantic_package:=my_description \
  robot_description_semantic_file:=config/robot.srdf \
  xacro_arguments:='' srdf_xacro_arguments:='' \
  moveit_config_package:=my_description joint_limits_file:=config/limits.yaml \
  kinematics_file:=config/kinematics.yaml fixed_frame:=world \
  joint_states_topic:=/my_robot/joint_states rviz_config_file:=/ruta/my_robot.rviz
```

El launch expande `${robot_namespace}` en los valores del YAML del planificador. El YAML MoveIt existente de Alpha y el RViz de ejemplo contienen nombres `cirtesub/...`: al cambiar namespace, adapta también esos archivos o proporciona versiones propias. Los límites adicionales del ejemplo proceden de `tasks.joint_limits` de la configuración de seguridad Alpha, se mapean por nombre y se intersectan con el modelo cargado; solo afectan a este planificador. Una postura nominal opcional se define mediante `planning.nominal_joint_names` y `planning.nominal_positions`; por defecto se usa la inicial.

## RViz y salidas

| Tópico por defecto | Tipo |
| --- | --- |
| `/cirtesub/moveit/monitored_planning_scene` | `moveit_msgs/PlanningScene` |
| `/cirtesub/moveit/display_planned_path` | `moveit_msgs/DisplayTrajectory` |
| `/cirtesub/bimanual_planner/joint_trajectory` | `trajectory_msgs/JointTrajectory` |
| `/cirtesub/bimanual_planner/arm_a_path`, `arm_b_path` | `nav_msgs/Path` de las herramientas izquierda y derecha |
| `/cirtesub/manipulation/markers` | `visualization_msgs/MarkerArray` del último plan |

El resultado de la acción lleva `joint_trajectory`, `nominal_progress`, `facing_path`, `left_path` y `right_path`. Los markers (namespaces `bimanual_cartesian/...`) muestran los paths de ambas herramientas, la línea final entre ellas (`facing_line`), los ejes de apuntado finales (`facing_axes`) y las poses finales. Usan `relative_reference_frame`, son `frame_locked` y comparten el publicador `manipulation_marker_visualization` con las demás acciones: un plan nuevo sustituye al anterior. Los paths llevan timestamp cero y se refrescan a 10 Hz.

Los marcadores interactivos del panel RQT definen distancia y roll arrastrando las herramientas; el apuntado se mantiene siempre encarado.

## Método y resolución de validación

Las seis filas son: apuntado izquierdo (2), apuntado derecho (2), roll y distancia. Las angulares usan `planning.orientation_weight` y la distancia `planning.position_weight`. Los módulos separan contexto de modelo/escena, planificación, visualización y transporte; la temporización tiene su módulo propio y el planificador valida los segmentos geométricos. La optimización secuencial usa Eigen y OSQP (`osqp_vendor`), FK y jacobianos de MoveIt, transformados desde el marco de cada cadena al marco común del modelo. Minimiza error de facing, cambios entre waypoints, movimiento articular ponderado respecto al inicio y distancia a la postura nominal. Los pesos no sustituyen la aceptación por límites articulares, tolerancias de facing y colisiones.

Se usa la solución anterior como semilla, hasta 100 iteraciones, ocho semillas locales deterministas y seis niveles de subdivisión; el máximo es 2.000 waypoints y se respeta el presupuesto del goal. El suavizado mantiene bloqueado el primer punto y solo acepta cambios que conservan restricciones. Se temporiza con `IterativeParabolicTimeParameterization` y los factores efectivos del goal (defaults Alpha `0.1 / 0.1`); después se valida la curva quíntica que se ejecutará. Puede subdividir, volver a temporizar y dilatar uniformemente el tiempo para cumplir los límites dinámicos. Los puntos incluyen q/v/a y tiempos estrictamente crecientes desde cero.

Antes de temporizar, cada segmento articular se muestrea con al menos cuatro subdivisiones, aumentando según el desplazamiento máximo por joint (`0.01 rad` o `0.001 m`). En la curva quíntica se comprueban analíticamente extremos de posición, velocidad y aceleración. FK, restricciones cartesianas y colisiones se muestrean con al menos cuatro subdivisiones, con intervalos máximos de `0.01 s` y desplazamientos por joint acotados por la velocidad máxima analítica y las resoluciones anteriores. Los límites de muestras por segmento son 4.096 y 20.000 respectivamente; superarlos produce fallo. Estos parámetros son configurables.

La validación geométrica tiene resolución numérica finita, no constituye una prueba de colisión continua. Un fallo de búsqueda significa que no se encontró una solución válida dentro del presupuesto, no que la pose sea globalmente inalcanzable. Los obstáculos que cambien después del despacho requieren la supervisión de ejecución del sistema existente.

## Pruebas

Las suites C++ cubren la geometría compartida (jacobiano por diferencias finitas y feedforward), el planner de facing (error inicial cero, roll, rechazos, base fija, revalidación), el servidor, la tarea (`FacingReference` y caducidad) y la simulación STPIK. Las pruebas de postura inicial cubren la selección por coste, los límites durante el reposicionamiento, la ejecución continua, los cambios de estado inicial y offsets, y la cancelación. Desde la raíz del workspace:

```bash
cd /home/salva/sura_ws_new_new
colcon test --packages-select sura_manipulation_actions task_priority_kinematic_control task_priority_kinematic_control_rqt
colcon test-result --verbose
```

## Backend `facing`

Se elige por goal (`execution_backend:=facing`) o como valor del servidor.
El valor `pose` del launch común se trata como `facing`. El servicio
`.../task_priority/check_facing_execution` comprueba cada tarea configurada
sin cambiar la jerarquía. Con `task_priority_controller` activo, habilita
`Facing_max_distance`, `Facing_pointing`, `Facing_roll` y `Facing_distance`
sobre los frames de herramienta del planificador. Deshabilita `left_pose`,
`right_pose` y `bimanual_joint_trajectory` según `pairs.<nombre>.disabled_tasks`.

| Tarea | Prioridad en Alpha y Bravo | Función |
| --- | --- | --- |
| `Facing_max_distance` | 3 | Límite euclídeo con activación a 0.45 m, consigna de retención 0.43 m y límite duro 0.50 m. |
| `Facing_pointing` | 24 | Igualdad de cuatro filas para apuntar ambas herramientas. Define la geometría de referencia. |
| `Facing_roll` | 25 | Banda de roll activa cuando ambos ejes están alineados. |
| `Facing_distance` | 26 | Igualdad de distancia firmada. |

Con `use_stpik: true`, `check_cartesian_trajectory` recibe `facing_path`,
`facing_timing` y la lista ordenada de tareas de seguimiento y seguridad
antes del primer envío. Las tareas de seguridad conservan sus propios
límites y participan en la simulación sin recibir la referencia. STPIK
trata cualquier distancia euclídea en modo `set_based` como límite físico.
Si la simulación falla, la acción devuelve el código y mensaje de STPIK. Con
`use_stpik: false`, el servidor empieza directamente después de comprobar
la disponibilidad de la jerarquía.

Cada 10 ms el servidor publica el mismo `FacingReference` en
`.../tasks/<id>/facing_reference` de cada tarea de seguimiento, con feedforward
`dref/ds · ds/dt` calculado con el reloj ROS. Un plan con nominal articular
también publica en `.../tasks/robot_nominal/reference`, con las seis filas de
base enmascaradas. Ese modo requiere `robot_nominal` habilitada por debajo de
las tareas de igualdad de facing. STPIK usa la nominal y `nominal_progress`
como fuente de tiempo en ese caso.

El seguimiento mide las seis filas geométricas de la primera tarea y aplica
la rampa de tolerancias y las reglas de activación de roll. El servidor
comprueba `execution.facing_path_tolerance` durante el recorrido y
`execution.facing_goal_tolerance` hasta `execution.goal_time_tolerance`
después de terminar el perfil. Al detenerse deja las referencias publicadas
con velocidad cero.

`pairs.<nombre>.facing_tasks` tiene por defecto
`[Facing_pointing, Facing_roll, Facing_distance]`. Una lista vacía usa
`pairs.<nombre>.facing_task` (`Facing_pointing` por defecto).
`pairs.<nombre>.facing_guard_tasks` tiene por defecto
`[Facing_max_distance]`. Un valor `[]` en la configuración de launch
deja vacía la lista de guardas comprobada por el servidor. Un ID presente en
ambas listas conserva su función de seguridad. Las comprobaciones de
disponibilidad y de offsets abarcan ambas listas. Solo las tareas de
seguimiento requieren un suscriptor de referencia.
Los tópicos de la primera tarea de seguimiento pueden configurarse con
`facing_reference_topic` y `arms.<arm>.facing_offset_topic`.
