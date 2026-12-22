# Planificación bimanual de *facing*

`PlanBimanualCartesianTrajectory` acerca y orienta las dos herramientas a partir
del estado medido. El servidor genera un camino geométrico y el controlador aplica
su jerarquía al seguirlo. La acción deja el plan pendiente por defecto y el
operador activa las tareas y los controladores.

## Lanzamiento y lifecycle

Primero debe estar disponible el modelo del robot, su TF, sus estados articulares y la escena con los obstáculos actuales. La lectura requiere estados recientes de todas las articulaciones independientes de una variable del modelo, también las pasivas, incluidas las que no se mueven en este plan, porque también afectan a las colisiones. El estado de la base se mantiene fijo durante el cálculo.

```bash
ros2 launch sura_manipulation_actions manipulation_actions.launch.py \
  use_rviz:=true
ros2 lifecycle set /plan_bimanual_cartesian_trajectory_lifecycle_action_server configure
ros2 lifecycle set /plan_bimanual_cartesian_trajectory_lifecycle_action_server activate
```

El launch no realiza estas transiciones ni activa ningún controlador. `configure` crea la acción y los servicios, como en el servidor joint; `activate` habilita los intentos de ejecución; estando inactivo se puede preparar un plan, pero no despacharlo. `deactivate`, `cleanup` y `shutdown` cancelan el trabajo actual y descartan el plan pendiente. Para recargar configuración, usa `cleanup` y vuelve a configurar.

El launch común reúne las acciones articulares y cartesianas, incluyendo la
acción cartesiana de un brazo. El launch `manipulation_cartesian_actions.launch.py`
se conserva como entrada independiente para la acción bimanual; utiliza uno u
otro para evitar servidores duplicados.

La acción por defecto es `/cirtesub/manipulation/plan_bimanual_cartesian_trajectory`, de tipo `sura_manipulation_actions/action/PlanBimanualCartesianTrajectory`.

## Offsets de la punta y la ranura

El servidor lee `use_left_offset` y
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
For plans approved by STPIK during the initial posture search, the server
checks each offset again before publishing references.
`facing.offset_replan_tolerance` defaults to 0.002 m of translation at index
0 and 0.02 rad of tilt of the offset's local z axis at index 1. The check
ignores roll about that axis. Send a new goal if either tolerance is exceeded.

## Goal y restricciones

| Campo | Significado |
| --- | --- |
| `left_pointing_axis`, `right_pointing_axis` | Eje puro con signo (±x, ±y, ±z) de cada herramienta, en su propio frame, que apunta a la otra. |
| `roll_angle` | Roll relativo alrededor de la línea izquierda → derecha [rad]. `NaN` mantiene el medido. |
| `distance` | Distancia entre herramientas [m], no menor que `planning.facing_min_distance`. |
| `cartesian_step` | Resolución de la previsualización. No positivo usa el YAML. |
| `velocity_scaling`, `acceleration_scaling` | Factores de los límites geométricos en `(0, 1]`; cero usa el YAML. |
| `pointing_tolerance`, `roll_tolerance`, `distance_tolerance`, `planning_time` | Se validan, pero no se usan. Aplican `execution.facing_*_tolerance`, `planning.budget` y `planning.wt_budget`. |
| `execute` | `false`: publicar y esperar el servicio de ejecución. |
| `use_stpik` | Simula el seguimiento antes de ejecutar. Obligatorio con cualquiera de las dos opciones de optimización. |
| `optimize_initial_posture` | Busca una postura inicial de los brazos y planifica desde ella. Por defecto, `false`. Requiere `use_stpik`. Excluye `optimize_trajectory_nominal`. |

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

## Rampa de tolerancias

**Rampa de tolerancias por distancia.** El campo `tolerance_ramp` del goal (0 a 1, por defecto 0) afloja las tolerancias de apuntado y roll cuando las herramientas están cerca: `tol = min(base · (1 + 99 · rampa · w), max_tolerance)`, nunca menor que la base, con `w = (lejos - d) / (lejos - cerca)` recortado a [0, 1] y `d` la distancia de la referencia en ese punto. En el último `facing_ramp_final_window` del progreso `w` se desvanece, así que el final exige la tolerancia base. La distancia no cambia. Parámetros: `planning.facing_ramp_near_distance` (0.03), `far_distance` (0.3), `max_tolerance` (0.5 rad) y `final_window` (0.1; 0 lo desactiva). Viaja en `facing_path`, de modo que optimizador, STPIK y ejecución usan la misma, cada uno sobre su tolerancia base.

## Optimización de toda la trayectoria (`optimize_trajectory_nominal`)

Con `use_stpik: true`, el servidor valida primero el camino geométrico
de STPIK. Si la comprobación falla, IP aún busca desde el estado medido. WT
usa el mejor plan validado o un prefijo muestreado del rollout fallido cuando
hay suficientes muestras. Cualquier candidato necesita una validación de la
secuencia completa. Si ya hay un plan válido, el candidato debe reducir su
coste. Cuando ningún plan pasa, se conserva el diagnóstico de STPIK junto
con `kept_reason`.
`planning.budget` (30 s) cubre el objetivo completo. Cuando se solicita WT,
`planning.ip_fraction` (0.5) acota la fracción del tiempo restante para IP.

Antes del primer movimiento se comprueban los planes retenidos por orden de
coste. Se ejecuta el primero que sigue siendo válido con el estado medido.
El resumen registra el nivel seleccionado y `kept_reason`. Si se registran
motivos de ambas etapas, aparecen en orden IP y WT, separados por ` | `.

## Optimización de la postura inicial (`optimize_initial_posture`)

Requiere STPIK activo. La optimización de toda la
trayectoria incluye esta etapa. Con `execute: false` se puede revisar el plan
antes de ejecutar.

La búsqueda conserva las cuatro filas de apuntamiento y la distancia entre
herramientas. El roll aporta al coste y conserva su tarea de seguridad
configurada. Cada comando de transición incluye la referencia fija de facing
y la muestra articular. El controlador aplica ambas en el mismo ciclo. Las
igualdades de apuntamiento y distancia deben estar activas por encima de
`robot_nominal`, que actúa sobre los brazos en el espacio nulo. La trayectoria
conserva su referencia original al terminar la transición.

`posture.nullspace_tolerance` se usa durante la búsqueda IP. Durante la
transición, el controlador y STPIK usan las filas de apuntamiento y distancia de
`execution.facing_path_tolerance`. La tarea de roll sigue su configuración
habitual. `facing.transition_joint_tolerance` y `facing.transition_timeout`
rigen el asentamiento.

Para dual Alpha, `posture.radius` fija el paso inicial en 0.25 rad.
`posture.screening_stride` y `posture.max_candidates` (3 y 5) fijan la
frecuencia y el máximo de simulaciones de cribado. El resumen incluye el
coste, la separación mínima, las activaciones por tarea y la fracción de
tiempo con alguna tarea set-based activa.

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

La respuesta positiva del servicio de ejecución confirma que se solicitó el intento; el feedback y el resultado de la acción informan de la ejecución real. Si el controlador está desactivado o no disponible, el plan permanece pendiente. Activarlo no ejecuta nada: hay que llamar otra vez al servicio. `--execute` del ejemplo hace el intento inicial automáticamente tras planificar, con la misma política de activación manual.

Antes de mover se comprueban la jerarquía y los offsets, y STPIK revalida el plan elegido. Un plan con postura inicial o nominal optimizadas exige además que las articulaciones sigan a menos de `facing.start_joint_tolerance` del inicio y la base a menos de `execution.base_position_tolerance` y `execution.base_orientation_tolerance`. Si no se cumple, se prueba el plan validado anterior; si no queda ninguno, hay que planificar de nuevo.

## Activación del controlador

El bringup carga `task_priority_controller` sin activarlo. Si `list_controllers` muestra `unconfigured`, configúralo primero:

```bash
ros2 control list_controllers -c /cirtesub/alpha/controller/controller_manager
ros2 control set_controller_state task_priority_controller inactive \
  -c /cirtesub/alpha/controller/controller_manager
```

Actívalo desactivando los controladores incompatibles que estén activos:

```bash
ros2 control switch_controllers -c /cirtesub/alpha/controller/controller_manager \
  --deactivate alpha_left_joint_trajectory_controller alpha_right_joint_trajectory_controller \
  --activate task_priority_controller
```

También puedes hacerlo desde el panel de tareas. El servidor solo consulta el estado del controlador. La selección de tareas se describe en [Ejecución](#ejecución).

## Configurar otros brazos

Usa una copia de `config/bimanual_cartesian_planner.yaml`. Cada brazo requiere un grupo MoveIt de cadena serial y un tip afectado por ese grupo. El grupo de cada pareja debe contener exactamente la unión de las articulaciones activas de sus dos brazos, sin joints compartidos. Se admiten distintos números de articulaciones actuables revolute y prismatic de una variable; los joints pasivos dentro del grupo comandado se rechazan; las cadenas con articulaciones mimic que afecten al tip se rechazan. La configuración se valida al cargar el modelo y al planificar.

Ejemplo de estructura, dentro de `/**: ros__parameters:`:

```yaml
arm_names: [arm_a, arm_b]
relative_reference_frame: robot_base
pair_names: [pair_ab]
arms.arm_a.group: group_a
arms.arm_a.tip_frame: tool_a
arms.arm_b.group: group_b
arms.arm_b.tip_frame: tool_b
pairs.pair_ab.arms: [arm_a, arm_b]
pairs.pair_ab.group: both_groups
pairs.pair_ab.task_controller_name: task_priority_controller
pairs.pair_ab.task_manager_service: /controller_manager/list_controllers
```

Configura también `joint_states_topic`, `relative_reference_frame` y los efectores del nuevo modelo. La referencia debe ser un link independiente de los brazos.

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

El launch expande `${robot_namespace}` en los valores del YAML del planificador. El YAML MoveIt existente de Alpha y el RViz de ejemplo contienen nombres `cirtesub/...`: al cambiar namespace, adapta también esos archivos o proporciona versiones propias.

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

## Pruebas

Las suites C++ cubren la geometría compartida (jacobiano por diferencias finitas y feedforward), el plan geométrico (fases, límites, offsets), el servidor, la tarea (`FacingReference` y caducidad) y la simulación STPIK. Las pruebas de postura inicial cubren la selección por coste, los límites durante el reposicionamiento, la ejecución continua, los cambios de estado inicial y offsets, y la cancelación. Desde la raíz del workspace:

```bash
colcon test --packages-select sura_manipulation_actions task_priority_kinematic_control task_priority_kinematic_control_rqt
colcon test-result --verbose
```

## Ejecución

El servicio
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
Si ningún plan se valida, la acción devuelve el código y mensaje de STPIK. Con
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
