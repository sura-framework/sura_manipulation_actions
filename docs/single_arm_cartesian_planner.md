# Planificación cartesiana de un brazo

## Referencias de pose

`PlanCartesianTrajectory` genera el recorrido del efector: posición lineal,
orientación SLERP por el arco corto y un perfil temporal quíntico que empieza y
termina en reposo. La planificación publica el recorrido sin IK; con
`use_stpik: true` (por defecto), STPIK comprueba seguimiento y seguridad con una
copia de la jerarquía del controlador. `desired_path` contiene el recorrido
geométrico. `joint_trajectory`, `base_trajectory` y `base_path` solo se rellenan
con la trayectoria nominal de cuerpo completo.

La referencia se publica a 100 Hz en los topics existentes de `left_pose` o
`right_pose`, expresada en `planning_frame` (`world_ned` por defecto). Las tareas
controlan `cirtesub/alpha_left/standard_jaws_tool` y
`cirtesub/alpha_right/standard_jaws_tool`, tanto en los ejemplos como en el perfil
de arranque `ros2_control_params_dual_alpha.yaml`. El Jacobiano corresponde al
frame de la herramienta. Las tareas, sus prioridades y los pesos del solver
determinan cómo participan la base y los brazos.

Los parámetros `pose.max_linear_velocity`, `pose.max_angular_velocity`,
`pose.max_linear_acceleration` y `pose.max_angular_acceleration` tienen defaults
de 1.0 m/s, 0.5 rad/s, 0.4 m/s² y 0.2 rad/s². `velocity_scaling` y
`acceleration_scaling` escalan esos máximos; cero conserva los factores del YAML.
Limitan la referencia cartesiana; las velocidades reales dependen del solver y
del error de seguimiento. `cartesian_step` y `planning.angular_step` controlan
la resolución del path visualizado. Se conserva `planning.max_waypoints`.

Cada brazo configura `arms.<arm>.pose_task` y
`arms.<arm>.pose_controller_node`. Por defecto los topics se derivan del namespace
de ese nodo y de la tarea: `task_priority/tasks/<task>/target` y `/feedforward`.
El perfil dual Alpha conserva el nodo en
`/cirtesub/alpha/controller/task_priority_controller`, pero el bringup remapea
los topics a `/cirtesub/alpha/controller/task_priority/tasks/<task>/target` y
`/feedforward`. El YAML del planificador configura explícitamente esas rutas
mediante `arms.<arm>.pose_target_topic` y `arms.<arm>.pose_feedforward_topic`.
Para otra distribución de nodos o remapeos, adapta ambos parámetros.
El servidor comprueba los parámetros del controlador y exige que su mundo y su
frame controlado coincidan con los del planificador, y que los topics tengan
suscriptores. La tarea seleccionada debe estar habilitada por el operador;
el planificador no la habilita ni cambia la jerarquía.

El recorrido geométrico y los ejes del objetivo se muestran también en
`/cirtesub/manipulation/markers`, con el mismo publicador común que los demás
planificadores. El productor envía un conjunto completo de markers `ADD` a
`/cirtesub/manipulation/marker_plans`; `manipulation_marker_visualization` limpia
el plan anterior y publica el nuevo conjunto retenido en el topic común.
El nodo debe estar activo al planificar (`launch_marker_visualization:=true`).

Se mantiene el protocolo `execute: false` y ejecución/cancelación del plan
pendiente. El objetivo se transforma y congela al planificar; si la herramienta
se ha desplazado fuera de `tip_path` antes de ejecutar se exige un nuevo plan.
Durante la ejecución se guarda y desactiva temporalmente
`auto_update_target_pose` de la tarea seleccionada. Junto con cada pose se publica
su velocidad lineal y angular de feedforward, con el mismo timestamp y frame.
Se calcula analíticamente: `v = (p_final - p_inicial) * ds/dt` y
`omega = rotacion_vectorial * ds/dt`, donde la rotación sigue el mismo arco corto
de SLERP y está expresada en los ejes del frame de planificación. Para
`u = t/T`, el perfil quíntico usa `ds/dt = 30*u²*(1-u)²/T`.
El feedforward es cero en los extremos, durante la convergencia final y cuando
el reloj ROS no avanza. Las ganancias de las tareas se mantienen sin cambios.
No envíes teleoperación u otras referencias a esa misma tarea mientras ejecuta.
Las tolerancias `tip_path` y `tip_goal` se comprueban por TF en los ejes congelados
del frame original del objetivo; `goal_time_tolerance` permite convergencia final.

El reloj ROS gobierna el avance: pausar simulación lo pausa y un salto hacia
atrás aborta el movimiento. Un TF perdido/obsoleto o exceso de error aborta el
seguimiento. Al terminar o cancelar se publica la pose medida, se anula el
feedforward y se restaura `auto_update_target_pose`; si se pierde TF se conserva
la última medida válida. Si falla la restauración, el resultado lo indica.
El envío por topics conserva la última referencia si desaparece el proceso del
planificador.

Con **Use STPIK** activado en RQT (`use_stpik: true` en el goal), antes de ejecutar
se valida el perfil mediante simulación STPIK aislada
de la jerarquía Task Priority efectiva. Un fallo rechaza el plan; ausencia del
checker, timeout o snapshot obsoleto conservan el plan para reintentar. El check
precede a cualquier publicación o cambio en la tarea real. Consulta
[parámetros, criterios y diagnósticos de STPIK](stpik_check.md).
Las tolerancias de seguimiento se toman del goal, sin un límite cartesiano adicional
en el controlador. Con `use_stpik: false` se omite el check previo y se mantiene
la supervisión del tracking durante la ejecución.

## Planificar la pose de la punta (`use_offset`)

Si la tarea de pose del brazo (`pose_task`, p. ej. `right_pose`) tiene `use_offset: true` en el controlador
(ver `task_priority_kinematic_control`), el planificador trabaja con el **punto controlado**, por ejemplo la
punta de una brida sujeta por la pinza, y no con `standard_jaws_tool`:

- `target_pose` es la pose deseada **de la punta**.
- La pose inicial del recorrido geométrico, los objetivos de mantenimiento y la comprobación de seguimiento
  usan `T_tool · T_tool→punta`, con el offset recibido en el topic de la tarea
  (`<prefijo de la tarea>/offset`, `PoseStamped` en el frame del tool; se deriva de `pose_target_topic`, o se fija
  con `arms.<arm>.pose_offset_topic`).
- El feedforward es la derivada del recorrido de la punta, es decir, la velocidad del punto controlado.
- La validación STPIK usa el offset tal como estaba al capturar la instantánea (congelado durante la simulación).

Cómo usarlo: pon `ros2 param set <controlador> tasks.<pose_task>.use_offset true` (solo se acepta con un offset
reciente) y envía el goal de siempre. Reglas de seguridad:

- Sin offset reciente (más viejo que `pose.offset_max_age`, 0.5 s por defecto) el goal **falla** con
  `No tip offset received` o `Tip offset ... is stale`; nunca se planifica para el tool en silencio.
- `use_offset` se lee al planificar y al ejecutar. Si cambia entre los dos, la ejecución se rechaza (`use_offset of
  the pose task changed since planning`): el plan queda retenido y hay que repetirlo o restaurar el valor.
- Si el offset caduca durante la ejecución, la tarea queda inactiva y la comprobación de seguimiento aborta el
  movimiento.

## Preparación de la postura inicial

`optimize_initial_posture: true` requiere `use_stpik: true`.
El planificador comprueba primero el recorrido desde la postura medida.
Si falla, IP aún puede proponer un recorrido válido. El controlador busca
incrementos en el espacio nulo de la pose del efector y de las igualdades de
prioridad superior. `posture.move_base` permite incluir la base en esa búsqueda
y su valor por defecto es `false`. Con una tarea de pose de rango completo y
seis articulaciones, se conserva la postura medida.

`RECHECK` valida la transición y el recorrido desde el estado medido.
`APPLY` ejecuta la transición del plan seleccionado. `planning.budget` (30 s)
cubre todas las etapas. `planning.ip_fraction` (0.5) acota la fracción del
tiempo restante para IP cuando se solicita WT. `posture.radius` fija el paso
inicial (0,15 en coordenadas generalizadas). `posture.duration` y
`posture.settle` fijan los tiempos de movimiento y asentamiento (6 y 4 s).

## Trayectoria nominal de cuerpo completo (`robot_nominal`)

`optimize_trajectory_nominal: true` incluye la preparación de la postura inicial.
El controlador toma como semilla la simulación STPIK desde esa postura. El SQP
mantiene fijo el primer nudo y propone cambios en el resto del recorrido. Sin
un plan válido, puede partir de un prefijo muestreado del rollout fallido.
La nominal debe superar la validación STPIK completa y reducir el coste si
ya hay un plan válido. Se revalida el estado antes de ejecutar.

El resultado `proposal` incluye el nivel elegido (`stpik`, `ip` o `wt`), el
coste, `kept_reason` y las métricas de seguridad. Cuando se elige
`wt`, el planificador publica la nominal en
`<controller>/task_priority/tasks/robot_nominal/reference` sincronizada con el
perfil de la herramienta y rellena `joint_trajectory`, `base_trajectory` y
`base_path`.

## Arranque

Con el robot, TF y estados disponibles:

```bash
ros2 launch sura_manipulation_actions manipulation_actions.launch.py \
  use_rviz:=true use_rqt:=true
ros2 lifecycle set /plan_cartesian_trajectory_lifecycle_action_server configure
ros2 lifecycle set /plan_cartesian_trajectory_lifecycle_action_server activate
```

El launch comparte un SRDF con raíz `world_joint` floating y frame `world_ned`
entre los cuatro servidores y RViz. No activa controladores: para ejecutar deben
estar activos `task_priority_controller` y la tarea de pose del brazo.

## Goal

| Campo | Significado |
| --- | --- |
| `arm` | Brazo configurado, por ejemplo `alpha_left`. |
| `target_pose` | Pose absoluta de la pinza en cualquier frame TF. Vacío selecciona `world_ned`; sello cero usa un instante común reciente. |
| `tracking_tolerances` | Tolerancias de la pinza durante el recorrido y al final, y tiempo adicional de llegada. |
| `cartesian_step` | Resolución del recorrido visualizado; no positivo usa configuración. |
| `velocity_scaling`, `acceleration_scaling` | Escalan los límites cartesianos; cero usa configuración. |
| `use_stpik` | Comprueba el recorrido con STPIK antes de moverse. |
| `optimize_initial_posture`, `optimize_trajectory_nominal` | Optimizaciones descritas arriba. Requieren `use_stpik`. |
| `use_predictive_local_planner` | Usa el [planificador local](predictive_local_planner.md). Requiere la trayectoria nominal. |
| `execute` | False permite revisar el plan antes de ejecutar. |
| `position_tolerance`, `orientation_tolerance`, `planning_time` | Se validan, pero no se usan. `planning.budget` y `planning.wt_budget` limitan el cálculo. |

El objetivo se transforma una vez al mundo y queda congelado, también cuando
la ejecución está pendiente. Un objetivo en `base_link` significa un punto
fijado en el mundo desde la pose inicial de la base.

`tip_path` y `tip_goal` contienen XYZ y componentes del error log SO(3), en los
ejes del frame de entrada, congelados al planificar. Arrays vacíos usan
configuración (0.02 m/0.3 rad); un cero explícito es estricto.
`goal_time_tolerance` cero usa 0.5 s.

## Ejecución y cancelación

```bash
ros2 service call /plan_cartesian_trajectory_lifecycle_action_server/execute_pending_trajectory std_srvs/srv/Trigger '{}'
ros2 service call /plan_cartesian_trajectory_lifecycle_action_server/cancel_pending_trajectory std_srvs/srv/Trigger '{}'
```

Un plan obsoleto exige otro goal; activar el controlador no inicia el plan por sí
solo. Mientras la preparación de postura mueve el robot, el controlador reserva las
tareas y rechaza otros cambios. Si se cancela o falla, las tareas vuelven a su
estado anterior con los objetivos en el estado medido.

## RQT, resultados y visualización

La pestaña **Cartesian** muestra las tolerancias y el frame editable.
**Read Current Pose (TF)** lee la pinza en el frame seleccionado. Cambiar el frame
transforma la pose escrita para conservar el objetivo físico; si falta TF, se
conserva el frame anterior. Los errores de la pinza aparecen en feedback.

Los tópicos incluyen `/cirtesub/cartesian_planner/base_trajectory` y `base_path`,
además de `joint_trajectory`, `path` y `desired_path`. Paths y markers quedan en
el mundo. `DisplayTrajectory` incluye el estado floating; el visualizador común
publica el último plan en `/cirtesub/manipulation/markers`, con namespaces
`cartesian/desired_path` y `cartesian/target`.

### Objetivos interactivos independientes de RQT

El launch unificado arranca `planning_marker_server`, un proceso independiente con
executor propio. Puede servir los markers a RViz con RQT cerrado. La pestaña
Cartesian solo recibe su estado confirmado y envía ediciones/reservas mediante
`PlanningTargetState` y `UpdatePlanningTarget`, definidos en este paquete. No se
han cambiado las acciones de planificación ni las tablas de errores de RQT.

En RViz selecciona **Interact** y estos valores de **Interactive Markers Namespace**:

- Cartesiana: `/cirtesub/manipulation/cartesian_goal_markers`.
- Bimanual: `/cirtesub/manipulation/bimanual_cartesian_goal_markers`.

La propiedad es un namespace sin `/update`. Los archivos RViz suministrados ya
lo configuran correctamente. RQT muestra los servicios de edición en **Planning
target service**, por defecto `/cirtesub/manipulation/planning_targets/cartesian/update`
y `/cirtesub/manipulation/planning_targets/bimanual/update`. El estado está en
los tópicos hermanos `/state`, con QoS transient local para reconexión.

**Read Current Pose (TF)** pide la pose al nodo. Arrastrar una pinza actualiza RQT;
editar campos solicita una actualización al nodo. Las dos pinzas bimanuales definen solo `pB-pA` y
`RB*RAᵀ`, con base fija: sus dos poses absolutas no son restricciones del plan.

Antes de enviar un goal, RQT obtiene una reserva confirmada y el objetivo congelado.
La vista cartesiana queda fijada en `world_ned` con el mismo instante TF del goal,
conservando el frame de entrada para las tolerancias. El nodo sigue el UUID y el
estado de la acción, bloquea los markers durante el plan y libera la edición al
terminar o cancelar. Cerrar RQT no destruye el servidor. Si se pierde el editor y
no puede determinarse el goal activo, conserva la reserva y explica cómo liberarla
explícitamente tras cancelar la acción; no supone que el robot haya terminado.

También puede arrancarse por separado:

```bash
ros2 launch task_priority_kinematic_control_rqt planning_markers.launch.py
```

No arranques dos autoridades para el mismo robot: usa `launch_planning_markers:=false`
en el launch unificado si ya tienes una. Tras actualizar, cierra el RQT anterior
antes de relanzar para eliminar los servicios de la implementación antigua.
Con **Mostrar objetivos en RViz** desmarcado se mantiene la entrada manual sin
necesitar el nodo de markers. Las nuevas interfaces requieren regeneración mediante
la compilación del usuario.

Las interfaces deben regenerarse y sus clientes reconstruirse. Las pruebas C++
requieren compilación posterior del usuario; Codex no ejecuta builds sin petición
explícita. Las validaciones de interfaces, YAML, xacro y pruebas Python no necesitan
compilar C++.
