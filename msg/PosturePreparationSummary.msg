uint64 preparation_id
RobotConfiguration configuration
bool baseline_feasible
float64 baseline_cost
float64 cost
float64 minimum_joint_margin
float64 minimum_clearance
float64 peak_tilt
string level
string start_posture_source "measured"
float64 transition_movement_cost
uint32 samples_evaluated
string kept_reason
string[] set_based_tasks
uint32[] set_based_activations
float64 set_based_active_percent
# Integral of the smooth activation indicators, in row-seconds.
float64 smooth_activation_seconds
# Validated plan used for the last accepted refinement's cost comparison.
PostureTaskCost[] incumbent_task_costs
PostureTaskCost[] task_costs
