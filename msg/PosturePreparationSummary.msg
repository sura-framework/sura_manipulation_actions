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
uint32 ip_candidates_validated
float64 ip_sampling_seconds
float64 ip_refinement_seconds
float64 ip_validation_seconds
# wt comparison over the set-based tasks included in the preventive SQP.
string[] prevention_task_ids
float64 prevention_before
float64 prevention_after
float64 planned_stage1_activation
float64 incumbent_stage1_activation
float64 activation_tie_tolerance 0.01
string nominal_selection_reason
string nominal_seed
# Zero is the configured band, positive numbers are whole-trajectory relaxations.
int32 nominal_relaxation_step -1
float64 nominal_path_band_fraction
float64 nominal_hold_band
float64 nominal_seed_seconds
float64 nominal_sqp_seconds
float64 nominal_validation_seconds
# Wall time across pre-execution STPIK checks, motion and settling.
float64 pre_execution_stpik_seconds
float64 transition_motion_seconds
float64 transition_settle_seconds
string kept_reason
string[] set_based_tasks
uint32[] set_based_activations
float64 set_based_active_percent
# Integral of the smooth activation indicators, in row-seconds.
float64 smooth_activation_seconds
# Validated plan used for the last accepted refinement's cost comparison.
PostureTaskCost[] incumbent_task_costs
PostureTaskCost[] task_costs
