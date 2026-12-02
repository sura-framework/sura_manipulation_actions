# Path of the end-effectors facing reference, parametrized by progress.
# Pure signed goal axes (+-x, +-y, +-z); they also define the zero of the roll.
geometry_msgs/Vector3 left_goal_axis
geometry_msgs/Vector3 right_goal_axis
FacingPathPoint[] points
# Pointing and roll tolerances grow while the reference distance is small; see
# facing::ToleranceRamp. Zero ramp keeps the given tolerances everywhere.
float64 tolerance_ramp 0.0
float64 ramp_near_distance 0.03
float64 ramp_far_distance 0.3
float64 ramp_max_tolerance 0.5
float64 ramp_final_window 0.1
# The ramp applies from this progress onward, with its final window relative to that span.
float64 ramp_start_progress 0.0
