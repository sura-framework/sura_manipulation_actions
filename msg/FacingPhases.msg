# Progress where the orientation phase ends. Zero disables phase limits and costs.
float64 stage
# The orientation phase is free in joint space inside the limits below.
bool joint_phase
# Allowed tool distance during the orientation phase [m].
float64 min_distance
float64 max_distance
# Maximum pointing angles from the final goal axes [rad].
float64 left_angle
float64 right_angle
# Allowed roll error [rad]: abs(wrap(goal roll - measured roll - roll_center)) <= roll_half.
float64 roll_center
float64 roll_half
