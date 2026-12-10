# Predicted tip or tool poses in the check goal's reference frame.
geometry_msgs/Pose[] poses
bool rejoined
string strategy
float64 cost
# Projection ratio for the candidate's initial posture target.
float64 rho
# For facing, poses contains the left tool and right_poses contains its paired samples.
geometry_msgs/Pose[] right_poses
# Diagnostics from the first and last evaluated rollout samples, before visualization.
RecoveryDiagnostics first_diagnostics
RecoveryDiagnostics last_diagnostics
# Sign of net progress per elapsed rollout second. NaN if no interval was sampled.
float64 mean_progress_rate_sign
