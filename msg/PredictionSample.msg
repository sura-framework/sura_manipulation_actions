# Predicted controlled-point pose in the world frame of the prediction request.
geometry_msgs/Pose tip_pose
float64 elapsed
float64 progress
float64 confirmed_progress
float64 configuration_error
float64[6] cartesian_error
uint32 hierarchy_rank
string[] active_constraints
# Minimum clearance from enabled self-collision tasks, or infinity if none report a distance.
float64 clearance
# Populated for facing; tip_pose is then the left tool.
geometry_msgs/Pose right_tool_pose
# Theorem-2 diagnostics at the sample's geometric progress. Undefined values are NaN.
float64 e_h_norm
float64 e_g_norm
float64 e_t_norm
float64 e_n_norm
float64 operational_coupling
float64 progress_predictor
# Null-space dimension (an integer when available).
float64 d_rec
# Tangent-to-total ratio of the scaled global nominal error at this progress.
float64 rho
# Minimum signed activation margin divided by its local scaled gradient norm.
float64 r_g
# Smallest singular value of the scaled stacked prefix Jacobian.
float64 sigma_min
