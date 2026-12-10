std_msgs/Header header
uint64 id
string mode
float64 trigger_progress
bool infeasible
bool canceled
string reason
string[] joint_names
float64[] delta_joints
# Scaled world translation and rotation vector, in x/y/z order.
float64[6] delta_base
float64 tangent_norm
float64 normal_norm
float64 hierarchy_error_norm
