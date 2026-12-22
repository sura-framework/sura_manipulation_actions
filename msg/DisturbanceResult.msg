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
float64 applied_tangent_norm
float64 applied_normal_norm
float64 initial_tangent_norm
float64 initial_normal_norm
float64 initial_hierarchy_error_norm
bool relative_to_current
# Measured displacement at release, projected onto the basis at application start.
float64 achieved_tangent_norm
float64 achieved_normal_norm
float64 release_residual_norm
# Tool translation in metres: requested, planned, and measured at release.
float64 requested_tool_displacement
float64 applied_tool_displacement
float64 achieved_tool_displacement
bool reference_reached
bool settled_before_capture
float64 settle_wait_seconds
# Wall time of the asynchronous preflight planner.
float64 plan_seconds
