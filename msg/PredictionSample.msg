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
