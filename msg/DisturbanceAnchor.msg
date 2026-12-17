uint64 id
float64 progress
float64 position_scale
float64 angle_scale
bool fixed_base
bool cancel
# The frozen command also defines the targets of synchronized hold tasks.
RobotNominalReference command
# Geometric whole-body nominal at progress, regardless of the active stream.
RobotNominalReference nominal
string pose_task
geometry_msgs/Pose pose_target
string[] facing_tasks
FacingReference facing_target
