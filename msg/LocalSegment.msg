# Local execution time is carried by the trajectory knots. Progress indexes the
# original global path and can repeat or decrease during recovery.
float64[] progress
trajectory_msgs/JointTrajectory joints
trajectory_msgs/MultiDOFJointTrajectory base
# Optional progress tangents at each knot for C1 interpolation.
float64[] progress_rates
