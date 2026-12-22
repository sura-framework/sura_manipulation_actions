# Empty arrays use configured defaults. Arrays have six entries: XYZ and
# rotation-vector components in the frozen target reference axes. Explicit zero
# is a strict tolerance.
float64[] tip_path
float64[] tip_goal
# Zero uses the configured convergence allowance.
builtin_interfaces/Duration goal_time_tolerance
