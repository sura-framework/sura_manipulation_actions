#pragma once

#include "sura_manipulation_actions/facing_geometry.hpp"
#include "sura_manipulation_actions/facing_tracking.hpp"
#include "sura_manipulation_actions/msg/facing_path.hpp"
#include "sura_manipulation_actions/msg/facing_reference.hpp"

namespace sura_manipulation_actions::facing
{

inline Eigen::Vector3d fromMessage(const geometry_msgs::msg::Vector3 & message)
{
  return {message.x, message.y, message.z};
}

inline geometry_msgs::msg::Vector3 toMessage(const Eigen::Vector3d & value)
{
  geometry_msgs::msg::Vector3 message;
  message.x = value.x(); message.y = value.y(); message.z = value.z();
  return message;
}

inline msg::FacingPath toMessage(
  const PureAxis & left_goal, const PureAxis & right_goal, const std::vector<Knot> & knots,
  const ToleranceRamp & ramp = {})
{
  msg::FacingPath message;
  message.tolerance_ramp = ramp.ramp;
  message.ramp_near_distance = ramp.near_distance;
  message.ramp_far_distance = ramp.far_distance;
  message.ramp_max_tolerance = ramp.max_tolerance;
  message.ramp_final_window = ramp.final_window;
  message.ramp_start_progress = ramp.start_progress;
  message.left_goal_axis = toMessage(left_goal.vector());
  message.right_goal_axis = toMessage(right_goal.vector());
  for (const auto & knot : knots) {
    msg::FacingPathPoint point;
    point.progress = knot.progress;
    point.left_pointing_axis = toMessage(knot.reference.left_axis);
    point.right_pointing_axis = toMessage(knot.reference.right_axis);
    point.roll_angle = knot.reference.roll;
    point.distance = knot.reference.distance;
    message.points.push_back(point);
  }
  return message;
}

inline ToleranceRamp rampFromMessage(const msg::FacingPath & message)
{
  return {message.tolerance_ramp, message.ramp_near_distance, message.ramp_far_distance,
    message.ramp_max_tolerance, message.ramp_final_window, message.ramp_start_progress};
}

inline bool fromMessage(
  const msg::FacingPath & message, PureAxis & left_goal, PureAxis & right_goal, Path & path,
  std::string & error)
{
  if (!pureAxis(fromMessage(message.left_goal_axis), left_goal, error) ||
    !pureAxis(fromMessage(message.right_goal_axis), right_goal, error)) {return false;}
  if (!rampFromMessage(message).valid()) {error = "Invalid facing tolerance ramp"; return false;}
  std::vector<Knot> knots;
  for (const auto & point : message.points) {
    Knot knot;
    knot.progress = point.progress;
    knot.reference.left_axis = fromMessage(point.left_pointing_axis);
    knot.reference.right_axis = fromMessage(point.right_pointing_axis);
    knot.reference.roll = point.roll_angle;
    knot.reference.distance = point.distance;
    knots.push_back(knot);
  }
  return path.init(std::move(knots), error);
}

// Settings shared by the facing check and the initial-posture preparation action.
template<typename Source, typename Destination>
void copyCheckSettings(const Source & source, Destination & destination)
{
  destination.trajectory.header.frame_id = source.trajectory.header.frame_id;
  destination.task_id = source.task_id;
  destination.tolerance_orientation = source.tolerance_orientation;
  destination.path_tolerance = source.path_tolerance;
  destination.goal_tolerance = source.goal_tolerance;
  destination.goal_time_tolerance = source.goal_time_tolerance;
  TrackingParameters::fromGoal(source).write(destination);
  destination.facing_path = source.facing_path;
  destination.facing_timing = source.facing_timing;
  destination.facing_tasks = source.facing_tasks;
  destination.facing_guard_tasks = source.facing_guard_tasks;
  destination.facing_disabled_tasks = source.facing_disabled_tasks;
  destination.transition_joint_tolerance = source.transition_joint_tolerance;
  destination.transition_timeout = source.transition_timeout;
  destination.facing_motion_limits = source.facing_motion_limits;
  destination.facing_orientation_fraction = source.facing_orientation_fraction;
  destination.facing_orientation_phase_distance = source.facing_orientation_phase_distance;
  destination.facing_angular_step = source.facing_angular_step;
}

// Reference at a progress value; progress_rate (ds/dt) turns path derivatives into feedforward.
inline msg::FacingReference referenceMessage(
  const PureAxis & left_goal, const PureAxis & right_goal, const Path & path,
  double progress, double progress_rate)
{
  ReferenceRate rate;
  const auto reference = path.sample(progress, &rate);
  msg::FacingReference message;
  message.left_goal_axis = toMessage(left_goal.vector());
  message.right_goal_axis = toMessage(right_goal.vector());
  message.left_pointing_axis = toMessage(reference.left_axis);
  message.right_pointing_axis = toMessage(reference.right_axis);
  message.roll_angle = reference.roll;
  message.distance = reference.distance;
  message.left_pointing_rate = toMessage(rate.left_axis * progress_rate);
  message.right_pointing_rate = toMessage(rate.right_axis * progress_rate);
  message.roll_rate = rate.roll * progress_rate;
  message.distance_rate = rate.distance * progress_rate;
  return message;
}

}  // namespace sura_manipulation_actions::facing
