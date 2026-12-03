#include "sura_manipulation_actions/bimanual_cartesian_planner.hpp"

namespace sura_manipulation_actions::bimanual_cartesian
{
namespace
{
Eigen::Isometry3d rightTipPose(
  const Eigen::Isometry3d & left, const Eigen::Isometry3d & measured_right,
  const facing::PureAxis & left_goal, const facing::PureAxis & right_goal,
  const facing::Reference & reference)
{
  const Eigen::Vector3d direction = left.rotation() * reference.left_axis;
  const Eigen::Vector3d right_direction = -direction;
  Eigen::Isometry3d right = Eigen::Isometry3d::Identity();
  right.translation() = left.translation() + reference.distance * direction;
  const auto left_roll = facing::rollReferenceAxis(left.rotation(), left_goal);
  const auto right_roll = facing::rollReferenceAxis(Eigen::Matrix3d::Identity(), right_goal);
  Eigen::Vector3d left_projection = left_roll - direction.dot(left_roll) * direction;
  Eigen::Vector3d right_projection =
    right_roll - reference.right_axis.dot(right_roll) * reference.right_axis;
  if (left_projection.squaredNorm() * right_projection.squaredNorm() <= facing::kRollMinSquaredNorm) {
    // At a roll singularity, align the pointing axis with the smallest rotation
    // from the measured right orientation.
    right.linear() = Eigen::Quaterniond::FromTwoVectors(
      measured_right.rotation() * reference.right_axis, right_direction).toRotationMatrix() *
      measured_right.rotation();
    return right;
  }
  left_projection.normalize();
  right_projection.normalize();
  const Eigen::Vector3d world_roll = Eigen::AngleAxisd(reference.roll, direction) * left_projection;
  Eigen::Matrix3d local_basis, world_basis;
  local_basis << reference.right_axis, right_projection, reference.right_axis.cross(right_projection);
  world_basis << right_direction, world_roll, right_direction.cross(world_roll);
  right.linear() = world_basis * local_basis.transpose();
  return right;
}
}  // namespace

bool planGeometricFacing(
  const moveit::core::RobotState & start, const Arm & left, const Arm & right,
  const GoalSpec & goal, const Options & options, facing::MotionLimits limits,
  PlannedTrajectory & output, std::string & error)
{
  if (!std::isfinite(goal.cartesian_step) || goal.cartesian_step <= 0.0 ||
    !std::isfinite(options.angular_step) || options.angular_step <= 0.0)
  {error = "Facing preview sampling steps must be finite and positive"; return false;}
  PlannedTrajectory plan;
  const auto & request = goal.facing;
  const auto measured_left = left.controlledPose(start);
  const auto measured_right = right.controlledPose(start);
  if (!facing::pureAxis(request.left_pointing_axis, plan.facing_left_goal, error) ||
    !facing::pureAxis(request.right_pointing_axis, plan.facing_right_goal, error) ||
    !facing::endpoints(measured_left, measured_right, plan.facing_left_goal, plan.facing_right_goal,
      request.roll, request.distance, options.facing_min_distance,
      plan.facing_start, plan.facing_target, error, false))
  {return false;}

  // One segment per phase keeps the geometry linear in each phase's progress.
  // The timing supplies the easing at both ends.
  facing::Path path;
  if (!path.init(facing::stagedKnots(plan.facing_start, plan.facing_target,
      options.facing_orientation_fraction, nullptr, options.angular_step, 0.002, 1,
      request.orientation_phase_distance), error))
  {return false;}
  plan.facing_path = path.knots();
  limits.angular_velocity *= options.velocity_scaling;
  limits.linear_velocity *= options.velocity_scaling;
  limits.angular_acceleration *= options.acceleration_scaling;
  limits.linear_acceleration *= options.acceleration_scaling;
  if (!limits.valid()) {error = "Facing motion limits must be finite and positive"; return false;}
  std::vector<msg::FacingPhaseTiming> phases;
  plan.initial_arm_a_pose = measured_left;
  plan.progress_values.push_back(0.0);
  plan.facing_right_poses.push_back(measured_right);
  const int preview_budget = std::max(1,
    (options.max_waypoints - 1) / static_cast<int>(plan.facing_path.size() - 1));
  for (std::size_t i = 1; i < plan.facing_path.size(); ++i) {
    const auto & from = plan.facing_path[i - 1];
    const auto & to = plan.facing_path[i];
    phases.push_back(facing::phaseTiming(from, to, limits));
    double distance = 0.0, angle = 0.0;
    facing::changes(from.reference, to.reference, distance, angle);
    const int segments = static_cast<int>(std::clamp(
        std::ceil(std::max(distance / goal.cartesian_step, angle / options.angular_step)),
        1.0, static_cast<double>(preview_budget)));
    for (int j = 1; j <= segments; ++j) {
      const double s = j == segments ? to.progress :
        from.progress + (to.progress - from.progress) * j / segments;
      plan.progress_values.push_back(s);
      plan.facing_right_poses.push_back(rightTipPose(measured_left, measured_right,
        plan.facing_left_goal, plan.facing_right_goal, path.sample(s)));
    }
  }
  plan.facing_timing.emplace();
  if (!plan.facing_timing->init(phases, error)) {return false;}
  const auto & model_frame = start.getRobotModel()->getModelFrame();
  plan.reference_frame = goal.reference_frame.empty() ? model_frame : goal.reference_frame;
  if (plan.reference_frame != model_frame) {
    plan.model_from_reference = start.getGlobalLinkTransform(plan.reference_frame);
  }
  output = std::move(plan);
  return true;
}

}  // namespace sura_manipulation_actions::bimanual_cartesian
