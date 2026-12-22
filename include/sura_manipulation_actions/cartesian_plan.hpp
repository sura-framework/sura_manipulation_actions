#pragma once

#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <Eigen/Geometry>

#include "sura_manipulation_actions/facing_geometry.hpp"
#include "sura_manipulation_actions/facing_timing.hpp"

#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace sura_manipulation_actions::bimanual_cartesian
{

// Apply the tool-local offset to a pose.
inline Eigen::Isometry3d controlledTip(
  const Eigen::Isometry3d & tool, const std::optional<Eigen::Isometry3d> & offset)
{
  return offset ? tool * *offset : tool;
}

struct Arm
{
  std::string name;
  std::string group_name;
  std::string tip_frame;
  std::vector<std::string> joint_names;
  std::optional<Eigen::Isometry3d> tip_offset;

  Eigen::Isometry3d controlledPose(const moveit::core::RobotState & state) const
  {
    return controlledTip(state.getGlobalLinkTransform(tip_frame), tip_offset);
  }
};

struct Pair
{
  std::vector<std::string> arm_names;
  std::string group_name;
  std::string task_controller_name;
  std::string task_manager_service;
};

// Bimanual goal: arm A (left) and arm B (right) face each other. Axes are pure signed
// axes of each controlled frame; see facing_geometry.hpp for the row definitions.
struct FacingGoal
{
  Eigen::Vector3d left_pointing_axis = Eigen::Vector3d::UnitX();
  Eigen::Vector3d right_pointing_axis = Eigen::Vector3d::UnitX();
  // NaN keeps the measured roll.
  double roll = std::numeric_limits<double>::quiet_NaN();
  double distance = 0.0;
  // Distance at the end of the orientation phase; negative keeps the measured one.
  double orientation_phase_distance = -1.0;
};

// The bimanual server uses facing; the single-arm server uses the absolute tip target.
struct GoalSpec
{
  FacingGoal facing;
  // Empty selects the model frame. The reference must not move with either arm.
  std::string reference_frame;
  Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
  double cartesian_step = 0.005;
  // Cartesian tolerances are evaluated in these fixed world axes.
  Eigen::Isometry3d world_from_tolerance = Eigen::Isometry3d::Identity();
};

struct Options
{
  int max_waypoints = 2000;
  double angular_step = 0.05;
  double velocity_scaling = 0.1;
  double acceleration_scaling = 0.1;
  // Facing: closer tools make the line between them (and the task) undefined.
  double facing_min_distance = 0.02;
  // Facing: progress fraction used to reach the pointing axes and the roll before the
  // distance changes; 0 changes everything simultaneously.
  double facing_orientation_fraction = 0.4;
  // Distance-dependent relaxation of the pointing and roll tolerances.
  facing::ToleranceRamp facing_ramp;
};

struct PlannedTrajectory
{
  robot_trajectory::RobotTrajectoryPtr trajectory;
  trajectory_msgs::msg::JointTrajectory joint_trajectory;
  trajectory_msgs::msg::MultiDOFJointTrajectory base_trajectory;
  // One geometric progress value per joint waypoint or desired tool pose sample.
  std::vector<double> progress_values;
  std::string reference_frame;
  Eigen::Isometry3d model_from_reference = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d initial_arm_a_pose = Eigen::Isometry3d::Identity();
  // Bimanual only: the facing reference as a function of progress (path knots), from the
  // measured configuration to the goal; progress_values places each waypoint on it.
  facing::PureAxis facing_left_goal, facing_right_goal;
  facing::Reference facing_start, facing_target;
  std::vector<facing::Knot> facing_path;
  std::optional<facing::Timing> facing_timing;
  // Model-frame preview of the right controlled tip. The left stays at initial_arm_a_pose.
  std::vector<Eigen::Isometry3d> facing_right_poses;
};

bool planGeometricFacing(
  const moveit::core::RobotState & start, const Arm & left, const Arm & right,
  const GoalSpec & goal, const Options & options, facing::MotionLimits limits,
  PlannedTrajectory & output, std::string & error);

}  // namespace sura_manipulation_actions::bimanual_cartesian
