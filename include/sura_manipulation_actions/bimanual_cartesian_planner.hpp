#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <Eigen/Geometry>

#include "sura_manipulation_actions/controller_collision_model.hpp"
#include "sura_manipulation_actions/facing_geometry.hpp"
#include "sura_manipulation_actions/facing_timing.hpp"
#include "sura_manipulation_actions/msg/facing_phases.hpp"

#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace sura_manipulation_actions::bimanual_cartesian
{

// Apply the tool-local offset to a pose and, if supplied, its model-frame Jacobian.
Eigen::Isometry3d controlledTip(
  const Eigen::Isometry3d & tool, const std::optional<Eigen::Isometry3d> & offset,
  Eigen::MatrixXd * jacobian = nullptr);

struct Arm
{
  std::string name;
  std::string group_name;
  std::string tip_frame;
  std::string controller_action;
  std::string controller_name;
  std::string manager_service;
  std::vector<std::string> joint_names;
  // Optional group containing this arm and the floating vehicle root.
  std::string whole_body_group_name;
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
  std::string task_action;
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
  double pointing_tolerance = 0.0;
  double roll_tolerance = 0.0;
  double distance_tolerance = 0.0;
};

// GoalSpec::facing drives the bimanual planner. The remaining Cartesian target and
// tolerance fields belong to the single-arm planner.
struct GoalSpec
{
  FacingGoal facing;
  // Empty selects the model frame. The reference must not move with either arm.
  std::string reference_frame;
  // p = p_arm_b - p_arm_a, R = R_arm_b * R_arm_a^T in reference axes.
  Eigen::Isometry3d relative_target = Eigen::Isometry3d::Identity();
  Eigen::Vector3d relative_position_tolerance = Eigen::Vector3d::Zero();
  Eigen::Vector3d relative_orientation_tolerance = Eigen::Vector3d::Zero();
  double planning_time = 5.0;
  double cartesian_step = 0.005;
  // Single-arm order: world XYZ, world ZYX Euler roll/pitch/yaw, arm joints.
  // Empty fixes the base and permits every selected-arm articulation.
  std::vector<bool> available_dofs;
  // Absolute targets and nominal paths remain in reference_frame. Cartesian
  // tolerances are evaluated in these fixed, snapshot world axes.
  Eigen::Isometry3d world_from_tolerance = Eigen::Isometry3d::Identity();
  // Resolved absolute XYZ/RPY limits; empty means no additional pose bounds.
  std::vector<double> base_lower_limits;
  std::vector<double> base_upper_limits;
  std::vector<double> base_velocity_limits;
  std::vector<double> base_acceleration_limits;
};

struct Options
{
  int max_iterations = 100;
  int max_waypoints = 2000;
  int max_subdivision_depth = 6;
  int recovery_seeds = 8;
  int smoothing_passes = 2;
  int max_timing_refinements = 6;
  double angular_step = 0.05;
  double position_weight = 10.0;
  double orientation_weight = 2.0;
  double continuity_weight = 5.0;
  // Active arm variable order of the combined MoveIt group, independent of A/B.
  // Empty means zero additional movement penalties.
  std::vector<double> weights;
  double nominal_weight = 0.1;
  double smoothness_weight = 0.5;
  double damping = 0.001;
  double max_joint_step = 0.05;
  double max_prismatic_step = 0.005;
  double validation_joint_step = 0.01;
  double validation_prismatic_step = 0.001;
  double validation_time_step = 0.01;
  double velocity_scaling = 0.1;
  double acceleration_scaling = 0.1;
  // Facing: closer tools make the line between them (and the task) undefined.
  double facing_min_distance = 0.02;
  // Facing: progress fraction used to reach the pointing axes and the roll before the
  // distance changes; 0 changes everything simultaneously.
  double facing_orientation_fraction = 0.4;
  // true plans the orientation phase in joint space inside the limits below instead of
  // following a facing reference. The distance phase always follows it within tolerance.
  bool facing_joint_phase = false;
  // Joint-space phase limits, which protect whatever links both tools. The distance stays
  // within the margin of [start, phase target] and, if positive, below the maximum; each
  // pointing angle and the roll stay within the margin of their start-to-goal range.
  double facing_phase_distance_margin = 0.05;
  double facing_phase_max_distance = 0.0;
  double facing_phase_pointing_margin = 0.35;
  double facing_phase_roll_margin = 0.35;
  // Distance-dependent relaxation of the pointing and roll tolerances.
  facing::ToleranceRamp facing_ramp;
  // Facing rows [left pointing (2), right pointing (2), roll, distance] accepted on the
  // timed interpolation between waypoints, ramped like the goal tolerances. Waypoints keep
  // the goal tolerances. Empty keeps the goal tolerances everywhere; the facing backend
  // sets its tracking tolerances because the controller follows the facing reference
  // and the joint trajectory is only its nominal.
  std::vector<double> facing_interpolation_tolerance;
  double position_epsilon = 1.0e-6;
  double orientation_epsilon = 1.0e-6;
  bool optimize_trajectory = true;
  std::map<std::string, std::pair<double, double>> tightened_limits;
  std::string self_collision_model = "controller";
  ControllerCollisionModel controller_collision;
  std::map<std::string, std::pair<double, double>> tp_joint_limits;
  double tp_joint_alpha = 0.0;
  double tp_joint_delta = 0.0;
  double tp_activation_buffer = 0.005;
  std::map<std::string, double> nominal_positions;
  std::string base_joint_name = "world_joint";
  std::string base_frame = "cirtesub/base_link";
  std::vector<double> base_velocity_limits{0.2, 0.2, 0.2, 0.3, 0.3, 0.3};
  std::vector<double> base_acceleration_limits{0.2, 0.2, 0.2, 0.3, 0.3, 0.3};
  std::vector<double> base_weights{10.0, 10.0, 10.0, 20.0, 20.0, 10.0};
};

struct InitialPostureOptions
{
  double movement_weight = 0.05;
  double joint_weight = 1.0;
  double clearance_weight = 1.0;
  double joint_buffer = 0.20;
  double clearance_buffer = 0.06;
  double budget = 30.0;
  int candidates = 24;
  int stpik_candidates = 3;

  bool valid() const;
};

msg::FacingPhases facingPhases(
  const facing::Reference & from, const facing::Reference & to, double stage,
  double stage_distance, const FacingGoal & goal, const Options & options);

struct PlannedTrajectory
{
  robot_trajectory::RobotTrajectoryPtr trajectory;
  trajectory_msgs::msg::JointTrajectory joint_trajectory;
  trajectory_msgs::msg::MultiDOFJointTrajectory base_trajectory;
  Eigen::Isometry3d base_reference_pose = Eigen::Isometry3d::Identity();
  std::vector<bool> available_dofs;
  // One geometric progress value per joint waypoint or desired tool pose sample.
  std::vector<double> progress_values;
  std::string reference_frame;
  Eigen::Isometry3d model_from_reference = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d initial_arm_a_pose = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d initial_relative_pose = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d relative_target = Eigen::Isometry3d::Identity();
  // Bimanual only: the facing reference as a function of progress (path knots), from the
  // measured configuration to the goal; progress_values places each waypoint on it.
  facing::PureAxis facing_left_goal, facing_right_goal;
  facing::Reference facing_start, facing_target;
  std::vector<facing::Knot> facing_path;
  std::optional<facing::Timing> facing_timing;
  // Model-frame preview of the right controlled tip. The left stays at initial_arm_a_pose.
  std::vector<Eigen::Isometry3d> facing_right_poses;
  msg::FacingPhases facing_phases;
  bool facing_repositioning = false;
  double repositioning_end_progress = 0.0;
  msg::FacingPhases repositioning_phases;
};

bool planGeometricFacing(
  const moveit::core::RobotState & start, const Arm & left, const Arm & right,
  const GoalSpec & goal, const Options & options, facing::MotionLimits limits,
  PlannedTrajectory & output, std::string & error);

struct InitialPostureProposal
{
  struct Candidate
  {
    PlannedTrajectory facing, repositioning;
    double cost, largest_joint_move, minimum_joint_margin, minimum_clearance;
  };

  PlannedTrajectory facing, repositioning;
  double measured_cost = std::numeric_limits<double>::infinity();
  double proposed_cost = std::numeric_limits<double>::infinity();
  double largest_joint_move = 0.0;
  double minimum_joint_margin = std::numeric_limits<double>::infinity();
  double minimum_clearance = std::numeric_limits<double>::infinity();
  std::vector<Candidate> alternatives;

  void select(const Candidate & candidate);
  std::string summary() const;
};

class BimanualCartesianPlanner
{
public:
  using CancelCheck = std::function<bool()>;
  using Progress = std::function<void(double, const std::string &)>;

  bool optimizeInitialPosture(
    const planning_scene::PlanningSceneConstPtr & scene, const moveit::core::RobotState & start,
    const Arm & arm_a, const Arm & arm_b, const Pair & pair, const GoalSpec & goal,
    const Options & options, const InitialPostureOptions & search,
    InitialPostureProposal & output, std::string & message,
    const CancelCheck & canceled = {}, const Progress & progress = {}) const;

  // Validate the measured state during repositioning against the original phase limits.
  static bool validateRepositioningState(
    const planning_scene::PlanningSceneConstPtr & scene, const Arm & arm_a, const Arm & arm_b,
    const FacingGoal & goal, const Options & options, const PlannedTrajectory & plan,
    std::string & error);

  bool plan(
    const planning_scene::PlanningSceneConstPtr & scene,
    const moveit::core::RobotState & start,
    const Arm & arm_a,
    const Arm & arm_b,
    const Pair & pair,
    const GoalSpec & goal,
    const Options & options,
    PlannedTrajectory & output,
    std::string & message,
    const CancelCheck & canceled = {},
    const Progress & progress = {}) const;

  bool validatePlan(
    const planning_scene::PlanningSceneConstPtr & scene,
    const Arm & arm_a,
    const Arm & arm_b,
    const Pair & pair,
    const GoalSpec & goal,
    const Options & options,
    const PlannedTrajectory & plan,
    std::string & message,
    const CancelCheck & canceled = {}) const;

  // Same boundary polynomials as joint_trajectory_controller: q/v/a -> quintic,
  // q/v -> cubic, positions -> linear. Times are seconds from trajectory start.
  static bool sampleTrajectory(
    const trajectory_msgs::msg::JointTrajectory & trajectory,
    double elapsed,
    trajectory_msgs::msg::JointTrajectoryPoint & sample,
    std::string & message);

  static Eigen::Isometry3d interpolateRelativePose(
    const Eigen::Isometry3d & initial,
    const Eigen::Isometry3d & target,
    double progress);

  static Eigen::Isometry3d relativePoseInReference(
    const Eigen::Isometry3d & model_from_arm_a,
    const Eigen::Isometry3d & model_from_arm_b,
    const Eigen::Isometry3d & model_from_reference);

  static Eigen::Vector3d orientationError(
    const Eigen::Matrix3d & target, const Eigen::Matrix3d & current);
};

}  // namespace sura_manipulation_actions::bimanual_cartesian
