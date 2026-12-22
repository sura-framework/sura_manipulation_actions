#pragma once

#include <atomic>

#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "sura_manipulation_actions/msg/local_prediction_visualization.hpp"
#include "sura_manipulation_actions/msg/disturbance_anchor.hpp"

#include "sura_manipulation_actions/action/check_cartesian_trajectory.hpp"
#include "sura_manipulation_actions/cartesian_moveit_context.hpp"
#include "sura_manipulation_actions/facing_progress_reference.hpp"
#include "sura_manipulation_actions/progress_nominal.hpp"

namespace sura_manipulation_actions
{
enum class LocalPlannerBaseline {None, StpikNominal, Slowed, StopAndRecover};

struct LocalPlannerSettings
{
  bool enabled = false;
  double period = 0.5;
  double blend_time = 0.2;
  double lookahead = 0.0;
  double stale_retry_timeout = 5.0;
  uint32_t stale_retries = 10;
  LocalPlannerBaseline baseline = LocalPlannerBaseline::None;
  double slowed_rate_scale = 0.5;
  double slowed_error_threshold = 0.15;
  double nominal_tolerance = 0.15;
  double operational_tolerance = 0.05;
  // Largest reference offset that may be blended back into the global trajectory.
  // Zero inherits the execution start tolerance of the corresponding coordinate.
  double rejoin_joint_tolerance = 0.0;
  double rejoin_base_position_tolerance = 0.0;
  double rejoin_base_orientation_tolerance = 0.0;
  // Peak speed added to the reference by that blend. Zero keeps blend_time.
  double rejoin_joint_speed = 0.0;
  double rejoin_linear_speed = 0.0;
  double rejoin_angular_speed = 0.0;
  // Longest recovery without new progress. Zero inherits the check timeout.
  double recovery_timeout = 0.0;
  msg::LocalPrediction prediction;
  // A timed-out request retains the slot across executions until it reaches a terminal state.
  std::shared_ptr<std::atomic_bool> prediction_in_flight = std::make_shared<std::atomic_bool>(false);
  bool load(rclcpp_lifecycle::LifecycleNode & node, std::string & error);
  double baselineRate(const msg::RecoveryDiagnostics & diagnostics, double current_rate) const;
  // Duration of the blend that removes the given reference offsets (rad, m, rad).
  double rejoinBlendTime(double joint, double position, double orientation, double minimum) const;
};

struct PredictivePaths
{
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr explored;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr base, predicted, right;
  void configure(const rclcpp::Node::SharedPtr & node, const std::string & prefix, bool bimanual);
  void clear(const std::string & frame, const rclcpp::Time & stamp) const;
  void watch(rclcpp::Node & node, const std::string & checker_action) const;
  void acceptVisualization(uint64_t id, const std::string & frame, const rclcpp::Time & stamp) const;

private:
  using Visualization = msg::LocalPredictionVisualization;
  struct VisualizationState;
  mutable rclcpp::Subscription<Visualization>::SharedPtr subscription_;
  std::shared_ptr<VisualizationState> visualization_;
  rclcpp::TimerBase::SharedPtr visualization_timer_;
  mutable std::string visualization_topic_;
};

struct PredictiveExecutionContext
{
  const CartesianMoveItContext & moveit;
  rclcpp::Node & parameter_node;
  rclcpp_action::Client<action::CheckCartesianTrajectory>::SharedPtr checker;
  const PredictivePaths & paths;
  const LocalPlannerSettings & settings;
  std::string base_frame;
  double state_timeout, state_max_age, check_timeout;
  double joint_tolerance, base_position_tolerance, base_orientation_tolerance;
  std::string checker_action;
};

// Operations on the measured reference. Scheduling and segment acceptance are
// shared regardless of the controller tasks used to track the reference.
struct PredictiveReference
{
  double initial_progress = 0.0;
  double duration = 0.0;
  double goal_time_tolerance = 0.0;
  std::function<PathPhase(double)> nominal_phase;
  std::function<rclcpp::Time()> now;
  std::function<bool()> canceled;
  std::function<bool(double, ToolPoses &, std::string &)> measure;
  std::function<double(double, const ToolPoses &)> confirm;
  std::function<bool(double, double, const ToolPoses &, BaseCoordinates &, std::string &)> track;
  std::function<bool(double, double, const ToolPoses &)> allows;
  std::function<bool(const ToolPoses &)> reached_goal;
  std::function<bool(const ToolPoses &, PathPhase, const WholeBodyNominalSample &, double, double)> rejoined;
  std::function<void(PathPhase, const rclcpp::Time &, msg::RobotNominalReference &)> publish;
  std::function<void(msg::DisturbanceAnchor &)> disturbance_target;
  std::function<void(double, const BaseCoordinates &)> tracking_feedback;
  std::function<void(float, const std::string &, const std::string &)> feedback;
};

// Publish the available decision and rollout diagnostics for a completed prediction attempt.
void emitLocalDiagnostics(const PredictiveReference &, double time, double progress, bool recovering,
  uint64_t disturbance_id, const action::CheckCartesianTrajectory::Result * report,
  bool validated, const std::string & reason);

bool executePredictive(const PredictiveExecutionContext &, const PredictiveReference &,
  action::CheckCartesianTrajectory::Goal, msg::RobotNominalReference & last, std::string & error);
}  // namespace sura_manipulation_actions
