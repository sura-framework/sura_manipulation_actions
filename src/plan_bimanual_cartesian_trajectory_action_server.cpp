#include "sura_manipulation_actions/plan_bimanual_cartesian_trajectory_action_server.hpp"
#include "sura_manipulation_actions/cartesian_trajectory_timing.hpp"
#include "predictive_pose_messages.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include <sstream>

#include "builtin_interfaces/msg/duration.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "moveit/robot_model/revolute_joint_model.h"
#include "moveit/robot_state/robot_state.h"

namespace sura_manipulation_actions
{
namespace
{
using GetParameters = rcl_interfaces::srv::GetParameters;
constexpr std::array<const char *, 2> facing_sides{"left", "right"};
using CheckAction = sura_manipulation_actions::action::CheckCartesianTrajectory;
// robot_nominal mask: no base row, every arm joint.
std::vector<bool> armsOnlyMask(std::size_t joints)
{
  std::vector<bool> mask(6 + joints, true);
  std::fill(mask.begin(), mask.begin() + 6, false);
  return mask;
}

template<typename T>
T parameter(rclcpp_lifecycle::LifecycleNode & node, const std::string & name, const T & fallback)
{
  if (node.has_parameter(name)) {
    const auto parameter = node.get_parameter(name);
    if constexpr (std::is_same_v<T, std::vector<std::string>> ||
      std::is_same_v<T, std::vector<double>>)
    {
      // ROS/launch can infer a different array type for an untyped YAML [].
      // An empty array still means no configured names/limits/nominal entries.
      const auto value = parameter.get_parameter_value().to_value_msg();
      if (parameter.get_type() >= rclcpp::ParameterType::PARAMETER_BYTE_ARRAY &&
        value.byte_array_value.empty() && value.bool_array_value.empty() &&
        value.integer_array_value.empty() && value.double_array_value.empty() &&
        value.string_array_value.empty()) {return T{};}
    }
    return parameter.get_value<T>();
  }
  return node.declare_parameter<T>(name, fallback);
}

Eigen::Vector3d vector(const geometry_msgs::msg::Vector3 & msg)
{
  return {msg.x, msg.y, msg.z};
}

std::vector<std::string> activeVariables(const moveit::core::JointModelGroup * group)
{
  std::vector<std::string> names;
  for (const auto * joint : group->getActiveJointModels()) {
    const auto & variables = joint->getVariableNames();
    names.insert(names.end(), variables.begin(), variables.end());
  }
  return names;
}

}  // namespace

PlanBimanualCartesianTrajectoryActionServer::PlanBimanualCartesianTrajectoryActionServer(
  const rclcpp::NodeOptions & options)
: LifecycleNode(
    "plan_bimanual_cartesian_trajectory_lifecycle_action_server",
    rclcpp::NodeOptions(options).automatically_declare_parameters_from_overrides(true)) {}

PlanBimanualCartesianTrajectoryActionServer::~PlanBimanualCartesianTrajectoryActionServer()
{
  cleanupResources();
}

std::string PlanBimanualCartesianTrajectoryActionServer::topic(const std::string & suffix) const
{
  std::string prefix = robot_namespace_;
  while (!prefix.empty() && prefix.front() == '/') {prefix.erase(0, 1);}
  while (!prefix.empty() && prefix.back() == '/') {prefix.pop_back();}
  return (prefix.empty() ? std::string() : "/" + prefix) + "/" + suffix;
}

bool PlanBimanualCartesianTrajectoryActionServer::loadConfiguration(std::string & error)
{
  robot_namespace_ = parameter<std::string>(*this, "robot_namespace", "cirtesub");
  moveit_namespace_ = parameter<std::string>(*this, "moveit_namespace", "moveit");
  action_name_ = parameter<std::string>(*this, "action_name", topic("manipulation/plan_bimanual_cartesian_trajectory"));
  execution_backend_ = parameter<std::string>(*this, "execution_backend", "controller");
  // The shared launch passes "pose" to every Cartesian server; here it selects facing.
  if (execution_backend_ == "pose") {execution_backend_ = "facing";}
  if (execution_backend_ != "controller" && execution_backend_ != "task" && execution_backend_ != "facing") {
    error = "execution_backend must be controller, task or facing"; return false;
  }
  fixed_frame_ = parameter<std::string>(*this, "visualization.fixed_frame", "");
  relative_reference_frame_ = parameter<std::string>(*this, "relative_reference_frame", "");
  planning_time_ = parameter<double>(*this, "planning.default_planning_time", 5.0);
  cartesian_step_ = parameter<double>(*this, "planning.cartesian_step", 0.005);
  state_timeout_ = parameter<double>(*this, "current_state_timeout", 2.0);
  state_max_age_ = parameter<double>(*this, "current_state_max_age", 2.0);
  facing_start_joint_tolerance_ = parameter<double>(*this, "facing.start_joint_tolerance", 0.02);
  start_joint_tolerance_ = parameter<double>(*this, "execution.start_joint_tolerance", 0.001);
  start_prismatic_tolerance_ = parameter<double>(*this, "execution.start_prismatic_tolerance", 0.0001);
  base_position_tolerance_ = parameter<double>(*this, "execution.base_position_tolerance", 0.005);
  base_orientation_tolerance_ = parameter<double>(*this, "execution.base_orientation_tolerance", 0.01);
  if (!local_planner_.load(*this, error)) {return false;}
  if (!std::isfinite(local_planner_.period) || local_planner_.period <= 0.0) {
    error = "local_planner.period must be finite and positive"; return false;
  }
  const std::vector<double> positive{planning_time_, cartesian_step_, state_timeout_, state_max_age_,
    facing_start_joint_tolerance_, start_joint_tolerance_, start_prismatic_tolerance_, base_position_tolerance_, base_orientation_tolerance_};
  if (std::any_of(positive.begin(), positive.end(), [](double value) {return !std::isfinite(value) || value <= 0.0;})) {
    error = "Planning, state, and execution tolerance defaults must be finite and positive"; return false;
  }
  auto & p = planner_options_;
  p.max_iterations = static_cast<int>(parameter<int64_t>(*this, "planning.max_iterations", 100));
  p.max_waypoints = static_cast<int>(parameter<int64_t>(*this, "planning.max_waypoints", 2000));
  p.max_subdivision_depth = static_cast<int>(parameter<int64_t>(*this, "planning.max_subdivision_depth", 6));
  p.recovery_seeds = static_cast<int>(parameter<int64_t>(*this, "planning.recovery_seeds", 8));
  p.smoothing_passes = static_cast<int>(parameter<int64_t>(*this, "planning.smoothing_passes", 2));
  p.max_timing_refinements = static_cast<int>(parameter<int64_t>(*this, "planning.max_timing_refinements", 6));
  p.angular_step = parameter<double>(*this, "planning.angular_step", 0.05);
  p.position_weight = parameter<double>(*this, "planning.position_weight", 10.0);
  p.orientation_weight = parameter<double>(*this, "planning.orientation_weight", 2.0);
  p.continuity_weight = parameter<double>(*this, "planning.continuity_weight", 5.0);
  p.weights = parameter<std::vector<double>>(*this, "planning.weights", {});
  for (const double weight : p.weights) {
    if (!std::isfinite(weight) || weight < 0.0) {
      error = "planning.weights must be finite and non-negative";
      return false;
    }
  }
  p.nominal_weight = parameter<double>(*this, "planning.nominal_weight", 0.1);
  p.smoothness_weight = parameter<double>(*this, "planning.smoothness_weight", 0.5);
  p.damping = parameter<double>(*this, "planning.damping", 0.001);
  p.max_joint_step = parameter<double>(*this, "planning.max_joint_step", 0.05);
  p.max_prismatic_step = parameter<double>(*this, "planning.max_prismatic_step", 0.005);
  p.validation_joint_step = parameter<double>(*this, "planning.validation_joint_step", 0.01);
  p.validation_prismatic_step = parameter<double>(*this, "planning.validation_prismatic_step", 0.001);
  p.validation_time_step = parameter<double>(*this, "planning.validation_time_step", 0.01);
  p.position_epsilon = parameter<double>(*this, "planning.position_epsilon", 1e-6);
  p.orientation_epsilon = parameter<double>(*this, "planning.orientation_epsilon", 1e-6);
  p.velocity_scaling = parameter<double>(*this, "planning.velocity_scaling", 0.1);
  p.acceleration_scaling = parameter<double>(*this, "planning.acceleration_scaling", 0.1);
  p.optimize_trajectory = parameter<bool>(*this, "planning.optimize_trajectory", true);
  p.self_collision_model = parameter<std::string>(*this, "planning.self_collision_model", "controller");
  p.tp_activation_buffer = parameter<double>(*this, "planning.tp_activation_buffer", 0.005);
  if ((p.self_collision_model != "controller" && p.self_collision_model != "moveit" &&
    p.self_collision_model != "both") || !std::isfinite(p.tp_activation_buffer) ||
    p.tp_activation_buffer < 0.0)
  {error = "Invalid planning.self_collision_model or planning.tp_activation_buffer"; return false;}
  p.facing_min_distance = parameter<double>(*this, "planning.facing_min_distance", 0.02);
  p.facing_orientation_fraction = parameter<double>(*this, "planning.facing_orientation_fraction", 0.4);
  if (!std::isfinite(p.facing_orientation_fraction) || p.facing_orientation_fraction < 0.0 ||
    p.facing_orientation_fraction >= 1.0)
  {error = "planning.facing_orientation_fraction must be in [0, 1)"; return false;}
  if (!std::isfinite(p.facing_min_distance) || p.facing_min_distance <= 0.0) {
    error = "planning.facing_min_distance must be finite and positive"; return false;
  }
  p.facing_joint_phase = parameter<bool>(*this, "planning.facing_joint_orientation_phase", true);
  p.facing_phase_distance_margin = parameter<double>(*this, "planning.facing_phase_distance_margin", 0.05);
  p.facing_phase_max_distance = parameter<double>(*this, "planning.facing_phase_max_distance", 0.0);
  p.facing_phase_pointing_margin = parameter<double>(*this, "planning.facing_phase_pointing_margin", 0.35);
  p.facing_phase_roll_margin = parameter<double>(*this, "planning.facing_phase_roll_margin", 0.35);
  for (const double value : {p.facing_phase_distance_margin, p.facing_phase_max_distance,
    p.facing_phase_pointing_margin, p.facing_phase_roll_margin})
  {
    if (!std::isfinite(value) || value < 0.0) {
      error = "planning.facing_phase_* limits must be finite and non-negative"; return false;
    }
  }
  posture_stpik_budget_ = parameter<double>(*this, "planning.initial_posture.stpik_budget", 60.0);
  transition_joint_tolerance_ = parameter<double>(*this, "facing.transition_joint_tolerance", 0.02);
  transition_timeout_ = parameter<double>(*this, "facing.transition_timeout", 20.0);
  const double max_budget = std::chrono::duration<double>(
    std::chrono::steady_clock::duration::max() / 2).count();
  if (!std::isfinite(posture_stpik_budget_) || posture_stpik_budget_ <= 0.0 ||
    posture_stpik_budget_ >= max_budget || !std::isfinite(transition_joint_tolerance_) ||
    transition_joint_tolerance_ <= 0.0 || !std::isfinite(transition_timeout_) ||
    transition_timeout_ <= 0.0 || transition_timeout_ >= max_budget)
  {error = "Invalid initial posture STPIK budget or facing transition tolerance/timeout"; return false;}
  auto & ramp = p.facing_ramp;
  ramp.near_distance = parameter<double>(*this, "planning.facing_ramp_near_distance", 0.03);
  ramp.far_distance = parameter<double>(*this, "planning.facing_ramp_far_distance", 0.3);
  ramp.max_tolerance = parameter<double>(*this, "planning.facing_ramp_max_tolerance", 0.5);
  ramp.final_window = parameter<double>(*this, "planning.facing_ramp_final_window", 0.1);
  if (!ramp.valid()) {
    error = "planning.facing_ramp_*: need 0 <= near < far, max_tolerance > 0 and final_window in [0, 1]";
    return false;
  }
  const auto limit_names = parameter<std::vector<std::string>>(*this, "planning.limit_joint_names", {});
  const auto lower = parameter<std::vector<double>>(*this, "planning.lower_limits", {});
  const auto upper = parameter<std::vector<double>>(*this, "planning.upper_limits", {});
  if (limit_names.size() != lower.size() || lower.size() != upper.size()) {
    error = "Named tightened joint limits have inconsistent lengths"; return false;
  }
  for (std::size_t i = 0; i < limit_names.size(); ++i) {
    if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] > upper[i] ||
      !p.tightened_limits.emplace(limit_names[i], std::make_pair(lower[i], upper[i])).second)
    {error = "Invalid or duplicate tightened joint limit: " + limit_names[i]; return false;}
  }
  const auto nominal_names = parameter<std::vector<std::string>>(*this, "planning.nominal_joint_names", {});
  const auto nominal = parameter<std::vector<double>>(*this, "planning.nominal_positions", {});
  if (nominal_names.size() != nominal.size()) {error = "Named nominal posture lengths differ"; return false;}
  for (std::size_t i = 0; i < nominal.size(); ++i) {
    if (!std::isfinite(nominal[i]) || !p.nominal_positions.emplace(nominal_names[i], nominal[i]).second) {
      error = "Invalid or duplicate nominal joint: " + nominal_names[i]; return false;
    }
  }
  execution_options_.controller_wait_timeout = parameter<double>(*this, "execution.controller_wait_timeout", 5.0);
  execution_options_.acceptance_timeout = parameter<double>(*this, "execution.acceptance_timeout", 2.0);
  execution_options_.start_delay = parameter<double>(*this, "execution.start_delay", 3.0);
  execution_options_.execution_wait_margin = parameter<double>(*this, "execution.wait_margin", 5.0);
  execution_options_.feedback_rate = parameter<double>(*this, "execution.feedback_rate", 10.0);
  const auto & execution = execution_options_;
  if (!std::isfinite(execution.controller_wait_timeout) || execution.controller_wait_timeout <= 0.0 ||
    !std::isfinite(execution.acceptance_timeout) || execution.acceptance_timeout <= 0.0 ||
    !std::isfinite(execution.start_delay) || execution.start_delay <= execution.acceptance_timeout ||
    !std::isfinite(execution.execution_wait_margin) || execution.execution_wait_margin <= 0.0 ||
    !std::isfinite(execution.feedback_rate) || execution.feedback_rate <= 0.0)
  {error = "Invalid execution timing; start_delay must exceed acceptance_timeout"; return false;}
  const auto arm_names = parameter<std::vector<std::string>>(*this, "arm_names", {});
  for (const auto & name : arm_names) {
    const auto prefix = "arms." + name + ".";
    bimanual_cartesian::Arm arm;
    arm.name = name;
    arm.group_name = parameter<std::string>(*this, prefix + "group", name);
    arm.tip_frame = parameter<std::string>(*this, prefix + "tip_frame", "");
    arm.controller_action = parameter<std::string>(*this, prefix + "controller_action", "");
    arm.controller_name = parameter<std::string>(*this, prefix + "controller_name", "");
    arm.manager_service = parameter<std::string>(*this, prefix + "manager_service", "");
    if (name.empty() || !arms_.emplace(name, arm).second) {error = "Empty or duplicate arm name"; return false;}
  }
  const auto pair_names = parameter<std::vector<std::string>>(*this, "pair_names", {});
  std::set<std::set<std::string>> registered_pairs;
  for (const auto & name : pair_names) {
    const auto prefix = "pairs." + name + ".";
    bimanual_cartesian::Pair pair;
    pair.arm_names = parameter<std::vector<std::string>>(*this, prefix + "arms", {});
    pair.group_name = parameter<std::string>(*this, prefix + "group", "");
    pair.task_action = parameter<std::string>(*this, prefix + "task_action", "");
    pair.task_controller_name = parameter<std::string>(*this, prefix + "task_controller_name", "");
    pair.task_manager_service = parameter<std::string>(*this, prefix + "task_manager_service", "");
    if (pair.arm_names.size() != 2 || pair.arm_names[0] == pair.arm_names[1] ||
      !arms_.count(pair.arm_names[0]) || !arms_.count(pair.arm_names[1]) ||
      !registered_pairs.insert(std::set<std::string>(pair.arm_names.begin(), pair.arm_names.end())).second ||
      !pairs_.emplace(name, pair).second)
    {error = "Invalid or duplicate pair: " + name; return false;}
  }
  if (arms_.size() < 2 || pairs_.empty()) {error = "Configure arm_names and pair_names for at least two arms"; return false;}
  // Goals do not select arms: the active pair lists them as [left, right].
  active_pair_ = parameter<std::string>(*this, "active_pair", pair_names.front());
  if (!pairs_.count(active_pair_)) {error = "Unknown active_pair: " + active_pair_; return false;}
  // Facing endpoints are always prepared so that a goal can select the facing backend.
  {
    facing_path_tolerance_ = parameter<std::vector<double>>(*this, "execution.facing_path_tolerance", facing_path_tolerance_);
    facing_goal_tolerance_ = parameter<std::vector<double>>(*this, "execution.facing_goal_tolerance", facing_goal_tolerance_);
    goal_time_tolerance_ = parameter<double>(*this, "execution.goal_time_tolerance", goal_time_tolerance_);
    facing_tracking_.facing_recovery_time = parameter<double>(
      *this, "execution.facing_recovery_time", facing_tracking_.facing_recovery_time);
    facing_tracking_.roll_window_margin = parameter<double>(
      *this, "execution.roll_window_margin", facing_tracking_.roll_window_margin);
    facing_tracking_.roll_band_margin = parameter<double>(
      *this, "execution.roll_band_margin", facing_tracking_.roll_band_margin);
    facing_tracking_.roll_window_time = parameter<double>(
      *this, "execution.roll_window_time", facing_tracking_.roll_window_time);
    facing_tracking_.distance_settle_time = parameter<double>(
      *this, "execution.distance_settle_time", facing_tracking_.distance_settle_time);
    facing_tracking_.distance_drift_limit = parameter<double>(
      *this, "execution.distance_drift_limit", facing_tracking_.distance_drift_limit);
    if (!facing_tracking_.valid()) {
      error = "Facing recovery, roll window and distance settling parameters must be finite and nonnegative";
      return false;
    }
    stpik_timeout_ = parameter<double>(*this, "facing.stpik_timeout", stpik_timeout_);
    facing_prepare_timeout_ = parameter<double>(*this, "facing.prepare_timeout", facing_prepare_timeout_);
    if (!std::isfinite(facing_prepare_timeout_) || facing_prepare_timeout_ <= 0.0) {
      error = "facing.prepare_timeout must be finite and positive"; return false;
    }
    const auto invalid = [](const std::vector<double> & values) {
        return values.size() != 6 || std::any_of(values.begin(), values.end(),
          [](double v) {return !std::isfinite(v) || v < 0.0;});
      };
    if (invalid(facing_path_tolerance_) || invalid(facing_goal_tolerance_) ||
      !std::isfinite(goal_time_tolerance_) || goal_time_tolerance_ < 0.0 ||
      !std::isfinite(stpik_timeout_) || stpik_timeout_ <= 0.0)
    {
      error = "Facing tolerances must contain six finite nonnegative values; stpik_timeout must be positive";
      return false;
    }
    facing_offset_max_age_ = parameter<double>(*this, "facing.offset_max_age", 0.5);
    if (!std::isfinite(facing_offset_max_age_) || facing_offset_max_age_ <= 0.0) {
      error = "facing.offset_max_age must be finite and positive"; return false;
    }
    facing_offset_replan_tolerance_ = parameter<std::vector<double>>(
      *this, "facing.offset_replan_tolerance", facing_offset_replan_tolerance_);
    if (facing_offset_replan_tolerance_.size() != 2 ||
      std::any_of(facing_offset_replan_tolerance_.begin(), facing_offset_replan_tolerance_.end(),
        [](double value) {return !std::isfinite(value) || value < 0.0;}))
    {error = "facing.offset_replan_tolerance needs finite nonnegative position and angle"; return false;}
    const auto & pair = pairs_.at(active_pair_);
    const auto prefix = "pairs." + active_pair_ + ".";
    const auto manager_suffix = pair.task_manager_service.rfind("/controller_manager/list_controllers");
    const auto arm_manager = parameter<std::string>(*this, "arm_manager_namespace", "controller");
    const auto controller_namespace = manager_suffix != std::string::npos ?
      pair.task_manager_service.substr(0, manager_suffix) : topic(arm_manager);
    const auto legacy_task = parameter<std::string>(*this, prefix + "facing_task", "Facing_pointing");
    facing_.tasks = parameter<std::vector<std::string>>(*this, prefix + "facing_tasks",
      {"Facing_pointing", "Facing_roll", "Facing_distance"});
    facing_.guard_tasks = parameter<std::vector<std::string>>(*this, prefix + "facing_guard_tasks",
      {"Facing_max_distance"});
    // Humble launch uses one empty string to pass an explicitly empty array.
    if (facing_.guard_tasks == std::vector<std::string>{""}) {facing_.guard_tasks.clear();}
    // Older configurations may still list the distance guard as a follower.
    auto & followers = facing_.tasks;
    const auto & guards = facing_.guard_tasks;
    followers.erase(std::remove_if(followers.begin(), followers.end(), [&guards](const auto & id) {
        return std::find(guards.begin(), guards.end(), id) != guards.end();
      }), followers.end());
    if (facing_.tasks.empty()) {facing_.tasks.push_back(legacy_task);}
    const auto checked_tasks = facing_.checkedTasks();
    if (std::set<std::string>(checked_tasks.begin(), checked_tasks.end()).size() !=
      checked_tasks.size())
    {error = "Facing task IDs must be unique for pair: " + active_pair_; return false;}
    auto & limits = facing_motion_limits_;
    limits.angular_velocity = parameter<double>(*this, "facing.angular_velocity", 0.2);
    limits.linear_velocity = parameter<double>(*this, "facing.linear_velocity", 0.02);
    limits.angular_acceleration = parameter<double>(*this, "facing.angular_acceleration", 0.2);
    limits.linear_acceleration = parameter<double>(*this, "facing.linear_acceleration", 0.02);
    if (!limits.valid()) {
      error = "Facing velocity and acceleration limits must be finite and positive"; return false;
    }
    facing_.nominal_task = parameter<std::string>(*this, prefix + "nominal_task", "robot_nominal");
    facing_.controller_node = parameter<std::string>(*this, prefix + "facing_controller_node",
      controller_namespace + "/" +
      (pair.task_controller_name.empty() ? "task_priority_controller" : pair.task_controller_name));
    const auto task_prefix = controller_namespace + "/task_priority/tasks/";
    const auto task_topic = task_prefix + facing_.tasks.front();
    facing_.offsets.resize(checked_tasks.size());
    for (std::size_t task = 0; task < checked_tasks.size(); ++task) {
      for (std::size_t i = 0; i < facing_sides.size(); ++i) {
        auto & offset = facing_.offsets[task][i];
        offset = std::make_shared<FacingOffset>();
        offset->topic = task_prefix + checked_tasks[task] + "/" + facing_sides[i] + "_offset";
        if (task == 0) {
          offset->topic = parameter<std::string>(*this, "arms." + pair.arm_names[i] + ".facing_offset_topic",
            offset->topic);
        }
        if (offset->topic.empty()) {error = "Facing offset topic cannot be empty"; return false;}
      }
    }
    facing_.reference_topics = {parameter<std::string>(*this, prefix + "facing_reference_topic",
      task_topic + "/facing_reference")};
    for (std::size_t i = 1; i < facing_.tasks.size(); ++i) {
      facing_.reference_topics.push_back(task_prefix + facing_.tasks[i] + "/facing_reference");
    }
    facing_.nominal_topic = parameter<std::string>(*this, prefix + "nominal_reference_topic",
      controller_namespace + "/task_priority/tasks/" + facing_.nominal_task + "/reference");
    facing_.check_action = parameter<std::string>(*this, prefix + "facing_stpik_action",
      controller_namespace + "/task_priority/check_cartesian_trajectory");
    facing_.prepare_action = parameter<std::string>(*this, prefix + "facing_prepare_action",
      controller_namespace + "/task_priority/prepare_cartesian_posture");
    facing_.ready_service = parameter<std::string>(*this, prefix + "facing_ready_service",
      controller_namespace + "/task_priority/check_facing_execution");
    facing_.disabled_tasks = parameter<std::vector<std::string>>(*this, prefix + "disabled_tasks",
      std::vector<std::string>{"left_pose", "right_pose", "bimanual_joint_trajectory"});
    if (std::any_of(checked_tasks.begin(), checked_tasks.end(),
        [](const std::string & id) {return id.empty();}) ||
      facing_.nominal_task.empty() || facing_.reference_topics.front().empty() ||
      facing_.nominal_topic.empty() ||
      facing_.check_action.empty() || facing_.ready_service.empty())
    {error = "Facing endpoint names cannot be empty for pair: " + active_pair_; return false;}
  }
  return true;
}

PlanBimanualCartesianTrajectoryActionServer::CallbackReturn
PlanBimanualCartesianTrajectoryActionServer::on_configure(const rclcpp_lifecycle::State &)
{
  cleanupResources();
  std::string error;
  try {
    if (!loadConfiguration(error)) {throw std::runtime_error(error);}
    const auto moveit_prefix = topic(moveit_namespace_);
    moveit_node_ = std::make_shared<rclcpp::Node>(
      "bimanual_cartesian_moveit_context", moveit_prefix,
      rclcpp::NodeOptions().allow_undeclared_parameters(true));
    for (const auto & name : list_parameters({}, 20).names) {
      const auto value = get_parameter(name);
      if (!moveit_node_->has_parameter(name)) {
        moveit_node_->declare_parameter(name, value.get_parameter_value());
      } else {moveit_node_->set_parameter(value);}
    }
    context_ = std::make_unique<CartesianMoveItContext>(moveit_node_);
    const auto arm_topic_prefix = parameter<std::string>(*this, "arm_topic_prefix", "alpha");
    if (!context_->start(
        parameter<std::string>(*this, "joint_states_topic", topic(arm_topic_prefix + "/joint_states")),
        parameter<std::string>(*this, "planning_scene_input_topic", moveit_prefix + "/planning_scene"),
        parameter<std::string>(*this, "planning_scene_topic", moveit_prefix + "/monitored_planning_scene"),
        parameter<std::string>(*this, "display_trajectory_topic", moveit_prefix + "/display_planned_path"),
        parameter<double>(*this, "planning_scene_publish_rate", 10.0), error))
    {throw std::runtime_error(error);}
    const auto & model = context_->model();
    if (relative_reference_frame_.empty()) {relative_reference_frame_ = model->getModelFrame();}
    if (relative_reference_frame_ != model->getModelFrame() &&
      !model->hasLinkModel(relative_reference_frame_))
    {throw std::runtime_error("Unknown relative_reference_frame in robot model: " + relative_reference_frame_);}
    const auto & variables = model->getVariableNames();
    for (const auto & entry : planner_options_.tightened_limits) {
      if (std::find(variables.begin(), variables.end(), entry.first) == variables.end()) {
        throw std::runtime_error("Unknown joint variable in tightened limits: " + entry.first);
      }
    }
    for (const auto & entry : planner_options_.nominal_positions) {
      if (std::find(variables.begin(), variables.end(), entry.first) == variables.end()) {
        throw std::runtime_error("Unknown joint variable in nominal posture: " + entry.first);
      }
    }
    for (auto & entry : arms_) {
      auto & arm = entry.second;
      const auto * group = model->getJointModelGroup(arm.group_name);
      if (!group || !group->isChain() || !model->hasLinkModel(arm.tip_frame) ||
        !group->getUpdatedLinkModelsSet().count(model->getLinkModel(arm.tip_frame)))
      {throw std::runtime_error("Invalid serial group or tip for arm '" + arm.name + "'");}
      for (const auto * joint : group->getActiveJointModels()) {
        if (joint->getVariableCount() != 1) {throw std::runtime_error("Only scalar arm joints are supported");}
        if (joint->isPassive()) {throw std::runtime_error("Arm group contains a passive joint: " + joint->getName());}
      }
      arm.joint_names = activeVariables(group);
      if (arm.joint_names.empty()) {throw std::runtime_error("Arm group contains no active joints: " + arm.name);}
    }
    for (const auto & entry : pairs_) {
      const auto & pair = entry.second;
      std::set<std::string> expected;
      for (const auto & name : pair.arm_names) {
        for (const auto & variable : arms_.at(name).joint_names) {
          if (!expected.insert(variable).second) {throw std::runtime_error("Pair arms share an active joint");}
        }
      }
      const auto * group = model->getJointModelGroup(pair.group_name);
      if (!group) {throw std::runtime_error("Missing combined MoveIt group: " + pair.group_name);}
      if (relative_reference_frame_ != model->getModelFrame() &&
        group->getUpdatedLinkModelsSet().count(model->getLinkModel(relative_reference_frame_)))
      {throw std::runtime_error("relative_reference_frame must be independent of the commanded arms");}
      const auto names = activeVariables(group);
      if (expected != std::set<std::string>(names.begin(), names.end())) {
        throw std::runtime_error("Combined group must contain exactly the pair's active joints");
      }
      const auto & weights = planner_options_.weights;
      if (!weights.empty() && weights.size() != names.size()) {
        throw std::runtime_error("planning.weights must contain " + std::to_string(names.size()) +
          " entries for combined group '" + pair.group_name + "'");
      }
      for (std::size_t i = 0; i < names.size(); ++i) {
        RCLCPP_INFO(get_logger(), "planning.weights[%zu] (%s): %s = %.6g", i,
          pair.group_name.c_str(), names[i].c_str(), weights.empty() ? 0.0 : weights[i]);
      }
    }
    if (fixed_frame_.empty()) {fixed_frame_ = model->getModelFrame();}
    predictive_paths_.configure(moveit_node_, topic("manipulation"), true);
    visualization_ = std::make_unique<CartesianTrajectoryVisualization>(
      moveit_node_, topic("bimanual_planner"), topic("manipulation"), fixed_frame_,
      parameter<bool>(*this, "visualization.publish_paths", true),
      parameter<bool>(*this, "visualization.publish_markers", true));
    for (const auto & topic : facing_.reference_topics) {
      facing_.references.push_back(moveit_node_->create_publisher<msg::FacingReference>(
        topic, rclcpp::QoS(1).reliable()));
    }
    facing_.nominal = moveit_node_->create_publisher<msg::RobotNominalReference>(
      facing_.nominal_topic, rclcpp::QoS(1).reliable());
    facing_.checker = rclcpp_action::create_client<CheckAction>(moveit_node_, facing_.check_action);
    facing_.ready = moveit_node_->create_client<srv::CheckFacingExecution>(facing_.ready_service);
    facing_.parameters = moveit_node_->create_client<GetParameters>(
      facing_.controller_node + "/get_parameters");
    facing_.task_parameters = moveit_node_->create_client<rcl_interfaces::srv::SetParameters>(
      facing_.controller_node + "/set_parameters");
    const auto & pair = pairs_.at(active_pair_);
    for (auto & task_offsets : facing_.offsets) {
      for (std::size_t i = 0; i < facing_sides.size(); ++i) {
        auto & offset = task_offsets[i];
        offset->subscription = moveit_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          offset->topic, rclcpp::QoS(1).reliable(),
          [state = std::weak_ptr<FacingOffset>(offset), tip_frame = arms_.at(pair.arm_names[i]).tip_frame,
          logger = get_logger(), clock = get_clock()](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
            const auto offset = state.lock();
            if (!offset) {return;}
            if (!message->header.frame_id.empty() && message->header.frame_id != tip_frame) {
              RCLCPP_WARN_THROTTLE(logger, *clock, 2000, "Facing offset ignored: expressed in '%s', expected '%s'",
                message->header.frame_id.c_str(), tip_frame.c_str());
              return;
            }
            const auto & p = message->pose.position;
            const auto & o = message->pose.orientation;
            const Eigen::Quaterniond rotation(o.w, o.x, o.y, o.z);
            const double norm = rotation.norm();
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              !std::isfinite(norm) || norm < 1e-6)
            {
              RCLCPP_WARN_THROTTLE(logger, *clock, 2000, "Facing offset ignored: invalid pose");
              return;
            }
            Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
            pose.translation() << p.x, p.y, p.z;
            pose.linear() = rotation.normalized().toRotationMatrix();
            std::scoped_lock lock(offset->mutex);
            offset->pose = pose;
            offset->received = std::chrono::steady_clock::now();
          });
      }
    }
    facing_.preparer = rclcpp_action::create_client<action::PrepareCartesianPosture>(
      moveit_node_, facing_.prepare_action);
    executor_ = std::make_unique<TrajectoryExecutor>(this);
    clients_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    action_ = rclcpp_action::create_server<Action>(
      this, action_name_,
      std::bind(&PlanBimanualCartesianTrajectoryActionServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&PlanBimanualCartesianTrajectoryActionServer::handleCancel, this, std::placeholders::_1),
      std::bind(&PlanBimanualCartesianTrajectoryActionServer::handleAccepted, this, std::placeholders::_1));
    execute_service_ = create_service<std_srvs::srv::Trigger>(
      "~/execute_pending_trajectory",
      std::bind(&PlanBimanualCartesianTrajectoryActionServer::executeTrigger, this, std::placeholders::_1, std::placeholders::_2));
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel_pending_trajectory",
      std::bind(&PlanBimanualCartesianTrajectoryActionServer::cancelTrigger, this, std::placeholders::_1, std::placeholders::_2));
    cancel_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
        std::shared_ptr<PendingPlan> pending;
        {std::lock_guard<std::mutex> lock(mutex_);
          if (stage_ == Stage::Pending && pending_ && pending_->handle->is_canceling()) {pending = pending_;}}
        if (pending) {finish(pending, false, "Pending plan canceled");}
      });
    stopped_.store(false);
    RCLCPP_INFO(get_logger(), "Configured '%s', execution backend '%s', manual activation", action_name_.c_str(), execution_backend_.c_str());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Configuring Cartesian planner: %s", ex.what());
    cleanupResources();
    return CallbackReturn::FAILURE;
  }
}

PlanBimanualCartesianTrajectoryActionServer::CallbackReturn
PlanBimanualCartesianTrajectoryActionServer::on_activate(const rclcpp_lifecycle::State &)
{execution_active_.store(true); return CallbackReturn::SUCCESS;}

PlanBimanualCartesianTrajectoryActionServer::CallbackReturn
PlanBimanualCartesianTrajectoryActionServer::on_deactivate(const rclcpp_lifecycle::State &)
{execution_active_.store(false); stop("Cartesian planner deactivated"); return CallbackReturn::SUCCESS;}

PlanBimanualCartesianTrajectoryActionServer::CallbackReturn
PlanBimanualCartesianTrajectoryActionServer::on_cleanup(const rclcpp_lifecycle::State &)
{cleanupResources(); return CallbackReturn::SUCCESS;}

PlanBimanualCartesianTrajectoryActionServer::CallbackReturn
PlanBimanualCartesianTrajectoryActionServer::on_shutdown(const rclcpp_lifecycle::State &)
{cleanupResources(); return CallbackReturn::SUCCESS;}

bool PlanBimanualCartesianTrajectoryActionServer::validateGoal(
  const Action::Goal & goal, PendingPlan & pending, std::string & error) const
{
  pending.backend = goal.execution_backend.empty() ? execution_backend_ : goal.execution_backend;
  if (pending.backend == "pose") {pending.backend = "facing";}
  pending.use_stpik = goal.use_stpik;
  if (pending.backend != "controller" && pending.backend != "task" && pending.backend != "facing") {
    error = "execution_backend must be empty, controller, task or facing"; return false;
  }
  pending.optimized = goal.optimize_trajectory_nominal;
  pending.use_predictive_local_planner =
    goal.use_predictive_local_planner || (local_planner_.enabled && pending.optimized);
  if (pending.use_predictive_local_planner &&
    (pending.backend != "facing" || !goal.use_stpik || !pending.optimized))
  {
    error = "Predictive local planning requires the facing backend, use_stpik and optimize_trajectory_nominal";
    return false;
  }
  pending.optimize_initial_posture = goal.optimize_initial_posture;
  if (pending.optimize_initial_posture && (pending.backend != "facing" || !goal.use_stpik)) {
    error = "Initial posture optimization requires the facing backend and STPIK"; return false;
  }
  if (pending.optimized && (pending.backend != "facing" || !goal.use_stpik)) {
    error = "Whole-trajectory nominal optimization requires the facing backend and STPIK"; return false;
  }
  const auto pair = pairs_.find(active_pair_);
  if (pair == pairs_.end()) {error = "No active arm pair is configured"; return false;}
  pending.pair = pair->second;
  pending.arm_a = arms_.at(pending.pair.arm_names[0]);
  pending.arm_b = arms_.at(pending.pair.arm_names[1]);
  for (const auto scaling : {goal.velocity_scaling, goal.acceleration_scaling}) {
    if (!std::isfinite(scaling) || scaling < 0.0 || scaling > 1.0) {
      error = "velocity_scaling and acceleration_scaling must be finite in [0, 1]; zero uses server defaults";
      return false;
    }
  }
  // Capture the effective timing limits with the pending plan. Revalidation
  // must use these same per-goal limits when execution is requested later.
  pending.options = planner_options_;
  if (goal.velocity_scaling > 0.0) {pending.options.velocity_scaling = goal.velocity_scaling;}
  if (goal.acceleration_scaling > 0.0) {pending.options.acceleration_scaling = goal.acceleration_scaling;}
  // The facing controller tracks the facing reference and only uses the joint trajectory as
  // its nominal, so between waypoints the plan needs its tracking tolerances, not the goal ones.
  if (pending.backend == "facing") {pending.options.facing_interpolation_tolerance = facing_path_tolerance_;}
  if (!std::isfinite(goal.facing_orientation_fraction) || goal.facing_orientation_fraction >= 1.0) {
    error = "facing_orientation_fraction must be in [0, 1); negative uses the server default"; return false;
  }
  if (goal.facing_orientation_fraction >= 0.0) {
    pending.options.facing_orientation_fraction = goal.facing_orientation_fraction;
  }
  if (!std::isfinite(goal.orientation_phase_distance) || (goal.orientation_phase_distance >= 0.0 &&
    goal.orientation_phase_distance < pending.options.facing_min_distance))
  {
    error = "orientation_phase_distance must be negative or at least planning.facing_min_distance";
    return false;
  }
  if (!std::isfinite(goal.tolerance_ramp) || goal.tolerance_ramp < 0.0 || goal.tolerance_ramp > 1.0) {
    error = "tolerance_ramp must be in [0, 1]"; return false;
  }
  pending.options.facing_ramp.ramp = goal.tolerance_ramp;
  auto & spec = pending.goal;
  spec.reference_frame = relative_reference_frame_;
  auto & facing_goal = spec.facing;
  facing_goal.left_pointing_axis = vector(goal.left_pointing_axis);
  facing_goal.right_pointing_axis = vector(goal.right_pointing_axis);
  facing_goal.roll = goal.roll_angle;
  facing_goal.distance = goal.distance;
  facing_goal.orientation_phase_distance = goal.orientation_phase_distance;
  facing_goal.pointing_tolerance = goal.pointing_tolerance;
  facing_goal.roll_tolerance = goal.roll_tolerance;
  facing_goal.distance_tolerance = goal.distance_tolerance;
  facing::PureAxis axis;
  if (!facing::pureAxis(facing_goal.left_pointing_axis, axis, error)) {
    error = "left_pointing_axis: " + error; return false;
  }
  if (!facing::pureAxis(facing_goal.right_pointing_axis, axis, error)) {
    error = "right_pointing_axis: " + error; return false;
  }
  const auto tolerance = [](double value) {return std::isfinite(value) && value >= 0.0;};
  if (std::isinf(goal.roll_angle) || !std::isfinite(goal.distance) ||
    goal.distance < pending.options.facing_min_distance ||
    !tolerance(goal.pointing_tolerance) || !tolerance(goal.roll_tolerance) ||
    !tolerance(goal.distance_tolerance) ||
    !std::isfinite(goal.cartesian_step) || !std::isfinite(goal.planning_time))
  {
    error = "roll_angle must be finite or NaN, distance at least planning.facing_min_distance, "
      "and tolerances finite and non-negative";
    return false;
  }
  spec.cartesian_step = goal.cartesian_step > 0.0 ? goal.cartesian_step : cartesian_step_;
  spec.planning_time = goal.planning_time > 0.0 ? goal.planning_time : planning_time_;
  return true;
}

rclcpp_action::GoalResponse PlanBimanualCartesianTrajectoryActionServer::handleGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (stage_ == Stage::Planning || stage_ == Stage::Executing) {return rclcpp_action::GoalResponse::REJECT;}
  PendingPlan pending;
  std::string error;
  if (!validateGoal(*goal, pending, error)) {
    RCLCPP_WARN(get_logger(), "Rejected Cartesian goal: %s", error.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  stage_ = Stage::Planning;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PlanBimanualCartesianTrajectoryActionServer::handleCancel(
  const std::shared_ptr<Handle> & handle)
{
  {std::lock_guard<std::mutex> lock(mutex_);
    if (!pending_ || pending_->handle != handle) {return rclcpp_action::CancelResponse::REJECT;}}
  stopped_.store(true);
  executor_->cancel();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PlanBimanualCartesianTrajectoryActionServer::handleAccepted(const std::shared_ptr<Handle> & handle)
{
  if (worker_.joinable()) {worker_.join();}
  auto pending = std::make_shared<PendingPlan>();
  std::string error;
  if (!validateGoal(*handle->get_goal(), *pending, error)) {
    pending->handle = handle;
    {std::lock_guard<std::mutex> lock(mutex_); stage_ = pending_ ? Stage::Pending : Stage::Idle;}
    finish(pending, false, error); return;
  }
  pending->handle = handle;
  std::shared_ptr<PendingPlan> previous;
  {std::lock_guard<std::mutex> lock(mutex_); previous = pending_; pending_ = pending; stage_ = Stage::Planning;}
  if (previous) {finish(previous, false, "Pending plan replaced by newer Cartesian goal");}
  stopped_.store(false);
  worker_ = std::thread([this, pending]() {planGoal(pending);});
}

void PlanBimanualCartesianTrajectoryActionServer::planGoal(const std::shared_ptr<PendingPlan> & pending)
{
  try {
    const auto canceled = [this, pending]() {return stopped_.load() || pending->handle->is_canceling() || !pending->handle->is_active();};
    std::vector<std::string> names = pending->arm_a.joint_names;
    names.insert(names.end(), pending->arm_b.joint_names.begin(), pending->arm_b.joint_names.end());
    planning_scene::PlanningScenePtr scene;
    std::string error;
    const bool geometric = pending->backend == "facing";
    feedback(pending->handle, 0.0F, "acquiring_state", "Reading current joint states and planning scene");
    if (!context_->snapshot(names, state_timeout_, state_max_age_, scene, error, canceled) ||
      ((!geometric || pending->optimized || pending->optimize_initial_posture) && !visualization_->modelTransform(
        context_->model()->getModelFrame(), pending->fixed_from_model, error)))
    {finish(pending, false, error); return;}
    if (!geometric && pending->options.self_collision_model != "moveit" &&
      !readControllerSafety(*pending, error))
    {
      finish(pending, false, "Cannot read Task Priority safety configuration: " + error); return;
    }
    if (pending->backend == "facing") {
      if (!readFacingOffsetFlags(*pending, pending->facing_offset_flags, error)) {
        finish(pending, false, error); return;
      }
      const auto & use = pending->facing_offset_flags.front();
      if ((use[0] && !readFacingOffset(0, pending->arm_a.tip_offset, error)) ||
        (use[1] && !readFacingOffset(1, pending->arm_b.tip_offset, error)))
      {finish(pending, false, error); return;}
    }
    const bimanual_cartesian::BimanualCartesianPlanner planner;
    if (geometric) {
      if (!bimanual_cartesian::planGeometricFacing(scene->getCurrentState(),
          pending->arm_a, pending->arm_b, pending->goal, pending->options,
          facing_motion_limits_, pending->plan, error) ||
        (pending->optimize_initial_posture && !planInitialPosture(pending, scene, error)))
      {finish(pending, false, canceled() ? "Planning canceled" : error); return;}
    } else if (!planner.plan(scene, scene->getCurrentState(), pending->arm_a, pending->arm_b, pending->pair,
        pending->goal, pending->options, pending->plan, error, canceled,
        [this, pending](double value, const std::string & stage) {
          feedback(pending->handle, static_cast<float>(0.1 + 0.7 * value), stage, "Planning end-effectors facing trajectory");
        }))
    {finish(pending, false, error); return;}
    if (pending->optimized && !planOptimized(pending, scene, error)) {
      finish(pending, false, canceled() ? "Planning canceled" : error); return;
    }
    if (canceled()) {finish(pending, false, "Planning canceled"); return;}
    if (geometric && !pending->optimized && !pending->optimize_initial_posture && pending->use_stpik) {
      feedback(pending->handle, 0.7F, "stpik_check", "Validating the facing trajectory with STPIK");
      bool retryable = false;
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(stpik_timeout_));
      if (!checkFacingStpik(pending, pending->plan, retryable, error, deadline)) {
        finish(pending, false, canceled() ? "Planning canceled" : error); return;
      }
    }
    pending->views = visualization_->publish(
      pending->plan, pending->arm_a, pending->arm_b, pending->simulated_views);
    if (pending->plan.trajectory) {context_->display(*pending->plan.trajectory);}
    retain(pending, pending->initial_posture_summary.empty() ?
      "Trajectory planned and published; waiting for execute trigger" :
      pending->initial_posture_summary + ". Proposal published; waiting for execute trigger");
    if (pending->handle->get_goal()->execute && !canceled()) {
      {std::lock_guard<std::mutex> lock(mutex_);
        if (pending_ != pending || stage_ != Stage::Pending || canceled()) {return;}
        stage_ = Stage::Executing;}
      executePlan(pending);
    }
  } catch (const std::exception & ex) {finish(pending, false, std::string("Planning exception: ") + ex.what());}
}

bool PlanBimanualCartesianTrajectoryActionServer::backendReady(const PendingPlan & pending, std::string & error)
{
  if (!execution_active_.load()) {
    error = "Operator must activate the Cartesian planner lifecycle before execution";
    return false;
  }
  std::map<std::string, std::set<std::string>> required;
  if (pending.backend == "task" || pending.backend == "facing") {
    if (pending.backend == "task" && pending.pair.task_action.empty()) {
      error = "No joint task action configured"; return false;
    }
    if (!pending.pair.task_manager_service.empty()) {
      required[pending.pair.task_manager_service].insert(pending.pair.task_controller_name);
    }
  } else {
    for (const auto & arm : {pending.arm_a, pending.arm_b}) {
      if (arm.controller_action.empty()) {error = "No controller action for arm '" + arm.name + "'"; return false;}
      if (!arm.manager_service.empty()) {required[arm.manager_service].insert(arm.controller_name);}
    }
  }
  for (const auto & entry : required) {
    auto & client = managers_[entry.first];
    if (!client) {client = create_client<controller_manager_msgs::srv::ListControllers>(
        entry.first, rmw_qos_profile_services_default, clients_group_);}
    if (!client->wait_for_service(std::chrono::duration<double>(execution_options_.controller_wait_timeout))) {
      error = "Controller manager unavailable: " + entry.first; return false;
    }
    auto future = client->async_send_request(std::make_shared<controller_manager_msgs::srv::ListControllers::Request>());
    if (future.wait_for(std::chrono::duration<double>(execution_options_.acceptance_timeout)) != std::future_status::ready) {
      client->remove_pending_request(future); error = "Timed out checking controller readiness"; return false;
    }
    const auto response = future.get();
    for (const auto & name : entry.second) {
      const auto it = std::find_if(response->controller.begin(), response->controller.end(),
        [&name](const auto & controller) {return controller.name == name && controller.state == "active";});
      if (name.empty() || it == response->controller.end()) {
        error = "Operator must activate controller '" + name + "'"; return false;
      }
    }
  }
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::validatePending(
  const PendingPlan & pending, const bimanual_cartesian::PlannedTrajectory & plan,
  std::string & error) const
{
  const auto canceled = [this, &pending]() {return stopped_.load() || pending.handle->is_canceling() || !pending.handle->is_active();};
  planning_scene::PlanningScenePtr scene;
  if (!context_->snapshot(plan.joint_trajectory.joint_names, state_timeout_, state_max_age_, scene, error, canceled)) {return false;}
  const auto & measured = scene->getCurrentState();
  const auto & planned_start = pending.transition_start ? *pending.transition_start :
    plan.trajectory->getFirstWayPoint();
  for (const auto & arm : {pending.arm_a, pending.arm_b}) {
    const auto * group = context_->model()->getJointModelGroup(arm.group_name);
    const auto * mount = group->getJointModels().front()->getParentLinkModel();
    if (!mount) {continue;}
    const auto & planned_mount = planned_start.getGlobalLinkTransform(mount);
    const auto & measured_mount = measured.getGlobalLinkTransform(mount);
    if ((measured_mount.translation() - planned_mount.translation()).norm() > base_position_tolerance_ ||
      Eigen::AngleAxisd(planned_mount.rotation().transpose() * measured_mount.rotation()).angle() > base_orientation_tolerance_)
    {
      error = "Plan obsolete: arm mount moved ('" + arm.name + "'); send a new goal";
      return false;
    }
  }
  for (std::size_t i = 0; i < plan.joint_trajectory.joint_names.size(); ++i) {
    const auto & name = plan.joint_trajectory.joint_names[i];
    const auto * joint = context_->model()->getJointOfVariable(name);
    const double tolerance = pending.backend == "facing" ? facing_start_joint_tolerance_ :
      (joint->getType() == moveit::core::JointModel::PRISMATIC ?
      start_prismatic_tolerance_ : start_joint_tolerance_);
    double delta = measured.getVariablePosition(name) - planned_start.getVariablePosition(name);
    if (joint->getType() == moveit::core::JointModel::REVOLUTE &&
      static_cast<const moveit::core::RevoluteJointModel *>(joint)->isContinuous()) {delta = std::remainder(delta, 2.0 * std::acos(-1.0));}
    if (std::abs(delta) > tolerance) {error = "Plan obsolete: initial joint moved ('" + name + "'); send a new goal"; return false;}
  }
  Eigen::Isometry3d current_transform;
  if (!visualization_->modelTransform(context_->model()->getModelFrame(), current_transform, error)) {return false;}
  if ((current_transform.translation() - pending.fixed_from_model.translation()).norm() > base_position_tolerance_ ||
    Eigen::AngleAxisd(pending.fixed_from_model.rotation().transpose() * current_transform.rotation()).angle() > base_orientation_tolerance_)
  {error = "Plan obsolete: robot base moved; send a new goal"; return false;}
  // An optimized plan has knot velocities but no quintic boundary accelerations: its
  // revalidation is the start state above and the STPIK simulation before streaming.
  if (pending.optimized || plan.facing_timing) {return true;}
  if ((plan.facing_repositioning || plan.repositioning_end_progress > 0.0) &&
    !bimanual_cartesian::BimanualCartesianPlanner::validateRepositioningState(
      scene, pending.arm_a, pending.arm_b, pending.goal.facing, pending.options, plan, error))
  {return false;}
  return bimanual_cartesian::BimanualCartesianPlanner().validatePlan(
    scene, pending.arm_a, pending.arm_b, pending.pair, pending.goal,
    pending.options, plan, error, canceled);
}

bool PlanBimanualCartesianTrajectoryActionServer::planInitialPosture(
  const std::shared_ptr<PendingPlan> & pending, const planning_scene::PlanningScenePtr & scene,
  std::string & error)
{
  using PrepareAction = action::PrepareCartesianPosture;
  const auto canceled = [this, pending]() {
      return stopped_.load() || pending->handle->is_canceling() || !pending->handle->is_active();
    };
  if (!facing_.preparer->wait_for_action_server(std::chrono::seconds(2))) {
    error = "Controller planning action unavailable: " + facing_.prepare_action; return false;
  }
  const auto & measured = scene->getCurrentState();
  const auto & initial = pending->plan;
  const auto & options = pending->options;
  PrepareAction::Goal goal;
  goal.operation = PrepareAction::Goal::PLAN;
  facing::copyCheckSettings(facingCheckGoal(*pending, initial, true), goal);
  goal.facing_transition_base = facingNominalBasePoint(initial, {});
  scene->getPlanningSceneMsg(goal.scene);
  if (!moveit_node_->get_parameter("robot_description", goal.robot_description) ||
    !moveit_node_->get_parameter("robot_description_semantic", goal.robot_description_semantic))
  {error = "Initial posture optimization requires the MoveIt URDF and SRDF"; return false;}

  feedback(pending->handle, 0.2F, "optimizing_initial_posture", "Evaluating facing postures");
  rclcpp_action::Client<PrepareAction>::SendGoalOptions callbacks;
  callbacks.feedback_callback = [this, pending](
    rclcpp_action::ClientGoalHandle<PrepareAction>::SharedPtr,
    const std::shared_ptr<const PrepareAction::Feedback> message) {
      feedback(pending->handle, 0.5F, "optimizing_initial_posture",
        message->stage + " (" + std::to_string(message->evaluations) + " evaluations)");
    };
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(facing_prepare_timeout_);
  auto accepted = facing_.preparer->async_send_goal(goal, callbacks);
  while (accepted.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    if (canceled() || std::chrono::steady_clock::now() >= deadline) {
      error = "Controller posture request canceled or timed out"; return false;
    }
  }
  const auto handle = accepted.get();
  if (!handle) {error = "Controller rejected initial posture optimization"; return false;}
  auto result = facing_.preparer->async_get_result(handle);
  while (result.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    if (canceled() || std::chrono::steady_clock::now() >= deadline) {
      facing_.preparer->async_cancel_goal(handle);
      error = "Controller posture search canceled or timed out"; return false;
    }
  }
  const auto wrapped = result.get();
  if (!wrapped.result || wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
    !wrapped.result->success)
  {
    error = wrapped.result ? wrapped.result->message : "Controller returned no posture proposal";
    return false;
  }

  const auto & summary = wrapped.result->proposal;
  if (pending->optimized && summary.preparation_id == 0) {
    error = "Controller returned no preparation ID for the starting posture"; return false;
  }
  const auto & config = summary.configuration;
  auto names = pending->arm_a.joint_names;
  names.insert(names.end(), pending->arm_b.joint_names.begin(), pending->arm_b.joint_names.end());
  if (config.joint_names.size() != names.size() || config.positions.size() != names.size()) {
    error = "Controller proposal must contain both arms"; return false;
  }
  auto proposed = measured;
  double largest_move = 0.0;
  trajectory_msgs::msg::JointTrajectoryPoint to;
  for (const auto & name : names) {
    const auto joint = std::find(config.joint_names.begin(), config.joint_names.end(), name);
    if (joint == config.joint_names.end()) {
      error = "Controller proposal is missing joint " + name; return false;
    }
    const double position = config.positions[joint - config.joint_names.begin()];
    if (!std::isfinite(position)) {error = "Nonfinite position for " + name; return false;}
    const double current = measured.getVariablePosition(name);
    largest_move = std::max(largest_move, std::abs(position - current));
    to.positions.push_back(position);
    proposed.setVariablePosition(name, position);
  }
  // Preserve a NaN roll request's original measured goal across the joint transition.
  pending->goal.facing.roll = initial.facing_target.roll;
  bimanual_cartesian::PlannedTrajectory plan;
  if (facing::requiresJointTransition(largest_move)) {
    proposed.update();
    if (!bimanual_cartesian::planGeometricFacing(proposed, pending->arm_a, pending->arm_b,
        pending->goal, options, facing_motion_limits_, plan, error))
    {return false;}
    pending->transition_start = std::make_shared<moveit::core::RobotState>(measured);
    plan.joint_trajectory.joint_names = names;
    plan.joint_trajectory.header.frame_id = goal.trajectory.header.frame_id;
    plan.joint_trajectory.points.push_back(std::move(to));
  } else {
    plan = initial;
  }
  if (pending->use_stpik) {
    bool retryable = false;
    const auto check_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(posture_stpik_budget_));
    feedback(pending->handle, 0.7F, "stpik_initial_posture", "Checking the joint transition and facing path");
    if (!checkFacingStpik(pending, plan, retryable, error, check_deadline, true)) {return false;}
  }
  std::ostringstream description;
  description << std::setprecision(4) << "Measured cost ";
  if (summary.baseline_feasible) {description << summary.baseline_cost;}
  else {description << "infeasible";}
  description << ", proposed cost " << summary.cost << ", largest joint move " << largest_move
              << ", minimum joint margin " << summary.minimum_joint_margin
              << ", minimum clearance " << summary.minimum_clearance;
  pending->preparation_id = summary.preparation_id;
  pending->initial_posture_summary = description.str();
  feedback(pending->handle, 0.75F, "initial_posture_proposed", pending->initial_posture_summary);
  pending->plan = std::move(plan);
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::planOptimized(
  const std::shared_ptr<PendingPlan> & pending, const planning_scene::PlanningScenePtr & scene,
  std::string & error)
{
  using PrepareAction = action::PrepareCartesianPosture;
  const auto canceled = [this, pending]() {
      return stopped_.load() || pending->handle->is_canceling() || !pending->handle->is_active();
    };
  const auto & model = context_->model();
  auto start = scene->getCurrentState();
  const auto & geometric = pending->plan;
  if (pending->transition_start) {
    start.setVariablePositions(geometric.joint_trajectory.joint_names,
      geometric.joint_trajectory.points.front().positions);
    start.update();
  }
  if (!facing_.preparer->wait_for_action_server(std::chrono::seconds(2))) {
    error = "Controller planning action unavailable: " + facing_.prepare_action; return false;
  }
  PrepareAction::Goal goal;
  goal.operation = PrepareAction::Goal::PLAN;
  goal.full_trajectory = true;
  goal.preparation_id = pending->preparation_id;
  goal.task_id = facing_.tasks.front();
  goal.trajectory.header.frame_id = model->getModelFrame();
  goal.tolerance_orientation.w = 1.0;
  std::copy_n(facing_path_tolerance_.begin(), 6, goal.path_tolerance.begin());
  std::copy_n(facing_goal_tolerance_.begin(), 6, goal.goal_tolerance.begin());
  goal.goal_time_tolerance = goal_time_tolerance_;
  facing_tracking_.write(goal);
  goal.facing_path = facing::toMessage(geometric.facing_left_goal, geometric.facing_right_goal,
    geometric.facing_path, pending->options.facing_ramp);
  goal.facing_timing = geometric.facing_timing->phases();
  goal.facing_tasks = facing_.checkedTasks();
  goal.facing_guard_tasks = facing_.guard_tasks;
  goal.nominal_activation = armsOnlyMask(
    pending->arm_a.joint_names.size() + pending->arm_b.joint_names.size());
  goal.facing_disabled_tasks = facing_.disabled_tasks;
  scene->getPlanningSceneMsg(goal.scene);
  if (!moveit_node_->get_parameter("robot_description", goal.robot_description) ||
    !moveit_node_->get_parameter("robot_description_semantic", goal.robot_description_semantic))
  {error = "Whole-trajectory optimization requires the MoveIt URDF and SRDF"; return false;}
  double duration = geometric.facing_timing->duration();
  PrepareAction::Result::SharedPtr result;
  // A plan rejected by the joint velocity limits is retried slower.
  for (int attempt = 0; attempt < 3; ++attempt, duration *= 2.0) {
    if (attempt > 0) {
      for (auto & phase : goal.facing_timing) {
        phase.duration *= 2.0;
        phase.acceleration_time *= 2.0;
      }
    }
    feedback(pending->handle, 0.3F, "optimizing_nominal",
      "Optimizing the whole facing trajectory over " + std::to_string(duration) + " s with the Task Priority hierarchy");
    rclcpp_action::Client<PrepareAction>::SendGoalOptions options;
    options.feedback_callback = [this, pending](
      rclcpp_action::ClientGoalHandle<PrepareAction>::SharedPtr,
      const std::shared_ptr<const PrepareAction::Feedback> message) {
        feedback(pending->handle, 0.5F, "optimizing_nominal", message->stage);
      };
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(facing_prepare_timeout_);
    auto accepted = facing_.preparer->async_send_goal(goal, options);
    while (accepted.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        error = "Controller planning request canceled or timed out"; return false;
      }
    }
    const auto handle = accepted.get();
    if (!handle) {error = "Controller planning request rejected: the controller may be busy"; return false;}
    auto future = facing_.preparer->async_get_result(handle);
    while (future.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        facing_.preparer->async_cancel_goal(handle);
        error = "Controller planning canceled or timed out"; return false;
      }
    }
    const auto wrapped = future.get();
    if (!wrapped.result) {error = "Controller planning returned no result"; return false;}
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result->success) {
      result = wrapped.result;
      break;
    }
    error = wrapped.result->message;
    const bool velocity = error.find("velocity") != std::string::npos ||
      error.find("VELOCITY") != std::string::npos;
    if (!velocity || attempt == 2) {return false;}
  }
  WholeBodyNominal check;
  if (!check.init(result->nominal_joints, result->nominal_base, error)) {
    error = "Invalid nominal trajectory from the controller: " + error; return false;
  }
  if (check.frame() != model->getModelFrame() ||
    result->nominal_progress.size() != result->nominal_joints.points.size())
  {error = "Nominal trajectory frame or progress does not match the plan"; return false;}
  if (pending->use_predictive_local_planner) {
    ProgressNominal progress;
    if (!progress.init(result->nominal_joints, result->nominal_base, result->nominal_progress, error, true)) {
      error = "Invalid geometric progress from the controller: " + error;
      return false;
    }
  }
  auto arm_joints = pending->arm_a.joint_names;
  arm_joints.insert(arm_joints.end(), pending->arm_b.joint_names.begin(), pending->arm_b.joint_names.end());
  const auto & nominal_joints = result->nominal_joints.joint_names;
  if (nominal_joints.size() != arm_joints.size() ||
    !std::is_permutation(arm_joints.begin(), arm_joints.end(), nominal_joints.begin()))
  {error = "Nominal trajectory must name every joint of both arms"; return false;}
  if (pending->transition_start) {
    const auto & first = result->nominal_joints.points.front().positions;
    for (std::size_t i = 0; i < nominal_joints.size(); ++i) {
      if (std::abs(start.getVariablePosition(nominal_joints[i]) - first[i]) > 1e-6) {
        error = "Nominal trajectory does not start at the posture proposal"; return false;
      }
    }
  }
  const auto & reference = result->facing_path.points.empty() ? goal.facing_path : result->facing_path;
  facing::PureAxis left_goal, right_goal;
  facing::Path path;
  if (!facing::fromMessage(reference, left_goal, right_goal, path, error)) {
    error = "Invalid facing path from the controller plan: " + error; return false;
  }
  bimanual_cartesian::PlannedTrajectory plan;
  plan.joint_trajectory = result->nominal_joints;
  plan.progress_values = result->nominal_progress;
  plan.reference_frame = relative_reference_frame_;
  if (relative_reference_frame_ != model->getModelFrame()) {
    plan.model_from_reference = start.getGlobalLinkTransform(relative_reference_frame_);
  }
  plan.initial_arm_a_pose = pending->arm_a.controlledPose(start);
  plan.facing_left_goal = left_goal;
  plan.facing_right_goal = right_goal;
  plan.facing_start = path.knots().front().reference;
  plan.facing_target = path.knots().back().reference;
  plan.facing_path = path.knots();
  pending->options.facing_ramp = facing::rampFromMessage(reference);
  auto trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(model, pending->pair.group_name);
  trajectory->setRobotTrajectoryMsg(start, plan.joint_trajectory);
  plan.trajectory = std::move(trajectory);
  if (pending->transition_start) {pending->transition_plan = std::move(pending->plan);}
  pending->plan = std::move(plan);
  pending->nominal_base = result->nominal_base;
  feedback(pending->handle, 0.75F, "nominal_planned",
    "Whole facing trajectory (" + result->nominal_method + ", cost " + std::to_string(result->nominal_cost) +
    ", " + std::to_string(plan.joint_trajectory.points.size()) + " knots over " +
    std::to_string(check.duration()) + " s)");
  return true;
}

void PlanBimanualCartesianTrajectoryActionServer::executePlan(const std::shared_ptr<PendingPlan> & pending)
{
  pending->facing_execution_started = pending->backend == "facing";
  try {
    std::string error;
    if (!backendReady(*pending, error)) {
      if (stopped_.load() || pending->handle->is_canceling()) {finish(pending, false, "Execution request canceled");}
      else {retain(pending, error + "; plan retained. Activate the backend and call execute_pending_trajectory");}
      return;
    }
    if (pending->backend == "facing" && !facingOffsetsReady(*pending, error)) {
      finish(pending, false, error); return;
    }
    if (!pending->plan.facing_timing && !pending->stpik_validated &&
      !validatePending(*pending, pending->plan, error))
    {
      finish(pending, false, error);
      return;
    }
    if (pending->backend == "facing") {executeFacingPlan(pending); return;}
    std::vector<ExecutionTarget> targets;
    auto options = execution_options_;
    if (pending->backend == "task") {
      targets.push_back({"bimanual_joint_task", pending->pair.task_action, {}});
      options.use_common_start_stamp = false;
      options.start_delay = 0.0;
    } else {
      for (const auto & arm : {pending->arm_a, pending->arm_b}) {
        targets.push_back({arm.name, arm.controller_action, arm.joint_names});
      }
    }
    feedback(pending->handle, 0.8F, "executing", "Sending joint trajectory to manually activated backend");
    const auto result = executor_->execute(pending->plan.joint_trajectory, targets, options,
      [this, pending]() {return stopped_.load() || !execution_active_.load() || pending->handle->is_canceling() || !pending->handle->is_active();},
      [this, pending]() {feedback(pending->handle, 0.85F, "executing", "Tracking coordinated joint trajectory");});
    if (!result.success && result.retryable && !stopped_.load() && !pending->handle->is_canceling()) {
      retain(pending, result.message + "; plan retained. Check the enabled joint trajectory task and retry the execute service");
    } else {finish(pending, result.success, result.message);}
  } catch (const std::exception & ex) {executor_->cancel(); finish(pending, false, std::string("Execution exception: ") + ex.what());}
}

bool PlanBimanualCartesianTrajectoryActionServer::readFacingParameters(
  const PendingPlan & pending, const std::vector<std::string> & names,
  std::vector<rcl_interfaces::msg::ParameterValue> & values, std::string & error, bool allow_unset)
{
  const auto & client = facing_.parameters;
  const auto canceled = [this, &pending]() {
      return stopped_.load() || pending.handle->is_canceling() || !pending.handle->is_active();
    };
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(execution_options_.controller_wait_timeout);
  while (!client->wait_for_service(std::chrono::milliseconds(20))) {
    if (canceled()) {error = "Facing controller parameter read canceled"; return false;}
    if (std::chrono::steady_clock::now() >= deadline) {
      error = "Facing controller parameter service unavailable: " + std::string(client->get_service_name());
      return false;
    }
  }
  auto request = std::make_shared<GetParameters::Request>();
  request->names = names;
  auto future = client->async_send_request(request);
  while (future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready) {
    if (canceled() || std::chrono::steady_clock::now() >= deadline) {
      client->remove_pending_request(future);
      error = canceled() ? "Facing controller parameter read canceled" :
        "Timed out reading facing controller parameters";
      return false;
    }
  }
  values = future.get()->values;
  // Humble can return an empty response for an undeclared parameter.
  if (allow_unset && names.size() == 1 && values.empty()) {values.resize(1);}
  if (values.size() != names.size()) {
    error = "Facing controller parameter request returned an unexpected number of values"; return false;
  }
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::readControllerSafety(
  PendingPlan & pending, std::string & error)
{
  const std::string collision = "tasks.self_collision_avoidance.";
  const std::string limits = "tasks.joint_limits.";
  std::map<std::string, rclcpp::Parameter> parameters;
  const auto read = [&](const std::vector<std::string> & names) {
      std::vector<rcl_interfaces::msg::ParameterValue> values;
      if (!readFacingParameters(pending, names, values, error)) {return false;}
      for (std::size_t i = 0; i < names.size(); ++i) {
        parameters.emplace(names[i], rclcpp::Parameter(names[i], rclcpp::ParameterValue(values[i])));
      }
      return true;
    };
  const auto get = [&](const std::string & name) -> const rclcpp::Parameter & {
      const auto & value = parameters.at(name);
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        throw std::invalid_argument("missing parameter " + name);
      }
      return value;
    };
  const auto & robot = *context_->model();
  const auto resolve = [](std::string name, const auto & exists) {
      name.erase(0, name.find_first_not_of('/'));
      if (exists(name)) {return name;}
      const auto slash = name.find('/');
      if (slash != std::string::npos && exists(name.substr(slash + 1))) {
        return name.substr(slash + 1);
      }
      throw std::invalid_argument("unknown MoveIt link or joint " + name);
    };
  const auto link = [&](const std::string & name) {
      return resolve(name, [&](const std::string & frame) {return robot.hasLinkModel(frame);});
    };
  try {
    if (!read({collision + "capsule_names", collision + "ignored_collision_pairs",
      collision + "plane_names", collision + "safe_distance", collision + "activation_distance",
      collision + "release_distance", collision + "parallel_epsilon",
      collision + "segment_length_epsilon", collision + "degenerate_axis_distance",
      limits + "lower_limits", limits + "upper_limits", limits + "alpha", limits + "delta",
      "left_arm_joints", "right_arm_joints", "base_frame"})) {return false;}

    auto & options = pending.options;
    auto & model = options.controller_collision;
    model.safe_distance = get(collision + "safe_distance").as_double();
    model.activation_distance = get(collision + "activation_distance").as_double();
    model.release_distance = get(collision + "release_distance").as_double();
    model.parallel_epsilon = get(collision + "parallel_epsilon").as_double();
    model.segment_length_epsilon = get(collision + "segment_length_epsilon").as_double();
    model.degenerate_axis_distance = get(collision + "degenerate_axis_distance").as_double();
    for (double value : {model.safe_distance, model.activation_distance, model.release_distance,
      model.parallel_epsilon, model.segment_length_epsilon, model.degenerate_axis_distance})
    {
      if (!std::isfinite(value)) {throw std::invalid_argument("nonfinite collision distance or epsilon");}
    }
    if (model.safe_distance < 0.0 || model.activation_distance < model.safe_distance ||
      model.release_distance <= model.activation_distance || model.parallel_epsilon <= 0.0 ||
      model.parallel_epsilon >= 1.0 || model.segment_length_epsilon <= 0.0 ||
      model.degenerate_axis_distance <= 0.0)
    {throw std::invalid_argument("invalid self_collision_avoidance distances or epsilons");}

    const auto & capsules = get(collision + "capsule_names").as_string_array();
    const auto & planes = get(collision + "plane_names").as_string_array();
    if (capsules.empty()) {throw std::invalid_argument("capsule_names is empty");}
    std::vector<std::string> fields;
    for (const auto & name : capsules) {
      const auto prefix = collision + "capsules." + name + ".";
      for (const auto * field : {"start_frame", "end_frame", "radius"}) {fields.push_back(prefix + field);}
    }
    for (const auto & name : planes) {
      const auto prefix = collision + "planes." + name + ".";
      for (const auto * field : {"reference_frame", "normal_axis", "position", "allowed_side",
        "bounds_min", "bounds_max", "checked_capsules"}) {fields.push_back(prefix + field);}
    }
    if (!read(fields)) {return false;}

    std::map<std::string, std::size_t> indices;
    for (const auto & name : capsules) {
      if (name.empty() || !indices.emplace(name, model.capsules.size()).second) {
        throw std::invalid_argument("empty or duplicate capsule name " + name);
      }
      const auto prefix = collision + "capsules." + name + ".";
      const double radius = get(prefix + "radius").as_double();
      if (!std::isfinite(radius) || radius <= 0.0) {
        throw std::invalid_argument("invalid capsule radius for " + name);
      }
      model.capsules.push_back({name, link(get(prefix + "start_frame").as_string()),
        link(get(prefix + "end_frame").as_string()), radius});
    }
    std::set<std::array<std::size_t, 2>> ignored;
    for (const auto & pair : get(collision + "ignored_collision_pairs").as_string_array()) {
      const auto comma = pair.find(',');
      const auto a = indices.find(pair.substr(0, comma));
      const auto b = comma == std::string::npos ? indices.end() : indices.find(pair.substr(comma + 1));
      if (a == indices.end() || b == indices.end() || a == b) {
        throw std::invalid_argument("invalid ignored collision pair " + pair);
      }
      ignored.insert({std::min(a->second, b->second), std::max(a->second, b->second)});
    }
    for (std::size_t i = 0; i < capsules.size(); ++i) {
      for (std::size_t j = i + 1; j < capsules.size(); ++j) {
        if (!ignored.count({i, j})) {model.capsule_pairs.push_back({i, j});}
      }
    }
    std::set<std::string> plane_names;
    for (const auto & name : planes) {
      const auto prefix = collision + "planes." + name + ".";
      const auto & frame = get(prefix + "reference_frame").as_string();
      const auto & axis = get(prefix + "normal_axis").as_string();
      const auto & side = get(prefix + "allowed_side").as_string();
      const double position = get(prefix + "position").as_double();
      const auto & minimum = get(prefix + "bounds_min").as_double_array();
      const auto & maximum = get(prefix + "bounds_max").as_double_array();
      if (name.empty() || !plane_names.insert(name).second || !std::isfinite(position) ||
        (axis != "x" && axis != "y" && axis != "z") || (side != "positive" && side != "negative") ||
        minimum.size() != 2 || maximum.size() != 2)
      {throw std::invalid_argument("invalid bounded plane " + name);}
      const Eigen::Vector2d min(minimum[0], minimum[1]), max(maximum[0], maximum[1]);
      if (!min.allFinite() || !max.allFinite() || (min.array() >= max.array()).any() ||
        !(max - min).allFinite())
      {throw std::invalid_argument("invalid bounds for plane " + name);}
      const std::size_t plane_index = model.planes.size();
      const int normal_axis = axis == "x" ? 0 : (axis == "y" ? 1 : 2);
      model.planes.push_back({name, link(frame.empty() ? get("base_frame").as_string() : frame),
        normal_axis, position, side == "positive" ? 1.0 : -1.0, min, max});
      const auto & selected = get(prefix + "checked_capsules").as_string_array();
      std::set<std::string> checked;
      for (const auto & capsule : selected.empty() ? capsules : selected) {
        const auto it = indices.find(capsule);
        if (it == indices.end() || !checked.insert(capsule).second) {
          throw std::invalid_argument("invalid checked capsule " + capsule + " for plane " + name);
        }
        model.plane_pairs.push_back({it->second, plane_index});
      }
    }

    // JointLimitsTask uses WholeBodyModel::all_joint_names(), left then right.
    auto joints = get("left_arm_joints").as_string_array();
    const auto & right = get("right_arm_joints").as_string_array();
    joints.insert(joints.end(), right.begin(), right.end());
    const auto & lower = get(limits + "lower_limits").as_double_array();
    const auto & upper = get(limits + "upper_limits").as_double_array();
    options.tp_joint_alpha = get(limits + "alpha").as_double();
    options.tp_joint_delta = get(limits + "delta").as_double();
    if (lower.size() > joints.size() || upper.size() > joints.size() ||
      !std::isfinite(options.tp_joint_alpha) || options.tp_joint_alpha < 0.0 ||
      !std::isfinite(options.tp_joint_delta) || options.tp_joint_delta <= options.tp_joint_alpha)
    {throw std::invalid_argument("invalid joint_limits arrays or alpha/delta");}
    const auto & variables = robot.getVariableNames();
    std::set<std::string> resolved;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      const auto name = resolve(joints[i], [&](const std::string & value) {
          return std::find(variables.begin(), variables.end(), value) != variables.end();
        });
      const double lo = i < lower.size() ? lower[i] : 0.0;
      const double hi = i < upper.size() ? upper[i] : 0.0;
      if (!resolved.insert(name).second || !std::isfinite(lo) || !std::isfinite(hi)) {
        throw std::invalid_argument("invalid joint_limits entry for " + name);
      }
      if (hi > lo) {options.tp_joint_limits.emplace(name, std::make_pair(lo, hi));}
    }
    for (const auto * arm : {&pending.arm_a, &pending.arm_b}) {
      for (const auto & name : arm->joint_names) {
        if (!resolved.count(name)) {throw std::invalid_argument("missing Task Priority joint " + name);}
      }
    }
    return true;
  } catch (const std::exception & exception) {
    error = exception.what();
    return false;
  }
}

bool PlanBimanualCartesianTrajectoryActionServer::readFacingOffsetFlags(
  const PendingPlan & pending, std::vector<std::array<bool, 2>> & use, std::string & error)
{
  std::vector<std::string> names;
  for (const auto & task : facing_.checkedTasks()) {
    for (const auto * side : facing_sides) {
      names.push_back("tasks." + task + ".use_" + side + "_offset");
    }
  }
  std::vector<rcl_interfaces::msg::ParameterValue> values;
  if (!readFacingParameters(pending, names, values, error)) {return false;}
  using Type = rcl_interfaces::msg::ParameterType;
  use.resize(names.size() / facing_sides.size());
  for (std::size_t i = 0; i < values.size(); ++i) {
    const auto & value = values[i];
    if (value.type != Type::PARAMETER_BOOL && value.type != Type::PARAMETER_NOT_SET) {
      error = names[i] + " must be a boolean parameter"; return false;
    }
    use[i / facing_sides.size()][i % facing_sides.size()] =
      value.type == Type::PARAMETER_BOOL && value.bool_value;
  }
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::readFacingTrackingTasks(
  const PendingPlan & pending, std::optional<FacingRollMonitor> & roll,
  std::vector<FacingDistanceGuard> & guards, std::string & error)
{
  const auto tasks = facing_.checkedTasks();
  std::vector<std::string> names;
  for (const auto & task : tasks) {names.push_back("tasks." + task + ".plugin");}
  std::vector<rcl_interfaces::msg::ParameterValue> values;
  if (!readFacingParameters(pending, names, values, error)) {return false;}
  using Type = rcl_interfaces::msg::ParameterType;
  const auto number = [](const auto & value, double fallback) {
      if (value.type == Type::PARAMETER_NOT_SET) {return fallback;}
      if (value.type == Type::PARAMETER_DOUBLE) {return value.double_value;}
      if (value.type == Type::PARAMETER_INTEGER) {return static_cast<double>(value.integer_value);}
      return std::numeric_limits<double>::quiet_NaN();
    };
  for (std::size_t i = 0; i < tasks.size(); ++i) {
    const auto & plugin = values[i].string_value;
    const auto prefix = "tasks." + tasks[i] + ".";
    std::vector<rcl_interfaces::msg::ParameterValue> settings;
    const auto read = [&](const char * name) {
        return readFacingParameters(pending, {prefix + name}, settings, error, true);
      };
    if (!roll && i < facing_.tasks.size() &&
      plugin == "task_priority_kinematic_control/FacingRollTask")
    {
      auto & monitor = roll.emplace();
      monitor.task_index = i;
      auto & gate = monitor.gate;
      if (!read("align_activate")) {return false;}
      gate.align_activate = number(settings.front(), gate.align_activate);
      if (!read("align_release")) {return false;}
      gate.align_release = number(settings.front(), gate.align_release);
      if (!std::isfinite(gate.align_activate) || !std::isfinite(gate.align_release) ||
        gate.align_activate <= 0.0 || gate.align_release < gate.align_activate)
      {
        error = prefix + "needs 0 < align_activate <= align_release"; return false;
      }
      if (!read("mode")) {return false;}
      if (settings.front().string_value == "set_based") {
        if (!read("activate_at")) {return false;}
        double activate = number(settings.front(), 25.0 * facing::kPi / 180.0);
        if (activate == 0.0) {activate = 25.0 * facing::kPi / 180.0;}
        if (!std::isfinite(activate) || activate <= 0.0) {
          error = prefix + "activate_at must be finite and positive"; return false;
        }
        monitor.band = activate;
      }
    }
    if (plugin != "task_priority_kinematic_control/FacingDistanceTask") {continue;}
    if (!read("mode")) {return false;}
    if (settings.front().string_value != "set_based") {continue;}
    if (!read("measure")) {return false;}
    if (settings.front().string_value == "signed") {continue;}
    if (!read("limit")) {return false;}
    const double limit = number(settings.front(), 0.0);
    if (!std::isfinite(limit)) {error = prefix + "limit must be finite"; return false;}
    if (limit > 0.0) {guards.push_back({tasks[i], i, limit});}
  }
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::readFacingOffset(
  std::size_t side, std::optional<Eigen::Isometry3d> & offset, std::string & error,
  std::size_t task_index) const
{
  auto & state = *facing_.offsets[task_index][side];
  std::scoped_lock lock(state.mutex);
  const std::string name = std::string(facing_sides[side]) + " facing offset";
  if (!state.pose) {error = "No " + name + " received on " + state.topic; return false;}
  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - state.received).count();
  if (age > facing_offset_max_age_) {error = "The " + name + " on " + state.topic + " is stale"; return false;}
  offset = state.pose;
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::facingOffsetsReady(
  const PendingPlan & pending, std::string & error)
{
  std::vector<std::array<bool, 2>> flags;
  if (!readFacingOffsetFlags(pending, flags, error)) {return false;}
  const auto & use = flags.front();
  const std::array<const std::optional<Eigen::Isometry3d> *, 2> planned{
    &pending.arm_a.tip_offset, &pending.arm_b.tip_offset};
  const std::string obsolete = "Plan obsolete: facing offset changed; send a new goal";
  for (std::size_t i = 0; i < use.size(); ++i) {
    const auto & before = *planned[i];
    if (use[i] != before.has_value()) {
      error = pending.optimize_initial_posture ? obsolete :
        std::string("Facing task use_") + facing_sides[i] + "_offset changed since planning; send a new goal";
      return false;
    }
    if (!use[i]) {continue;}
    std::optional<Eigen::Isometry3d> offset;
    if (!readFacingOffset(i, offset, error)) {return false;}
    if (pending.optimize_initial_posture &&
      facing::offsetExceedsReplanTolerance(
        *before, *offset, facing_offset_replan_tolerance_[0], facing_offset_replan_tolerance_[1]))
    {error = obsolete; return false;}
  }
  const auto tasks = facing_.checkedTasks();
  for (std::size_t i = 1; i < flags.size(); ++i) {
    if (flags[i] != pending.facing_offset_flags[i]) {
      error = "Facing task '" + tasks[i] + "' offset flags changed since planning; send a new goal";
      return false;
    }
  }
  return true;
}

bool PlanBimanualCartesianTrajectoryActionServer::facingTasksReady(
  const PendingPlan & pending, std::string & error)
{
  if (!facing_.ready->wait_for_service(
      std::chrono::duration<double>(execution_options_.controller_wait_timeout)))
  {error = "Facing readiness service unavailable: " + facing_.ready_service; return false;}
  const auto tasks = facing_.checkedTasks();
  for (std::size_t i = 0; i < tasks.size(); ++i) {
    auto request = std::make_shared<srv::CheckFacingExecution::Request>();
    request->facing_task = tasks[i];
    const bool follows_path = i < facing_.tasks.size();
    if (follows_path && !pending.plan.joint_trajectory.points.empty()) {
      request->nominal_task = facing_.nominal_task;
    }
    request->left_frame = pending.arm_a.tip_frame;
    request->right_frame = pending.arm_b.tip_frame;
    request->use_left_offset = pending.facing_offset_flags[i][0];
    request->use_right_offset = pending.facing_offset_flags[i][1];
    request->min_distance = pending.options.facing_min_distance;
    request->disabled_tasks = facing_.disabled_tasks;
    auto future = facing_.ready->async_send_request(request);
    if (future.wait_for(std::chrono::duration<double>(execution_options_.acceptance_timeout)) !=
      std::future_status::ready)
    {
      facing_.ready->remove_pending_request(future);
      error = "Timed out checking facing task '" + request->facing_task + "'"; return false;
    }
    const auto response = future.get();
    if (!response->success) {error = request->facing_task + ": " + response->message; return false;}
    if (follows_path && facing_.references[i]->get_subscription_count() == 0) {
      error = "Facing reference subscriber is unavailable on " + facing_.reference_topics[i]; return false;
    }
  }
  if (!pending.plan.joint_trajectory.points.empty() && facing_.nominal->get_subscription_count() == 0) {
    error = "robot_nominal reference subscriber is unavailable on " + facing_.nominal_topic; return false;
  }
  return true;
}

trajectory_msgs::msg::MultiDOFJointTrajectoryPoint
PlanBimanualCartesianTrajectoryActionServer::facingNominalBasePoint(
  const bimanual_cartesian::PlannedTrajectory & plan,
  const builtin_interfaces::msg::Duration & time) const
{
  const auto pose = relative_reference_frame_ == context_->model()->getModelFrame() ?
    Eigen::Isometry3d::Identity() : plan.model_from_reference;
  return baseTrajectoryPoint(
    baseCoordinates(pose), BaseCoordinates::Zero(), BaseCoordinates::Zero(), time);
}

bool PlanBimanualCartesianTrajectoryActionServer::wholeBodyNominal(
  const PendingPlan & pending, const bimanual_cartesian::PlannedTrajectory & plan,
  trajectory_msgs::msg::JointTrajectory & joints,
  trajectory_msgs::msg::MultiDOFJointTrajectory & base, std::string & error) const
{
  const auto & model = context_->model();
  joints = plan.joint_trajectory;
  joints.header.frame_id = model->getModelFrame();
  if (pending.optimized && !plan.facing_timing) {
    base = pending.nominal_base;
    WholeBodyNominal check;
    return check.init(joints, base, error);
  }
  base = trajectory_msgs::msg::MultiDOFJointTrajectory();
  base.header.frame_id = model->getModelFrame();
  base.joint_names = {"floating_base"};
  for (const auto & point : joints.points) {
    base.points.push_back(facingNominalBasePoint(plan, point.time_from_start));
  }
  WholeBodyNominal check;
  return check.init(joints, base, error);
}

CheckAction::Goal PlanBimanualCartesianTrajectoryActionServer::facingCheckGoal(
  const PendingPlan & pending, const bimanual_cartesian::PlannedTrajectory & plan,
  bool simulate_tasks_enabled) const
{
  CheckAction::Goal goal;
  goal.trajectory.header.frame_id = context_->model()->getModelFrame();
  goal.task_id = facing_.tasks.front();
  goal.facing_tasks = facing_.checkedTasks();
  goal.facing_guard_tasks = facing_.guard_tasks;
  goal.simulate_tasks_enabled = simulate_tasks_enabled;
  if (simulate_tasks_enabled) {goal.facing_disabled_tasks = facing_.disabled_tasks;}
  auto ramp = pending.options.facing_ramp;
  ramp.start_progress = plan.repositioning_end_progress;
  goal.facing_path = facing::toMessage(plan.facing_left_goal,
    plan.facing_right_goal, plan.facing_path, ramp);
  if (plan.facing_timing) {
    goal.facing_timing = plan.facing_timing->phases();
  }
  goal.tolerance_orientation.w = 1.0;
  std::copy_n(facing_path_tolerance_.begin(), 6, goal.path_tolerance.begin());
  std::copy_n(facing_goal_tolerance_.begin(), 6, goal.goal_tolerance.begin());
  goal.goal_time_tolerance = goal_time_tolerance_;
  facing_tracking_.write(goal);
  goal.transition_joint_tolerance = transition_joint_tolerance_;
  goal.transition_timeout = transition_timeout_;
  goal.facing_motion_limits = {
    facing_motion_limits_.linear_velocity * pending.options.velocity_scaling,
    facing_motion_limits_.angular_velocity * pending.options.velocity_scaling,
    facing_motion_limits_.linear_acceleration * pending.options.acceleration_scaling,
    facing_motion_limits_.angular_acceleration * pending.options.acceleration_scaling};
  goal.facing_orientation_fraction = pending.options.facing_orientation_fraction;
  goal.facing_orientation_phase_distance = pending.goal.facing.orientation_phase_distance;
  goal.facing_angular_step = pending.options.angular_step;
  return goal;
}

bool PlanBimanualCartesianTrajectoryActionServer::checkFacingStpik(
  const std::shared_ptr<PendingPlan> & pending, const bimanual_cartesian::PlannedTrajectory & plan,
  bool & retryable, std::string & error,
  std::optional<std::chrono::steady_clock::time_point> planning_deadline,
  bool simulate_tasks_enabled, uint64_t validation_id, bool * stale)
{
  retryable = true;
  if (stale) {*stale = false;}
  const auto canceled = [this, pending, planning_deadline]() {
      return stopped_.load() || (!planning_deadline && !execution_active_.load()) ||
        pending->handle->is_canceling() || !pending->handle->is_active();
    };
  if (canceled()) {error = "STPIK canceled"; return false;}
  const auto now = std::chrono::steady_clock::now();
  const double timeout = planning_deadline ? std::min(stpik_timeout_,
    std::chrono::duration<double>(*planning_deadline - now).count()) : stpik_timeout_;
  if (timeout <= 0.0) {error = "STPIK budget exhausted before check"; return false;}
  const auto deadline = now + std::chrono::duration<double>(timeout);
  while (!facing_.checker->action_server_is_ready()) {
    if (canceled()) {error = "STPIK canceled"; return false;}
    if (std::chrono::steady_clock::now() >= deadline) {
      error = "STPIK checker unavailable: " + facing_.check_action; return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  auto goal = facingCheckGoal(*pending, plan, simulate_tasks_enabled);
  if (!plan.joint_trajectory.points.empty()) {
    if (!wholeBodyNominal(*pending, plan, goal.nominal_joints, goal.nominal_base, error)) {return false;}
    if (!plan.facing_timing) {goal.nominal_progress = plan.progress_values;}
    goal.nominal_activation = armsOnlyMask(goal.nominal_joints.joint_names.size());
  }
  goal.validation_id = validation_id;
  try {
    auto accepted = facing_.checker->async_send_goal(goal);
    while (accepted.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        error = "STPIK request canceled or timed out; feasibility unknown"; return false;
      }
    }
    const auto handle = accepted.get();
    if (!handle) {error = "STPIK request rejected: checker may be busy"; return false;}
    auto result = facing_.checker->async_get_result(handle);
    while (result.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        facing_.checker->async_cancel_goal(handle);
        error = "STPIK simulation canceled or timed out; feasibility unknown"; return false;
      }
    }
    const auto wrapped = result.get();
    if (!wrapped.result) {error = "STPIK returned no diagnostic"; return false;}
    const auto & report = *wrapped.result;
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      report.outcome == CheckAction::Result::SUCCESS)
    {
      pending->stpik_validated = true;
      pending->validation_id = report.validation_id;
      if (validation_id == 0) {
        if (report.left_path.poses.empty() ||
          report.left_path.poses.size() != report.right_path.poses.size() ||
          report.left_path.header.frame_id != goal.trajectory.header.frame_id ||
          report.right_path.header.frame_id != goal.trajectory.header.frame_id)
        {error = "STPIK returned incomplete facing paths"; return false;}
        pending->simulated_views.arm_a_path = report.left_path;
        pending->simulated_views.arm_b_path = report.right_path;
      }
      return true;
    }
    if (stale) {*stale = report.code == "STALE_SNAPSHOT";}
    retryable = report.outcome != CheckAction::Result::FAIL;
    std::ostringstream detail;
    detail << "STPIK " << report.code << " at t=" << report.time_from_start << " s: " << report.message;
    if (!report.task_id.empty()) {detail << "; task=" << report.task_id;}
    if (!report.constraint.empty()) {detail << "; constraint=" << report.constraint;}
    error = detail.str();
    return false;
  } catch (const std::exception & exception) {
    error = "STPIK communication failed: " + std::string(exception.what());
    return false;
  }
}

void PlanBimanualCartesianTrajectoryActionServer::executeFacingPlan(
  const std::shared_ptr<PendingPlan> & pending)
{
  std::string error;
  const auto canceled = [this, pending]() {
      return stopped_.load() || !execution_active_.load() ||
        pending->handle->is_canceling() || !pending->handle->is_active();
    };
  const auto & plan = pending->plan;
  if (!facingTasksReady(*pending, error)) {
    if (canceled()) {finish(pending, false, "Facing execution canceled");}
    else {retain(pending, error + "; plan retained; retry execution");}
    return;
  }
  if (pending->transition_start && !validatePending(*pending, plan, error)) {
    finish(pending, false, error); return;
  }
  if (pending->use_stpik) {
    bool retryable = false, stale = false;
    const auto & preflight = pending->transition_plan ? *pending->transition_plan : plan;
    const auto token = pending->optimize_initial_posture ? 0 : pending->validation_id;
    bool valid = token && checkFacingStpik(pending, preflight, retryable, error, std::nullopt, false, token, &stale);
    if (!token || stale) {
      feedback(pending->handle, 0.8F, "stpik_check", "Validating the facing trajectory with STPIK");
      valid = checkFacingStpik(pending, preflight, retryable, error);
      if (valid) {
        pending->views = visualization_->publish(plan, pending->arm_a, pending->arm_b, pending->simulated_views);
      }
    }
    if (!valid) {
      finish(pending, false, canceled() ? "Facing execution canceled during STPIK" : error);
      return;
    }
  }
  if ((!plan.facing_timing || pending->transition_start) && !validatePending(*pending, plan, error)) {
    finish(pending, false, error); return;
  }
  if (canceled()) {finish(pending, false, "Facing execution canceled"); return;}
  bimanual_cartesian::PlannedTrajectory reached;
  bool ready = !pending->transition_start || transitionFacing(pending, reached, error);
  if (ready && pending->transition_plan) {
    bool retryable = false;
    ready = checkFacingStpik(pending, plan, retryable, error, std::nullopt, true);
    if (ready && !canceled()) {
      ready = setFacingFollowersEnabled(true, error);
    }
  }
  const auto & stream = pending->transition_start && !pending->optimized ? reached : plan;
  const bool success = ready && streamFacing(pending, stream, error);
  finish(pending, success, error);
}

bool PlanBimanualCartesianTrajectoryActionServer::setFacingFollowersEnabled(
  bool enabled, std::string & error)
{
  using Service = rcl_interfaces::srv::SetParameters;
  auto & client = facing_.task_parameters;
  const std::string operation = enabled ? "re-enable" : "disable";
  if (!client->wait_for_service(std::chrono::duration<double>(execution_options_.controller_wait_timeout))) {
    error = "Cannot " + operation + " facing followers: controller parameter service unavailable";
    return false;
  }
  auto request = std::make_shared<Service::Request>();
  for (const auto & id : facing_.tasks) {
    request->parameters.push_back(rclcpp::Parameter("tasks." + id + ".enabled", enabled).to_parameter_msg());
  }
  auto future = client->async_send_request(request);
  if (future.wait_for(std::chrono::duration<double>(execution_options_.acceptance_timeout)) !=
    std::future_status::ready)
  {
    client->remove_pending_request(future);
    error = "Timed out trying to " + operation + " facing followers";
    return false;
  }
  const auto response = future.get();
  if (response->results.size() != facing_.tasks.size()) {
    error = "Incomplete response while trying to " + operation + " facing followers"; return false;
  }
  bool success = true;
  for (std::size_t i = 0; i < response->results.size(); ++i) {
    if (!response->results[i].successful) {
      if (!success) {error += "; ";}
      else {error = "Cannot " + operation + " facing follower ";}
      error += facing_.tasks[i] + ": " + response->results[i].reason;
      success = false;
    }
  }
  return success;
}

bool PlanBimanualCartesianTrajectoryActionServer::transitionFacing(
  const std::shared_ptr<PendingPlan> & pending, bimanual_cartesian::PlannedTrajectory & reached,
  std::string & error)
{
  const auto canceled = [this, pending]() {
      return stopped_.load() || !execution_active_.load() ||
        pending->handle->is_canceling() || !pending->handle->is_active();
    };
  const auto & plan = pending->plan;
  trajectory_msgs::msg::JointTrajectory joints;
  trajectory_msgs::msg::MultiDOFJointTrajectory base;
  WholeBodyNominal nominal;
  msg::RobotNominalReference reference;
  if (!wholeBodyNominal(*pending, plan, joints, base, error) ||
    !nominal.init(joints, base, error) || !nominal.reference(0.0, now(), reference, error))
  {return false;}
  reference.activation = armsOnlyMask(joints.joint_names.size());
  bool streamed = false, settled = false;
  try {
    if (!canceled() && setFacingFollowersEnabled(false, error)) {
      feedback(pending->handle, 0.8F, "transitioning_nominal", "Streaming the proposed robot_nominal posture");
      const auto start = std::chrono::steady_clock::now();
      facing::TransitionProgress watchdog;
      while (!canceled()) {
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        std::vector<double> positions;
        if (!context_->jointPositions(joints.joint_names, state_max_age_, positions, error)) {break;}
        double deviation = 0.0;
        for (std::size_t i = 0; i < positions.size(); ++i) {
          deviation = std::max(deviation, std::abs(positions[i] - reference.positions[i]));
        }
        if (streamed && deviation <= transition_joint_tolerance_) {
          auto measured = *pending->transition_start;
          measured.setVariablePositions(joints.joint_names, positions);
          measured.update();
          settled = facingOffsetsReady(*pending, error) &&
            (pending->optimized || bimanual_cartesian::planGeometricFacing(measured, pending->arm_a, pending->arm_b,
              pending->goal, pending->options, facing_motion_limits_, reached, error));
          break;
        }
        if (elapsed >= transition_timeout_) {
          error = "Joint transition timed out before reaching the proposed posture"; break;
        }
        if (watchdog.stalled(deviation, elapsed)) {
          error = "Joint transition stalled before reaching the proposed posture"; break;
        }
        reference.header.stamp = now();
        facing_.nominal->publish(reference);
        streamed = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  } catch (const std::exception & exception) {error = exception.what();}
  if (canceled()) {settled = false; error = "Facing execution canceled during joint transition";}
  if (streamed) {
    try {
      std::fill(reference.activation.begin(), reference.activation.end(), false);
      reference.header.stamp = now();
      facing_.nominal->publish(reference);
    } catch (const std::exception & exception) {settled = false; error = exception.what();}
  }
  if (!settled || canceled()) {return false;}
  if (pending->optimized) {return true;}
  const auto restore = [this](std::string & reason) {
      try {return setFacingFollowersEnabled(true, reason);}
      catch (const std::exception & exception) {reason = exception.what(); return false;}
    };
  std::string restore_error;
  if (!restore(restore_error) && !restore(restore_error)) {
    if (!error.empty()) {error += "; ";}
    error += restore_error; return false;
  }
  if (canceled()) {error = "Facing execution canceled during joint transition"; return false;}
  return settled;
}

bool PlanBimanualCartesianTrajectoryActionServer::streamFacing(
  const std::shared_ptr<PendingPlan> & pending, const bimanual_cartesian::PlannedTrajectory & plan,
  std::string & error)
{
  const auto canceled = [this, pending]() {
      return stopped_.load() || !execution_active_.load() ||
        pending->handle->is_canceling() || !pending->handle->is_active();
    };
  if (!facingOffsetsReady(*pending, error)) {return false;}
  std::optional<FacingRollMonitor> roll;
  std::vector<FacingDistanceGuard> guards;
  if (!readFacingTrackingTasks(*pending, roll, guards, error)) {return false;}
  facing::Path path;
  if (!path.init(plan.facing_path, error)) {return false;}
  std::vector<double> times;
  for (const auto & point : plan.joint_trajectory.points) {
    times.push_back(rclcpp::Duration(point.time_from_start).seconds());
  }
  if (!plan.facing_timing && (times.size() != plan.progress_values.size() || times.size() < 2)) {
    error = "Stored facing plan has inconsistent trajectory progress"; return false;
  }
  trajectory_msgs::msg::JointTrajectory nominal_joints;
  trajectory_msgs::msg::MultiDOFJointTrajectory nominal_base;
  WholeBodyNominal nominal;
  const bool has_nominal = !plan.joint_trajectory.points.empty();
  if (has_nominal && (!wholeBodyNominal(*pending, plan, nominal_joints, nominal_base, error) ||
    !nominal.init(nominal_joints, nominal_base, error))) {return false;}
  const auto mask = armsOnlyMask(nominal_joints.joint_names.size());
  const auto & model = context_->model();
  auto names = plan.joint_trajectory.joint_names;
  if (plan.facing_timing) {
    names = pending->arm_a.joint_names;
    names.insert(names.end(), pending->arm_b.joint_names.begin(), pending->arm_b.joint_names.end());
  }
  const double duration = plan.facing_timing ? plan.facing_timing->duration() : times.back();
  const auto progress = [&](double elapsed, double * rate = nullptr) {
      return plan.facing_timing ? plan.facing_timing->progress(elapsed, rate) :
             facing::progressAtTime(times, plan.progress_values, elapsed, rate);
    };
  auto ramp = pending->options.facing_ramp;
  ramp.start_progress = plan.repositioning_end_progress;

  facing::FacingTracking checker(facing_tracking_, ramp,
    Eigen::Map<const facing::Vector6>(facing_path_tolerance_.data()),
    Eigen::Map<const facing::Vector6>(facing_goal_tolerance_.data()),
    duration + goal_time_tolerance_, roll ? roll->band : std::nullopt);

  auto left = pending->arm_a;
  auto right = pending->arm_b;
  // Facing errors of the measured arms against the reference at one progress value.
  const auto measure = [&](double s, facing::Rows & rows, ToolPoses * measured = nullptr) {
      if ((left.tip_offset && !readFacingOffset(0, left.tip_offset, error)) ||
        (right.tip_offset && !readFacingOffset(1, right.tip_offset, error))) {return false;}
      moveit::core::RobotState state(model);
      if (!pending->use_predictive_local_planner && !plan.facing_timing &&
        s < plan.repositioning_end_progress)
      {
        planning_scene::PlanningScenePtr measured_scene;
        if (!context_->snapshot(names, 0.0, state_max_age_, measured_scene, error, canceled) ||
          !bimanual_cartesian::BimanualCartesianPlanner::validateRepositioningState(
            measured_scene, left, right, pending->goal.facing, pending->options, plan, error))
        {return false;}
        state = measured_scene->getCurrentState();
      } else {
        std::vector<double> positions;
        if (!context_->jointPositions(names, state_max_age_, positions, error)) {return false;}
        state.setToDefaultValues();
        state.setVariablePositions(names, positions);
        state.update();
      }
      const auto task_poses = [&](std::size_t task, Eigen::Isometry3d & a, Eigen::Isometry3d & b) {
          std::array<std::optional<Eigen::Isometry3d>, 2> offsets;
          for (std::size_t side = 0; side < offsets.size(); ++side) {
            if (pending->facing_offset_flags[task][side] &&
              !readFacingOffset(side, offsets[side], error, task)) {return false;}
          }
          a = bimanual_cartesian::controlledTip(state.getGlobalLinkTransform(left.tip_frame), offsets[0]);
          b = bimanual_cartesian::controlledTip(state.getGlobalLinkTransform(right.tip_frame), offsets[1]);
          return true;
        };
      Eigen::Isometry3d a, b;
      for (const auto & guard : guards) {
        if (!task_poses(guard.task_index, a, b)) {return false;}
        const double distance = (b.translation() - a.translation()).norm();
        if (const auto failure = facing::FacingTracking::checkDistanceLimit(distance, guard.limit)) {
          error = std::string(failure->code) + " " + guard.id + " " + failure->message();
          return false;
        }
      }
      const auto target = path.sample(s);
      const auto evaluate = [&]() {
          return facing::evaluate(a, b, {}, {}, plan.facing_left_goal, plan.facing_right_goal,
            target, pending->options.facing_min_distance);
        };
      a = left.controlledPose(state);
      b = right.controlledPose(state);
      rows = evaluate();
      if (measured) {*measured = {a, b};}
      if (roll) {
        if (roll->task_index == 0) {
          roll->gate.update(rows);
        } else {
          if (!task_poses(roll->task_index, a, b)) {return false;}
          roll->gate.update(evaluate());
        }
      }
      return true;
    };
  if (pending->use_predictive_local_planner) {
    auto goal = facingCheckGoal(*pending, plan, false);
    goal.nominal_joints = std::move(nominal_joints);
    goal.nominal_base = std::move(nominal_base);
    if (!plan.facing_timing) {goal.nominal_progress = plan.progress_values;}
    goal.nominal_activation = mask;
    goal.prediction.global_progress = goal.nominal_progress;
    facing::ProgressGeometry geometry;
    if (!geometry.init(goal, pending->options.facing_min_distance,
        roll ? roll->band : std::nullopt, 0.0, error)) {return false;}
    const auto frame = goal.trajectory.header.frame_id;
    predictive_paths_.clear(frame, now());
    double last_progress = plan.progress_values.front();
    auto local_tracking = geometry.tracking(duration + goal_time_tolerance_);
    PredictiveReference reference;
    reference.initial_progress = last_progress;
    reference.duration = duration;
    reference.goal_time_tolerance = goal_time_tolerance_;
    reference.nominal_phase = [&](double elapsed) {
        double rate = 0.0;
        const double s = progress(elapsed, &rate);
        return PathPhase{s, rate};
      };
    reference.now = [this] {return now();};
    reference.canceled = canceled;
    facing::Rows measured_rows;
    reference.measure = [&](double s, ToolPoses & measured, std::string &) {
        return measure(s, measured_rows, &measured);
      };
    reference.confirm = [&](double s, const ToolPoses & measured) {
        return geometry.measuredProgress(s, measured);
      };
    reference.track = [&](double s, double elapsed, const ToolPoses &,
        BaseCoordinates & tracking, std::string & reason) {
        tracking = measured_rows.error;
        const auto result = local_tracking.check(measured_rows, s, !roll || roll->gate.open, elapsed, false);
        if (!result.failure) {return true;}
        reason = std::string(result.failure->code) + " " + result.failure->message();
        return false;
      };
    reference.allows = [&](double s, double confirmed, const ToolPoses &) {
        return geometry.withinLead(s, confirmed);
      };
    reference.reached_goal = [&](const ToolPoses & measured) {return geometry.reachedGoal(measured);};
    reference.rejoined = [&](const ToolPoses & measured, PathPhase phase,
        const WholeBodyNominalSample & sample, double position, double orientation) {
        if (!geometry.rejoined(phase.s, measured)) {return false;}
        moveit::core::RobotState state(model);
        state.setToDefaultValues();
        for (size_t i = 0; i < nominal.joint_names().size(); ++i) {
          state.setVariablePosition(nominal.joint_names()[i], sample.joints(i));
        }
        state.update();
        return posesWithin(left.controlledPose(state), measured.left, position, orientation) &&
          posesWithin(right.controlledPose(state), measured.right, position, orientation);
      };
    reference.publish = [&](PathPhase phase, const rclcpp::Time & stamp, msg::RobotNominalReference & joints) {
        last_progress = phase.s;
        auto target = geometry.command(phase.s, phase.rate);
        target.header.frame_id = frame;
        target.header.stamp = stamp;
        for (const auto & publisher : facing_.references) {publisher->publish(target);}
        if (!joints.positions.empty()) {
          joints.header.stamp = stamp;
          joints.activation = mask;
          facing_.nominal->publish(joints);
        }
      };
    reference.disturbance_target = [&](msg::DisturbanceAnchor & anchor) {
        anchor.command.activation = mask;
        anchor.facing_tasks = facing_.tasks;
        anchor.facing_target = geometry.command(anchor.progress, 0.0);
        anchor.facing_target.header = anchor.command.header;
      };
    reference.tracking_feedback = [&](double s, const BaseCoordinates & tracking) {
        auto output = std::make_shared<Action::Feedback>();
        output->progress = static_cast<float>(s);
        output->current_stage = "local_tracking";
        std::copy_n(tracking.data(), 6, output->facing_error.begin());
        pending->handle->publish_feedback(output);
      };
    reference.feedback = [&](float s, const std::string & stage, const std::string & message) {
        feedback(pending->handle, s, stage, message);
      };

    if (canceled()) {error = "Facing execution canceled"; return false;}
    msg::RobotNominalReference last;
    bool success = false;
    try {
      success = executePredictive(
        {*context_, *moveit_node_, facing_.checker, predictive_paths_, local_planner_,
          model->getRootLinkName(), state_timeout_, state_max_age_, stpik_timeout_, facing_start_joint_tolerance_,
          base_position_tolerance_, base_orientation_tolerance_, facing_.check_action},
        reference, std::move(goal), last, error);
    } catch (const std::exception & exception) {error = exception.what();}
    try {
      last.velocities.assign(last.positions.size(), 0.0);
      last.base_twist = geometry_msgs::msg::Twist();
      reference.publish({last_progress, 0.0}, now(), last);
    } catch (const std::exception & exception) {
      success = false;
      error += "; stopping the references: " + std::string(exception.what());
    }
    return success;
  }
  // All references of one tick share the progress, the stamp and the stop condition.
  const auto publish = [&](double elapsed, const rclcpp::Time & stamp, bool moving) {
      double rate = 0.0;
      const double s = progress(elapsed, &rate);
      auto target = facing::referenceMessage(
        plan.facing_left_goal, plan.facing_right_goal, path, s, moving ? rate : 0.0);
      target.header.frame_id = model->getModelFrame();
      target.header.stamp = stamp;
      msg::RobotNominalReference reference;
      if (has_nominal) {
        if (!nominal.reference(elapsed, stamp, reference, error, !moving)) {return false;}
        reference.activation = mask;
      }
      for (const auto & publisher : facing_.references) {publisher->publish(target);}
      if (has_nominal) {facing_.nominal->publish(reference);}
      return true;
    };

  bool success = false, published = false;
  double last_elapsed = 0.0;
  try {
    if (pending->transition_start && !canceled()) {
      if (!publish(0.0, now(), false)) {return false;}
      published = true;
    }
    const auto start = now();
    auto previous = start;
    auto next_tick = std::chrono::steady_clock::now();
    auto next_feedback = next_tick;
    while (!canceled()) {
      const auto time = now();
      if (time < previous) {error = "ROS time moved backwards during facing execution"; break;}
      const bool advancing = time > previous;
      previous = time;
      const double elapsed = (time - start).seconds();
      const double s = progress(elapsed);
      facing::Rows tracking;
      if (!measure(s, tracking)) {break;}
      published = true;
      last_elapsed = elapsed;
      if (!publish(elapsed, time, advancing && elapsed < duration)) {break;}
      const auto result = checker.check(tracking, s, !roll || roll->gate.open,
        elapsed, elapsed >= duration);
      if (result.failure) {
        error = std::string(result.failure->code) + " " + result.failure->message();
        break;
      }
      if (result.reached_goal) {success = true; error = "Facing goal reached"; break;}
      if (std::chrono::steady_clock::now() >= next_feedback) {
        auto output = std::make_shared<Action::Feedback>();
        output->progress = static_cast<float>(0.8 + 0.2 * s);
        output->current_stage = elapsed >= duration ? "converging_facing" : "tracking_facing";
        output->message = "Streaming facing references";
        if (has_nominal) {output->message += " and " + facing_.nominal_task;}
        pending->handle->publish_feedback(output);
        next_feedback += std::chrono::milliseconds(100);
      }
      // Wall scheduling remains cancelable when ROS/simulation time is paused.
      next_tick = std::max(next_tick + std::chrono::milliseconds(10), std::chrono::steady_clock::now());
      std::this_thread::sleep_until(next_tick);
    }
  } catch (const std::exception & exception) {success = false; error = exception.what();}
  if (canceled()) {success = false; error = "Facing execution canceled or controller deactivated";}
  // Stop all streams at rest: success holds the goal, otherwise where they stopped.
  if (published) {
    try {
      const std::string outcome = error;
      if (publish(success ? duration : std::min(last_elapsed, duration), now(), false)) {error = outcome;}
      else {success = false;}
    } catch (const std::exception & exception) {
      success = false; error += "; stopping the references: " + std::string(exception.what());
    }
  }
  return success;
}

void PlanBimanualCartesianTrajectoryActionServer::executeTrigger(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!execution_active_.load()) {
    response->message = "Activate the Cartesian planner lifecycle before requesting execution";
    return;
  }
  std::shared_ptr<PendingPlan> pending;
  {std::lock_guard<std::mutex> lock(mutex_);
    if (stage_ != Stage::Pending || !pending_) {response->message = "No pending plan is available"; return;}
    pending = pending_; stage_ = Stage::Executing;}
  if (worker_.joinable()) {worker_.join();}
  if (pending->handle->is_canceling() || !pending->handle->is_active()) {
    finish(pending, false, "Execution request canceled");
    response->message = "Execution request canceled";
    return;
  }
  stopped_.store(false);
  response->success = true;
  response->message = "Requested pending trajectory execution; readiness and current scene will be checked";
  worker_ = std::thread([this, pending]() {executePlan(pending);});
}

void PlanBimanualCartesianTrajectoryActionServer::cancelTrigger(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::shared_ptr<PendingPlan> pending;
  Stage stage;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending = pending_;
    stage = stage_;
    if (pending) {stopped_.store(true);}
  }
  if (!pending) {response->message = "No pending or active Cartesian goal"; return;}
  executor_->cancel();
  if (stage == Stage::Pending) {
    pending->facing_execution_started = pending->backend == "facing";
    finish(pending, false, "Plan canceled by operator service");
  }
  response->success = true; response->message = "Cancellation requested";
}

void PlanBimanualCartesianTrajectoryActionServer::feedback(
  const std::shared_ptr<Handle> & handle, float progress,
  const std::string & stage, const std::string & message) const
{
  if (!handle || !handle->is_active()) {return;}
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->progress = progress; feedback->current_stage = stage; feedback->message = message;
  try {
    handle->publish_feedback(feedback);
  } catch (const std::exception & ex) {
    RCLCPP_DEBUG(get_logger(), "Cartesian feedback unavailable: %s", ex.what());
  }
}

void PlanBimanualCartesianTrajectoryActionServer::retain(
  const std::shared_ptr<PendingPlan> & pending, const std::string & message)
{
  {std::lock_guard<std::mutex> lock(mutex_); if (pending_ != pending) {return;} stage_ = Stage::Pending;}
  feedback(pending->handle, 0.8F, "waiting_for_execute", message);
}

void PlanBimanualCartesianTrajectoryActionServer::finish(
  const std::shared_ptr<PendingPlan> & pending, bool success, const std::string & message)
{
  if (pending->finished.exchange(true)) {return;}
  std::string outcome = message;
  const bool goal_canceled = pending->handle && pending->handle->is_canceling();
  if (pending->backend == "facing" &&
    (goal_canceled || (pending->facing_execution_started && (!success || stopped_.load()))))
  {
    if (success) {outcome = "Facing execution canceled";}
    success = false;
    std::string disable_error;
    try {
      setFacingFollowersEnabled(false, disable_error);
    } catch (const std::exception & exception) {
      disable_error = exception.what();
    }
    if (!disable_error.empty()) {outcome += ". " + disable_error;}
  }
  auto result = std::make_shared<Action::Result>();
  result->success = success;
  result->message = pending->initial_posture_summary.empty() ?
    outcome : outcome + ". " + pending->initial_posture_summary;
  result->joint_trajectory = pending->plan.joint_trajectory;
  result->nominal_progress = pending->plan.progress_values;
  if (!pending->plan.facing_path.empty()) {
    auto ramp = pending->options.facing_ramp;
    ramp.start_progress = pending->plan.repositioning_end_progress;
    result->facing_path = facing::toMessage(pending->plan.facing_left_goal,
      pending->plan.facing_right_goal, pending->plan.facing_path, ramp);
  }
  result->left_path = pending->views.arm_a_path;
  result->right_path = pending->views.arm_b_path;
  {std::lock_guard<std::mutex> lock(mutex_);
    if (pending_ == pending || !pending_) {pending_.reset(); stage_ = Stage::Idle;}}
  try {
    if (pending->handle && pending->handle->is_active()) {
      if (pending->handle->is_canceling()) {result->success = false; pending->handle->canceled(result);}
      else if (success) {feedback(pending->handle, 1.0F, "completed", result->message); pending->handle->succeed(result);}
      else {pending->handle->abort(result);}
    }
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "Could not report Cartesian result: %s", ex.what());
  }
}

void PlanBimanualCartesianTrajectoryActionServer::stop(const std::string & message)
{
  stopped_.store(true);
  if (executor_) {executor_->cancel();}
  if (worker_.joinable()) {worker_.join();}
  std::shared_ptr<PendingPlan> pending;
  {std::lock_guard<std::mutex> lock(mutex_); pending = pending_;}
  if (pending) {finish(pending, false, message);}
}

void PlanBimanualCartesianTrajectoryActionServer::cleanupResources()
{
  execution_active_.store(false);
  stop("Cartesian planner cleaned up");
  cancel_timer_.reset(); action_.reset(); execute_service_.reset(); cancel_service_.reset();
  if (context_) {context_->stop();}
  managers_.clear(); clients_group_.reset(); executor_.reset(); visualization_.reset(); context_.reset(); moveit_node_.reset();
  arms_.clear(); pairs_.clear(); facing_ = FacingEndpoint();
  predictive_paths_ = {};
  planner_options_.tightened_limits.clear(); planner_options_.nominal_positions.clear();
}

}  // namespace sura_manipulation_actions

#ifndef SURA_MANIPULATION_ACTIONS_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_manipulation_actions::PlanBimanualCartesianTrajectoryActionServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
#endif
