#include "sura_manipulation_actions/plan_cartesian_trajectory_action_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>


namespace sura_manipulation_actions
{
namespace
{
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

bool finiteArray(const std::vector<double> & values, std::size_t size)
{
  return values.size() == size && std::all_of(values.begin(), values.end(),
    [](double v) {return std::isfinite(v);});
}

bool resolveTolerance(
  const std::vector<double> & input, const std::vector<double> & fallback,
  std::size_t size, std::vector<double> & output)
{
  output = input.empty() ? fallback : input;
  return finiteArray(output, size) && std::all_of(output.begin(), output.end(),
    [](double v) {return v >= 0.0;});
}
}  // namespace

PlanCartesianTrajectoryActionServer::PlanCartesianTrajectoryActionServer(
  const rclcpp::NodeOptions & options)
: LifecycleNode(
    "plan_cartesian_trajectory_lifecycle_action_server",
    rclcpp::NodeOptions(options).automatically_declare_parameters_from_overrides(true)) {}

PlanCartesianTrajectoryActionServer::~PlanCartesianTrajectoryActionServer()
{
  cleanupResources();
}

std::string PlanCartesianTrajectoryActionServer::topic(const std::string & suffix) const
{
  std::string prefix = robot_namespace_;
  while (!prefix.empty() && prefix.front() == '/') {prefix.erase(0, 1);}
  while (!prefix.empty() && prefix.back() == '/') {prefix.pop_back();}
  return (prefix.empty() ? std::string() : "/" + prefix) + "/" + suffix;
}

bool PlanCartesianTrajectoryActionServer::loadConfiguration(std::string & error)
{
  robot_namespace_ = parameter<std::string>(*this, "robot_namespace", "cirtesub");
  moveit_namespace_ = parameter<std::string>(*this, "moveit_namespace", "moveit");
  action_name_ = parameter<std::string>(*this, "action_name", topic("manipulation/plan_cartesian_trajectory"));
  fixed_frame_ = parameter<std::string>(*this, "visualization.fixed_frame", "");
  const auto profile = parameter<std::string>(*this, "description_profile", "");
  reference_frame_ = parameter<std::string>(*this, "reference_frame", "");
  reference_frame_ = parameter<std::string>(*this, "planning_frame",
    reference_frame_.empty() ? (profile == "g1" ? "world" : "world_ned") : reference_frame_);
  base_frame_ = parameter<std::string>(*this, "base_frame", topic("base_link").substr(1));
  cartesian_step_ = parameter<double>(*this, "planning.cartesian_step", 0.02);
  state_timeout_ = parameter<double>(*this, "current_state_timeout", 2.0);
  state_max_age_ = parameter<double>(*this, "current_state_max_age", 2.0);
  start_joint_tolerance_ = parameter<double>(*this, "execution.start_joint_tolerance", 0.005);
  base_position_tolerance_ = parameter<double>(*this, "execution.base_position_tolerance", 0.005);
  base_orientation_tolerance_ = parameter<double>(*this, "execution.base_orientation_tolerance", 0.01);
  pose_linear_velocity_ = parameter<double>(*this, "pose.max_linear_velocity", 1.0);
  pose_angular_velocity_ = parameter<double>(*this, "pose.max_angular_velocity", 0.5);
  pose_linear_acceleration_ = parameter<double>(*this, "pose.max_linear_acceleration", 0.4);
  pose_angular_acceleration_ = parameter<double>(*this, "pose.max_angular_acceleration", 0.2);
  require_tip_offset_ = parameter<bool>(*this, "local_planner.require_tip_offset", false);
  if (!local_planner_.load(*this, error)) {return false;}
  stpik_timeout_ = parameter<double>(*this, "pose.stpik_timeout", 35.0);
  planning_budget_ = parameter<double>(*this, "planning.budget", 30.0);
  nominal_budget_ = parameter<double>(*this, "planning.wt_budget", 30.0);
  if (!std::isfinite(planning_budget_) || planning_budget_ <= 0.0 ||
    !std::isfinite(nominal_budget_) || nominal_budget_ < 0.0 || !std::isfinite(planning_budget_ + nominal_budget_))
  {error = "Invalid Cartesian or WT planning budget"; return false;}
  pose_offset_max_age_ = parameter<double>(*this, "pose.offset_max_age", 0.5);
  const std::vector<double> positive{local_planner_.period, pose_offset_max_age_, cartesian_step_, state_timeout_, state_max_age_,
    start_joint_tolerance_, base_position_tolerance_, base_orientation_tolerance_,
    pose_linear_velocity_, pose_angular_velocity_, pose_linear_acceleration_, pose_angular_acceleration_, stpik_timeout_};
  if (std::any_of(positive.begin(), positive.end(), [](double value) {return !std::isfinite(value) || value <= 0.0;})) {
    error = "Planning, state, and execution tolerance defaults must be finite and positive"; return false;
  }
  auto & p = planner_options_;
  p.max_waypoints = static_cast<int>(parameter<int64_t>(*this, "planning.max_waypoints", 2000));
  p.angular_step = parameter<double>(*this, "planning.angular_step", 0.05);
  p.velocity_scaling = parameter<double>(*this, "planning.velocity_scaling", 0.8);
  p.acceleration_scaling = parameter<double>(*this, "planning.acceleration_scaling", 0.4);
  auto & t = default_tracking_tolerances_;
  t.tip_path = parameter<std::vector<double>>(*this, "execution.tip_path_tolerance", {0.02, 0.02, 0.02, 0.3, 0.3, 0.3});
  t.tip_goal = parameter<std::vector<double>>(*this, "execution.tip_goal_tolerance", t.tip_path);
  for (const auto * values : {&t.tip_path, &t.tip_goal}) {
    if (!finiteArray(*values, 6) || std::any_of(values->begin(), values->end(), [](double v) {return v < 0.0;})) {
      error = "Execution pose tolerances must contain six finite nonnegative values"; return false;
    }
  }
  const auto goal_time = parameter<double>(*this, "execution.goal_time_tolerance", 0.5);
  if (!std::isfinite(goal_time) || goal_time <= 0.0) {error = "Invalid goal convergence time"; return false;}
  t.goal_time_tolerance = rclcpp::Duration::from_seconds(goal_time);
  controller_wait_timeout_ = parameter<double>(*this, "execution.controller_wait_timeout", 5.0);
  acceptance_timeout_ = parameter<double>(*this, "execution.acceptance_timeout", 2.0);
  if (!std::isfinite(controller_wait_timeout_) || controller_wait_timeout_ <= 0.0 ||
    !std::isfinite(acceptance_timeout_) || acceptance_timeout_ <= 0.0)
  {error = "Execution timeouts must be finite and positive"; return false;}
  const auto arm_names = parameter<std::vector<std::string>>(*this, "arm_names", {});
  for (const auto & name : arm_names) {
    const auto prefix = "arms." + name + ".";
    bimanual_cartesian::Arm arm;
    arm.name = name;
    arm.group_name = parameter<std::string>(*this, prefix + "group", name);
    arm.tip_frame = parameter<std::string>(*this, prefix + "tip_frame", "");
    if (name.empty() || !arms_.emplace(name, arm).second) {error = "Empty or duplicate arm name"; return false;}
    PoseEndpoint pose;
    pose.controller_name = parameter<std::string>(*this, prefix + "task_controller_name", "");
    pose.manager_service = parameter<std::string>(*this, prefix + "task_manager_service", "");
    auto controller_namespace = topic("controller");
    const auto manager_suffix = pose.manager_service.rfind("/controller_manager/list_controllers");
    if (manager_suffix != std::string::npos) {
      controller_namespace = pose.manager_service.substr(0, manager_suffix);
    }
    pose.controller_node = parameter<std::string>(*this, prefix + "pose_controller_node",
      controller_namespace + "/" + (pose.controller_name.empty() ? "task_priority_controller" : pose.controller_name));
    pose.task_id = parameter<std::string>(*this, prefix + "pose_task",
      name.find("right") != std::string::npos ? "right_pose" :
      name.find("left") != std::string::npos ? "left_pose" :
      arms_.size() == 1 ? "left_pose" : "right_pose");
    const auto node_separator = pose.controller_node.rfind('/');
    const auto pose_namespace = node_separator == std::string::npos ? std::string() :
      pose.controller_node.substr(0, node_separator);
    const auto pose_prefix = pose_namespace + "/task_priority/tasks/" + pose.task_id;
    pose.target_topic = parameter<std::string>(*this, prefix + "pose_target_topic", pose_prefix + "/target");
    auto feedforward_prefix = pose.target_topic;
    if (feedforward_prefix.size() >= 7 && feedforward_prefix.compare(feedforward_prefix.size() - 7, 7, "/target") == 0) {
      feedforward_prefix.resize(feedforward_prefix.size() - 7);
    } else {feedforward_prefix = pose_prefix;}
    pose.feedforward_topic = parameter<std::string>(*this, prefix + "pose_feedforward_topic", feedforward_prefix + "/feedforward");
    pose.offset_topic = parameter<std::string>(*this, prefix + "pose_offset_topic", feedforward_prefix + "/offset");
    const auto tasks_separator = pose.target_topic.rfind("/tasks/");
    pose.check_action = parameter<std::string>(*this, prefix + "pose_stpik_action",
      (tasks_separator == std::string::npos ? pose_namespace + "/task_priority" :
      pose.target_topic.substr(0, tasks_separator)) + "/check_cartesian_trajectory");
    pose.prepare_action = parameter<std::string>(*this, prefix + "pose_prepare_action",
      pose.check_action.substr(0, pose.check_action.rfind('/') + 1) + "prepare_cartesian_posture");
    pose.nominal_topic = parameter<std::string>(*this, prefix + "pose_nominal_topic",
      (tasks_separator == std::string::npos ? pose_namespace + "/task_priority" :
      pose.target_topic.substr(0, tasks_separator)) + "/tasks/" +
      parameter<std::string>(*this, prefix + "pose_nominal_task", "robot_nominal") + "/reference");
    if (pose.controller_node.empty() || pose.task_id.empty() || pose.target_topic.empty() || pose.feedforward_topic.empty()) {
      error = "Pose task endpoints cannot be empty: " + name; return false;
    }
    pose_endpoints_.emplace(name, std::move(pose));
  }
  if (arms_.empty()) {error = "Configure at least one arm"; return false;}
  return true;
}

PlanCartesianTrajectoryActionServer::CallbackReturn
PlanCartesianTrajectoryActionServer::on_configure(const rclcpp_lifecycle::State &)
{
  cleanupResources();
  std::string error;
  try {
    if (!loadConfiguration(error)) {throw std::runtime_error(error);}
    const auto moveit_prefix = topic(moveit_namespace_);
    moveit_node_ = std::make_shared<rclcpp::Node>(
      "single_arm_cartesian_moveit_context", moveit_prefix,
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
    pose_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(moveit_node_->get_clock());
    pose_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*pose_tf_buffer_, moveit_node_, false);
    for (auto & entry : pose_endpoints_) {
      entry.second.preparer = rclcpp_action::create_client<PrepareAction>(moveit_node_, entry.second.prepare_action);
      entry.second.checker = rclcpp_action::create_client<CheckAction>(moveit_node_, entry.second.check_action);
      entry.second.target = moveit_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        entry.second.target_topic, rclcpp::QoS(1).reliable());
      entry.second.feedforward = moveit_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
        entry.second.feedforward_topic, rclcpp::QoS(1).reliable());
      entry.second.nominal = moveit_node_->create_publisher<msg::RobotNominalReference>(
        entry.second.nominal_topic, rclcpp::QoS(1).reliable());
      entry.second.parameters = moveit_node_->create_client<rcl_interfaces::srv::GetParameters>(
        entry.second.controller_node + "/get_parameters");
      // Offset of the controlled point (tip pose in the task frame), the same topic the pose task listens to.
      entry.second.offset_subscription = moveit_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        entry.second.offset_topic, rclcpp::QoS(1).reliable(),
        [state = entry.second.offset, tip_frame = arms_.at(entry.first).tip_frame, logger = get_logger(),
        clock = get_clock()](const geometry_msgs::msg::PoseStamped::SharedPtr message) {
          if (!message) {return;}
          const auto & p = message->pose.position;
          const auto & o = message->pose.orientation;
          Eigen::Quaterniond rotation(o.w, o.x, o.y, o.z);
          if (!message->header.frame_id.empty() && message->header.frame_id != tip_frame) {
            RCLCPP_WARN_THROTTLE(logger, *clock, 2000, "Tip offset ignored: expressed in '%s', expected '%s'",
              message->header.frame_id.c_str(), tip_frame.c_str());
            return;
          }
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !rotation.coeffs().allFinite() || rotation.norm() < 1e-6)
          {
            RCLCPP_WARN_THROTTLE(logger, *clock, 2000, "Tip offset ignored: invalid pose");
            return;
          }
          Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
          pose.translation() << p.x, p.y, p.z;
          pose.linear() = rotation.normalized().toRotationMatrix();
          std::scoped_lock lock(state->mutex);
          state->pose = pose;
          state->received = std::chrono::steady_clock::now();
          state->valid = true;
        });
    }
    const auto & model = context_->model();
    if (reference_frame_ != model->getModelFrame()) {
      throw std::runtime_error("planning_frame must equal the MoveIt model frame; express goals in any TF frame instead");
    }
    if (!model->hasLinkModel(base_frame_)) {base_frame_ = model->getRootLinkName();}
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
    for (const auto & entry : arms_) {
      const auto * group = model->getJointModelGroup(entry.second.group_name);
      if (reference_frame_ != model->getModelFrame() &&
        group->getUpdatedLinkModelsSet().count(model->getLinkModel(reference_frame_)))
      {throw std::runtime_error("reference_frame must be independent of the selected arm");}
    }
    if (fixed_frame_.empty()) {fixed_frame_ = model->getModelFrame();}
    predictive_paths_.configure(moveit_node_, topic("manipulation"), false);
    visualization_ = std::make_unique<CartesianTrajectoryVisualization>(
      moveit_node_, topic("cartesian_planner"), topic("manipulation"), fixed_frame_,
      parameter<bool>(*this, "visualization.publish_paths", true),
      parameter<bool>(*this, "visualization.publish_markers", true), true);
    clients_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    action_ = rclcpp_action::create_server<Action>(
      this, action_name_,
      std::bind(&PlanCartesianTrajectoryActionServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&PlanCartesianTrajectoryActionServer::handleCancel, this, std::placeholders::_1),
      std::bind(&PlanCartesianTrajectoryActionServer::handleAccepted, this, std::placeholders::_1));
    execute_service_ = create_service<std_srvs::srv::Trigger>(
      "~/execute_pending_trajectory",
      std::bind(&PlanCartesianTrajectoryActionServer::executeTrigger, this, std::placeholders::_1, std::placeholders::_2));
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel_pending_trajectory",
      std::bind(&PlanCartesianTrajectoryActionServer::cancelTrigger, this, std::placeholders::_1, std::placeholders::_2));
    cancel_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
        std::shared_ptr<PendingPlan> pending;
        {std::lock_guard<std::mutex> lock(mutex_);
          if (stage_ == Stage::Pending && pending_ && pending_->handle->is_canceling()) {pending = pending_;}}
        if (pending) {finish(pending, false, "Pending plan canceled");}
      });
    stopped_.store(false);
    RCLCPP_INFO(get_logger(), "Configured '%s', manual activation", action_name_.c_str());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Configuring Cartesian planner: %s", ex.what());
    cleanupResources();
    return CallbackReturn::FAILURE;
  }
}

PlanCartesianTrajectoryActionServer::CallbackReturn
PlanCartesianTrajectoryActionServer::on_activate(const rclcpp_lifecycle::State &)
{execution_active_.store(true); return CallbackReturn::SUCCESS;}

PlanCartesianTrajectoryActionServer::CallbackReturn
PlanCartesianTrajectoryActionServer::on_deactivate(const rclcpp_lifecycle::State &)
{execution_active_.store(false); stop("Cartesian planner deactivated"); return CallbackReturn::SUCCESS;}

PlanCartesianTrajectoryActionServer::CallbackReturn
PlanCartesianTrajectoryActionServer::on_cleanup(const rclcpp_lifecycle::State &)
{cleanupResources(); return CallbackReturn::SUCCESS;}

PlanCartesianTrajectoryActionServer::CallbackReturn
PlanCartesianTrajectoryActionServer::on_shutdown(const rclcpp_lifecycle::State &)
{cleanupResources(); return CallbackReturn::SUCCESS;}

bool PlanCartesianTrajectoryActionServer::validateGoal(
  const Action::Goal & goal, PendingPlan & pending, std::string & error) const
{
  const auto arm = arms_.find(goal.arm);
  if (arm == arms_.end()) {error = "Unknown arm: " + goal.arm; return false;}
  pending.arm = arm->second;
  if (goal.optimize_initial_posture && !goal.use_stpik) {
    error = "Initial posture optimization requires STPIK"; return false;
  }
  if (goal.optimize_trajectory_nominal && !goal.use_stpik) {
    error = "Whole-trajectory nominal optimization requires STPIK"; return false;
  }
  if (goal.use_predictive_local_planner && !goal.optimize_trajectory_nominal) {
    error = "Predictive local planning requires optimize_trajectory_nominal"; return false;
  }
  pending.wants_nominal = goal.optimize_trajectory_nominal;
  pending.use_predictive_local_planner =
    goal.use_predictive_local_planner || (local_planner_.enabled && pending.wants_nominal);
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
  auto & spec = pending.goal;
  spec.reference_frame = reference_frame_;
  auto & tol = pending.tracking_tolerances;
  const auto & requested = goal.tracking_tolerances;
  const auto & defaults = default_tracking_tolerances_;
  if (!resolveTolerance(requested.tip_path, defaults.tip_path, 6, tol.tip_path) ||
    !resolveTolerance(requested.tip_goal, defaults.tip_goal, 6, tol.tip_goal)) {
    error = "Tracking tolerances must match their coordinate counts and be finite and nonnegative"; return false;
  }
  tol.goal_time_tolerance = requested.goal_time_tolerance;
  if (tol.goal_time_tolerance.sec < 0 || tol.goal_time_tolerance.nanosec >= 1000000000U) {
    error = "Invalid goal_time_tolerance"; return false;
  }
  if (tol.goal_time_tolerance.sec == 0 && tol.goal_time_tolerance.nanosec == 0) {
    tol.goal_time_tolerance = defaults.goal_time_tolerance;
  }
  const auto & pose = goal.target_pose.pose;
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  spec.target.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  const auto position_tolerance = vector(goal.position_tolerance);
  const auto orientation_tolerance = vector(goal.orientation_tolerance);
  if (!quaternion.coeffs().allFinite() || std::abs(quaternion.norm() - 1.0) > 0.001 ||
    !spec.target.translation().allFinite() ||
    !position_tolerance.allFinite() || (position_tolerance.array() < 0.0).any() ||
    !orientation_tolerance.allFinite() || (orientation_tolerance.array() < 0.0).any() ||
    !std::isfinite(goal.cartesian_step) || !std::isfinite(goal.planning_time))
  {error = "Pose must have a unit quaternion and finite coordinates; constraints must be finite and non-negative"; return false;}
  spec.target.linear() = quaternion.normalized().toRotationMatrix();
  spec.cartesian_step = goal.cartesian_step > 0.0 ? goal.cartesian_step : cartesian_step_;
  return true;
}

rclcpp_action::GoalResponse PlanCartesianTrajectoryActionServer::handleGoal(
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

rclcpp_action::CancelResponse PlanCartesianTrajectoryActionServer::handleCancel(
  const std::shared_ptr<Handle> & handle)
{
  {std::lock_guard<std::mutex> lock(mutex_);
    if (!pending_ || pending_->handle != handle) {return rclcpp_action::CancelResponse::REJECT;}}
  stopped_.store(true);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PlanCartesianTrajectoryActionServer::handleAccepted(const std::shared_ptr<Handle> & handle)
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

bool PlanCartesianTrajectoryActionServer::controllerReady(const PendingPlan & pending, std::string & error)
{
  if (!execution_active_.load()) {
    error = "Operator must activate the Cartesian planner lifecycle before execution";
    return false;
  }
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  if (endpoint.manager_service.empty()) {return true;}
  auto & client = managers_[endpoint.manager_service];
  if (!client) {client = create_client<controller_manager_msgs::srv::ListControllers>(
      endpoint.manager_service, rmw_qos_profile_services_default, clients_group_);}
  if (!client->wait_for_service(std::chrono::duration<double>(controller_wait_timeout_))) {
    error = "Controller manager unavailable: " + endpoint.manager_service; return false;
  }
  auto future = client->async_send_request(std::make_shared<controller_manager_msgs::srv::ListControllers::Request>());
  if (future.wait_for(std::chrono::duration<double>(acceptance_timeout_)) != std::future_status::ready) {
    client->remove_pending_request(future); error = "Timed out checking controller readiness"; return false;
  }
  const auto response = future.get();
  const auto & name = endpoint.controller_name;
  if (name.empty() || std::none_of(response->controller.begin(), response->controller.end(),
    [&name](const auto & controller) {return controller.name == name && controller.state == "active";}))
  {
    error = "Operator must activate controller '" + name + "'"; return false;
  }
  return true;
}

void PlanCartesianTrajectoryActionServer::executeTrigger(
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

void PlanCartesianTrajectoryActionServer::cancelTrigger(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::shared_ptr<PendingPlan> pending;
  Stage stage;
  {std::lock_guard<std::mutex> lock(mutex_); pending = pending_; stage = stage_;}
  if (!pending) {response->message = "No pending or active Cartesian goal"; return;}
  stopped_.store(true);
  if (stage == Stage::Pending) {finish(pending, false, "Plan canceled by operator service");}
  response->success = true; response->message = "Cancellation requested";
}

void PlanCartesianTrajectoryActionServer::feedback(
  const std::shared_ptr<Handle> & handle, float progress,
  const std::string & stage, const std::string & message,
  const msg::PosturePreparationSummary * proposal) const
{
  if (!handle || !handle->is_active()) {return;}
  auto feedback = std::make_shared<Action::Feedback>();
  if (proposal) {feedback->proposal = *proposal;}
  feedback->progress = progress; feedback->current_stage = stage; feedback->message = message;
  try {
    handle->publish_feedback(feedback);
  } catch (const std::exception & ex) {
    RCLCPP_DEBUG(get_logger(), "Cartesian feedback unavailable: %s", ex.what());
  }
}

void PlanCartesianTrajectoryActionServer::retain(
  const std::shared_ptr<PendingPlan> & pending, const std::string & message)
{
  {std::lock_guard<std::mutex> lock(mutex_); if (pending_ != pending) {return;} stage_ = Stage::Pending;}
  feedback(pending->handle, 0.8F, "waiting_for_execute", message, &pending->proposal);
}

void PlanCartesianTrajectoryActionServer::finish(
  const std::shared_ptr<PendingPlan> & pending, bool success, const std::string & message)
{
  if (pending->finished.exchange(true)) {return;}
  auto result = std::make_shared<Action::Result>();
  result->proposal = pending->proposal;
  result->success = success;
  result->message = message;
  result->joint_trajectory = pending->plan.joint_trajectory;
  result->base_trajectory = pending->plan.base_trajectory;
  result->nominal_progress = pending->nominal_progress;
  result->base_path = pending->views.base_path;
  result->path = pending->views.arm_b_path;
  result->desired_path = pending->views.desired_relative_path;
  {std::lock_guard<std::mutex> lock(mutex_);
    if (pending_ == pending || !pending_) {pending_.reset(); stage_ = Stage::Idle;}}
  try {
    if (pending->handle && pending->handle->is_active()) {
      if (pending->handle->is_canceling()) {result->success = false; pending->handle->canceled(result);}
      else if (success) {feedback(pending->handle, 1.0F, "completed", message); pending->handle->succeed(result);}
      else {pending->handle->abort(result);}
    }
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "Could not report Cartesian result: %s", ex.what());
  }
}

void PlanCartesianTrajectoryActionServer::stop(const std::string & message)
{
  stopped_.store(true);
  if (worker_.joinable()) {worker_.join();}
  std::shared_ptr<PendingPlan> pending;
  {std::lock_guard<std::mutex> lock(mutex_); pending = pending_;}
  if (pending) {finish(pending, false, message);}
}

void PlanCartesianTrajectoryActionServer::cleanupResources()
{
  execution_active_.store(false);
  stop("Cartesian planner cleaned up");
  cancel_timer_.reset(); action_.reset(); execute_service_.reset(); cancel_service_.reset();
  if (context_) {context_->stop();}
  managers_.clear(); clients_group_.reset();
  pose_endpoints_.clear(); pose_tf_listener_.reset(); pose_tf_buffer_.reset();
  predictive_paths_ = {};
  visualization_.reset(); context_.reset(); moveit_node_.reset();
  arms_.clear();
}

}  // namespace sura_manipulation_actions

#ifndef SURA_MANIPULATION_ACTIONS_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_manipulation_actions::PlanCartesianTrajectoryActionServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
#endif
