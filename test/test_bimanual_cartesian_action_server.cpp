#include "sura_manipulation_actions/plan_bimanual_cartesian_trajectory_action_server.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <mutex>
#include <set>
#include <thread>

#include "builtin_interfaces/msg/time.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "moveit_msgs/msg/display_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sura_manipulation_actions/msg/facing_reference.hpp"
#include "sura_manipulation_actions/msg/robot_nominal_reference.hpp"
#include "sura_manipulation_actions/base_trajectory_sampling.hpp"
#include "sura_manipulation_actions/facing_geometry.hpp"
#include "sura_manipulation_actions/facing_messages.hpp"
#include "sura_manipulation_actions/srv/check_facing_execution.hpp"
#include "sura_manipulation_actions/action/prepare_cartesian_posture.hpp"
#include "sura_manipulation_actions/action/check_cartesian_trajectory.hpp"

namespace sura_manipulation_actions
{
namespace
{
using PlanAction = sura_manipulation_actions::action::PlanBimanualCartesianTrajectory;
using PlanHandle = rclcpp_action::ClientGoalHandle<PlanAction>;
using FollowAction = control_msgs::action::FollowJointTrajectory;
using FollowHandle = rclcpp_action::ServerGoalHandle<FollowAction>;
using Trigger = std_srvs::srv::Trigger;
using PrepareAction = sura_manipulation_actions::action::PrepareCartesianPosture;
using PrepareHandle = rclcpp_action::ServerGoalHandle<PrepareAction>;
using CheckAction = sura_manipulation_actions::action::CheckCartesianTrajectory;
using CheckHandle = rclcpp_action::ServerGoalHandle<CheckAction>;

const char * kUrdf = R"(
<robot name="cartesian_action_fixture">
  <link name="base"/>
  <link name="left_tip"/>
  <link name="right_tip"/>
  <joint name="left_joint" type="prismatic">
    <parent link="base"/><child link="left_tip"/>
    <origin xyz="-1 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.5" velocity="1" effort="10"/>
  </joint>
  <joint name="right_joint" type="prismatic">
    <parent link="base"/><child link="right_tip"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.5" velocity="1" effort="10"/>
  </joint>
</robot>)";

const char * kSrdf = R"(
<robot name="cartesian_action_fixture">
  <group name="left"><chain base_link="base" tip_link="left_tip"/></group>
  <group name="right"><chain base_link="base" tip_link="right_tip"/></group>
  <group name="both"><group name="left"/><group name="right"/></group>
</robot>)";

bool waitUntil(const std::function<bool()> & predicate, double timeout = 5.0)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

class CartesianActionServerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  virtual bool legacyFacing() const {return false;}
  virtual double distanceSettleTime() const {return 2.5;}
  virtual double nominalDuration() const {return 1.0;}
  virtual double predictionPeriod() const {return 2.0;}
  virtual double predictionBudget() const {return 1.0;}

  void SetUp() override
  {
    static unsigned sequence = 0;
    suffix_ = std::to_string(++sequence);
    ns_ = "/cartesian_action_fixture_" + suffix_;
    server_name_ = "cartesian_action_server_" + suffix_;
    fake_ = std::make_shared<rclcpp::Node>("cartesian_action_clients_" + suffix_);
    auto node_options = rclcpp::NodeOptions();
    node_options.arguments({"--ros-args", "-r", "__node:=" + server_name_});
    node_options.parameter_overrides({
      rclcpp::Parameter("robot_namespace", ns_),
      rclcpp::Parameter("robot_description", std::string(kUrdf)),
      rclcpp::Parameter("robot_description_semantic", std::string(kSrdf)),
      rclcpp::Parameter("joint_states_topic", ns_ + "/joint_states"),
      rclcpp::Parameter("execution_backend", "controller"),
      rclcpp::Parameter("local_planner.period", predictionPeriod()),
      rclcpp::Parameter("local_planner.horizon", 0.5),
      rclcpp::Parameter("local_planner.budget", predictionBudget()),
      rclcpp::Parameter("local_planner.stale_retry_timeout", 0.6),
      rclcpp::Parameter("local_planner.stale_retries", 10000),
      rclcpp::Parameter("arm_names", std::vector<std::string>{"A", "B"}),
      rclcpp::Parameter("arms.A.group", "left"),
      rclcpp::Parameter("arms.A.tip_frame", "left_tip"),
      rclcpp::Parameter("arms.A.controller_action", ns_ + "/left/follow_joint_trajectory"),
      rclcpp::Parameter("arms.A.controller_name", "left_controller"),
      rclcpp::Parameter("arms.A.manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("arms.B.group", "right"),
      rclcpp::Parameter("arms.B.tip_frame", "right_tip"),
      rclcpp::Parameter("arms.B.controller_action", ns_ + "/right/follow_joint_trajectory"),
      rclcpp::Parameter("arms.B.controller_name", "right_controller"),
      rclcpp::Parameter("arms.B.manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("pair_names", std::vector<std::string>{"AB"}),
      rclcpp::Parameter("pairs.AB.arms", std::vector<std::string>{"A", "B"}),
      rclcpp::Parameter("pairs.AB.group", "both"),
      rclcpp::Parameter("execution.facing_path_tolerance",
        std::vector<double>{0.1, 0.1, 0.1, 0.1, 0.15, 0.004}),
      // The fake robot follows the planned joints, which may sit on the planning tolerance.
      rclcpp::Parameter("execution.facing_goal_tolerance",
        std::vector<double>{0.05, 0.05, 0.05, 0.05, 0.1, 0.0015}),
      rclcpp::Parameter("execution.facing_recovery_time", 0.8),
      rclcpp::Parameter("execution.roll_window_margin", 0.18),
      rclcpp::Parameter("execution.roll_window_time", 4.0),
      rclcpp::Parameter("execution.distance_settle_time", distanceSettleTime()),
      rclcpp::Parameter("execution.distance_drift_limit", 0.12),
      rclcpp::Parameter("visualization.fixed_frame", "base"),
      rclcpp::Parameter("relative_reference_frame", "base"),
      rclcpp::Parameter("planning.default_planning_time", 3.0),
      rclcpp::Parameter("planning.budget", planningBudget()),
      rclcpp::Parameter("planning.optimize_trajectory", false),
      rclcpp::Parameter("facing.transition_joint_tolerance", 0.002),
      rclcpp::Parameter("facing.transition_timeout", 0.6),
      // Untyped empty YAML arrays may arrive as another ROS array type.
      rclcpp::Parameter("planning.limit_joint_names", std::vector<uint8_t>{}),
      rclcpp::Parameter("planning.lower_limits", std::vector<uint8_t>{}),
      rclcpp::Parameter("planning.upper_limits", std::vector<uint8_t>{}),
      rclcpp::Parameter("execution.controller_wait_timeout", 0.5),
      rclcpp::Parameter("execution.acceptance_timeout", 0.5),
      rclcpp::Parameter("execution.start_delay", 1.0),
      rclcpp::Parameter("robot_description_planning.joint_limits.left_joint.has_acceleration_limits", true),
      rclcpp::Parameter("robot_description_planning.joint_limits.left_joint.max_acceleration", 1.0),
      rclcpp::Parameter("robot_description_planning.joint_limits.right_joint.has_acceleration_limits", true),
      rclcpp::Parameter("robot_description_planning.joint_limits.right_joint.max_acceleration", 1.0),
    });
    if (legacyFacing()) {
      node_options.append_parameter_override("pairs.AB.facing_tasks", std::vector<std::string>{});
      node_options.append_parameter_override("pairs.AB.facing_task", std::string("legacy_facing"));
      node_options.append_parameter_override("pairs.AB.facing_guard_tasks", std::vector<std::string>{""});
      facing_ids_ = {"legacy_facing"};
      guard_ids_.clear();
    }
    server_ = std::make_shared<PlanBimanualCartesianTrajectoryActionServer>(node_options);
    joint_pub_ = fake_->create_publisher<sensor_msgs::msg::JointState>(ns_ + "/joint_states", rclcpp::SensorDataQoS());
    state_timer_ = fake_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      sensor_msgs::msg::JointState state;
      state.header.stamp = fake_->now();
      state.name = {"left_joint", "right_joint"};
      state.position = {left_position_.load(), right_position_.load()};
      joint_pub_->publish(state);
    });
    list_service_ = fake_->create_service<controller_manager_msgs::srv::ListControllers>(
      ns_ + "/controller_manager/list_controllers",
      [this](std::shared_ptr<controller_manager_msgs::srv::ListControllers::Request>,
      std::shared_ptr<controller_manager_msgs::srv::ListControllers::Response> response) {
        for (const auto & name : {"left_controller", "right_controller", ""}) {
          controller_manager_msgs::msg::ControllerState state;
          state.name = name;
          state.state = backend_active_.load() ? "active" : "inactive";
          response->controller.push_back(state);
        }
      });
    switch_service_ = fake_->create_service<controller_manager_msgs::srv::SwitchController>(
      ns_ + "/controller_manager/switch_controller",
      [this](std::shared_ptr<controller_manager_msgs::srv::SwitchController::Request>,
      std::shared_ptr<controller_manager_msgs::srv::SwitchController::Response> response) {
        switch_requests_.fetch_add(1);
        response->ok = true;
      });
    for (const auto & arm : {"left", "right"}) {
      backends_.push_back(rclcpp_action::create_server<FollowAction>(
        fake_, ns_ + "/" + arm + "/follow_joint_trajectory",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowAction::Goal>) {
          backend_requests_.fetch_add(1);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<FollowHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [](std::shared_ptr<FollowHandle> handle) {
          auto result = std::make_shared<FollowAction::Result>();
          result->error_code = FollowAction::Result::SUCCESSFUL;
          handle->succeed(result);
        }));
    }
    // The fake controller receives each facing stream and the whole-body nominal.
    const auto tasks = ns_ + "/controller/task_priority";
    const std::string parameter_prefix = "tasks." + facing_ids_.front() + ".";
    const std::string collision = "tasks.self_collision_avoidance.";
    const std::string limits = "tasks.joint_limits.";
    const std::vector<rclcpp::Parameter> safety{
      {"left_arm_joints", std::vector<std::string>{"cirtesub/left_joint"}},
      {"right_arm_joints", std::vector<std::string>{"cirtesub/right_joint"}},
      {"base_frame", "cirtesub/base"},
      {collision + "capsule_names", std::vector<std::string>{"left", "right"}},
      {collision + "ignored_collision_pairs", std::vector<std::string>{}},
      {collision + "plane_names", std::vector<std::string>{"guard"}},
      {collision + "safe_distance", 0.02},
      {collision + "activation_distance", 0.03},
      {collision + "release_distance", 0.045},
      {collision + "parallel_epsilon", 1e-8},
      {collision + "segment_length_epsilon", 1e-9},
      {collision + "degenerate_axis_distance", 1e-6},
      {collision + "capsules.left.start_frame", "cirtesub/left_tip"},
      {collision + "capsules.left.end_frame", "cirtesub/left_tip"},
      {collision + "capsules.left.radius", 0.025},
      {collision + "capsules.right.start_frame", "cirtesub/right_tip"},
      {collision + "capsules.right.end_frame", "cirtesub/right_tip"},
      {collision + "capsules.right.radius", 0.025},
      {collision + "planes.guard.reference_frame", ""},
      {collision + "planes.guard.normal_axis", "z"},
      {collision + "planes.guard.position", 0.0},
      {collision + "planes.guard.allowed_side", "positive"},
      {collision + "planes.guard.bounds_min", std::vector<double>{10.0, 10.0}},
      {collision + "planes.guard.bounds_max", std::vector<double>{11.0, 11.0}},
      {collision + "planes.guard.checked_capsules", std::vector<std::string>{"left"}},
      {limits + "lower_limits", std::vector<double>{-0.5, -0.5}},
      {limits + "upper_limits", std::vector<double>{0.5, 0.5}},
      {limits + "alpha", 0.01},
      {limits + "delta", 0.05},
      {parameter_prefix + "plugin", legacyFacing() ?
        "task_priority_kinematic_control/EndEffectorsFacingTask" :
        "task_priority_kinematic_control/FacingPointingTask"},
      {"tasks.Facing_roll.plugin", "task_priority_kinematic_control/FacingRollTask"},
      {"tasks.Facing_roll.mode", "set_based"},
      {"tasks.Facing_roll.align_activate", 0.35},
      {"tasks.Facing_roll.activate_at", 0.45},
      {"tasks.Facing_max_distance.plugin", "task_priority_kinematic_control/FacingDistanceTask"},
      {"tasks.Facing_max_distance.mode", "set_based"}};
    parameters_service_ = fake_->create_service<rcl_interfaces::srv::GetParameters>(
      ns_ + "/controller/task_priority_controller/get_parameters",
      [this, parameter_prefix, safety](rcl_interfaces::srv::GetParameters::Request::ConstSharedPtr request,
      rcl_interfaces::srv::GetParameters::Response::SharedPtr response) {
        for (const auto & name : request->names) {
          rcl_interfaces::msg::ParameterValue value;
          value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
          if (name == parameter_prefix + "use_left_offset") {value.bool_value = use_left_offset_.load();}
          else if (name == parameter_prefix + "use_right_offset") {value.bool_value = use_right_offset_.load();}
          else if (name == "tasks.Facing_max_distance.use_right_offset") {
            value.bool_value = max_distance_uses_right_offset_.load();
          } else if (name == "tasks.Facing_max_distance.limit") {
            value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
            value.double_value = max_distance_limit_.load();
          } else {
            const auto param = std::find_if(safety.begin(), safety.end(),
              [&](const rclcpp::Parameter & entry) {return entry.get_name() == name;});
            value.type = rcl_interfaces::msg::ParameterType::PARAMETER_NOT_SET;
            if (safety_available_.load() && param != safety.end()) {
              value = param->get_parameter_value().to_value_msg();
            }
          }
          response->values.push_back(value);
        }
      });
    ready_service_ = fake_->create_service<srv::CheckFacingExecution>(
      tasks + "/check_facing_execution",
      [this](std::shared_ptr<srv::CheckFacingExecution::Request> request,
      std::shared_ptr<srv::CheckFacingExecution::Response> response) {
        {
          std::lock_guard<std::mutex> lock(observation_mutex_);
          readiness_requests_.push_back(*request);
        }
        const bool primary = request->facing_task == facing_ids_.front();
        const bool right_offset = primary ? use_right_offset_.load() :
          request->facing_task == "Facing_max_distance" && max_distance_uses_right_offset_.load();
        response->success = facing_ready_.load() && request->left_frame == "left_tip" &&
          request->right_frame == "right_tip" && (primary && use_left_offset_.load()) == request->use_left_offset &&
          right_offset == request->use_right_offset &&
          (request->facing_task != "Facing_max_distance" || guard_ready_.load());
        response->message = response->success ? "ready" : "Enable the facing tasks";
      });
    task_parameters_service_ = fake_->create_service<rcl_interfaces::srv::SetParameters>(
      ns_ + "/controller/task_priority_controller/set_parameters",
      [this](const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
        std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        const bool enabled = request->parameters.front().value.bool_value;
        EXPECT_EQ(request->parameters.size(), facing_ids_.size());
        for (std::size_t i = 0; i < request->parameters.size(); ++i) {
          EXPECT_EQ(request->parameters[i].name, "tasks." + facing_ids_[i] + ".enabled");
          EXPECT_EQ(request->parameters[i].value.bool_value, enabled);
          response->results.emplace_back().successful = true;
        }
        followers_enabled_ = enabled;
        transition_events_.push_back(enabled ? "enable" : "disable");
      });
    extra_references_.resize(facing_ids_.size() - 1);
    const auto checked_ids = checkedFacingIds();
    for (std::size_t i = 0; i < checked_ids.size(); ++i) {
      reference_subs_.push_back(fake_->create_subscription<msg::FacingReference>(
        tasks + "/tasks/" + checked_ids[i] + "/facing_reference", rclcpp::QoS(10).reliable(),
        [this, i](msg::FacingReference::ConstSharedPtr message) {
          if (i >= facing_ids_.size()) {++guard_references_; return;}
          std::lock_guard<std::mutex> lock(observation_mutex_);
          auto & references = i == 0 ? references_ : extra_references_[i - 1];
          if (!followers_enabled_) {EXPECT_DOUBLE_EQ(message->distance_rate, 0.0);}
          if (i == 0 && references.empty()) {transition_events_.push_back("facing");}
          references.push_back(*message);
          if (i == 0 && follow_facing_.load() && (posture_joint_delta_ == 0.0 || posture_settled_)) {
            left_position_.store(measured_facing_distance_.load() - message->distance);
          }
        }));
    }
    // The controller's whole-trajectory planner: a straight left-joint motion to the goal.
    preparer_ = rclcpp_action::create_server<PrepareAction>(
      fake_, tasks + "/prepare_cartesian_posture",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const PrepareAction::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<PrepareHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<PrepareHandle> handle) {
        const auto goal = handle->get_goal();
        {std::lock_guard<std::mutex> lock(observation_mutex_); prepared_.push_back(*goal);}
        auto result = std::make_shared<PrepareAction::Result>();
        result->success = true;
        if (!goal->full_trajectory && reject_posture_) {
          result->success = false;
          result->message = "Fixture rejected the candidate";
          handle->abort(result);
          return;
        }
        const auto make_transition = [&](double delta) {
            std::string error;
            const Eigen::Vector2d start(left_position_.load(), right_position_.load());
            const Eigen::Vector2d end = start.array() + delta;
            EXPECT_TRUE(buildWholeBodyNominal({0.0, 0.25},
              {BaseCoordinates::Zero(), BaseCoordinates::Zero()}, {start, end},
              {"left_joint", "right_joint"}, "base",
              result->transition_joints, result->transition_base, error)) << error;
          };
        if (!goal->full_trajectory) {
          auto & proposal = result->proposal;
          proposal.preparation_id = 42;
          proposal.baseline_feasible = !goal->baseline_failed;
          proposal.baseline_cost = goal->baseline_failed ? std::numeric_limits<double>::infinity() : 10.0;
          proposal.cost = posture_cost_.load();
          proposal.minimum_joint_margin = 0.1;
          proposal.minimum_clearance = 0.05;
          proposal.configuration.joint_names = {"right_joint", "left_joint"};
          proposal.configuration.positions = {
            right_position_.load() + posture_joint_delta_, left_position_.load() + posture_joint_delta_};
          proposal.level = posture_joint_delta_ == 0.0 ? (goal->baseline_failed ? "" : "stpik") : "ip";
          if (proposal.level.empty()) {
            proposal.cost = proposal.baseline_cost;
            proposal.kept_reason = "No initial posture passed validation";
          }
          if (posture_joint_delta_ != 0.0) {
            proposal.start_posture_source = "ip_sampled";
            proposal.samples_evaluated = 35;
            make_transition(posture_joint_delta_);
          }
          if (delay_initial_posture_result_) {
            std::this_thread::sleep_for(std::chrono::duration<double>(goal->budget) + std::chrono::milliseconds(80));
          }
          if (handle->is_canceling()) {handle->canceled(result);}
          else {handle->succeed(result);}
          return;
        }
        result->proposal.preparation_id = goal->preparation_id;
        result->proposal.level = reject_nominal_ ? "ip" : "wt";
        result->proposal.cost = nominal_cost_.load();
        result->proposal.baseline_feasible = !goal->baseline_failed;
        result->proposal.baseline_cost = goal->baseline_failed ? std::numeric_limits<double>::infinity() : 10.0;
        if (reject_nominal_) {
          result->proposal.kept_reason = "Nominal budget exhausted";
          handle->succeed(result);
          return;
        }
        result->nominal_method = "fake";
        result->facing_path = goal->facing_path;
        result->nominal_joints.header.frame_id = "base";
        result->nominal_joints.joint_names = {"left_joint", "right_joint"};
        result->nominal_base.header.frame_id = "base";
        result->nominal_base.joint_names = {"floating_base"};
        const double delta = nominal_posture_joint_delta_.value_or(goal->preparation_id ? posture_joint_delta_ : 0.0);
        if (delta != 0.0) {make_transition(delta);}
        if (nominal_posture_joint_delta_) {result->proposal.start_posture_source = "wt_free_start";}
        else if (delta != 0.0) {result->proposal.start_posture_source = "ip_sampled";}
        const double left = left_position_.load() + delta;
        const double move = goal->facing_path.points.back().distance - goal->facing_path.points.front().distance;
        // The returned joint schedule is deliberately different from the geometric timing.
        const double duration = nominalDuration();
        for (int k = 0; k <= 4; ++k) {
          const double u = k / 4.0;
          trajectory_msgs::msg::JointTrajectoryPoint point;
          point.positions = {left - move * u, right_position_.load() + delta};
          point.velocities = {k == 0 || k == 4 ? 0.0 : -move / duration, 0.0};
          point.time_from_start = rclcpp::Duration::from_seconds(u * duration);
          result->nominal_joints.points.push_back(point);
          result->nominal_base.points.push_back(baseTrajectoryPoint(
            BaseCoordinates::Zero(), BaseCoordinates::Zero(), BaseCoordinates::Zero(), point.time_from_start));
          result->nominal_progress.push_back(u);
        }
        handle->succeed(result);
      });
    checker_group_ = fake_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    checker_ = rclcpp_action::create_server<CheckAction>(
      fake_, tasks + "/check_cartesian_trajectory",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const CheckAction::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<CheckHandle> handle) {
        if (!handle->get_goal()->prediction.global_progress.empty()) {++prediction_cancels_;}
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<CheckHandle> handle) {
        const auto goal = handle->get_goal();
        const bool predictive = !goal->prediction.global_progress.empty();
        {
          std::lock_guard<std::mutex> lock(observation_mutex_);
          checked_.push_back(*goal);
        }
        auto result = std::make_shared<CheckAction::Result>();
        if (goal->validation_id != 0) {
          ++stpik_revalidations_;
          const int remaining = predictive ? stale_predictive_validations_.load() : 0;
          if (stale_stpik_snapshot_ || remaining != 0) {
            if (remaining > 0) {--stale_predictive_validations_;}
            result->outcome = CheckAction::Result::UNAVAILABLE;
            result->code = "STALE_SNAPSHOT";
            if (predictive) {result->message = "Effective task hierarchy changed";}
            handle->abort(result);
          } else {
            result->outcome = CheckAction::Result::SUCCESS;
            result->validation_id = goal->validation_id;
            handle->succeed(result);
          }
          return;
        }
        const int check = ++stpik_checks_;
        if (check <= rejected_stpik_checks_.load() ||
          (reject_transition_ && !goal->transition_joints.points.empty()))
        {
          result->outcome = CheckAction::Result::FAIL;
          result->code = "FIXTURE_REJECTED";
          result->message = "Rejected check " + std::to_string(check);
          handle->abort(result);
          return;
        }
        result->outcome = CheckAction::Result::SUCCESS;
        result->validation_id = check;
        result->cost = 10.0;
        if (predictive) {
          const int prediction = ++predictions_;
          if (drop_predictions_ && (!hold_before_drop_ || prediction > 1)) {
            unanswered_prediction_ = handle;
            return;
          }
          const int delay = prediction == 1 ? first_prediction_delay_ms_.load() : later_prediction_delay_ms_.load();
          std::this_thread::sleep_for(std::chrono::milliseconds(delay));
          result->segment = goal->prediction.global_continuation;
          result->nominal_checked = true;
          result->rejoin_position_tolerance = 0.005;
          result->rejoin_orientation_tolerance = 0.01;
          result->selected_strategy = "nominal";
          if (prediction == 1 && hold_before_drop_) {
            result->recovery_required = true;
            result->continuation_cost = std::numeric_limits<double>::infinity();
            result->segment = msg::LocalSegment();
          }
          if (prediction == 1 && recover_first_) {
            result->recovery_required = true;
            result->continuation_cost = first_infeasible_ ? std::numeric_limits<double>::infinity() : 1.0;
            result->segment_cost = 0.1;
            result->selected_strategy = "physical_progress";
            const auto & points = result->segment.joints.points;
            const double duration = rclcpp::Duration(points.back().time_from_start).seconds();
            for (auto & point : result->segment.joints.points) {
              const double phase = std::acos(-1.0) *
                rclcpp::Duration(point.time_from_start).seconds() / duration;
              point.positions.front() += 0.00025 * std::pow(std::sin(phase), 2);
              point.velocities.front() += 0.00025 * std::acos(-1.0) * std::sin(2.0 * phase) / duration;
            }
          }
        }
        result->left_path.header.frame_id = result->right_path.header.frame_id =
          goal->trajectory.header.frame_id;
        for (double x : {-0.65, -0.66, -0.67}) {
          auto & left = result->left_path.poses.emplace_back();
          left.pose.orientation.w = 1.0;
          left.pose.position.x = x;
          left.pose.position.y = 0.123;
          auto & right = result->right_path.poses.emplace_back();
          right.pose.orientation.w = 1.0;
          right.pose.position.y = 0.456;
        }
        handle->succeed(result);
      }, rcl_action_server_get_default_options(), checker_group_);
    // A fake robot: the measured joints follow the robot_nominal reference when asked to.
    nominal_sub_ = fake_->create_subscription<msg::RobotNominalReference>(
      tasks + "/tasks/robot_nominal/reference", rclcpp::QoS(10).reliable(),
      [this](msg::RobotNominalReference::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        if (!message->transition_facing_tasks.empty()) {
          EXPECT_EQ(message->transition_facing_tasks, facing_ids_);
          EXPECT_EQ(message->transition_facing_hold.header.stamp, message->header.stamp);
          EXPECT_DOUBLE_EQ(message->transition_facing_hold.distance_rate, 0.0);
          ASSERT_FALSE(message->activation.empty());
          if (message->activation.back() && nominals_.empty()) {
            EXPECT_TRUE(followers_enabled_);
            EXPECT_TRUE(references_.empty());
            transition_events_.push_back("transition");
          }
          if (!message->activation.back()) {posture_settled_ = true;}
        }
        nominals_.push_back(*message);
        if (!follow_nominal_.load()) {return;}
        for (std::size_t i = 0; i < message->joint_names.size(); ++i) {
          if (!message->activation.empty() && !message->activation[6 + i]) {continue;}
          (message->joint_names[i] == "left_joint" ? left_position_ : right_position_)
          .store(message->positions[i]);
        }
      });
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    trajectory_sub_ = fake_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      ns_ + "/bimanual_planner/joint_trajectory", qos,
      [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_); published_ = *msg;
      });
    path_sub_ = fake_->create_subscription<nav_msgs::msg::Path>(
      ns_ + "/bimanual_planner/arm_a_path", qos,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        path_view_ = *msg;
        visual_refreshes_.fetch_add(1);
      });
    markers_sub_ = fake_->create_subscription<visualization_msgs::msg::MarkerArray>(
      ns_ + "/manipulation/marker_plans", rclcpp::QoS(10).reliable(),
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_); markers_ = *msg;
      });
    display_sub_ = fake_->create_subscription<moveit_msgs::msg::DisplayTrajectory>(
      ns_ + "/moveit/display_planned_path", qos,
      [this](moveit_msgs::msg::DisplayTrajectory::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_); display_ = *msg;
      });
    client_ = rclcpp_action::create_client<PlanAction>(fake_, ns_ + "/manipulation/plan_bimanual_cartesian_trajectory");
    execute_ = fake_->create_client<Trigger>("/" + server_name_ + "/execute_pending_trajectory");
    cancel_ = fake_->create_client<Trigger>("/" + server_name_ + "/cancel_pending_trajectory");
    executor_.add_node(fake_);
    executor_.add_node(server_->get_node_base_interface());
    spin_ = std::thread([this]() {executor_.spin();});
    ASSERT_EQ(server_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(server_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(2)));
  }

  void TearDown() override
  {
    // Stop the worker while ROS callbacks are still serviced.
    server_->deactivate();
    if (spin_.joinable()) {stopExecutor();}
    unanswered_prediction_.reset();
    static_cast<rclcpp_lifecycle::LifecycleNode &>(*server_).cleanup();
    server_.reset();
    fake_.reset();
  }

  void stopExecutor()
  {
    executor_.cancel();
    spin_.join();
    executor_.remove_node(server_->get_node_base_interface());
    executor_.remove_node(fake_);
  }

  PlanAction::Goal goal(bool execute = false) const
  {
    PlanAction::Goal result;
    result.left_pointing_axis.x = 1.0;
    result.right_pointing_axis.x = -1.0;
    result.roll_angle = std::numeric_limits<double>::quiet_NaN();
    result.distance = 2.01;
    result.pointing_tolerance = 0.001;
    result.roll_tolerance = 0.001;
    result.distance_tolerance = 0.001;
    result.cartesian_step = 0.005;
    result.planning_time = 3.0;
    result.execute = execute;
    return result;
  }

  PlanHandle::SharedPtr sendGoal(const PlanAction::Goal & goal)
  {
    rclcpp_action::Client<PlanAction>::SendGoalOptions options;
    options.feedback_callback = [this](PlanHandle::SharedPtr, std::shared_ptr<const PlanAction::Feedback> msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        stage_ = msg->current_stage; message_ = msg->message;
        stages_.push_back(stage_);
        if (stage_ == "local_prediction_retry" && first_retry_message_.empty()) {
          first_retry_message_ = message_;
        }
      };
    auto sent = client_->async_send_goal(goal, options);
    if (sent.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {return {};}
    return sent.get();
  }

  PlanAction::Goal initialPostureGoal(bool execute = false)
  {
    facing_ready_.store(true);
    auto request = goal(execute);
    request.execution_backend = "facing";
    request.optimize_initial_posture = true;
    request.distance = 2.02;
    request.velocity_scaling = 0.5;
    request.acceleration_scaling = 0.5;
    return request;
  }

  bool waiting(const std::string & diagnostic = {}) const
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return stage_ == "waiting_for_execute" && message_.find(diagnostic) != std::string::npos;
  }

  std::shared_ptr<Trigger::Response> trigger(const rclcpp::Client<Trigger>::SharedPtr & client)
  {
    if (!client->wait_for_service(std::chrono::seconds(1))) {return {};}
    auto response = client->async_send_request(std::make_shared<Trigger::Request>());
    if (response.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {return {};}
    return response.get();
  }

  virtual double planningBudget() const {return 30.0;}

  std::string suffix_, ns_, server_name_;
  std::vector<std::string> checkedFacingIds() const
  {
    auto ids = facing_ids_;
    ids.insert(ids.end(), guard_ids_.begin(), guard_ids_.end());
    return ids;
  }
  rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr parameters_service_;
  std::atomic_bool use_left_offset_{false}, use_right_offset_{false};
  std::atomic_bool max_distance_uses_right_offset_{false};
  std::atomic<double> max_distance_limit_{0.0};
  std::vector<std::string> facing_ids_{"Facing_pointing", "Facing_roll", "Facing_distance"};
  std::vector<std::string> guard_ids_{"Facing_max_distance"};
  std::vector<srv::CheckFacingExecution::Request> readiness_requests_;
  rclcpp::Service<srv::CheckFacingExecution>::SharedPtr ready_service_;
  std::vector<rclcpp::Subscription<msg::FacingReference>::SharedPtr> reference_subs_;
  rclcpp::Subscription<msg::RobotNominalReference>::SharedPtr nominal_sub_;
  rclcpp_action::Server<PrepareAction>::SharedPtr preparer_;
  std::vector<PrepareAction::Goal> prepared_;
  rclcpp_action::Server<CheckAction>::SharedPtr checker_;
  rclcpp::CallbackGroup::SharedPtr checker_group_;
  std::atomic_int predictions_{0}, first_prediction_delay_ms_{0}, later_prediction_delay_ms_{0};
  std::atomic_bool recover_first_{false}, first_infeasible_{false};
  std::atomic_bool drop_predictions_{false}, hold_before_drop_{false};
  std::atomic_int prediction_cancels_{0};
  std::shared_ptr<CheckHandle> unanswered_prediction_;
  std::vector<CheckAction::Goal> checked_;
  rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr task_parameters_service_;
  bool followers_enabled_ = true;
  std::vector<std::string> transition_events_;
  std::atomic_int stpik_checks_{0}, stpik_revalidations_{0};
  std::atomic_bool stale_stpik_snapshot_{false};
  std::atomic_int rejected_stpik_checks_{0}, stale_predictive_validations_{0};
  std::atomic_bool safety_available_{true};
  std::vector<msg::RobotNominalReference> nominals_;
  std::vector<msg::FacingReference> references_;
  std::vector<std::vector<msg::FacingReference>> extra_references_;
  std::atomic_bool facing_ready_{false};
  std::atomic_bool guard_ready_{true};
  std::atomic_int guard_references_{0};
  double posture_joint_delta_ = 0.0;
  std::optional<double> nominal_posture_joint_delta_;
  std::atomic_bool delay_initial_posture_result_{false};
  bool posture_settled_ = false;
  std::atomic<double> posture_cost_{1.0}, nominal_cost_{0.0};
  std::atomic_bool reject_nominal_{false}, reject_posture_{false}, reject_transition_{false};
  std::atomic_bool follow_nominal_{true};
  std::atomic_bool follow_facing_{false};
  std::atomic<double> measured_facing_distance_{2.0};
  std::atomic<double> left_position_{0.0};
  std::shared_ptr<PlanBimanualCartesianTrajectoryActionServer> server_;
  rclcpp::Node::SharedPtr fake_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 4};
  std::thread spin_;
  rclcpp_action::Client<PlanAction>::SharedPtr client_;
  rclcpp::Client<Trigger>::SharedPtr execute_, cancel_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Service<controller_manager_msgs::srv::ListControllers>::SharedPtr list_service_;
  rclcpp::Service<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_service_;
  std::vector<rclcpp_action::Server<FollowAction>::SharedPtr> backends_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr markers_sub_;
  rclcpp::Subscription<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_sub_;
  std::atomic_bool backend_active_{false};
  std::atomic_int backend_requests_{0}, switch_requests_{0};
  std::atomic_int visual_refreshes_{0};
  std::atomic<double> right_position_{0.0};
  mutable std::mutex observation_mutex_;
  std::string stage_, message_, first_retry_message_;
  std::vector<std::string> stages_;
  trajectory_msgs::msg::JointTrajectory published_;
  nav_msgs::msg::Path path_view_;
  visualization_msgs::msg::MarkerArray markers_;
  moveit_msgs::msg::DisplayTrajectory display_;
};

class InitialPostureActionServerTest : public CartesianActionServerTest
{
protected:
  void SetUp() override
  {
    left_position_.store(0.35);
    right_position_.store(0.35);
    posture_joint_delta_ = -0.01;
    CartesianActionServerTest::SetUp();
  }

  rclcpp::TimerBase::SharedPtr publishOffsets()
  {
    use_left_offset_.store(true);
    use_right_offset_.store(true);
    const auto topic = ns_ + "/controller/task_priority/tasks/" + facing_ids_.front() + "/";
    const auto left = fake_->create_publisher<geometry_msgs::msg::PoseStamped>(
      topic + "left_offset", rclcpp::QoS(1).reliable());
    const auto right = fake_->create_publisher<geometry_msgs::msg::PoseStamped>(
      topic + "right_offset", rclcpp::QoS(1).reliable());
    return fake_->create_wall_timer(std::chrono::milliseconds(20), [this, left, right]() {
      if (left->get_subscription_count() == 0 || right->get_subscription_count() == 0) {return;}
      geometry_msgs::msg::PoseStamped offset;
      offset.pose.orientation.w = 1.0;
      offset.header.frame_id = "left_tip";
      offset.pose.position.x = left_offset_.load();
      left->publish(offset);
      offset.header.frame_id = "right_tip";
      offset.pose.position.x = -0.02;
      right->publish(offset);
      ++offset_samples_;
    });
  }

  std::atomic<double> left_offset_{0.01};
  std::atomic_int offset_samples_{0};
};

class LegacyFacingActionServerTest : public CartesianActionServerTest
{
protected:
  bool legacyFacing() const override {return true;}
};

TEST_F(CartesianActionServerTest, PlanOnlyPublishesTheRobotTrajectoryAndKeepsGoalPending)
{
  auto handle = sendGoal(goal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !published_.points.empty() && !display_.trajectory.empty() &&
      !markers_.markers.empty() && visual_refreshes_.load() >= 2;
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_EQ(published_.joint_names.size(), 2u);
    EXPECT_EQ(published_.points.front().positions, (std::vector<double>{0.0, 0.0}));
    EXPECT_EQ(display_.trajectory.front().joint_trajectory.joint_names, published_.joint_names);
    EXPECT_EQ(display_.trajectory.front().joint_trajectory.points.size(), published_.points.size());
    EXPECT_EQ(path_view_.header.frame_id, "base");
    EXPECT_EQ(path_view_.header.stamp.sec, 0);
    EXPECT_EQ(path_view_.header.stamp.nanosec, 0u);
    // Two tool paths, the facing line, two pointing arrows and two final triads.
    ASSERT_EQ(markers_.markers.size(), 11u);
    std::set<std::pair<std::string, int>> marker_keys;
    for (const auto & marker : markers_.markers) {
      EXPECT_TRUE(marker_keys.emplace(marker.ns, marker.id).second)
        << "Duplicate marker in the same message: " << marker.ns << "/" << marker.id;
      EXPECT_EQ(marker.header.frame_id, "base");
      EXPECT_TRUE(marker.frame_locked);
      EXPECT_NE(marker.action, visualization_msgs::msg::Marker::DELETEALL);
      EXPECT_EQ(marker.ns.find("bimanual_cartesian/"), 0u);
    }
    EXPECT_EQ(std::count_if(markers_.markers.begin(), markers_.markers.end(),
      [](const auto & marker) {return marker.type == visualization_msgs::msg::Marker::ARROW;}), 8);
  }
  for (const auto & publisher : fake_->get_publishers_info_by_topic("/tf_static")) {
    EXPECT_FALSE(publisher.node_name() == "bimanual_cartesian_moveit_context" &&
      publisher.node_namespace() == ns_ + "/moveit");
  }
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
  const auto canceled = trigger(cancel_);
  ASSERT_TRUE(canceled);
  EXPECT_TRUE(canceled->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  const auto & output = *finished.result;
  EXPECT_FALSE(output.left_path.poses.empty());
  EXPECT_EQ(output.left_path.header.frame_id, "base");
  EXPECT_EQ(output.right_path.header.frame_id, "base");
  ASSERT_EQ(output.nominal_progress.size(), output.joint_trajectory.points.size());
  ASSERT_GE(output.facing_path.points.size(), 2u);
  EXPECT_DOUBLE_EQ(output.nominal_progress.front(), 0.0);
  EXPECT_DOUBLE_EQ(output.nominal_progress.back(), 1.0);
  EXPECT_NEAR(output.facing_path.points.front().distance, 2.0, 1e-9);
  EXPECT_NEAR(output.facing_path.points.back().distance, 2.01, 1e-9);
  EXPECT_NEAR(output.right_path.poses.back().pose.position.x -
    output.left_path.poses.back().pose.position.x, 2.01, goal().distance_tolerance + 1e-6);
}

TEST_F(CartesianActionServerTest, RejectsInvalidFacingGoals)
{
  auto wrong_axis = goal();
  wrong_axis.left_pointing_axis.y = 1.0;
  auto too_close = goal();
  too_close.distance = 0.001;
  auto negative = goal();
  negative.roll_tolerance = -1.0;
  for (const auto & invalid : {wrong_axis, too_close, negative}) {
    auto rejected = client_->async_send_goal(invalid);
    ASSERT_EQ(rejected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_FALSE(rejected.get());
  }
  auto accepted = sendGoal(goal());
  ASSERT_TRUE(accepted);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(CartesianActionServerTest, ConfigurationRejectsWrongLengthAndInvalidWeights)
{
  // Exercise the lifecycle calls synchronously while no executor is waiting on the action server.
  stopExecutor();
  ASSERT_EQ(server_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(static_cast<rclcpp_lifecycle::LifecycleNode &>(*server_).cleanup().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  const std::vector<std::vector<double>> invalid_weights{
    {1.0}, {0.0, 0.0, 0.0}, {-1.0, 0.0},
    {std::numeric_limits<double>::quiet_NaN(), 0.0},
    {0.0, std::numeric_limits<double>::infinity()}};
  for (const auto & weights : invalid_weights) {
    ASSERT_TRUE(server_->set_parameter(rclcpp::Parameter("planning.weights", weights)).successful);
    EXPECT_EQ(server_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
  ASSERT_TRUE(server_->set_parameter(
      rclcpp::Parameter("planning.weights", std::vector<double>{0.0, 0.0})).successful);
  EXPECT_EQ(server_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(CartesianActionServerTest, InactiveBackendRetainsPlanAndManualActivationRequiresNewExecuteTrigger)
{
  auto handle = sendGoal(goal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("activate controller");}));
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
  backend_active_.store(true);
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
  EXPECT_EQ(backend_requests_.load(), 0);
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(backend_requests_.load(), 2);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(CartesianActionServerTest, RejectsInvalidVelocityAndAccelerationFactors)
{
  for (double value : {-0.01, 1.01, std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity()})
  {
    for (bool acceleration : {false, true}) {
      auto invalid = goal();
      if (acceleration) {invalid.acceleration_scaling = value;}
      else {invalid.velocity_scaling = value;}
      auto rejected = client_->async_send_goal(invalid);
      ASSERT_EQ(rejected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
      EXPECT_FALSE(rejected.get());
    }
  }
  auto defaults = sendGoal(goal());
  ASSERT_TRUE(defaults);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
}

TEST_F(CartesianActionServerTest, PerGoalTimingFactorsChangeDurationAndSurvivePendingExecution)
{
  double slow_duration = 0.0;
  auto slow = goal();
  slow.velocity_scaling = slow.acceleration_scaling = 0.05;
  auto slow_handle = sendGoal(slow);
  ASSERT_TRUE(slow_handle);
  auto slow_result = client_->async_get_result(slow_handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  ASSERT_TRUE(trigger(cancel_));
  ASSERT_EQ(slow_result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto slow_finished = slow_result.get();
  ASSERT_TRUE(slow_finished.result);
  ASSERT_FALSE(slow_finished.result->joint_trajectory.points.empty());
  const auto & slow_end = slow_finished.result->joint_trajectory.points.back().time_from_start;
  slow_duration = slow_end.sec + slow_end.nanosec * 1e-9;

  // Above the configured 0.1 defaults: execution revalidation must retain 0.5.
  backend_active_.store(true);
  {std::lock_guard<std::mutex> lock(observation_mutex_); stage_.clear();}
  auto fast = goal();
  fast.velocity_scaling = fast.acceleration_scaling = 0.5;
  auto fast_handle = sendGoal(fast);
  ASSERT_TRUE(fast_handle);
  auto fast_result = client_->async_get_result(fast_handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(fast_result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto fast_finished = fast_result.get();
  ASSERT_TRUE(fast_finished.result);
  EXPECT_TRUE(fast_finished.result->success) << fast_finished.result->message;
  ASSERT_FALSE(fast_finished.result->joint_trajectory.points.empty());
  const auto & fast_end = fast_finished.result->joint_trajectory.points.back().time_from_start;
  EXPECT_LT(fast_end.sec + fast_end.nanosec * 1e-9, slow_duration);
  EXPECT_EQ(backend_requests_.load(), 2);
}

TEST_F(CartesianActionServerTest, CancelingPendingActionFinishesCanceledWithoutBackendRequests)
{
  auto handle = sendGoal(goal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  auto cancellation = client_->async_cancel_goal(handle);
  ASSERT_EQ(cancellation.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(cancellation.get()->goals_canceling.empty());
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(CartesianActionServerTest, ChangedInitialStateInvalidatesPendingPlanBeforeDispatch)
{
  backend_active_.store(true);
  auto handle = sendGoal(goal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  right_position_.store(0.02);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_NE(finished.result->message.find("Plan obsolete"), std::string::npos);
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(CartesianActionServerTest, InactiveLifecycleKeepsNewPlanPendingUntilActivationAndExplicitTrigger)
{
  backend_active_.store(true);
  ASSERT_EQ(server_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  auto handle = sendGoal(goal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("planner lifecycle");}));
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
  const auto rejected = trigger(execute_);
  ASSERT_TRUE(rejected);
  EXPECT_FALSE(rejected->success);
  EXPECT_NE(rejected->message.find("lifecycle"), std::string::npos);
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  ASSERT_EQ(server_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
  EXPECT_EQ(backend_requests_.load(), 0);
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(backend_requests_.load(), 2);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(CartesianActionServerTest, GeometricFacingChecksGuardsAndStreamsOnlyToFollowers)
{
  facing_ready_.store(true);
  follow_facing_.store(true);
  guard_ready_.store(false);
  max_distance_uses_right_offset_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.velocity_scaling = request.acceleration_scaling = 1.0;
  request.orientation_phase_distance = 2.003;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  // An unready hierarchy retains the plan without publishing anything.
  ASSERT_TRUE(waitUntil([this]() {return waiting("Facing_max_distance: Enable the facing tasks");}));
  EXPECT_EQ(stpik_checks_.load(), 1);
  EXPECT_EQ(stpik_revalidations_.load(), 0);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !path_view_.poses.empty() && path_view_.poses.front().pose.position.y == 0.123 &&
      std::any_of(markers_.markers.begin(), markers_.markers.end(), [](const auto & marker) {
        return marker.ns.find("/arm_a_path") != std::string::npos &&
               !marker.points.empty() && marker.points.front().y == 0.123;
      });
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(references_.empty());
    for (const auto & references : extra_references_) {EXPECT_TRUE(references.empty());}
    EXPECT_TRUE(nominals_.empty());
    const auto checked_ids = checkedFacingIds();
    ASSERT_EQ(readiness_requests_.size(), checked_ids.size());
    for (std::size_t i = 0; i < checked_ids.size(); ++i) {
      EXPECT_EQ(readiness_requests_[i].facing_task, checked_ids[i]);
      EXPECT_TRUE(readiness_requests_[i].nominal_task.empty());
      EXPECT_EQ(readiness_requests_[i].use_right_offset, checked_ids[i] == "Facing_max_distance");
    }
  }
  guard_ready_.store(true);
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  ASSERT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_TRUE(finished.result->joint_trajectory.points.empty());
  ASSERT_EQ(finished.result->left_path.poses.size(), 3U);
  ASSERT_EQ(finished.result->right_path.poses.size(), 3U);
  EXPECT_DOUBLE_EQ(finished.result->left_path.poses.back().pose.position.y, 0.123);
  EXPECT_DOUBLE_EQ(finished.result->right_path.poses.back().pose.position.y, 0.456);
  EXPECT_EQ(stpik_checks_.load(), 1);
  EXPECT_EQ(stpik_revalidations_.load(), 1);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && std::abs(references_.back().distance - 2.01) < 1e-9 &&
      references_.back().distance_rate == 0.0 &&
      std::all_of(extra_references_.begin(), extra_references_.end(), [this](const auto & references) {
          return !references.empty() && references.back() == references_.back();
        });
  }));
  EXPECT_EQ(backend_requests_.load(), 0);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(checked_.size(), 2U);
  EXPECT_EQ(checked_.front().validation_id, 0U);
  EXPECT_EQ(checked_.back().validation_id, 1U);
  EXPECT_TRUE(checked_.front().simulate_tasks_enabled);
  EXPECT_EQ(checked_.front().task_id, facing_ids_.front());
  EXPECT_EQ(checked_.front().facing_tasks, checkedFacingIds());
  EXPECT_EQ(checked_.front().facing_guard_tasks, guard_ids_);
  EXPECT_DOUBLE_EQ(checked_.front().facing_recovery_time, 0.8);
  EXPECT_DOUBLE_EQ(checked_.front().roll_window_margin, 0.18);
  EXPECT_DOUBLE_EQ(checked_.front().roll_window_time, 4.0);
  EXPECT_DOUBLE_EQ(checked_.front().distance_settle_time, 2.5);
  EXPECT_DOUBLE_EQ(checked_.front().distance_drift_limit, 0.12);
  EXPECT_EQ(guard_references_.load(), 0);
  EXPECT_TRUE(checked_.front().nominal_joints.points.empty());
  EXPECT_TRUE(checked_.front().nominal_base.points.empty());
  ASSERT_EQ(checked_.front().facing_timing.size(), 2U);
  facing::Timing timing;
  facing::PureAxis left_goal, right_goal;
  facing::Path path;
  std::string error;
  ASSERT_TRUE(timing.init(checked_.front().facing_timing, error)) << error;
  ASSERT_TRUE(facing::fromMessage(checked_.front().facing_path, left_goal, right_goal, path, error)) << error;
  EXPECT_NEAR(references_.front().distance, 2.0, 1e-6);
  bool fed_forward = false;
  for (std::size_t i = 1; i < references_.size(); ++i) {
    EXPECT_GE(references_[i].distance, references_[i - 1].distance - 1e-9);
    fed_forward |= references_[i].distance_rate > 0.0;
    const double elapsed = (rclcpp::Time(references_[i].header.stamp) -
      rclcpp::Time(references_.front().header.stamp)).seconds();
    double rate = 0.0;
    const double s = timing.progress(elapsed, &rate);
    facing::ReferenceRate tangent;
    EXPECT_NEAR(references_[i].distance, path.sample(s, &tangent).distance, 1e-5);
    EXPECT_NEAR(references_[i].distance_rate, tangent.distance * rate, 1e-5);
  }
  EXPECT_TRUE(fed_forward);
  for (const auto & references : extra_references_) {
    EXPECT_TRUE(std::any_of(references.begin(), references.end(), [this](const auto & reference) {
        return reference.distance_rate > 0.0 &&
               std::find(references_.begin(), references_.end(), reference) != references_.end();
      }));
  }
  EXPECT_TRUE(nominals_.empty());
}

TEST_F(CartesianActionServerTest, StaleFacingSnapshotRunsANewSimulation)
{
  facing_ready_.store(true);
  follow_facing_.store(true);
  auto request = goal();
  request.execution_backend = "facing";
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  stale_stpik_snapshot_.store(true);
  const auto response = trigger(execute_);
  ASSERT_TRUE(response);
  ASSERT_TRUE(response->success) << response->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(stpik_checks_.load(), 2);
  EXPECT_EQ(stpik_revalidations_.load(), 1);
}

TEST_F(CartesianActionServerTest, GeometricPlanFailsDuringPlanningWhenStpikRejects)
{
  safety_available_.store(false);
  facing_ready_.store(true);
  rejected_stpik_checks_.store(1);
  auto request = goal();
  request.execution_backend = "facing";
  request.left_pointing_axis.x = -1.0;
  request.distance = 5.0;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto future = client_->async_get_result(handle);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = future.get();
  ASSERT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("FIXTURE_REJECTED"), std::string::npos);
  EXPECT_NE(finished.result->message.find("Rejected check 1"), std::string::npos);
  EXPECT_TRUE(finished.result->joint_trajectory.points.empty());
  EXPECT_TRUE(finished.result->right_path.poses.empty());
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(checked_.size(), 1U);
  EXPECT_TRUE(references_.empty());
  for (const auto & references : extra_references_) {EXPECT_TRUE(references.empty());}
  EXPECT_TRUE(nominals_.empty());
}

TEST_F(CartesianActionServerTest, FacingPlanningRequiresAnEnabledOffset)
{
  use_left_offset_.store(true);
  auto request = goal();
  request.execution_backend = "facing";
  const auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("No left facing offset received"), std::string::npos);
}

TEST_F(CartesianActionServerTest, FacingExecutionRefusesChangedOffsetFlags)
{
  auto request = goal();
  request.execution_backend = "facing";
  const auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  use_right_offset_.store(true);
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("use_right_offset changed since planning"), std::string::npos);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(references_.empty());
}

TEST_F(CartesianActionServerTest, FacingExecutionRefusesChangedGuardOffsetFlags)
{
  auto request = goal();
  request.execution_backend = "facing";
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  max_distance_uses_right_offset_.store(true);
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("'Facing_max_distance' offset flags changed"), std::string::npos);
  EXPECT_EQ(stpik_checks_.load(), 1);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(references_.empty());
}

TEST_F(CartesianActionServerTest, FacingReadinessAndTrackingUseThePlannedOffset)
{
  use_right_offset_.store(true);
  facing_ready_.store(true);
  follow_facing_.store(true);
  measured_facing_distance_.store(1.97);
  // Guard readiness does not depend on a reference subscriber.
  reference_subs_.back().reset();
  const auto publisher = fake_->create_publisher<geometry_msgs::msg::PoseStamped>(
    ns_ + "/controller/task_priority/tasks/" + facing_ids_.front() + "/right_offset", rclcpp::QoS(1).reliable());
  geometry_msgs::msg::PoseStamped offset;
  offset.header.frame_id = "right_tip";
  offset.pose.position.x = -0.03;
  offset.pose.orientation.w = 1.0;
  const auto samples = std::make_shared<std::atomic_int>(0);
  const auto timer = fake_->create_wall_timer(std::chrono::milliseconds(20),
    [publisher, offset, samples]() {
      if (publisher->get_subscription_count() > 0) {
        publisher->publish(offset);
        ++*samples;
      }
    });
  auto request = goal();
  request.execution_backend = "facing";
  request.use_stpik = false;
  request.velocity_scaling = request.acceleration_scaling = 1.0;
  request.distance = 1.98;
  ASSERT_TRUE(waitUntil([samples]() {return samples->load() >= 3;}));
  const auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([&]() {
    return waiting() || result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }));
  ASSERT_TRUE(waiting()) << (result.wait_for(std::chrono::seconds(0)) == std::future_status::ready ?
    result.get().result->message : "Plan did not reach the pending stage");
  const auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  ASSERT_FALSE(finished.result->facing_path.points.empty());
  EXPECT_NEAR(finished.result->facing_path.points.front().distance, 1.97, 1e-9);
  EXPECT_EQ(stpik_checks_.load(), 0);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(readiness_requests_.size(), checkedFacingIds().size());
  for (const auto & ready : readiness_requests_) {
    EXPECT_FALSE(ready.use_left_offset);
    EXPECT_EQ(ready.use_right_offset, ready.facing_task == facing_ids_.front());
  }
}

class ShortFacingSettleActionServerTest : public CartesianActionServerTest
{
protected:
  double distanceSettleTime() const override {return 0.03;}
};

TEST_F(ShortFacingSettleActionServerTest, FacingExecutionStopsWhenDistanceDoesNotSettle)
{
  facing_ready_.store(true);
  follow_nominal_.store(false);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.use_stpik = false;
  request.velocity_scaling = request.acceleration_scaling = 1.0;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("PATH_TRACKING distance settle"), std::string::npos) << finished.result->message;
  EXPECT_NE(finished.result->message.find("distance error"), std::string::npos) << finished.result->message;
  EXPECT_NE(finished.result->message.find("(limit "), std::string::npos) << finished.result->message;
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && references_.back().distance_rate == 0.0 &&
      references_.back().distance < 2.01;
  }));
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_FALSE(followers_enabled_);
}

TEST_F(CartesianActionServerTest, FacingExecutionAllowsDistanceToRecover)
{
  facing_ready_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.use_stpik = false;
  request.velocity_scaling = request.acceleration_scaling = 1.0;
  const auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && references_.back().distance > 2.006;
  }));
  follow_facing_.store(true);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
}

TEST_F(CartesianActionServerTest, FacingExecutionEnforcesThePhysicalMaximumWithoutStpik)
{
  facing_ready_.store(true);
  max_distance_limit_.store(2.02);
  max_distance_uses_right_offset_.store(true);
  auto publisher = fake_->create_publisher<geometry_msgs::msg::PoseStamped>(
    ns_ + "/controller/task_priority/tasks/Facing_max_distance/right_offset",
    rclcpp::QoS(1).reliable());
  const auto samples = std::make_shared<std::atomic_int>(0);
  auto offsets = fake_->create_wall_timer(std::chrono::milliseconds(20), [this, publisher, samples]() {
      if (publisher->get_subscription_count() == 0) {return;}
      geometry_msgs::msg::PoseStamped offset;
      offset.header.frame_id = "right_tip";
      offset.header.stamp = fake_->now();
      offset.pose.orientation.w = 1.0;
      offset.pose.position.x = 0.03;
      publisher->publish(offset);
      ++*samples;
    });
  ASSERT_TRUE(waitUntil([samples]() {return samples->load() >= 3;}));
  auto request = goal(true);
  request.execution_backend = "facing";
  request.use_stpik = false;
  const auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("FACING_DISTANCE_LIMIT Facing_max_distance"),
    std::string::npos) << finished.result->message;
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(references_.empty());
}

TEST_F(CartesianActionServerTest, CancelingGeometricFacingLeavesReferencesAtRest)
{
  facing_ready_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.use_stpik = false;
  request.velocity_scaling = request.acceleration_scaling = 0.02;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && references_.back().distance_rate > 0.0;
  }));
  client_->async_cancel_goal(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return references_.back().distance_rate == 0.0;
  }));
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_LT(references_.back().distance, 2.01);
  EXPECT_TRUE(nominals_.empty());
  EXPECT_FALSE(followers_enabled_);
}

TEST_F(CartesianActionServerTest, OperatorCancelHoldsAndDisablesFacingFollowers)
{
  facing_ready_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.use_stpik = false;
  request.velocity_scaling = request.acceleration_scaling = 0.02;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && references_.back().distance_rate > 0.0;
  }));
  const auto stopped = trigger(cancel_);
  ASSERT_TRUE(stopped && stopped->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return references_.back().distance_rate == 0.0 && !followers_enabled_;
  }));
}

TEST_F(CartesianActionServerTest, InitialPostureRequiresFacingAndStpik)
{
  auto request = goal();
  request.optimize_initial_posture = true;
  for (const auto * backend : {"controller", "task"}) {
    request.execution_backend = backend;
    EXPECT_FALSE(sendGoal(request));
  }
  request.execution_backend = "facing";
  request.use_stpik = false;
  EXPECT_FALSE(sendGoal(request));
  EXPECT_EQ(stpik_checks_.load(), 0);
}

TEST_F(InitialPostureActionServerTest, PreparesAndStreamsATimedTransitionWithActiveFollowers)
{
  const auto offsets = publishOffsets();
  ASSERT_TRUE(waitUntil([this]() {return offset_samples_.load() >= 3;}));
  auto request = initialPostureGoal();
  request.distance -= 0.03;
  request.tolerance_ramp = 0.5;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("Proposal published");}));
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return published_.points.size() == 2 && !path_view_.poses.empty();
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    ASSERT_EQ(prepared_.size(), 1u);
    EXPECT_FALSE(prepared_.front().full_trajectory);
    EXPECT_EQ(prepared_.front().facing_tasks, checkedFacingIds());
    EXPECT_EQ(prepared_.front().facing_guard_tasks, guard_ids_);
    EXPECT_DOUBLE_EQ(prepared_.front().facing_recovery_time, 0.8);
    ASSERT_EQ(checked_.size(), 1u);
    EXPECT_TRUE(checked_.front().nominal_joints.points.empty());
    EXPECT_EQ(published_.points.size(), 2u);
    EXPECT_TRUE(checked_.front().planning_only);
    EXPECT_NEAR(checked_.back().facing_path.points.front().distance, 1.97, 1e-9);
    EXPECT_TRUE(references_.empty());
    EXPECT_TRUE(nominals_.empty());
  }
  follow_facing_.store(true);
  measured_facing_distance_.store(2.31);
  const auto response = trigger(execute_);
  ASSERT_TRUE(response && response->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished);
  ASSERT_TRUE(finished->success) << finished->message;
  EXPECT_EQ(finished->proposal.level, "ip");
  EXPECT_LT(finished->proposal.cost, finished->proposal.baseline_cost);
  EXPECT_NE(finished->message.find("minimum clearance"), std::string::npos);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(checked_.size(), 2u);
  EXPECT_FALSE(checked_.back().planning_only);
  EXPECT_EQ(published_.points, checked_.back().transition_joints.points);
  EXPECT_EQ(checked_.back().transition_base.points.size(), 2u);
  EXPECT_EQ(checked_.front().facing_path, checked_.back().facing_path);
  EXPECT_EQ(checked_.front().goal_tolerance, checked_.back().goal_tolerance);
  EXPECT_TRUE(checked_.back().nominal_joints.points.empty());
  EXPECT_TRUE(followers_enabled_);
  ASSERT_FALSE(references_.empty());
  EXPECT_NEAR(references_.front().distance, 1.97, 1e-9);
  ASSERT_GT(nominals_.size(), 2u);
  EXPECT_NEAR(nominals_.front().positions.front(), 0.35, 1e-6);
  EXPECT_NEAR(nominals_.front().transition_facing_hold.distance, 1.97, 1e-9);
  EXPECT_NEAR(nominals_.back().positions.front(), 0.34, 1e-6);
  EXPECT_EQ(nominals_.back().activation, std::vector<bool>(8, false));
  EXPECT_EQ(guard_references_.load(), 0);
}

TEST_F(InitialPostureActionServerTest, AFailedPreflightSelectsTheEarlierValidatedPlan)
{
  reject_transition_ = true;
  auto handle = sendGoal(initialPostureGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("Proposal published");}));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    ASSERT_EQ(checked_.size(), 1u);
    ASSERT_FALSE(published_.points.empty());
    EXPECT_TRUE(references_.empty());
    posture_settled_ = true;
  }
  measured_facing_distance_ = 2.35;
  follow_facing_ = true;
  const auto response = trigger(execute_);
  ASSERT_TRUE(response && response->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "stpik");
  EXPECT_LE(finished->proposal.cost, finished->proposal.baseline_cost);
  EXPECT_FALSE(finished->proposal.kept_reason.empty());
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(checked_.size(), 3u);
  EXPECT_FALSE(checked_[1].transition_joints.points.empty());
  EXPECT_TRUE(checked_[2].transition_joints.points.empty());
  EXPECT_EQ(checked_[0].facing_path, checked_[2].facing_path);
  EXPECT_TRUE(nominals_.empty());
  EXPECT_FALSE(references_.empty());
}

TEST_F(InitialPostureActionServerTest, ARejectedPostureLeavesTheValidatedStpikPlan)
{
  reject_posture_ = true;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    posture_settled_ = true;
  }
  measured_facing_distance_ = 2.35;
  follow_facing_ = true;
  auto handle = sendGoal(initialPostureGoal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "stpik");
  EXPECT_EQ(finished->proposal.cost, finished->proposal.baseline_cost);
  EXPECT_EQ(finished->message.find("Fixture rejected the candidate"), std::string::npos);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(nominals_.empty());
  EXPECT_FALSE(references_.empty());
}

TEST_F(InitialPostureActionServerTest, AcceptsStartDriftWithinFacingTolerance)
{
  auto handle = sendGoal(initialPostureGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("Proposal published");}));
  left_position_.store(0.352);  // Planned at 0.35 m.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  measured_facing_distance_.store(2.34);
  follow_facing_.store(true);
  const auto response = trigger(execute_);
  ASSERT_TRUE(response);
  ASSERT_TRUE(response->success) << response->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(stpik_checks_.load(), 2);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_FALSE(nominals_.empty());
  EXPECT_EQ(nominals_.back().activation, std::vector<bool>(8, false));
  EXPECT_FALSE(references_.empty());
}

TEST(FacingOffsetReplanToleranceTest, IgnoresThirtyDegreesOfLocalRoll)
{
  Eigen::Isometry3d before = Eigen::Isometry3d::Identity();
  before.rotate(Eigen::AngleAxisd(facing::kPi / 4.0, Eigen::Vector3d::UnitY()));
  Eigen::Isometry3d now = before;
  now.rotate(Eigen::AngleAxisd(facing::kPi / 6.0, Eigen::Vector3d::UnitZ()));
  EXPECT_FALSE(facing::offsetExceedsReplanTolerance(before, now, 0.002, 0.02));
}

TEST(FacingOffsetReplanToleranceTest, RejectsFifteenDegreesOfTilt)
{
  const Eigen::Isometry3d before = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d now = before;
  now.rotate(Eigen::AngleAxisd(facing::kPi / 12.0, Eigen::Vector3d::UnitX()));
  EXPECT_TRUE(facing::offsetExceedsReplanTolerance(before, now, 0.002, 0.02));
}

TEST(FacingOffsetReplanToleranceTest, RejectsThreeCentimetersOfTranslation)
{
  const Eigen::Isometry3d before = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d now = before;
  now.translation().x() = 0.03;
  EXPECT_TRUE(facing::offsetExceedsReplanTolerance(before, now, 0.002, 0.02));
}

TEST_F(InitialPostureActionServerTest, RejectsAChangedOffsetBeforeStreaming)
{
  const auto offsets = publishOffsets();
  ASSERT_TRUE(waitUntil([this]() {return offset_samples_.load() >= 3;}));
  auto request = initialPostureGoal();
  request.distance -= 0.03;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("Proposal published");}));
  left_offset_.store(0.013);
  const int previous = offset_samples_.load();
  ASSERT_TRUE(waitUntil([this, previous]() {return offset_samples_.load() >= previous + 3;}));
  const auto response = trigger(execute_);
  ASSERT_TRUE(response);
  ASSERT_TRUE(response->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.result->message.find("Plan obsolete: facing offset changed; send a new goal"), 0U);
  EXPECT_EQ(stpik_checks_.load(), 1);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(nominals_.empty());
  EXPECT_TRUE(references_.empty());
}

TEST_F(InitialPostureActionServerTest, AValidatedInitialPostureCanReplaceARejectedBaseline)
{
  rejected_stpik_checks_ = 1;
  measured_facing_distance_ = 2.34;
  follow_facing_ = true;
  auto handle = sendGoal(initialPostureGoal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result && finished.result->success)
    << (finished.result ? finished.result->message : "");
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(finished.result->proposal.level, "ip");
  EXPECT_FALSE(finished.result->proposal.baseline_feasible);
  EXPECT_TRUE(std::isinf(finished.result->proposal.baseline_cost));

  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 1u);
  EXPECT_TRUE(prepared_.front().baseline_failed);
  EXPECT_EQ(prepared_.front().baseline_validation_id, 0u);
  ASSERT_EQ(checked_.size(), 2u);
  EXPECT_FALSE(checked_.back().transition_joints.points.empty());
  EXPECT_FALSE(nominals_.empty());
}

TEST_F(InitialPostureActionServerTest, ACostlierNominalLeavesTheValidatedInitialPosture)
{
  nominal_cost_ = 2.0;
  measured_facing_distance_ = 2.34;
  follow_facing_ = true;
  auto request = initialPostureGoal(true);
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "ip");
  EXPECT_EQ(finished->proposal.cost, posture_cost_.load());
  EXPECT_LT(finished->proposal.cost, finished->proposal.baseline_cost);

  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 2u);
  ASSERT_EQ(checked_.size(), 2u);
  EXPECT_TRUE(checked_.back().nominal_joints.points.empty());
  EXPECT_FALSE(checked_.back().transition_joints.points.empty());
}

TEST_F(CartesianActionServerTest, MissingControllerSafetyConfigurationFailsPlanning)
{
  safety_available_.store(false);
  auto handle = sendGoal(goal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("Cannot read Task Priority safety configuration"), std::string::npos);
}

TEST_F(CartesianActionServerTest, MeasuredInitialPostureExecutesOnlyTheFacingTrajectory)
{
  facing_ready_.store(true);
  follow_facing_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.optimize_initial_posture = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_TRUE(finished.result->joint_trajectory.points.empty());
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(checked_.size(), 2U);
  EXPECT_TRUE(checked_.front().nominal_joints.points.empty());
  EXPECT_FALSE(checked_.front().facing_timing.empty());
  EXPECT_TRUE(nominals_.empty());
  EXPECT_EQ(stpik_checks_.load(), 1);
  EXPECT_EQ(stpik_revalidations_.load(), 1);
}

TEST_F(InitialPostureActionServerTest, CancelingTheNominalTransitionLeavesFollowersDisabled)
{
  follow_nominal_.store(false);
  auto handle = sendGoal(initialPostureGoal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !nominals_.empty();
  }));
  client_->async_cancel_goal(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(finished.result);
  EXPECT_NE(finished.result->message.find("Facing execution canceled"), std::string::npos);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_FALSE(followers_enabled_);
  EXPECT_TRUE(references_.empty());
  ASSERT_FALSE(nominals_.empty());
  EXPECT_EQ(nominals_.front().transition_facing_tasks, facing_ids_);
  EXPECT_EQ(transition_events_.back(), "disable");
}

TEST_F(InitialPostureActionServerTest, NominalTransitionTimeoutLeavesFollowersDisabled)
{
  follow_nominal_.store(false);
  auto handle = sendGoal(initialPostureGoal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_NE(finished.result->message.find("Null-space transition failed to settle"), std::string::npos);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_FALSE(followers_enabled_);
  EXPECT_TRUE(references_.empty());
  ASSERT_FALSE(nominals_.empty());
  EXPECT_EQ(nominals_.front().transition_facing_tasks, facing_ids_);
  EXPECT_EQ(transition_events_.back(), "disable");
}

TEST_F(CartesianActionServerTest, PredictiveLocalPlanningRequiresFacingStpikAndTheOptimizedNominal)
{
  auto request = goal();
  EXPECT_FALSE(request.use_predictive_local_planner);
  request.use_predictive_local_planner = true;
  request.execution_backend = "facing";
  EXPECT_FALSE(sendGoal(request));

  request.optimize_trajectory_nominal = true;
  request.use_stpik = false;
  EXPECT_FALSE(sendGoal(request));

  request.use_stpik = true;
  for (const auto * backend : {"controller", "task"}) {
    request.execution_backend = backend;
    EXPECT_FALSE(sendGoal(request));
  }

  request.execution_backend = "facing";
  const auto valid = sendGoal(request);
  ASSERT_TRUE(valid);
  client_->async_cancel_goal(valid);
}

class PredictiveFacingActionServerTest : public CartesianActionServerTest
{
protected:
  double nominalDuration() const override {return 2.0;}
  double predictionPeriod() const override {return 0.1;}

  PlanAction::Goal predictiveGoal() const
  {
    auto request = goal(true);
    request.execution_backend = "facing";
    request.optimize_trajectory_nominal = true;
    request.use_predictive_local_planner = true;
    return request;
  }

  void checkStreamContinuity()
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    ASSERT_GT(nominals_.size(), 50u);
    for (std::size_t i = 1; i + 1 < nominals_.size(); ++i) {
      const auto & a = nominals_[i - 1];
      const auto & b = nominals_[i];
      const double dt = (rclcpp::Time(b.header.stamp) - rclcpp::Time(a.header.stamp)).seconds();
      ASSERT_GT(dt, 0.0);
      EXPECT_LT(dt, 0.1);
      const double expected = (a.velocities.front() + b.velocities.front()) * dt / 2.0;
      EXPECT_NEAR(b.positions.front() - a.positions.front(), expected, 7e-5);
      if (b.positions.front() < -0.001 && b.positions.front() > -0.009) {
        EXPECT_LT(b.velocities.front(), -1e-4);
      }
    }
  }

  void runRecovery(bool infeasible, int delay_ms)
  {
    facing_ready_.store(true);
    recover_first_.store(true);
    first_infeasible_.store(infeasible);
    later_prediction_delay_ms_.store(delay_ms);
    const auto handle = sendGoal(predictiveGoal());
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    checkStreamContinuity();
    std::lock_guard<std::mutex> lock(observation_mutex_);
    const auto recovery = std::find(stages_.begin(), stages_.end(), "local_mode_recovery");
    ASSERT_NE(recovery, stages_.end());
    const auto accepted = std::find(recovery, stages_.end(), "local_segment_accepted");
    ASSERT_NE(accepted, stages_.end());
    const auto rejoined = std::find(accepted, stages_.end(), "local_rejoined");
    ASSERT_NE(rejoined, stages_.end());
    EXPECT_NE(std::find(rejoined, stages_.end(), "local_mode_nominal"), stages_.end());
  }

  void runWithStaleRevalidation(bool always_stale)
  {
    facing_ready_.store(true);
    stale_predictive_validations_.store(always_stale ? -1 : 1);
    auto request = goal(true);
    request.execution_backend = "facing";
    request.optimize_trajectory_nominal = true;
    request.use_predictive_local_planner = true;
    auto handle = sendGoal(request);
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    const auto finished = result.get();
    ASSERT_TRUE(finished.result);
    EXPECT_TRUE(finished.result->success) << finished.result->message;
    EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_TRUE(waitUntil([this]() {
      std::lock_guard<std::mutex> lock(observation_mutex_);
      return !first_retry_message_.empty();
    }));

    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_EQ(first_retry_message_.find("attempt=1 STALE_SNAPSHOT: Effective task hierarchy changed"), 0u);
    EXPECT_NE(first_retry_message_.find("snapshot_s="), std::string::npos);
    EXPECT_NE(first_retry_message_.find("controller_check_s="), std::string::npos);
    EXPECT_NE(first_retry_message_.find("revalidation_s="), std::string::npos);
    std::vector<uint64_t> tokens;
    for (const auto & check : checked_) {
      if (!check.prediction.global_progress.empty()) {tokens.push_back(check.validation_id);}
    }
    ASSERT_GE(tokens.size(), 4u);
    EXPECT_EQ(tokens[0], 0u);
    EXPECT_NE(tokens[1], 0u);
    EXPECT_EQ(tokens[2], 0u);
    EXPECT_NE(tokens[3], 0u);
    EXPECT_NE(tokens[1], tokens[3]);
    const bool accepted = std::find(stages_.begin(), stages_.end(), "local_segment_accepted") != stages_.end();
    const bool replan = std::find(stages_.begin(), stages_.end(), "local_replan_required") != stages_.end();
    EXPECT_FALSE(accepted);
    EXPECT_FALSE(replan);
  }

  void runWithUnansweredPrediction(bool hold)
  {
    facing_ready_.store(true);
    hold_before_drop_.store(hold);
    drop_predictions_.store(true);
    const auto handle = sendGoal(predictiveGoal());
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    const auto finished = result.get();
    ASSERT_TRUE(finished.result);
    EXPECT_EQ(finished.result->success, !hold) << finished.result->message;
    EXPECT_EQ(finished.code, hold ? rclcpp_action::ResultCode::ABORTED :
      rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_TRUE(waitUntil([this]() {return prediction_cancels_.load() > 0;}));
    EXPECT_EQ(predictions_.load(), hold ? 2 : 1);
    ASSERT_TRUE(waitUntil([&] {
      std::lock_guard<std::mutex> lock(observation_mutex_);
      return !first_retry_message_.empty() && (!hold ||
        std::find(stages_.begin(), stages_.end(), "local_replan_required") != stages_.end());
    }));
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_NE(first_retry_message_.find("Controller action canceled or timed out"), std::string::npos);
    const auto replan = std::find(stages_.begin(), stages_.end(), "local_replan_required");
    EXPECT_EQ(replan != stages_.end(), hold);
    if (hold) {
      EXPECT_NE(finished.result->message.find("local prediction retry limit reached"), std::string::npos);
    }
  }
};

TEST_F(PredictiveFacingActionServerTest, RechecksWithFreshSnapshotAfterStaleValidation)
{
  runWithStaleRevalidation(false);
}

TEST_F(PredictiveFacingActionServerTest, CompletesNominalWhenRevalidationRemainsStale)
{
  runWithStaleRevalidation(true);
}

TEST_F(PredictiveFacingActionServerTest, CompletesNominalWithAnUnansweredPrediction)
{
  runWithUnansweredPrediction(false);
}

TEST_F(PredictiveFacingActionServerTest, HoldFailsWhenPredictionRemainsUnanswered)
{
  runWithUnansweredPrediction(true);
}

TEST_F(PredictiveFacingActionServerTest, SlowHealthyPredictionLeavesTheTimedGlobalStreamUntouched)
{
  facing_ready_.store(true);
  first_prediction_delay_ms_.store(850);
  const auto handle = sendGoal(predictiveGoal());
  ASSERT_TRUE(handle);
  ASSERT_TRUE(waitUntil([this]() {return predictions_.load() > 0;}));
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !nominals_.empty() && nominals_.back().positions.front() < -0.001;
  }, 0.65));
  EXPECT_EQ(stpik_revalidations_.load(), 0);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  ASSERT_TRUE(finished.result->success) << finished.result->message;
  checkStreamContinuity();

  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(std::find(stages_.begin(), stages_.end(), "local_segment_accepted"), stages_.end());
  ASSERT_FALSE(checked_.empty());
  EXPECT_FALSE(checked_.front().facing_timing.empty());
  EXPECT_TRUE(checked_.front().nominal_joints.points.empty());
  const auto nominal_check = std::find_if(checked_.begin(), checked_.end(), [](const auto & check) {
    return check.prediction.global_progress.empty() && !check.nominal_progress.empty();
  });
  ASSERT_NE(nominal_check, checked_.end());
  EXPECT_EQ(nominal_check->nominal_joints, finished.result->joint_trajectory);
  EXPECT_EQ(nominal_check->nominal_progress, finished.result->nominal_progress);
  WholeBodyNominal global;
  std::string reason;
  ASSERT_TRUE(global.init(nominal_check->nominal_joints, nominal_check->nominal_base, reason)) << reason;
  const auto first = rclcpp::Time(nominals_.front().header.stamp);
  for (size_t i = 0; i + 1 < nominals_.size(); ++i) {
    const auto & nominal = nominals_[i];
    WholeBodyNominalSample expected;
    ASSERT_TRUE(global.sample((rclcpp::Time(nominal.header.stamp) - first).seconds(), expected, reason));
    EXPECT_NEAR(nominal.positions.front(), expected.joints(0), 2e-5);
    EXPECT_NEAR(nominal.velocities.front(), expected.joint_velocities(0), 2e-4);
  }
  const auto prediction = std::find_if(checked_.begin(), checked_.end(),
    [](const auto & check) {return !check.prediction.global_progress.empty();});
  ASSERT_NE(prediction, checked_.end());
  EXPECT_NEAR(prediction->prediction.application_offset, 0.5, 1e-6);
  EXPECT_GT(prediction->prediction.start_progress, 0.1);
}

TEST_F(PredictiveFacingActionServerTest, InfeasibleNominalRecoversAndRejoinsContinuously)
{
  runRecovery(true, 0);
}

class RecoveryBudgetActionServerTest : public PredictiveFacingActionServerTest
{
protected:
  double predictionBudget() const override {return 0.25;}
};

TEST_F(RecoveryBudgetActionServerTest, RequestWindowAllowsALateRecoveryPrediction)
{
  // 750 ms exceeds the nominal budget plus period but fits the recovery window.
  runRecovery(false, 750);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  const auto revalidated = std::find_if(checked_.begin(), checked_.end(), [](const auto & check) {
    return check.prediction.in_recovery && check.validation_id != 0;
  });
  ASSERT_NE(revalidated, checked_.end());
  EXPECT_DOUBLE_EQ(revalidated->prediction.budget, 0.25);
  EXPECT_DOUBLE_EQ(revalidated->prediction.recovery_budget, 1.0);
}

TEST_F(CartesianActionServerTest, OptimizedSplitFacingStreamsOnTheReturnedJointSchedule)
{
  auto invalid = goal();
  invalid.optimize_trajectory_nominal = true;
  invalid.execution_backend = "controller";
  auto rejected = client_->async_send_goal(invalid);
  ASSERT_EQ(rejected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(rejected.get());
  invalid.execution_backend = "facing";
  invalid.use_stpik = false;
  auto unchecked = client_->async_send_goal(invalid);
  ASSERT_EQ(unchecked.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(unchecked.get());

  facing_ready_.store(true);
  auto request = goal(true);
  request.execution_backend = "facing";
  request.optimize_trajectory_nominal = true;
  request.orientation_phase_distance = 2.004;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(15)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(stpik_checks_.load(), 2);
  EXPECT_EQ(finished.result->nominal_progress, (std::vector<double>{0.0, 0.25, 0.5, 0.75, 1.0}));
  EXPECT_NEAR(finished.result->facing_path.points.back().distance, 2.01, 1e-9);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !references_.empty() && std::abs(references_.back().distance - 2.01) < 1e-9;
  }));
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(followers_enabled_);
  ASSERT_EQ(prepared_.size(), 2u);
  const auto & sent = prepared_.back();
  EXPECT_EQ(sent.task_id, "Facing_pointing");
  EXPECT_EQ(sent.facing_tasks, checkedFacingIds());
  EXPECT_EQ(sent.facing_guard_tasks, guard_ids_);
  ASSERT_EQ(readiness_requests_.size(), checkedFacingIds().size());
  ASSERT_EQ(checked_.size(), 2u);
  EXPECT_EQ(checked_.back().facing_tasks, checkedFacingIds());
  EXPECT_EQ(checked_.back().facing_guard_tasks, guard_ids_);
  EXPECT_TRUE(checked_.back().facing_timing.empty());
  EXPECT_EQ(checked_.back().nominal_progress, finished.result->nominal_progress);
  EXPECT_EQ(checked_.back().nominal_joints.points, finished.result->joint_trajectory.points);
  EXPECT_TRUE(sent.full_trajectory);
  ASSERT_EQ(sent.facing_timing.size(), 2u);
  EXPECT_LT(sent.facing_timing[0].end_progress, 1.0);
  EXPECT_GT(sent.facing_timing[0].duration, 0.0);
  EXPECT_GT(sent.facing_timing[1].duration, 0.0);
  EXPECT_EQ(sent.facing_disabled_tasks,
    (std::vector<std::string>{"left_pose", "right_pose", "bimanual_joint_trajectory"}));
  EXPECT_NEAR(sent.facing_path.points.back().distance, 2.01, 1e-9);
  EXPECT_EQ(sent.nominal_activation,
    (std::vector<bool>{false, false, false, false, false, false, true, true}));
  ASSERT_FALSE(nominals_.empty());
  EXPECT_NEAR(nominals_.back().positions[0], -0.01, 1e-9);
  for (const auto & nominal : nominals_) {EXPECT_EQ(nominal.activation, sent.nominal_activation);}
  EXPECT_TRUE(std::any_of(references_.begin(), references_.end(), [&](const auto & reference) {
    return reference.distance_rate > 0.0 && std::any_of(nominals_.begin(), nominals_.end(), [&](const auto & nominal) {
      return reference.header.stamp == nominal.header.stamp;
    });
  }));
  const auto first_stamp = rclcpp::Time(references_.front().header.stamp);
  EXPECT_NEAR((rclcpp::Time(references_.back().header.stamp) - first_stamp).seconds(), 1.0, 0.15);
  EXPECT_EQ(guard_references_.load(), 0);
}

TEST_F(CartesianActionServerTest, AValidatedNominalCanBeTheFirstIncumbent)
{
  facing_ready_ = true;
  rejected_stpik_checks_ = 1;
  reject_posture_ = true;
  auto request = goal(true);
  request.execution_backend = "facing";
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "wt");
  EXPECT_FALSE(finished->proposal.baseline_feasible);
  EXPECT_TRUE(std::isinf(finished->proposal.baseline_cost));

  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 2u);
  EXPECT_TRUE(prepared_[1].full_trajectory);
  EXPECT_TRUE(prepared_[1].baseline_failed);
  ASSERT_EQ(checked_.size(), 2u);
  EXPECT_TRUE(checked_.back().transition_joints.points.empty());
  EXPECT_FALSE(checked_.back().nominal_joints.points.empty());
}

TEST_F(CartesianActionServerTest, NoValidFacingPlanReportsTheBaselineAndRefinementFailures)
{
  facing_ready_.store(true);
  rejected_stpik_checks_ = 1;
  reject_posture_ = reject_nominal_ = true;
  auto request = goal(true);
  request.execution_backend = "facing";
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(finished.result->message.find("STPIK FIXTURE_REJECTED"), std::string::npos);
  EXPECT_NE(finished.result->message.find("Fixture rejected the candidate"), std::string::npos);
  EXPECT_NE(finished.result->message.find("Nominal budget exhausted"), std::string::npos);
  EXPECT_TRUE(finished.result->proposal.level.empty());
  EXPECT_FALSE(finished.result->proposal.baseline_feasible);
  EXPECT_TRUE(std::isinf(finished.result->proposal.cost));
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 2u);
  EXPECT_TRUE(prepared_[0].baseline_failed);
  EXPECT_TRUE(prepared_[1].baseline_failed);
  EXPECT_TRUE(followers_enabled_);
  EXPECT_TRUE(references_.empty());
  EXPECT_TRUE(nominals_.empty());
}

TEST_F(LegacyFacingActionServerTest, OptimizedFacingAcceptsTheCombinedFollower)
{
  auto request = goal();
  request.execution_backend = "facing";
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    ASSERT_EQ(prepared_.size(), 2u);
    EXPECT_EQ(prepared_.back().facing_tasks, (std::vector<std::string>{"legacy_facing"}));
  }
  const auto stopped = trigger(cancel_);
  ASSERT_TRUE(stopped && stopped->success);
}

TEST_F(InitialPostureActionServerTest, OptimizedFacingValidatesAndExecutesItsOwnStartTransition)
{
  nominal_posture_joint_delta_ = -0.02;
  auto request = initialPostureGoal(true);
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  ASSERT_TRUE(finished.result->success) << finished.result->message;
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 2u);
  EXPECT_FALSE(prepared_[0].full_trajectory);
  EXPECT_TRUE(prepared_[1].full_trajectory);
  EXPECT_EQ(prepared_[1].preparation_id, 42u);
  ASSERT_FALSE(finished.result->joint_trajectory.points.empty());
  EXPECT_EQ(finished.result->proposal.start_posture_source, "wt_free_start");
  EXPECT_NEAR(finished.result->joint_trajectory.points.front().positions.front(), 0.33, 1e-8);
  ASSERT_EQ(checked_.size(), 2u);
  ASSERT_FALSE(checked_.back().transition_joints.points.empty());
  EXPECT_NEAR(checked_.back().transition_joints.points.back().positions.front(), 0.33, 1e-8);
  EXPECT_FALSE(checked_.front().facing_timing.empty());
  EXPECT_TRUE(checked_.back().facing_timing.empty());
  EXPECT_EQ(checked_.back().nominal_progress, finished.result->nominal_progress);
  EXPECT_EQ(transition_events_, (std::vector<std::string>{"transition", "facing"}));
  EXPECT_TRUE(followers_enabled_);
}

class LateInitialPostureActionServerTest : public InitialPostureActionServerTest
{
protected:
  double planningBudget() const override {return 4.0;}
};

TEST_F(LateInitialPostureActionServerTest, WholeTrajectoryInheritsIpAfterItsComputeSlice)
{
  delay_initial_posture_result_ = true;
  auto request = initialPostureGoal(true);
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "wt");
  EXPECT_LE(finished->proposal.cost, posture_cost_.load());
  EXPECT_EQ(finished->proposal.start_posture_source, "ip_sampled");
  EXPECT_EQ(finished->proposal.samples_evaluated, 35u);
  EXPECT_GT(finished->proposal.pre_execution_stpik_seconds, 0.0);
  EXPECT_GT(finished->proposal.transition_motion_seconds, 0.0);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  ASSERT_EQ(prepared_.size(), 2u);
  EXPECT_EQ(prepared_[1].preparation_id, 42u);
}

TEST_F(CartesianActionServerTest, NominalBudgetExhaustionKeepsTheValidatedFacingPlan)
{
  reject_nominal_ = true;
  facing_ready_ = true;
  follow_facing_ = true;
  auto request = goal(true);
  request.execution_backend = "facing";
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = result.get().result;
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success) << response->message;
  EXPECT_EQ(response->proposal.level, "stpik");
  EXPECT_EQ(response->proposal.kept_reason,
    "No lower-cost initial posture passed validation within the budget | "
    "No validated nominal improved the activation and cost comparison");
  EXPECT_EQ(response->proposal.cost, response->proposal.baseline_cost);
  EXPECT_TRUE(response->joint_trajectory.points.empty());
}

}  // namespace
}  // namespace sura_manipulation_actions
