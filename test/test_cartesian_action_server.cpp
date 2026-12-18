#include "sura_manipulation_actions/plan_cartesian_trajectory_action_server.hpp"

#include <gtest/gtest.h>
#include "sura_manipulation_actions/whole_body_nominal.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "moveit_msgs/msg/display_trajectory.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl/time.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sura_manipulation_actions/action/follow_cartesian_trajectory.hpp"
#include "sura_manipulation_actions/cartesian_trajectory_timing.hpp"
#include "sura_manipulation_actions/msg/local_prediction_visualization.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace sura_manipulation_actions
{
namespace
{
using PlanAction = sura_manipulation_actions::action::PlanCartesianTrajectory;
using PlanHandle = rclcpp_action::ClientGoalHandle<PlanAction>;
using FollowAction = control_msgs::action::FollowJointTrajectory;
using FollowHandle = rclcpp_action::ServerGoalHandle<FollowAction>;
using CartesianFollowAction = sura_manipulation_actions::action::FollowCartesianTrajectory;
using CartesianFollowHandle = rclcpp_action::ServerGoalHandle<CartesianFollowAction>;
using CheckAction = sura_manipulation_actions::action::CheckCartesianTrajectory;
using CheckServerHandle = rclcpp_action::ServerGoalHandle<CheckAction>;
using Trigger = std_srvs::srv::Trigger;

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

bool zeroTwist(const geometry_msgs::msg::Twist & twist)
{
  return twist.linear.x == 0.0 && twist.linear.y == 0.0 && twist.linear.z == 0.0 &&
         twist.angular.x == 0.0 && twist.angular.y == 0.0 && twist.angular.z == 0.0;
}

class SingleCartesianActionServerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    static unsigned sequence = 0;
    suffix_ = std::to_string(++sequence);
    ns_ = "/single_cartesian_action_fixture_" + suffix_;
    server_name_ = "single_cartesian_action_server_" + suffix_;
    fake_ = std::make_shared<rclcpp::Node>("single_cartesian_action_clients_" + suffix_);
    fake_->declare_parameter("world_frame", std::string("base"));
    for (const auto & side : {"left", "right"}) {
      const auto prefix = "tasks." + std::string(side) + "_pose.";
      fake_->declare_parameter(prefix + "frame_id", std::string(side) + "_tip");
      fake_->declare_parameter(prefix + "plugin", std::string("task_priority_kinematic_control/FramePoseTask"));
      fake_->declare_parameter(prefix + "auto_update_target_pose", true);
      fake_->declare_parameter(prefix + "use_offset", false);
      fake_->declare_parameter(prefix + "activation", std::vector<int64_t>{});
    }
    dynamic_tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(fake_);
    auto node_options = rclcpp::NodeOptions();
    node_options.arguments({"--ros-args", "-r", "__node:=" + server_name_});
    node_options.parameter_overrides({
      rclcpp::Parameter("robot_namespace", ns_),
      rclcpp::Parameter("robot_description", std::string(kUrdf)),
      rclcpp::Parameter("robot_description_semantic", std::string(kSrdf)),
      rclcpp::Parameter("joint_states_topic", ns_ + "/joint_states"),
      rclcpp::Parameter("execution_backend", "controller"),
      rclcpp::Parameter("pose.stpik_timeout", 1.0),
      // Apply predictive replies before the short fixture trajectory ends.
      rclcpp::Parameter("local_planner.lookahead", 0.04),
      rclcpp::Parameter("execution.coordinated_action", ns_ + "/follow_cartesian_trajectory"),
      rclcpp::Parameter("execution.base_manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("arm_names", std::vector<std::string>{"A", "B"}),
      rclcpp::Parameter("arms.A.group", "left"),
      rclcpp::Parameter("arms.A.tip_frame", "left_tip"),
      rclcpp::Parameter("arms.A.task_action", ns_ + "/left_task/follow_joint_trajectory"),
      rclcpp::Parameter("arms.A.task_controller_name", "task_priority_controller"),
      rclcpp::Parameter("arms.A.task_manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("arms.A.pose_controller_node", std::string(fake_->get_fully_qualified_name())),
      rclcpp::Parameter("arms.A.pose_task", "left_pose"),
      rclcpp::Parameter("arms.A.pose_target_topic", ns_ + "/task_priority/tasks/left_pose/target"),
      rclcpp::Parameter("arms.A.controller_action", ns_ + "/left/follow_joint_trajectory"),
      rclcpp::Parameter("arms.A.controller_name", "left_controller"),
      rclcpp::Parameter("arms.A.manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("arms.B.group", "right"),
      rclcpp::Parameter("arms.B.tip_frame", "right_tip"),
      rclcpp::Parameter("arms.B.task_action", ns_ + "/right_task/follow_joint_trajectory"),
      rclcpp::Parameter("arms.B.task_controller_name", "task_priority_controller"),
      rclcpp::Parameter("arms.B.task_manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("arms.B.pose_controller_node", std::string(fake_->get_fully_qualified_name())),
      rclcpp::Parameter("arms.B.pose_task", "right_pose"),
      rclcpp::Parameter("arms.B.pose_target_topic", ns_ + "/task_priority/tasks/right_pose/target"),
      rclcpp::Parameter("arms.B.controller_action", ns_ + "/right/follow_joint_trajectory"),
      rclcpp::Parameter("arms.B.controller_name", "right_controller"),
      rclcpp::Parameter("arms.B.manager_service", ns_ + "/controller_manager/list_controllers"),
      rclcpp::Parameter("visualization.fixed_frame", "base"),
      rclcpp::Parameter("reference_frame", "base"),
      rclcpp::Parameter("planning_frame", "base"),
      rclcpp::Parameter("base_frame", "base"),
      rclcpp::Parameter("planning.default_planning_time", 3.0),
      rclcpp::Parameter("planning.optimize_trajectory", false),
      // Untyped empty YAML arrays may arrive as another ROS array type.
      rclcpp::Parameter("planning.limit_joint_names", std::vector<uint8_t>{}),
      rclcpp::Parameter("planning.lower_limits", std::vector<uint8_t>{}),
      rclcpp::Parameter("planning.upper_limits", std::vector<uint8_t>{}),
      rclcpp::Parameter("execution.controller_wait_timeout", 0.5),
      rclcpp::Parameter("execution.acceptance_timeout", 0.5),
      rclcpp::Parameter("execution.start_delay", 1.0),
      rclcpp::Parameter("pose.max_linear_velocity", 0.5),
      rclcpp::Parameter("pose.max_angular_velocity", 1.0),
      rclcpp::Parameter("pose.max_linear_acceleration", 1.0),
      rclcpp::Parameter("pose.max_angular_acceleration", 2.0),
      rclcpp::Parameter("robot_description_planning.joint_limits.left_joint.has_acceleration_limits", true),
      rclcpp::Parameter("robot_description_planning.joint_limits.left_joint.max_acceleration", 1.0),
      rclcpp::Parameter("robot_description_planning.joint_limits.right_joint.has_acceleration_limits", true),
      rclcpp::Parameter("robot_description_planning.joint_limits.right_joint.max_acceleration", 1.0),
    });
    server_ = std::make_shared<PlanCartesianTrajectoryActionServer>(node_options);
    joint_pub_ = fake_->create_publisher<sensor_msgs::msg::JointState>(ns_ + "/joint_states", rclcpp::SensorDataQoS());
    state_timer_ = fake_->create_wall_timer(std::chrono::milliseconds(5), [this]() {
      updateBackendState();
      publishMeasuredPoses();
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
        for (const auto & name : {"left_controller", "right_controller", "task_priority_controller", "body_velocity"}) {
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
      const auto endpoint = ns_ + "/" + arm + "/follow_joint_trajectory";
      backends_.push_back(rclcpp_action::create_server<FollowAction>(fake_, endpoint,
        [this, endpoint](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowAction::Goal> goal) {
          backend_requests_.fetch_add(1);
          {std::lock_guard<std::mutex> lock(observation_mutex_);
            endpoint_ = endpoint; dispatched_ = goal->trajectory;}
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](std::shared_ptr<FollowHandle>) {
          backend_cancels_.fetch_add(1); return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<FollowHandle> handle) {
          std::lock_guard<std::mutex> lock(observation_mutex_); controller_handle_ = handle;
        }));
    }
    coordinated_backend_ = rclcpp_action::create_server<CartesianFollowAction>(fake_,
      ns_ + "/follow_cartesian_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const CartesianFollowAction::Goal> goal) {
        backend_requests_.fetch_add(1);
        {std::lock_guard<std::mutex> lock(observation_mutex_);
          endpoint_ = ns_ + "/follow_cartesian_trajectory";
          dispatched_ = goal->joint_trajectory; coordinated_goal_ = *goal;}
        return task_enabled_.load() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
          rclcpp_action::GoalResponse::REJECT;
      },
      [this](std::shared_ptr<CartesianFollowHandle>) {
        backend_cancels_.fetch_add(1); return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<CartesianFollowHandle> handle) {
        std::lock_guard<std::mutex> lock(observation_mutex_); coordinated_handle_ = handle;
      });
    const auto checker_name = ns_ + "/task_priority/check_cartesian_trajectory";
    const auto prediction_visualization = fake_->create_publisher<msg::LocalPredictionVisualization>(
      checker_name + "/local_prediction_visualization", rclcpp::QoS(4));
    checker_ = rclcpp_action::create_server<CheckAction>(fake_, checker_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const CheckAction::Goal> goal) {
        {std::lock_guard<std::mutex> lock(observation_mutex_); checked_goal_ = *goal;}
        check_requests_.fetch_add(1); return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      }, [this](std::shared_ptr<CheckServerHandle>) {
        check_cancels_.fetch_add(1); return rclcpp_action::CancelResponse::ACCEPT;
      }, [this](std::shared_ptr<CheckServerHandle> handle) {
        std::lock_guard<std::mutex> lock(observation_mutex_); check_handle_ = handle;
      });
    check_timer_ = fake_->create_wall_timer(
      std::chrono::milliseconds(5), [this, prediction_visualization]() {
      std::shared_ptr<CheckServerHandle> handle;
      {std::lock_guard<std::mutex> lock(observation_mutex_);
        if (!check_handle_ || (hold_check_.load() && !check_handle_->is_canceling())) {return;}
        handle = std::move(check_handle_);}
      auto result = std::make_shared<CheckAction::Result>();
      result->outcome = check_outcome_.load();
      result->cost = 10.0;
      if (handle->get_goal()->validation_id != 0 && stale_check_.load()) {
        result->outcome = CheckAction::Result::UNAVAILABLE;
      }
      result->code = result->outcome == CheckAction::Result::FAIL ? "COLLISION_CLEARANCE" :
        result->outcome == CheckAction::Result::UNAVAILABLE ? "CHECK_UNAVAILABLE" : "SUCCESS";
      const auto & goal = *handle->get_goal();
      if (goal.prediction.visualization_id != 0 && goal.validation_id == 0) {
        ++local_requests_;
        result->nominal_checked = true;
        result->selected_strategy = "nominal";
        result->rho = {0.5};
        result->decision_diagnostics.e_g_norm = 0.25;
        msg::LocalPredictionVisualization visualization;
        visualization.id = goal.prediction.visualization_id;
        visualization.explored_paths.resize(2);
        geometry_msgs::msg::Pose tip;
        tip.position.y = 0.123;
        tip.orientation.w = 1.0;
        for (auto & candidate : visualization.explored_paths) {
          candidate.poses.assign(2, tip);
        }
        visualization.explored_paths[0].poses.back().position.y = 0.25;
        visualization.explored_paths[0].rejoined = true;
        visualization.explored_paths[1].poses.back().position.y = -0.25;
        prediction_visualization->publish(visualization);
        if (reject_local_.load()) {
          result->outcome = result->FAIL;
          result->code = "NO_LOCAL_CONTINUATION";
          result->selected_strategy.clear();
          result->recovery_required = true;
          result->continuation_cost = std::numeric_limits<double>::infinity();
        } else {
          result->segment.joints = goal.nominal_joints;
          result->segment.base = goal.nominal_base;
          result->segment.progress = goal.prediction.global_progress;
          result->trace.emplace_back().tip_pose = tip;
        }
      }
      result->message = "fixture check"; result->validation_id = 42;
      if (stalled_check_.load() && result->outcome == CheckAction::Result::FAIL) {
        result->code = "STALLED"; result->constraint = "position";
        result->message = "stalled=position; position_stalled=true; orientation_stalled=false; measured_delta_m=0";
        result->tracking_error[2] = 0.00124;
      }
      result->time_from_start = 0.12; result->joint_names = {"left_joint", "right_joint"};
      result->joint_positions = {0.1,0.2};
      if (handle->is_canceling()) {handle->canceled(result);}
      else if (result->outcome == CheckAction::Result::SUCCESS) {handle->succeed(result);}
      else {handle->abort(result);}
    });
    tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(fake_);
    for (std::size_t side = 0; side < 2; ++side) {
      const std::string prefix = ns_ + "/task_priority/tasks/" + (side == 0 ? "left_pose" : "right_pose");
      pose_target_subs_.push_back(fake_->create_subscription<geometry_msgs::msg::PoseStamped>(
        prefix + "/target", rclcpp::QoS(10),
        [this, side](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(observation_mutex_);
          pose_targets_[side].push_back(*msg);
          if (pose_tracks_.load()) {measured_poses_[side] = msg->pose;}
        }));
      pose_feedforward_subs_.push_back(fake_->create_subscription<geometry_msgs::msg::TwistStamped>(
        prefix + "/feedforward", rclcpp::QoS(10),
        [this, side](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(observation_mutex_);
          pose_feedforwards_[side].push_back(*msg);
        }));
    }
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    trajectory_sub_ = fake_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      ns_ + "/cartesian_planner/joint_trajectory", qos,
      [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_); published_ = *msg;
      });
    relative_sub_ = fake_->create_subscription<nav_msgs::msg::Path>(
      ns_ + "/cartesian_planner/path", qos,
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        relative_view_ = *msg;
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
    client_ = rclcpp_action::create_client<PlanAction>(fake_, ns_ + "/manipulation/plan_cartesian_trajectory");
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
    executor_.cancel();
    spin_.join();
    executor_.remove_node(server_->get_node_base_interface());
    executor_.remove_node(fake_);
    static_cast<rclcpp_lifecycle::LifecycleNode &>(*server_).cleanup();
    server_.reset();
    fake_.reset();
  }

  PlanAction::Goal goal(bool execute = false, bool right = false, const std::string & backend = "") const
  {
    PlanAction::Goal result;
    result.arm = right ? "B" : "A";
    result.target_pose.header.frame_id = "base";
    result.target_pose.pose.position.x = right ? 1.01 : -0.99;
    result.target_pose.pose.orientation.w = 1.0;
    result.position_tolerance.x = 0.001;
    result.cartesian_step = 0.005;
    result.planning_time = 3.0;
    result.execution_backend = backend;
    result.execute = execute;
    return result;
  }

  PlanHandle::SharedPtr sendGoal(const PlanAction::Goal & goal)
  {
    rclcpp_action::Client<PlanAction>::SendGoalOptions options;
    options.feedback_callback = [this](PlanHandle::SharedPtr, std::shared_ptr<const PlanAction::Feedback> msg) {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        stage_ = msg->current_stage; message_ = msg->message; last_feedback_ = *msg;
        if (stage_ == "local_diagnostics") {diagnostic_feedback_.push_back(message_);}
      };
    auto sent = client_->async_send_goal(goal, options);
    if (sent.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {return {};}
    return sent.get();
  }

  PlanAction::Goal poseGoal(bool execute = false, bool right = false) const
  {
    auto result = goal(execute, right, "pose");
    result.velocity_scaling = result.acceleration_scaling = 1.0;
    return result;
  }

  void publishMeasuredPoses()
  {
    std::vector<geometry_msgs::msg::TransformStamped> transforms(2);
    std::lock_guard<std::mutex> lock(observation_mutex_);
    for (std::size_t side = 0; side < transforms.size(); ++side) {
      auto & transform = transforms[side];
      transform.header.frame_id = "base";
      transform.header.stamp = fake_->now();
      transform.child_frame_id = side == 0 ? "left_tip" : "right_tip";
      transform.transform.translation.x = measured_poses_[side].position.x;
      transform.transform.translation.y = measured_poses_[side].position.y;
      transform.transform.translation.z = measured_poses_[side].position.z;
      transform.transform.rotation = measured_poses_[side].orientation;
    }
    dynamic_tf_broadcaster_->sendTransform(transforms);
  }

  bool automaticTarget(bool right = false) const
  {
    return fake_->get_parameter(right ? "tasks.right_pose.auto_update_target_pose" :
      "tasks.left_pose.auto_update_target_pose").as_bool();
  }

  bool overrideClock(const rclcpp::Clock::SharedPtr & clock, int64_t time_ns)
  {
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    return rcl_set_ros_time_override(clock->get_clock_handle(), time_ns) == RCL_RET_OK &&
      rcl_enable_ros_time_override(clock->get_clock_handle()) == RCL_RET_OK;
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

  void setMeasuredJoints(const trajectory_msgs::msg::JointTrajectory & trajectory,
    const std::vector<double> & positions)
  {
    for (std::size_t i = 0; i < trajectory.joint_names.size(); ++i) {
      if (trajectory.joint_names[i] == "left_joint") {left_position_.store(positions.at(i));}
      if (trajectory.joint_names[i] == "right_joint") {right_position_.store(positions.at(i));}
    }
  }

  void updateBackendState()
  {
    std::shared_ptr<FollowHandle> controller;
    std::shared_ptr<CartesianFollowHandle> coordinated;
    {std::lock_guard<std::mutex> lock(observation_mutex_);
      controller = controller_handle_; coordinated = coordinated_handle_;}
    if (controller) {
      auto result = std::make_shared<FollowAction::Result>();
      if (controller->is_canceling()) {
        result->error_code = FollowAction::Result::SUCCESSFUL;
        controller->canceled(result);
        std::lock_guard<std::mutex> lock(observation_mutex_); controller_handle_.reset();
      } else if (controller->is_active()) {
        const auto & trajectory = controller->get_goal()->trajectory;
        const double elapsed = (fake_->now() - rclcpp::Time(
          trajectory.header.stamp, fake_->get_clock()->get_clock_type())).seconds();
        const auto & points = trajectory.points;
        if (!points.empty() && elapsed >= 0.0 && controller_tracks_.load()) {
          auto sample = points.back();
          for (std::size_t i = 1; i < points.size(); ++i) {
            const double begin = bimanual_cartesian::timing::seconds(points[i - 1].time_from_start);
            const double end = bimanual_cartesian::timing::seconds(points[i].time_from_start);
            if (elapsed <= end) {
              bimanual_cartesian::timing::interpolateSegment(points[i - 1], points[i],
                std::clamp((elapsed - begin) / (end - begin), 0.0, 1.0), end - begin, sample);
              break;
            }
          }
          setMeasuredJoints(trajectory, sample.positions);
        }
        // Let the state publication at the final waypoint reach MoveIt before success.
        if (!points.empty() && elapsed >= bimanual_cartesian::timing::seconds(
            points.back().time_from_start) + 0.1) {
          result->error_code = FollowAction::Result::SUCCESSFUL;
          controller->succeed(result);
          std::lock_guard<std::mutex> lock(observation_mutex_); controller_handle_.reset();
        }
      }
    }
    if (coordinated && coordinated->is_active()) {
      auto result = std::make_shared<CartesianFollowAction::Result>();
      if (coordinated->is_canceling()) {
        result->message = "Fake coordinated execution canceled";
        coordinated->canceled(result);
        std::lock_guard<std::mutex> lock(observation_mutex_); coordinated_handle_.reset();
      } else if (!hold_coordinated_.load()) {
        const auto & joints = coordinated->get_goal()->joint_trajectory;
        if (!joints.points.empty()) {setMeasuredJoints(joints, joints.points.back().positions);}
        result->success = true; result->message = "Fake synchronized execution completed";
        coordinated->succeed(result);
        std::lock_guard<std::mutex> lock(observation_mutex_); coordinated_handle_.reset();
      } else {
        auto feedback = std::make_shared<CartesianFollowAction::Feedback>();
        feedback->progress = 0.5F; feedback->current_stage = "tracking";
        feedback->message = "Fake synchronized tracking";
        feedback->base_error[0] = 0.01; feedback->joint_error = {0.02}; feedback->tip_error[1] = 0.03;
        coordinated->publish_feedback(feedback);
      }
    }
  }

  std::string suffix_, ns_, server_name_;
  std::shared_ptr<PlanCartesianTrajectoryActionServer> server_;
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
  rclcpp_action::Server<CartesianFollowAction>::SharedPtr coordinated_backend_;
  rclcpp_action::Server<CheckAction>::SharedPtr checker_;
  std::shared_ptr<CheckServerHandle> check_handle_;
  rclcpp::TimerBase::SharedPtr check_timer_;
  std::atomic_int check_requests_{0}, check_cancels_{0};
  std::atomic<uint8_t> check_outcome_{CheckAction::Result::SUCCESS};
  std::atomic_bool hold_check_{false}, stale_check_{false};
  std::atomic_bool stalled_check_{false};
  CheckAction::Goal checked_goal_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic_tf_broadcaster_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_target_subs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> pose_feedforward_subs_;
  std::shared_ptr<FollowHandle> controller_handle_;
  std::shared_ptr<CartesianFollowHandle> coordinated_handle_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr relative_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr markers_sub_;
  rclcpp::Subscription<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_sub_;
  std::atomic_bool backend_active_{false}, task_enabled_{true};
  std::atomic_bool controller_tracks_{true}, hold_coordinated_{false};
  std::atomic_int local_requests_{0};
  std::atomic_bool reject_local_{false};
  std::atomic_bool pose_tracks_{true};
  std::atomic_int backend_requests_{0}, switch_requests_{0}, backend_cancels_{0};
  std::atomic_int visual_refreshes_{0};
  std::atomic<double> left_position_{0.0}, right_position_{0.0};
  mutable std::mutex observation_mutex_;
  std::string stage_, message_;
  std::vector<std::string> diagnostic_feedback_;
  trajectory_msgs::msg::JointTrajectory published_, dispatched_;
  std::string endpoint_;
  nav_msgs::msg::Path relative_view_;
  visualization_msgs::msg::MarkerArray markers_;
  moveit_msgs::msg::DisplayTrajectory display_;
  CartesianFollowAction::Goal coordinated_goal_;
  PlanAction::Feedback last_feedback_;
  std::array<geometry_msgs::msg::Pose, 2> measured_poses_ = []() {
      std::array<geometry_msgs::msg::Pose, 2> poses;
      poses[0].position.x = -1.0; poses[1].position.x = 1.0;
      poses[0].orientation.w = poses[1].orientation.w = 1.0;
      return poses;
    }();
  std::vector<geometry_msgs::msg::PoseStamped> pose_targets_[2];
  std::vector<geometry_msgs::msg::TwistStamped> pose_feedforwards_[2];
};

TEST_F(SingleCartesianActionServerTest, PendingPlanHasOnlySelectedArmAndAbsoluteFkPath)
{
  auto handle = sendGoal(goal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  EXPECT_EQ(backend_requests_.load(), 0);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !markers_.markers.empty() && visual_refreshes_.load() >= 2;
  }));
  auto cancel = client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(finished.result->joint_trajectory.joint_names, (std::vector<std::string>{"left_joint"}));
  ASSERT_FALSE(finished.result->path.poses.empty());
  EXPECT_EQ(finished.result->path.header.frame_id, "base");
  EXPECT_NEAR(finished.result->path.poses.back().pose.position.x, -0.99, 0.001001);
  EXPECT_EQ(finished.result->desired_path.poses.size(), finished.result->path.poses.size());
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(std::count_if(markers_.markers.begin(), markers_.markers.end(),
    [](const auto & marker) {return marker.action == visualization_msgs::msg::Marker::ADD &&
      marker.type == visualization_msgs::msg::Marker::ARROW;}), 6);
  ASSERT_EQ(markers_.markers.size(), 9u);  // Base/tool paths and XYZ triads.
  std::set<std::pair<std::string, int>> marker_keys;
  for (const auto & marker : markers_.markers) {
    EXPECT_TRUE(marker_keys.emplace(marker.ns, marker.id).second)
      << "Duplicate marker in the same message: " << marker.ns << "/" << marker.id;
    EXPECT_NE(marker.action, visualization_msgs::msg::Marker::DELETEALL);
    EXPECT_EQ(marker.ns.find("cartesian/"), 0u);
    EXPECT_EQ(marker.header.frame_id, "base");
    EXPECT_TRUE(marker.frame_locked);
    if (marker.action != visualization_msgs::msg::Marker::ADD ||
      marker.type != visualization_msgs::msg::Marker::ARROW) {continue;}
    EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::ARROW);
    ASSERT_EQ(marker.points.size(), 2u);
    EXPECT_FLOAT_EQ(marker.color.r, marker.id == 0 ? 1.0F : 0.0F);
    EXPECT_FLOAT_EQ(marker.color.g, marker.id == 1 ? 1.0F : 0.0F);
    EXPECT_FLOAT_EQ(marker.color.b, marker.id == 2 ? 1.0F : 0.0F);
    const auto & pose = marker.ns == "cartesian/target" ?
      goal().target_pose.pose : finished.result->path.poses.back().pose;
    EXPECT_EQ(marker.points.front(), pose.position);
    const double length = marker.ns == "cartesian/target" ? 0.06 : 0.04;
    // This fixture has identity orientation: the triad endpoints must be XYZ.
    EXPECT_NEAR(marker.points.back().x - pose.position.x, marker.id == 0 ? length : 0.0, 1e-9);
    EXPECT_NEAR(marker.points.back().y - pose.position.y, marker.id == 1 ? length : 0.0, 1e-9);
    EXPECT_NEAR(marker.points.back().z - pose.position.z, marker.id == 2 ? length : 0.0, 1e-9);
  }
  EXPECT_EQ(std::count_if(markers_.markers.begin(), markers_.markers.end(),
    [](const auto & marker) {return marker.action == visualization_msgs::msg::Marker::ADD &&
      marker.type == visualization_msgs::msg::Marker::LINE_STRIP;}), 3);
  for (const auto & path : markers_.markers) {
    EXPECT_NE(path.action, visualization_msgs::msg::Marker::DELETEALL);
    EXPECT_EQ(path.ns.find("cartesian/"), 0u);
    EXPECT_TRUE(path.frame_locked);
    if (path.action != visualization_msgs::msg::Marker::ADD ||
      path.type != visualization_msgs::msg::Marker::LINE_STRIP) {continue;}
    EXPECT_EQ(path.type, visualization_msgs::msg::Marker::LINE_STRIP);
    const auto & poses = path.ns == "cartesian/base_path" ? finished.result->base_path.poses :
      path.ns == "cartesian/planned_path" ? finished.result->path.poses : finished.result->desired_path.poses;
    ASSERT_EQ(path.points.size(), poses.size());
    for (std::size_t i = 0; i < poses.size(); ++i) {
      EXPECT_EQ(path.points[i], poses[i].pose.position);
    }
    if (path.ns == "cartesian/planned_path") {EXPECT_FLOAT_EQ(path.color.g, 1.0F);}
    else if (path.ns == "cartesian/desired_path") {
      EXPECT_FLOAT_EQ(path.color.r, 0.7F);
      EXPECT_FLOAT_EQ(path.color.b, 1.0F);
      EXPECT_DOUBLE_EQ(path.scale.x, 0.006);
    }
  }
}

TEST_F(SingleCartesianActionServerTest, PendingPosePlanContainsOnlyCartesianReferences)
{
  auto handle = sendGoal(poseGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_TRUE(automaticTarget());
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return std::any_of(markers_.markers.begin(), markers_.markers.end(), [](const auto & marker) {
      return marker.ns == "cartesian/desired_path" &&
             marker.action == visualization_msgs::msg::Marker::ADD;
    });
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty());
    EXPECT_TRUE(pose_targets_[1].empty());
    // The shared publisher accepts complete ADD-only snapshots and handles
    // removal of the previous plan on manipulation/markers.
    EXPECT_EQ(markers_.markers.size(), 4u);  // Desired path and target XYZ triad.
    for (const auto & marker : markers_.markers) {
      EXPECT_EQ(marker.action, visualization_msgs::msg::Marker::ADD);
    }
  }
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(finished.result->joint_trajectory.joint_names.empty());
  EXPECT_TRUE(finished.result->joint_trajectory.points.empty());
  EXPECT_TRUE(finished.result->base_trajectory.joint_names.empty());
  EXPECT_TRUE(finished.result->base_trajectory.points.empty());
  const auto & path = finished.result->desired_path;
  ASSERT_GE(path.poses.size(), 2u);
  EXPECT_EQ(path.header.frame_id, "base");
  EXPECT_NEAR(path.poses.front().pose.position.x, -1.0, 1e-12);
  EXPECT_NEAR(path.poses.back().pose.position.x, -0.99, 1e-12);
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionSelectsEachArmAndRestoresAutomaticTargets)
{
  backend_active_.store(true);
  for (std::size_t side = 0; side < 2; ++side) {
    SCOPED_TRACE(side == 0 ? "left_pose" : "right_pose");
    auto request = poseGoal(false, side == 1);
    const double angle = side == 0 ? 0.08 : -0.06;
    request.target_pose.pose.orientation.z = std::sin(angle / 2.0);
    request.target_pose.pose.orientation.w = std::cos(angle / 2.0);
    auto handle = sendGoal(request);
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_TRUE(waitUntil([this]() {return waiting();}));
    ASSERT_TRUE(automaticTarget(side == 1));
    auto executed = trigger(execute_);
    ASSERT_TRUE(executed);
    ASSERT_TRUE(executed->success) << executed->message;
    ASSERT_TRUE(waitUntil([this, side]() {return !automaticTarget(side == 1);}));
    ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    const auto finished = result.get();
    ASSERT_TRUE(finished.result);
    EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(finished.result->success) << finished.result->message;
    EXPECT_TRUE(automaticTarget(side == 1));
    ASSERT_TRUE(waitUntil([this, side]() {
      std::lock_guard<std::mutex> lock(observation_mutex_);
      return !pose_targets_[side].empty() && !pose_feedforwards_[side].empty() &&
             zeroTwist(pose_feedforwards_[side].back().twist) &&
             std::any_of(pose_feedforwards_[side].begin(), pose_feedforwards_[side].end(),
        [](const auto & reference) {return !zeroTwist(reference.twist);});
    }));
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_GE(pose_targets_[side].size(), 10u);
    EXPECT_EQ(pose_targets_[side].back().header.frame_id, "base");
    EXPECT_NEAR(measured_poses_[side].position.x, side == 0 ? -0.99 : 1.01, 0.001);
    EXPECT_NEAR(measured_poses_[side].orientation.z, std::sin(angle / 2.0), 0.001);
    EXPECT_TRUE(zeroTwist(pose_feedforwards_[side].front().twist));
    EXPECT_TRUE(zeroTwist(pose_feedforwards_[side].back().twist));
    bool moving = false;
    for (const auto & reference : pose_feedforwards_[side]) {
      EXPECT_EQ(reference.header.frame_id, "base");
      EXPECT_GE(reference.twist.linear.x, 0.0);
      EXPECT_LE(reference.twist.linear.x, 0.5 + 1.0e-9);
      EXPECT_DOUBLE_EQ(reference.twist.linear.y, 0.0);
      EXPECT_DOUBLE_EQ(reference.twist.linear.z, 0.0);
      EXPECT_DOUBLE_EQ(reference.twist.angular.x, 0.0);
      EXPECT_DOUBLE_EQ(reference.twist.angular.y, 0.0);
      EXPECT_LE(std::abs(reference.twist.angular.z), 1.0 + 1.0e-9);
      if (reference.twist.linear.x > 0.0) {
        moving = true;
        // Both velocities must share the pose trajectory's progress rate.
        EXPECT_NEAR(reference.twist.angular.z / reference.twist.linear.x, angle / 0.01, 1.0e-8);
      }
    }
    EXPECT_TRUE(moving);
    if (side == 0) {EXPECT_TRUE(pose_targets_[1].empty());}
  }
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionRetriesBusyParameterPreparationAndRestoration)
{
  backend_active_.store(true);
  const std::array<std::string, 2> reasons = {
    "Task priority is busy; retry the parameter update",
    "A controller update is in progress; retry the parameter change"};
  for (std::size_t side = 0; side < reasons.size(); ++side) {
    SCOPED_TRACE(reasons[side]);
    auto disabling = std::make_shared<std::atomic<unsigned>>(0);
    auto restoring = std::make_shared<std::atomic<unsigned>>(0);
    const auto parameter_name = side == 0 ? "tasks.left_pose.auto_update_target_pose" :
      "tasks.right_pose.auto_update_target_pose";
    const auto callback = fake_->add_on_set_parameters_callback(
      [disabling, restoring, parameter_name, reason = reasons[side]](
        const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult response;
        response.successful = true;
        for (const auto & parameter : parameters) {
          if (parameter.get_name() != parameter_name) {continue;}
          auto & attempts = parameter.as_bool() ? *restoring : *disabling;
          if (attempts.fetch_add(1) < 2) {
            response.successful = false;
            response.reason = reason;
          }
        }
        return response;
      });
    auto request = poseGoal(true, side == 1);
    request.use_stpik = false;
    auto handle = sendGoal(request);
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    const auto finished = result.get();
    ASSERT_TRUE(finished.result);
    EXPECT_EQ(finished.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(finished.result->success) << finished.result->message;
    EXPECT_EQ(disabling->load(), 3u);
    EXPECT_EQ(restoring->load(), 3u);
    EXPECT_TRUE(automaticTarget(side == 1));
    fake_->remove_on_set_parameters_callback(callback.get());
  }
}

TEST_F(SingleCartesianActionServerTest, StpikFailureRejectsPosePlanningWithoutWritingToTask)
{
  backend_active_.store(true); check_outcome_.store(CheckAction::Result::FAIL);
  for (bool immediate : {false, true}) {
    const int before = check_requests_.load();
    auto handle = sendGoal(poseGoal(immediate)); ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    EXPECT_EQ(check_requests_.load(), before + 1);
    const auto response = result.get(); ASSERT_TRUE(response.result);
    EXPECT_FALSE(response.result->success);
    EXPECT_NE(response.result->message.find("COLLISION_CLEARANCE"), std::string::npos);
    EXPECT_NE(response.result->message.find("left_joint=0.1"), std::string::npos);
    EXPECT_TRUE(automaticTarget());
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());
  }
}

TEST_F(SingleCartesianActionServerTest, StpikDefaultsToEnabledAndReceivesTheGoalTrackingTolerances)
{
  EXPECT_TRUE(PlanAction::Goal().use_stpik);
  backend_active_.store(true);
  auto request = poseGoal(true);
  request.tracking_tolerances.tip_path = {0.02, 0.02, 0.21, 0.3, 0.3, 0.3};
  request.tracking_tolerances.tip_goal = {0.02, 0.02, 0.22, 0.3, 0.3, 0.3};
  auto handle = sendGoal(request); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(check_requests_.load(), 3);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_DOUBLE_EQ(checked_goal_.path_tolerance[2], 0.21);
  EXPECT_DOUBLE_EQ(checked_goal_.goal_tolerance[2], 0.22);
}

TEST_F(SingleCartesianActionServerTest, PostureProposalIsPreviewedRecheckedAndAppliedOnce)
{
  using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
  using PrepareHandle = rclcpp_action::ServerGoalHandle<Prepare>;
  std::atomic_int plans{0}, rechecks{0}, applies{0};
  auto server = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Prepare::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }, [](std::shared_ptr<PrepareHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&](std::shared_ptr<PrepareHandle> handle) {
      const auto & request = *handle->get_goal();
      EXPECT_EQ(request.tip_frame, "left_tip");
      if (request.operation == request.PLAN) {
        EXPECT_EQ(request.preparation_id, 0u);
        ++plans;
      } else {
        EXPECT_EQ(request.preparation_id, 71u);
        EXPECT_EQ(check_requests_.load(), 1);
        if (request.operation == request.RECHECK) {++rechecks;}
        else {++applies;}
      }
      auto response = std::make_shared<Prepare::Result>();
      response->success = true;
      response->proposal.preparation_id = 71;
      response->proposal.level = "ip";
      if (request.operation == request.APPLY) {
        response->proposal.transition_motion_seconds = 0.15;
        response->proposal.transition_settle_seconds = 0.025;
      }
      handle->succeed(response);
    });
  backend_active_.store(true);
  auto request = poseGoal();
  request.optimize_initial_posture = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this](){return waiting();}));
  EXPECT_EQ(plans.load(), 1);
  EXPECT_EQ(applies.load(), 0);
  {std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_EQ(last_feedback_.proposal.preparation_id, 71u);
    EXPECT_TRUE(pose_targets_[0].empty());}
  auto executed = trigger(execute_);
  ASSERT_TRUE(executed && executed->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(finished.result->proposal.preparation_id, 71u);
  EXPECT_GT(finished.result->proposal.pre_execution_stpik_seconds, 0.0);
  EXPECT_DOUBLE_EQ(finished.result->proposal.transition_motion_seconds, 0.15);
  EXPECT_DOUBLE_EQ(finished.result->proposal.transition_settle_seconds, 0.025);
  EXPECT_EQ(applies.load(), 1);
  EXPECT_EQ(rechecks.load(), 1);
  EXPECT_EQ(check_requests_.load(), 1);
}

TEST_F(SingleCartesianActionServerTest, APostureRejectedBeforeMotionKeepsStpik)
{
  using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
  using PrepareHandle = rclcpp_action::ServerGoalHandle<Prepare>;
  std::atomic_int rechecks{0}, applies{0};
  auto server = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Prepare::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }, [](std::shared_ptr<PrepareHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&](std::shared_ptr<PrepareHandle> handle) {
      const auto & request = *handle->get_goal();
      auto response = std::make_shared<Prepare::Result>();
      if (request.operation == request.APPLY) {
        ++applies;
        response->preflight_rejected = true;
        response->message = "State changed after RECHECK";
        handle->abort(response);
        return;
      }
      if (request.operation == request.RECHECK) {++rechecks;}
      response->success = true;
      response->proposal.preparation_id = 71;
      response->proposal.level = "ip";
      response->proposal.cost = 1.0;
      handle->succeed(response);
    });
  backend_active_ = true;
  auto request = poseGoal(true);
  request.optimize_initial_posture = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(rechecks.load(), 1);
  EXPECT_EQ(applies.load(), 1);
  EXPECT_EQ(finished->proposal.level, "stpik");
  EXPECT_EQ(finished->proposal.cost, finished->proposal.baseline_cost);
}

TEST_F(SingleCartesianActionServerTest, WholeBodyNominalIsPlannedCheckedAndStreamed)
{
  using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
  using PrepareHandle = rclcpp_action::ServerGoalHandle<Prepare>;
  std::atomic_int plans{0}, rechecks{0}, applies{0}, full{0};
  const auto nominal = [](double shift) {
      std::vector<double> times{0.0, 0.5, 1.0};
      std::vector<sura_manipulation_actions::BaseCoordinates> base(3, sura_manipulation_actions::BaseCoordinates::Zero());
      std::vector<Eigen::VectorXd> joints(3, Eigen::VectorXd::Zero(2));
      for (size_t k = 0; k < 3; ++k) {base[k](0) = shift + 0.01 * k; joints[k](0) = 0.1 * k;}
      trajectory_msgs::msg::JointTrajectory joint_msg;
      trajectory_msgs::msg::MultiDOFJointTrajectory base_msg;
      std::string error;
      EXPECT_TRUE(sura_manipulation_actions::buildWholeBodyNominal(times, base, joints,
        {"left_joint", "right_joint"}, "base", joint_msg, base_msg, error)) << error;
      return std::make_pair(joint_msg, base_msg);
    };
  auto server = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Prepare::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }, [](std::shared_ptr<PrepareHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&](std::shared_ptr<PrepareHandle> handle) {
      const auto & request = *handle->get_goal();
      full += request.full_trajectory ? 1 : 0;
      if (request.operation == request.PLAN) {++plans;}
      else if (request.operation == request.RECHECK) {++rechecks;}
      else {++applies;}
      auto response = std::make_shared<Prepare::Result>();
      response->success = true;
      response->proposal.preparation_id = 72;
      response->proposal.level = "wt";
      const auto trajectory = nominal(0.002);
      response->nominal_joints = trajectory.first;
      response->nominal_base = trajectory.second;
      response->nominal_method = "stpik_rollout+sqp";
      handle->succeed(response);
    });
  std::mutex nominal_mutex;
  std::vector<sura_manipulation_actions::msg::RobotNominalReference> references;
  auto nominal_sub = fake_->create_subscription<sura_manipulation_actions::msg::RobotNominalReference>(
    ns_ + "/task_priority/tasks/robot_nominal/reference", rclcpp::QoS(10),
    [&](sura_manipulation_actions::msg::RobotNominalReference::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(nominal_mutex); references.push_back(*msg);
    });
  backend_active_.store(true);
  auto request = poseGoal();
  request.optimize_trajectory_nominal = true;
  request.optimize_initial_posture = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this](){return waiting();}));
  EXPECT_EQ(plans.load(), 1);
  auto executed = trigger(execute_);
  ASSERT_TRUE(executed && executed->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_EQ(applies.load(), 1);
  EXPECT_EQ(rechecks.load(), 1);
  EXPECT_EQ(full.load(), 3);
  // The same nominal is approved at preflight and streamed after APPLY.
  ASSERT_EQ(finished.result->base_trajectory.points.size(), 3u);
  EXPECT_NEAR(finished.result->base_trajectory.points.front().transforms.front().translation.x, 0.002, 1e-12);
  {std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(checked_goal_.nominal_joints.points.empty());
    EXPECT_TRUE(checked_goal_.planning_only);}
  ASSERT_TRUE(waitUntil([&]() {std::lock_guard<std::mutex> lock(nominal_mutex); return references.size() >= 3;}));
  std::lock_guard<std::mutex> lock(nominal_mutex);
  EXPECT_EQ(references.front().header.frame_id, "base");
  EXPECT_EQ(references.front().joint_names, (std::vector<std::string>{"left_joint", "right_joint"}));
  // The stream ends at rest.
  EXPECT_DOUBLE_EQ(references.back().velocities.at(0), 0.0);
}

class PredictivePoseExecution : public SingleCartesianActionServerTest
{
protected:
  void runPredictiveGoal(bool reject)
  {
    using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
    using ServerHandle = rclcpp_action::ServerGoalHandle<Prepare>;
    reject_local_ = reject;
    std::atomic_size_t base_knots{0};
    std::atomic_bool explored_paths_received{false};
    std::atomic_bool predicted_pose_received{false};
    const auto path_qos = rclcpp::QoS(1).transient_local();
    auto predicted_path = fake_->create_subscription<nav_msgs::msg::Path>(
      ns_ + "/manipulation/local_predicted_path", path_qos,
      [&](nav_msgs::msg::Path::ConstSharedPtr path) {
        predicted_pose_received = path->header.frame_id == "base" &&
          path->poses.size() == 1 && path->poses.front().pose.position.y == 0.123;
      });
    using Marker = visualization_msgs::msg::Marker;
    auto explored_paths = fake_->create_subscription<visualization_msgs::msg::MarkerArray>(
      ns_ + "/manipulation/local_path", path_qos,
      [&](visualization_msgs::msg::MarkerArray::ConstSharedPtr message) {
        const auto & markers = message->markers;
        if (markers.size() != 3) {return;}
        explored_paths_received = markers[0].action == Marker::DELETEALL &&
          markers[1].header.frame_id == "base" && markers[1].type == Marker::LINE_STRIP &&
          markers[2].type == Marker::LINE_STRIP && markers[1].points.size() == 2 &&
          markers[2].points.size() == 2 && markers[1].points.back().y == 0.25 &&
          markers[2].points.back().y == -0.25;
      });
    auto base_path = fake_->create_subscription<nav_msgs::msg::Path>(
      ns_ + "/manipulation/local_base_path", path_qos,
      [&](nav_msgs::msg::Path::ConstSharedPtr path) {base_knots = path->poses.size();});
    auto prepare = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
      [](const auto &, auto){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto){return rclcpp_action::CancelResponse::ACCEPT;},
      [](std::shared_ptr<ServerHandle> h) {
        auto result = std::make_shared<Prepare::Result>();
        result->success = true; result->proposal.preparation_id = 1;
        result->proposal.level = "wt";
        result->nominal_progress = {0.0,1.0};
        std::string error;
        using namespace sura_manipulation_actions;
        EXPECT_TRUE(buildWholeBodyNominal({0.0,0.30}, {BaseCoordinates::Zero(),BaseCoordinates::Zero()},
          {Eigen::Vector2d::Zero(),Eigen::Vector2d::Zero()},{"left_joint","right_joint"},"base",
          result->nominal_joints,result->nominal_base,error));
        h->succeed(result);
      });
    auto sub = fake_->create_subscription<sura_manipulation_actions::msg::RobotNominalReference>(
      ns_ + "/task_priority/tasks/robot_nominal/reference",10,[](sura_manipulation_actions::msg::RobotNominalReference::ConstSharedPtr) {});
    backend_active_.store(true);
    auto request = poseGoal(true);
    request.optimize_trajectory_nominal = true;
    request.use_predictive_local_planner = true;
    auto handle = sendGoal(request);
    ASSERT_TRUE(handle);
    auto future = client_->async_get_result(handle);
    ASSERT_EQ(future.wait_for(std::chrono::seconds(8)), std::future_status::ready);
    auto result = future.get().result;
    ASSERT_TRUE(result);
    EXPECT_GT(local_requests_.load(),0);
    EXPECT_EQ(result->success,!reject) << result->message;
    EXPECT_TRUE(waitUntil([&] {
      std::lock_guard<std::mutex> lock(observation_mutex_);
      return std::any_of(diagnostic_feedback_.begin(), diagnostic_feedback_.end(), [&](const auto & message) {
        return message.find("\"e_g_norm\":0.25") != std::string::npos &&
          message.find(reject ? "\"selected_strategy\":null" : "\"selected_strategy\":\"nominal\"") != std::string::npos &&
          message.find(reject ? "\"outcome\":1" : "\"outcome\":0") != std::string::npos;
      });
    }));
    EXPECT_TRUE(waitUntil([&] {return explored_paths_received.load();}));
    if (reject) {
      EXPECT_EQ(base_knots.load(), 0u);
      EXPECT_FALSE(predicted_pose_received);
    } else {
      EXPECT_TRUE(waitUntil([&] {return base_knots == 2 && predicted_pose_received;}));
    }
    if (reject) {
      EXPECT_NE(result->message.find("No sustained local recovery"), std::string::npos);
    }
    EXPECT_EQ(backend_requests_.load(),0);
  }
};
TEST_F(PredictivePoseExecution, StreamsValidatedSegment) {runPredictiveGoal(false);}
TEST_F(PredictivePoseExecution, ReportsNoContinuation) {runPredictiveGoal(true);}

TEST_F(SingleCartesianActionServerTest, PredictiveGoalRequiresWholeBodyNominal)
{
  auto request = poseGoal();
  request.use_predictive_local_planner = true;
  EXPECT_FALSE(sendGoal(request));
}

TEST_F(SingleCartesianActionServerTest, WholeBodyNominalRequiresPoseAndStpik)
{
  auto request = poseGoal();
  request.optimize_trajectory_nominal = true;
  request.use_stpik = false;
  auto handle = sendGoal(request);
  EXPECT_FALSE(handle);
}

TEST_F(SingleCartesianActionServerTest, AValidatedPostureCanReplaceARejectedPoseBaseline)
{
  using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
  using Handle = rclcpp_action::ServerGoalHandle<Prepare>;
  auto server = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Prepare::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }, [](std::shared_ptr<Handle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [](std::shared_ptr<Handle> handle) {
      const auto & goal = *handle->get_goal();
      if (goal.operation == goal.PLAN) {
        EXPECT_TRUE(goal.baseline_failed);
        EXPECT_EQ(goal.baseline_validation_id, 0u);
      }
      auto response = std::make_shared<Prepare::Result>();
      response->success = true;
      response->proposal.preparation_id = 71;
      response->proposal.level = "ip";
      response->proposal.cost = 1.0;
      response->proposal.baseline_cost = std::numeric_limits<double>::infinity();
      handle->succeed(response);
    });
  backend_active_ = true;
  check_outcome_ = CheckAction::Result::FAIL;
  auto request = poseGoal(true);
  request.optimize_initial_posture = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get().result;
  ASSERT_TRUE(finished && finished->success) << (finished ? finished->message : "");
  EXPECT_EQ(finished->proposal.level, "ip");
  EXPECT_FALSE(finished->proposal.baseline_feasible);
  EXPECT_TRUE(std::isinf(finished->proposal.baseline_cost));
  EXPECT_EQ(check_requests_.load(), 1);
}

TEST_F(SingleCartesianActionServerTest, FailedPosturePreparationKeepsTheStpikPlan)
{
  using Prepare = sura_manipulation_actions::action::PrepareCartesianPosture;
  using Handle = rclcpp_action::ServerGoalHandle<Prepare>;
  auto server = rclcpp_action::create_server<Prepare>(fake_, ns_ + "/task_priority/prepare_cartesian_posture",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Prepare::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }, [](std::shared_ptr<Handle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [](std::shared_ptr<Handle> handle) {
      auto response = std::make_shared<Prepare::Result>();
      response->message = "Posture budget exhausted";
      handle->abort(response);
    });
  backend_active_.store(true);
  auto request = poseGoal(true);
  request.optimize_trajectory_nominal = true;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto response = result.get().result;
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success) << response->message;
  EXPECT_EQ(response->proposal.level, "stpik");
  EXPECT_EQ(response->proposal.kept_reason, "No lower-cost posture or nominal passed validation within the budget");
  EXPECT_EQ(response->proposal.cost, response->proposal.baseline_cost);
  EXPECT_TRUE(response->joint_trajectory.points.empty());
}

TEST_F(SingleCartesianActionServerTest, PoseCanSkipStpikForImmediateAndPendingExecutionWithoutAChecker)
{
  backend_active_.store(true); checker_.reset();
  for (bool immediate : {false, true}) {
    auto request = poseGoal(immediate); request.use_stpik = false;
    auto handle = sendGoal(request); ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    if (!immediate) {
      ASSERT_TRUE(waitUntil([this]() {return waiting("use_stpik=false");}));
      auto executed = trigger(execute_); ASSERT_TRUE(executed); ASSERT_TRUE(executed->success);
    }
    ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    EXPECT_TRUE(result.get().result->success);
  }
  EXPECT_EQ(check_requests_.load(), 0);
  EXPECT_EQ(backend_requests_.load(), 0); EXPECT_EQ(switch_requests_.load(), 0);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_FALSE(pose_targets_[0].empty()); EXPECT_FALSE(pose_feedforwards_[0].empty());
}

TEST_F(SingleCartesianActionServerTest, StalledReasonAndSimulatedErrorArePublishedInActionFeedback)
{
  backend_active_.store(true); check_outcome_.store(CheckAction::Result::FAIL); stalled_check_.store(true);
  auto handle = sendGoal(poseGoal(true)); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto response = result.get(); EXPECT_FALSE(response.result->success);
  EXPECT_NE(response.result->message.find("stalled=position"), std::string::npos);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_); return stage_ == "stpik_failed";
  }));
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_NE(last_feedback_.message.find("orientation_stalled=false"), std::string::npos);
  EXPECT_NE(last_feedback_.message.find("measured_delta_m=0"), std::string::npos);
  EXPECT_DOUBLE_EQ(last_feedback_.tip_error[2], 0.00124);
  EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());
}

TEST_F(SingleCartesianActionServerTest, DisablingStpikPreservesExecutionTrackingChecks)
{
  backend_active_.store(true); checker_.reset(); pose_tracks_.store(false);
  auto request = poseGoal(true); request.use_stpik = false;
  request.target_pose.pose.position.x = -0.8;
  request.tracking_tolerances.tip_path = std::vector<double>(6, 0.002);
  auto handle = sendGoal(request); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto response = result.get();
  EXPECT_FALSE(response.result->success);
  EXPECT_NE(response.result->message.find("Cartesian pose path tracking tolerance violated"), std::string::npos);
  EXPECT_EQ(check_requests_.load(), 0);
  EXPECT_TRUE(automaticTarget());
}

TEST_F(SingleCartesianActionServerTest, StpikUnavailableRetainsThePlanAndRetryChecksAgain)
{
  backend_active_.store(true);
  auto handle = sendGoal(poseGoal()); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  check_outcome_.store(CheckAction::Result::UNAVAILABLE);
  auto first = trigger(execute_); ASSERT_TRUE(first && first->success);
  ASSERT_TRUE(waitUntil([this]() {return waiting("CHECK_UNAVAILABLE");}));
  EXPECT_NE(result.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_TRUE(automaticTarget());
  {std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());}
  check_outcome_.store(CheckAction::Result::SUCCESS);
  auto executed = trigger(execute_); ASSERT_TRUE(executed); ASSERT_TRUE(executed->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(check_requests_.load(), 4);  // Baseline, failed attempt, simulation and freshness token.
}

TEST_F(SingleCartesianActionServerTest, StaleStpikTokenBlocksReferencesAndParameterChanges)
{
  backend_active_.store(true); stale_check_.store(true);
  auto handle = sendGoal(poseGoal(true)); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("CHECK_UNAVAILABLE");}));
  EXPECT_EQ(check_requests_.load(), 3); EXPECT_TRUE(automaticTarget());
  {std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());}
  auto canceled = trigger(cancel_); ASSERT_TRUE(canceled);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
}

TEST_F(SingleCartesianActionServerTest, MissingStpikServerRetainsThePlanWithoutTaskWrites)
{
  backend_active_.store(true);
  auto handle = sendGoal(poseGoal()); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  checker_.reset();
  auto executed = trigger(execute_); ASSERT_TRUE(executed && executed->success);
  ASSERT_TRUE(waitUntil([this]() {return waiting("plan retained");}));
  EXPECT_NE(result.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  EXPECT_EQ(check_requests_.load(), 1); EXPECT_TRUE(automaticTarget());
  {std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());}
  auto canceled = trigger(cancel_); ASSERT_TRUE(canceled);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
}

TEST_F(SingleCartesianActionServerTest, CancelDuringStpikCancelsTheCheckerAndPublishesNoMotionReferences)
{
  backend_active_.store(true); hold_check_.store(true);
  auto handle = sendGoal(poseGoal(true)); ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return check_requests_.load() == 1;}));
  EXPECT_TRUE(automaticTarget());
  auto canceled = trigger(cancel_); ASSERT_TRUE(canceled);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(result.get().result->success);
  ASSERT_TRUE(waitUntil([this]() {return check_cancels_.load() > 0;}));
  EXPECT_TRUE(automaticTarget());
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(pose_targets_[0].empty()); EXPECT_TRUE(pose_feedforwards_[0].empty());
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionPreservesInitiallyDisabledAutomaticTarget)
{
  backend_active_.store(true);
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter(
    "tasks.right_pose.auto_update_target_pose", false)).successful);
  auto handle = sendGoal(poseGoal(true, true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_FALSE(automaticTarget(true));
  EXPECT_TRUE(automaticTarget());
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, CancelingPoseExecutionHoldsMeasuredPoseAndRestoresTask)
{
  backend_active_.store(true);
  pose_tracks_.store(false);
  auto request = poseGoal(true);
  request.target_pose.pose.position.x = -0.8;
  request.tracking_tolerances.tip_path = std::vector<double>(6, 0.5);
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !pose_targets_[0].empty() && pose_targets_[0].back().pose.position.x > -0.995;
  }));
  EXPECT_FALSE(automaticTarget());
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_TRUE(automaticTarget());
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !pose_targets_[0].empty() && pose_targets_[0].back().pose == measured_poses_[0] &&
           !pose_feedforwards_[0].empty() && zeroTwist(pose_feedforwards_[0].back().twist);
  }));
  EXPECT_EQ(backend_requests_.load(), 0);
  EXPECT_EQ(backend_cancels_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionRetainsPendingPlanWhenTaskFrameDoesNotMatch)
{
  backend_active_.store(true);
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter(
    "tasks.left_pose.frame_id", "wrong_controlled_frame")).successful);
  auto handle = sendGoal(poseGoal(true));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("frame");}));
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
  EXPECT_TRUE(automaticTarget());
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty());
  }
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter("tasks.left_pose.frame_id", "left_tip")).successful);
  auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success) << executed->message;
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  EXPECT_TRUE(automaticTarget());
  EXPECT_EQ(backend_requests_.load(), 0);
}

// With use_offset on the pose task, the pose path starts at the tip (tool pose * offset) and ends at the
// target, which is then a tip pose.
TEST_F(SingleCartesianActionServerTest, PosePlanStartsAtTheTipWhenThePoseTaskUsesAnOffset)
{
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter("tasks.left_pose.use_offset", true)).successful);
  auto offset_publisher = fake_->create_publisher<geometry_msgs::msg::PoseStamped>(
    ns_ + "/task_priority/tasks/left_pose/offset", rclcpp::QoS(1).reliable());
  auto offset_timer = fake_->create_wall_timer(std::chrono::milliseconds(20), [offset_publisher]() {
    geometry_msgs::msg::PoseStamped offset;
    offset.header.frame_id = "left_tip";
    offset.pose.position.z = 0.2;
    offset.pose.orientation.w = 1.0;
    offset_publisher->publish(offset);
  });
  auto handle = sendGoal(poseGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  const auto & path = finished.result->desired_path;
  ASSERT_GE(path.poses.size(), 2u);
  double tool_z = 0.0;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    tool_z = measured_poses_[0].position.z;
  }
  EXPECT_NEAR(path.poses.front().pose.position.x, -1.0, 1e-9);
  EXPECT_NEAR(path.poses.front().pose.position.z, tool_z + 0.2, 1e-9);  // tip, not tool
  EXPECT_NEAR(path.poses.back().pose.position.x, -0.99, 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.z, 0.0, 1e-9);            // the target as given
  offset_timer->cancel();
}

TEST_F(SingleCartesianActionServerTest, PosePlanFailsWithoutAnOffsetWhenThePoseTaskUsesOne)
{
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter("tasks.left_pose.use_offset", true)).successful);
  auto handle = sendGoal(poseGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(8)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("No tip offset received"), std::string::npos)
    << finished.result->message;
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_TRUE(pose_targets_[0].empty());
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionRefusesWhenUseOffsetChangedSincePlanning)
{
  backend_active_.store(true);
  auto handle = sendGoal(poseGoal());
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter("tasks.left_pose.use_offset", true)).successful);
  auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  ASSERT_TRUE(waitUntil([this]() {return waiting("use_offset");}));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_TRUE(pose_targets_[0].empty());
  }
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(result.wait_for(std::chrono::seconds(2)), std::future_status::ready);
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionIgnoresMaskedOrientationForBothArms)
{
  backend_active_.store(true);
  pose_tracks_.store(false);
  for (const bool right : {false, true}) {
    SCOPED_TRACE(right);
    const std::string name = right ? "tasks.right_pose.activation" : "tasks.left_pose.activation";
    ASSERT_TRUE(fake_->set_parameter(rclcpp::Parameter(name,
      std::vector<int64_t>{1,1,1,0,0,0})).successful);
    auto request = poseGoal(true, right);
    request.use_stpik = false;
    request.target_pose.pose.position.x = right ? 1.0 : -1.0;
    request.target_pose.pose.orientation.z = std::sin(0.1);
    request.target_pose.pose.orientation.w = std::cos(0.1);
    request.tracking_tolerances.tip_path = {0.001,0.001,0.001,0.001,0.001,0.001};
    request.tracking_tolerances.tip_goal = request.tracking_tolerances.tip_path;
    auto handle = sendGoal(request);
    ASSERT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    const auto finished = result.get();
    ASSERT_TRUE(finished.result);
    EXPECT_TRUE(finished.result->success) << finished.result->message;
    EXPECT_TRUE(automaticTarget(right));
  }
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionAbortsOnCartesianTrackingErrorAndRestoresTask)
{
  backend_active_.store(true);
  pose_tracks_.store(false);
  auto request = poseGoal(true);
  request.target_pose.pose.position.x = -0.8;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("tracking tolerance"), std::string::npos);
  EXPECT_TRUE(automaticTarget());
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !pose_targets_[0].empty() && pose_targets_[0].back().pose == measured_poses_[0] &&
           !pose_feedforwards_[0].empty() && zeroTwist(pose_feedforwards_[0].back().twist);
  }));
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, PoseExecutionPausesWithRosTimeAndCanStillBeCanceled)
{
  backend_active_.store(true);
  const auto initial_ns = fake_->now().nanoseconds();
  ASSERT_TRUE(overrideClock(fake_->get_clock(), initial_ns));
  ASSERT_TRUE(overrideClock(server_->get_clock(), initial_ns));
  auto request = poseGoal(true);
  request.target_pose.pose.position.x = -0.8;
  request.tracking_tolerances.tip_path = std::vector<double>(6, 0.5);
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return !automaticTarget();}));
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return pose_targets_[0].size() >= 3;
  }));
  // Jump into the path, then leave ROS time frozen while wall callbacks run.
  ASSERT_TRUE(overrideClock(fake_->get_clock(), initial_ns + 200000000LL));
  ASSERT_TRUE(overrideClock(server_->get_clock(), initial_ns + 200000000LL));
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return !pose_targets_[0].empty() && pose_targets_[0].back().pose.position.x > -0.999 &&
           !pose_feedforwards_[0].empty() && zeroTwist(pose_feedforwards_[0].back().twist) &&
           pose_feedforwards_[0].back().header.stamp == pose_targets_[0].back().header.stamp;
  }));
  geometry_msgs::msg::Pose frozen;
  std::size_t before, before_feedforward;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    frozen = pose_targets_[0].back().pose;
    before = pose_targets_[0].size();
    before_feedforward = pose_feedforwards_[0].size();
  }
  ASSERT_TRUE(waitUntil([this, before, before_feedforward]() {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return pose_targets_[0].size() >= before + 10 &&
           pose_feedforwards_[0].size() >= before_feedforward + 10;
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    for (std::size_t i = before; i < pose_targets_[0].size(); ++i) {
      EXPECT_EQ(pose_targets_[0][i].pose, frozen);
    }
    for (std::size_t i = before_feedforward; i < pose_feedforwards_[0].size(); ++i) {
      EXPECT_TRUE(zeroTwist(pose_feedforwards_[0][i].twist));
    }
  }
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
  EXPECT_FALSE(automaticTarget());
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(automaticTarget());
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, SelectedControllerReceivesOnlyLeftTrajectory)
{
  backend_active_.store(true);
  auto request = goal(true, false, "controller");
  request.velocity_scaling = request.acceleration_scaling = 0.5;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(result.get().result->success);
  EXPECT_EQ(backend_requests_.load(), 1);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(endpoint_, ns_ + "/left/follow_joint_trajectory");
  EXPECT_EQ(dispatched_.joint_names, (std::vector<std::string>{"left_joint"}));
  EXPECT_GT(dispatched_.header.stamp.sec, 0);
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, SelectedTaskReceivesRightArmAndFixedBaseWithCommonFutureStart)
{
  backend_active_.store(true);
  auto handle = sendGoal(goal(false, true, "task"));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  auto executed = trigger(execute_);
  ASSERT_TRUE(executed);
  EXPECT_TRUE(executed->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(result.get().result->success);
  EXPECT_EQ(backend_requests_.load(), 1);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(endpoint_, ns_ + "/follow_cartesian_trajectory");
  EXPECT_EQ(dispatched_.joint_names, (std::vector<std::string>{"right_joint"}));
  EXPECT_GT(dispatched_.header.stamp.sec, 0);
  EXPECT_EQ(coordinated_goal_.base_trajectory.header.stamp, dispatched_.header.stamp);
  EXPECT_EQ(coordinated_goal_.available_dofs, (std::vector<bool>{false, false, false, false, false, false, true}));
  EXPECT_EQ(coordinated_goal_.arm, "B");
  EXPECT_EQ(coordinated_goal_.tip_frame, "right_tip");
  EXPECT_EQ(coordinated_goal_.target_pose.header.frame_id, "base");
  EXPECT_EQ(coordinated_goal_.base_trajectory.header.frame_id, "base");
  ASSERT_EQ(coordinated_goal_.base_trajectory.points.size(), dispatched_.points.size());
  for (std::size_t i = 0; i < dispatched_.points.size(); ++i) {
    EXPECT_EQ(coordinated_goal_.base_trajectory.points[i].time_from_start, dispatched_.points[i].time_from_start);
    ASSERT_EQ(coordinated_goal_.base_trajectory.points[i].transforms.size(), 1u);
    EXPECT_DOUBLE_EQ(coordinated_goal_.base_trajectory.points[i].transforms[0].translation.x, 0.0);
  }
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, DisabledTaskRetainsPlanUntilManualRetry)
{
  backend_active_.store(true);
  task_enabled_.store(false);
  auto handle = sendGoal(goal(true, true, "task"));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting("plan retained");}));
  EXPECT_EQ(backend_requests_.load(), 1);
  task_enabled_.store(true);
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
  EXPECT_EQ(backend_requests_.load(), 1);
  auto retry = trigger(execute_);
  ASSERT_TRUE(retry);
  EXPECT_TRUE(retry->success);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(backend_requests_.load(), 2);
}

TEST_F(SingleCartesianActionServerTest, RejectsUnknownBackendAndObsoleteStart)
{
  auto invalid = client_->async_send_goal(goal(false, true, "unknown"));
  ASSERT_EQ(invalid.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_FALSE(invalid.get());
  backend_active_.store(true);
  auto handle = sendGoal(goal(false, true, "controller"));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  right_position_.store(0.02);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  ASSERT_TRUE(trigger(execute_));
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("Plan obsolete"), std::string::npos);
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, JointOrderMetadataIsReadableAndImmutable)
{
  auto parameters = fake_->create_client<rcl_interfaces::srv::GetParameters>(
    "/" + server_name_ + "/get_parameters");
  ASSERT_TRUE(parameters->wait_for_service(std::chrono::seconds(1)));
  auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names = {"arms.A.joint_names", "arms.B.joint_names"};
  auto future = parameters->async_send_request(request);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto response = future.get();
  ASSERT_EQ(response->values.size(), 2u);
  EXPECT_EQ(response->values[0].string_array_value, (std::vector<std::string>{"left_joint"}));
  EXPECT_EQ(response->values[1].string_array_value, (std::vector<std::string>{"right_joint"}));
  EXPECT_FALSE(server_->set_parameter(rclcpp::Parameter(
    "arms.A.joint_names", std::vector<std::string>{"wrong_joint"})).successful);
}

TEST_F(SingleCartesianActionServerTest, RejectsWrongMaskLengthsAndUnavailableBase)
{
  for (const std::size_t count : {1u, 6u, 8u}) {
    auto request = goal();
    request.available_dofs.assign(count, false);
    auto sent = client_->async_send_goal(request);
    ASSERT_EQ(sent.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_FALSE(sent.get()) << "Accepted a mask with " << count << " entries";
  }
  for (const auto & backend : {"controller", "task", ""}) {
    auto request = goal(false, false, backend);
    request.available_dofs = {true, false, false, false, false, false, true};
    auto sent = client_->async_send_goal(request);
    ASSERT_EQ(sent.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_FALSE(sent.get()) << "Fixed-root model accepted base planning with " << backend;
  }
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, LockedArmCannotReachDifferentTarget)
{
  auto request = goal();
  request.available_dofs = {false, false, false, false, false, false, false};
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(finished.result->success);
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, RejectsInvalidBaseBoundsAndDynamicLimits)
{
  std::vector<PlanAction::Goal> invalid;
  invalid.push_back(goal()); invalid.back().base_limits.lower_limits = std::vector<double>(6, -1.0);
  invalid.push_back(goal()); invalid.back().base_limits.lower_limits = {-1.0};
  invalid.back().base_limits.upper_limits = {1.0};
  invalid.push_back(goal()); invalid.back().base_limits.lower_limits = std::vector<double>(6, -1.0);
  invalid.back().base_limits.upper_limits = std::vector<double>(6, 1.0);
  invalid.back().base_limits.lower_limits[2] = 2.0;
  invalid.push_back(goal()); invalid.back().base_limits.lower_limits = std::vector<double>(6, -1.0);
  invalid.back().base_limits.upper_limits = std::vector<double>(6, 1.0);
  invalid.back().base_limits.upper_limits[4] = std::numeric_limits<double>::infinity();
  invalid.push_back(goal()); invalid.back().base_limits.max_velocity = {0.2};
  invalid.push_back(goal()); invalid.back().base_limits.max_velocity = std::vector<double>(6, 0.2);
  invalid.back().base_limits.max_velocity[0] = 0.0;
  invalid.push_back(goal()); invalid.back().base_limits.max_acceleration = std::vector<double>(6, 0.2);
  invalid.back().base_limits.max_acceleration[3] = std::numeric_limits<double>::quiet_NaN();
  for (const auto & request : invalid) {
    auto sent = client_->async_send_goal(request);
    ASSERT_EQ(sent.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_FALSE(sent.get());
  }
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, RejectsInvalidTrackingToleranceDimensionsAndValues)
{
  std::vector<PlanAction::Goal> invalid;
  invalid.push_back(goal()); invalid.back().tracking_tolerances.base_path = {0.05};
  invalid.push_back(goal()); invalid.back().tracking_tolerances.joint_goal = {0.05, 0.05};
  invalid.push_back(goal()); invalid.back().tracking_tolerances.tip_goal = std::vector<double>(6, 0.03);
  invalid.back().tracking_tolerances.tip_goal[2] = -0.01;
  invalid.push_back(goal()); invalid.back().tracking_tolerances.base_goal = std::vector<double>(6, 0.05);
  invalid.back().tracking_tolerances.base_goal[0] = std::numeric_limits<double>::quiet_NaN();
  invalid.push_back(goal()); invalid.back().tracking_tolerances.goal_time_tolerance.sec = -1;
  invalid.push_back(goal()); invalid.back().tracking_tolerances.goal_time_tolerance.nanosec = 1000000000U;
  for (const auto & request : invalid) {
    auto sent = client_->async_send_goal(request);
    ASSERT_EQ(sent.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_FALSE(sent.get());
  }
}

TEST_F(SingleCartesianActionServerTest, MissingTargetTfAbortsAcceptedGoalWithoutDispatch)
{
  auto request = goal();
  request.target_pose.header.frame_id = "missing_target_frame_" + suffix_;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);  // Frames are resolved asynchronously after goal admission.
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("frames"), std::string::npos);
  EXPECT_EQ(backend_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, ArbitraryTargetFrameIsTransformedAndFrozenBeforeExecution)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "base";
  transform.child_frame_id = "target_reference_" + suffix_;
  transform.transform.translation.x = 1.0;
  transform.transform.translation.y = 2.0;
  transform.transform.rotation.z = std::sqrt(0.5);
  transform.transform.rotation.w = std::sqrt(0.5);
  tf_broadcaster_->sendTransform(transform);
  // A local TF listener confirms that the retained transform has been delivered.
  tf2_ros::Buffer buffer(fake_->get_clock());
  tf2_ros::TransformListener listener(buffer, fake_, false);
  ASSERT_TRUE(waitUntil([&]() {
    return buffer.canTransform("base", transform.child_frame_id, tf2::TimePointZero);
  }));
  auto request = goal(false, false, "task");
  request.target_pose.header.frame_id = transform.child_frame_id;
  request.target_pose.pose.position.x = -2.0;
  request.target_pose.pose.position.y = 1.99;
  request.target_pose.pose.orientation.z = -std::sqrt(0.5);
  request.target_pose.pose.orientation.w = std::sqrt(0.5);
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {return waiting();}));
  transform.transform.translation.x = 3.0;
  tf_broadcaster_->sendTransform(transform);
  backend_active_.store(true);
  ASSERT_TRUE(trigger(execute_));
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_TRUE(finished.result->success) << finished.result->message;
  ASSERT_FALSE(finished.result->path.poses.empty());
  EXPECT_EQ(finished.result->path.header.frame_id, "base");
  EXPECT_NEAR(finished.result->path.poses.back().pose.position.x, -0.99, 1e-6);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_NEAR(coordinated_goal_.target_pose.pose.position.x, -0.99, 1e-12);
  EXPECT_NEAR(coordinated_goal_.target_pose.pose.position.y, 0.0, 1e-12);
  EXPECT_NEAR(coordinated_goal_.target_pose.pose.orientation.w, 1.0, 1e-12);
  EXPECT_NEAR(coordinated_goal_.tolerance_reference_pose.pose.orientation.z, std::sqrt(0.5), 1e-12);
}

TEST_F(SingleCartesianActionServerTest, CoordinatedExecutionForwardsToleranceAndLimitOverrides)
{
  backend_active_.store(true);
  auto request = goal(true, false, "task");
  request.base_limits.max_velocity = std::vector<double>(6, 0.12);
  request.base_limits.max_acceleration = std::vector<double>(6, 0.18);
  request.tracking_tolerances.base_path = std::vector<double>(6, 0.08);
  request.tracking_tolerances.joint_goal = {0.015};
  request.tracking_tolerances.tip_goal = std::vector<double>(6, 0.02);
  request.tracking_tolerances.goal_time_tolerance.sec = 1;
  request.tracking_tolerances.goal_time_tolerance.nanosec = 250000000U;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(result.get().result->success);
  std::lock_guard<std::mutex> lock(observation_mutex_);
  EXPECT_EQ(coordinated_goal_.base_limits.max_velocity, request.base_limits.max_velocity);
  EXPECT_EQ(coordinated_goal_.base_limits.max_acceleration, request.base_limits.max_acceleration);
  EXPECT_EQ(coordinated_goal_.tracking_tolerances.base_path, request.tracking_tolerances.base_path);
  EXPECT_EQ(coordinated_goal_.tracking_tolerances.joint_goal, request.tracking_tolerances.joint_goal);
  EXPECT_EQ(coordinated_goal_.tracking_tolerances.tip_goal, request.tracking_tolerances.tip_goal);
  EXPECT_EQ(coordinated_goal_.tracking_tolerances.goal_time_tolerance,
    request.tracking_tolerances.goal_time_tolerance);
}

TEST_F(SingleCartesianActionServerTest, CancelingCoordinatedExecutionCancelsBackendAndForwardsErrors)
{
  backend_active_.store(true); hold_coordinated_.store(true);
  auto handle = sendGoal(goal(true, false, "task"));
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_TRUE(waitUntil([this]() {
    std::lock_guard<std::mutex> lock(observation_mutex_); return stage_ == "tracking";
  }));
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    EXPECT_DOUBLE_EQ(last_feedback_.base_error[0], 0.01);
    ASSERT_EQ(last_feedback_.joint_error.size(), 1u);
    EXPECT_DOUBLE_EQ(last_feedback_.joint_error[0], 0.02);
    EXPECT_DOUBLE_EQ(last_feedback_.tip_error[1], 0.03);
  }
  auto canceled = client_->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto finished = result.get();
  EXPECT_EQ(finished.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(finished.result->success);
  EXPECT_TRUE(waitUntil([this]() {return backend_cancels_.load() > 0;}));
  EXPECT_EQ(switch_requests_.load(), 0);
}

TEST_F(SingleCartesianActionServerTest, ControllerSuccessRequiresMeasuredToolTracking)
{
  backend_active_.store(true); controller_tracks_.store(false);
  auto request = goal(true, false, "controller");
  // The fixture commands 10 mm of travel. Make a stationary tool fail the tracking check.
  request.tracking_tolerances.tip_goal = std::vector<double>(6, 0.001);
  request.velocity_scaling = request.acceleration_scaling = 0.5;
  auto handle = sendGoal(request);
  ASSERT_TRUE(handle);
  auto result = client_->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  const auto finished = result.get();
  ASSERT_TRUE(finished.result);
  EXPECT_FALSE(finished.result->success);
  EXPECT_NE(finished.result->message.find("tolerance"), std::string::npos);
}

}  // namespace
}  // namespace sura_manipulation_actions

