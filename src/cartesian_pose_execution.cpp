#include "sura_manipulation_actions/plan_cartesian_trajectory_action_server.hpp"
#include "sura_manipulation_actions/cartesian_tracking.hpp"
#include "controller_action_request.hpp"
#include "predictive_pose_messages.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <thread>
#include <sstream>

#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"

namespace sura_manipulation_actions
{
namespace
{
using GetParameters = rcl_interfaces::srv::GetParameters;
using SetParameters = rcl_interfaces::srv::SetParametersAtomically;
using PoseError = Eigen::Matrix<double, 6, 1>;

template<class Goal, class Plan>
void setTrackingGoal(Goal & goal, const Plan & pending, const std::string & frame, const std::string & task_id)
{
  goal.trajectory = pending.pose_path.descriptor(frame);
  goal.task_id = task_id;
  goal.tip_frame = pending.arm.tip_frame;
  const Eigen::Quaterniond tolerance(pending.goal.world_from_tolerance.rotation());
  goal.tolerance_orientation.x = tolerance.x(); goal.tolerance_orientation.y = tolerance.y();
  goal.tolerance_orientation.z = tolerance.z(); goal.tolerance_orientation.w = tolerance.w();
  std::copy_n(pending.tracking_tolerances.tip_path.begin(), 6, goal.path_tolerance.begin());
  std::copy_n(pending.tracking_tolerances.tip_goal.begin(), 6, goal.goal_tolerance.begin());
  goal.goal_time_tolerance = rclcpp::Duration(pending.tracking_tolerances.goal_time_tolerance).seconds();
}

template<class Service>
typename Service::Response::SharedPtr request(
  const typename rclcpp::Client<Service>::SharedPtr & client,
  const typename Service::Request::SharedPtr & input, double timeout,
  std::string & error, const std::function<bool()> & canceled = {})
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (!client->service_is_ready()) {
    if (!rclcpp::ok() || (canceled && canceled())) {error = "Pose task preparation canceled"; return {};}
    if (std::chrono::steady_clock::now() >= deadline) {
      error = "Pose task parameter service unavailable: " + std::string(client->get_service_name()); return {};
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  auto future = client->async_send_request(input);
  while (future.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    if (!rclcpp::ok() || (canceled && canceled()) || std::chrono::steady_clock::now() >= deadline) {
      client->remove_pending_request(future);
      error = "Pose task parameter request interrupted or timed out: " + std::string(client->get_service_name());
      return {};
    }
  }
  return future.get();
}

bool setAutoUpdate(
  const rclcpp::Client<SetParameters>::SharedPtr & client,
  const std::string & name, bool enabled, double timeout, std::string & error)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  do {
    auto input = std::make_shared<SetParameters::Request>();
    input->parameters.push_back(rclcpp::Parameter(name, enabled).to_parameter_msg());
    const double remaining = std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count();
    const auto response = request<SetParameters>(client, input, std::max(0.0, remaining), error);
    if (!response) {return false;}
    if (response->result.successful) {return true;}
    error = response->result.reason;
    // Both hosts can briefly reject parameters while updating tasks.
    const bool busy = error.find("retry the parameter change") != std::string::npos ||
      error.find("retry the parameter update") != std::string::npos;
    if (!busy) {return false;}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

PoseError poseError(
  const Eigen::Isometry3d & desired, const Eigen::Isometry3d & measured,
  const Eigen::Matrix3d & reference, const PoseError & activation = PoseError::Ones())
{
  return cartesianTrackingError(desired, measured, reference, activation);
}

bool within(const PoseError & error, const std::vector<double> & tolerance)
{
  for (Eigen::Index i = 0; i < error.size(); ++i) {
    if (!std::isfinite(error(i)) || std::abs(error(i)) > tolerance[static_cast<std::size_t>(i)] + 1e-9) {return false;}
  }
  return true;
}
}  // namespace

bool PlanCartesianTrajectoryActionServer::readTipPose(
  const PendingPlan & pending, Eigen::Isometry3d & pose, std::string & error) const
{
  try {
    const auto transform = pose_tf_buffer_->lookupTransform(reference_frame_, pending.arm.tip_frame, tf2::TimePointZero);
    const auto & stamp = transform.header.stamp;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
      const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
      if (std::abs(age) > state_max_age_) {error = "Tool TF is stale or ahead of ROS time"; return false;}
    }
    pose = transformPose(transform.transform);
    if (pending.use_tip_offset) {
      // The pose task controls the offset point: every pose in this backend is a tip pose.
      Eigen::Isometry3d offset;
      if (!readTipOffset(pending, offset, error)) {return false;}
      pose = pose * offset;
    }
    return true;
  } catch (const std::exception & exception) {
    error = "Tool TF unavailable: " + std::string(exception.what()); return false;
  }
}

bool PlanCartesianTrajectoryActionServer::readTipOffset(
  const PendingPlan & pending, Eigen::Isometry3d & offset, std::string & error) const
{
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  std::scoped_lock lock(endpoint.offset->mutex);
  if (!endpoint.offset->valid) {
    error = "No tip offset received on " + endpoint.offset_topic + " (use_offset is on)"; return false;
  }
  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - endpoint.offset->received).count();
  if (age > pose_offset_max_age_) {
    error = "Tip offset on " + endpoint.offset_topic + " is stale"; return false;
  }
  offset = endpoint.offset->pose;
  return true;
}

bool PlanCartesianTrajectoryActionServer::readUseOffset(
  const PendingPlan & pending, bool & use, double timeout, std::string & error)
{
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  const auto & client = endpoint.parameters;
  auto input = std::make_shared<GetParameters::Request>();
  input->names = {"tasks." + endpoint.task_id + ".use_offset"};
  const auto response = request<GetParameters>(client, input, timeout, error,
    [this, &pending]() {return stopped_.load() || pending.handle->is_canceling();});
  if (!response) {return false;}
  using Type = rcl_interfaces::msg::ParameterType;
  if (response->values.size() != 1) {error = "use_offset parameter request returned no value"; return false;}
  const auto & value = response->values[0];
  if (value.type == Type::PARAMETER_BOOL) {use = value.bool_value; return true;}
  // A controller without offset support does not declare the parameter.
  if (value.type == Type::PARAMETER_NOT_SET) {use = false; return true;}
  error = "use_offset must be a boolean parameter"; return false;
}

void PlanCartesianTrajectoryActionServer::planPoseGoal(const std::shared_ptr<PendingPlan> & pending)
{
  try {
    const auto planning_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(planning_budget_);
    std::string error;
    const auto canceled = [this, &pending]() {
        return stopped_.load() || pending->handle->is_canceling() || !pending->handle->is_active();
      };
    feedback(pending->handle, 0.0F, "acquiring_pose", "Reading tool TF; generating a geometric pose reference");
    std::string predictive_reason;
    {
      // With use_offset on the pose task, start pose and target are poses of the tip, not of the tool.
      // Without a reachable controller at planning time the plan is for the tool; execution rechecks.
      std::string offset_error;
      bool use_offset = false;
      if (!readUseOffset(*pending, use_offset, std::min(execution_options_.controller_wait_timeout, 1.0), offset_error)) {
        if (pending->use_predictive_local_planner) {
          predictive_reason = "Predictive planning unavailable: " + offset_error;
          pending->use_predictive_local_planner = false;
        }
        RCLCPP_WARN(get_logger(), "Cannot read use_offset of %s; planning for the tool: %s",
          pose_endpoints_.at(pending->arm.name).task_id.c_str(), offset_error.c_str());
      }
      if (pending->use_predictive_local_planner && require_tip_offset_ && !use_offset) {
        predictive_reason = "Predictive planning requires a measured tip offset";
        pending->use_predictive_local_planner = false;
      }
      pending->use_tip_offset = use_offset;
      if (use_offset) {
        feedback(pending->handle, 0.0F, "acquiring_pose", "use_offset is on: planning the pose of the tip");
      }
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(state_timeout_);
    while (!readTipPose(*pending, pending->pose_start, error)) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {finish(pending, false, error); return;}
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    auto input = pending->handle->get_goal()->target_pose;
    if (input.header.frame_id.empty()) {input.header.frame_id = reference_frame_;}
    Eigen::Isometry3d world_from_input = Eigen::Isometry3d::Identity();
    if (input.header.frame_id != reference_frame_) {
      world_from_input = transformPose(pose_tf_buffer_->lookupTransform(
        reference_frame_, input.header.frame_id,
        rclcpp::Time(input.header.stamp, get_clock()->get_clock_type())).transform);
    }
    pending->goal.relative_target = world_from_input * pending->goal.relative_target;
    pending->goal.world_from_tolerance = world_from_input;
    const auto & options = pending->options;
    if (!pending->pose_path.init(pending->pose_start, pending->goal.relative_target,
        pose_linear_velocity_ * options.velocity_scaling,
        pose_angular_velocity_ * options.velocity_scaling,
        pose_linear_acceleration_ * options.acceleration_scaling,
        pose_angular_acceleration_ * options.acceleration_scaling,
        pending->goal.cartesian_step, options.angular_step,
        static_cast<std::size_t>(std::max(0, options.max_waypoints)), error))
    {finish(pending, false, error); return;}
    if (canceled()) {finish(pending, false, "Pose planning canceled"); return;}
    auto desired = pending->pose_path.desiredPath(reference_frame_);
    desired.header.stamp = now();
    for (auto & point : desired.poses) {point.header.stamp = desired.header.stamp;}
    pending->views = visualization_->publishPosePath(desired);
    if (pending->handle->get_goal()->use_stpik) {
      uint64_t validation_id = 0;
      bool retryable = false;
      feedback(pending->handle, 0.3F, "stpik_check", "Validating the geometric pose trajectory");
      const bool refine = pending->handle->get_goal()->optimize_initial_posture || pending->wants_nominal;
      std::string baseline_error;
      if (!checkPoseTrajectory(*pending, validation_id, retryable, baseline_error, planning_deadline)) {
        pending->proposal.cost = pending->proposal.baseline_cost = std::numeric_limits<double>::infinity();
        if (canceled() || !refine) {
          finish(pending, false, canceled() ? "Pose planning canceled" : baseline_error); return;
        }
      }
      pending->baseline = pending->proposal;
      pending->baseline_validation_id = validation_id;
      if (refine && !preparePosture(*pending, PrepareAction::Goal::PLAN, planning_deadline, error)) {
        pending->proposal.kept_reason = pending->proposal.level.empty() ? error :
          "No lower-cost posture or nominal passed validation within the budget";
        pending->wants_nominal = false;
      }
      if (canceled() || pending->proposal.level.empty()) {
        finish(pending, false, canceled() ? "Pose planning canceled" :
          baseline_error + " | " + pending->proposal.kept_reason);
        return;
      }
      pending->use_predictive_local_planner &= pending->wants_nominal;
    }
    if (!predictive_reason.empty()) {
      if (!pending->proposal.kept_reason.empty()) {pending->proposal.kept_reason += " | ";}
      pending->proposal.kept_reason += predictive_reason;
    }
    const auto & proposal = pending->proposal;
    retain(pending, proposal.level.empty() ? "Geometric tool path published; use_stpik=false" :
      "Planned with " + proposal.level + (proposal.kept_reason.empty() ? "" :
      " (kept: " + proposal.kept_reason + ")"));
    if (canceled()) {finish(pending, false, "Pose planning canceled"); return;}
    if (pending->handle->get_goal()->execute && !canceled()) {
      {std::lock_guard<std::mutex> lock(mutex_);
        if (pending_ != pending || stage_ != Stage::Pending) {return;}
        stage_ = Stage::Executing;}
      executePosePlan(pending);
    }
  } catch (const std::exception & exception) {
    finish(pending, false, "Pose planning exception: " + std::string(exception.what()));
  }
}

bool PlanCartesianTrajectoryActionServer::validatePosePending(const PendingPlan & pending, std::string & error) const
{
  Eigen::Isometry3d measured;
  if (!readTipPose(pending, measured, error)) {return false;}
  if (!within(poseError(pending.pose_start, measured, pending.goal.world_from_tolerance.rotation(),
      pending.pose_activation),
      pending.tracking_tolerances.tip_path))
  {error = "Plan obsolete: tool moved since planning; send a new goal"; return false;}
  return true;
}

bool PlanCartesianTrajectoryActionServer::poseBackendReady(
  PendingPlan & pending, bool & auto_update, std::string & error)
{
  if (!backendReady(pending, error)) {return false;}
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  {
    bool use_offset_now = false;
    // The controller can be slow to serve parameters while it replans; retry before giving up.
    bool read = false;
    for (int attempt = 0; attempt < 3 && !read; ++attempt) {
      read = readUseOffset(pending, use_offset_now, execution_options_.controller_wait_timeout, error);
    }
    if (!read) {return false;}
    if (use_offset_now != pending.use_tip_offset) {
      error = std::string("use_offset of the pose task changed since planning (") +
        (pending.use_tip_offset ? "planned for the tip" : "planned for the tool") + "); send a new goal";
      return false;
    }
  }
  const auto client = moveit_node_->create_client<GetParameters>(endpoint.controller_node + "/get_parameters");
  auto input = std::make_shared<GetParameters::Request>();
  const auto prefix = "tasks." + endpoint.task_id + ".";
  input->names = {"world_frame", prefix + "frame_id", prefix + "plugin", prefix + "auto_update_target_pose"};
  const auto response = request<GetParameters>(client, input, execution_options_.controller_wait_timeout, error,
    [this, &pending]() {return stopped_.load() || pending.handle->is_canceling() || !execution_active_.load();});
  if (!response) {return false;}
  const auto & values = response->values;
  using Type = rcl_interfaces::msg::ParameterType;
  if (values.size() != 4 || values[0].type != Type::PARAMETER_STRING ||
    values[1].type != Type::PARAMETER_STRING || values[2].type != Type::PARAMETER_STRING ||
    values[3].type != Type::PARAMETER_BOOL)
  {error = "Pose task parameters are missing or have invalid types"; return false;}
  if (values[0].string_value != reference_frame_ || values[1].string_value != pending.arm.tip_frame) {
    error = "Pose task world/tool frames must match planner world/tool frames"; return false;
  }
  if (values[2].string_value != "task_priority_kinematic_control/FramePoseTask" &&
    values[2].string_value != "task_priority_kinematic_control/EndEffectorPoseTask")
  {error = "Selected task must be FramePoseTask or EndEffectorPoseTask"; return false;}
  auto_update = values[3].bool_value;
  pending.pose_activation.setOnes();
  if (values[2].string_value == "task_priority_kinematic_control/FramePoseTask") {
    auto mask_request = std::make_shared<GetParameters::Request>();
    mask_request->names = {prefix + "activation"};
    const auto mask_response = request<GetParameters>(client, mask_request,
      execution_options_.controller_wait_timeout, error,
      [this, &pending]() {return stopped_.load() || pending.handle->is_canceling() || !execution_active_.load();});
    if (!mask_response) {return false;}
    if (mask_response->values.size() != 1 ||
      mask_response->values[0].type != Type::PARAMETER_INTEGER_ARRAY)
    {error = "Frame pose activation must be an integer array"; return false;}
    const auto & mask = mask_response->values[0].integer_array_value;
    if (!mask.empty() && mask.size() != 6)
    {error = "Frame pose activation must contain six values or be empty"; return false;}
    for (size_t i = 0; i < mask.size(); ++i) {
      if (mask[i] != 0 && mask[i] != 1)
      {error = "Frame pose activation values must be 0 or 1"; return false;}
      pending.pose_activation(i) = mask[i];
    }
    if (pending.pose_activation.isZero())
    {error = "Frame pose task has no active axes"; return false;}
  }
  if (endpoint.target->get_subscription_count() == 0 || endpoint.feedforward->get_subscription_count() == 0) {
    error = "Pose target/feedforward subscribers are unavailable; check controller namespace and task ID"; return false;
  }
  if (pending.wants_nominal && (!endpoint.nominal || endpoint.nominal->get_subscription_count() == 0)) {
    error = "robot_nominal reference subscriber is unavailable on " + endpoint.nominal_topic +
      "; configure a RobotNominalTask in the controller"; return false;
  }
  return true;
}

bool PlanCartesianTrajectoryActionServer::preparePosture(PendingPlan & pending, uint8_t operation,
  const PlanningDeadline & deadline, std::string & error, bool * preflight_rejected)
{
  if (preflight_rejected) {*preflight_rejected = false;}
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  const bool planning = operation == PrepareAction::Goal::PLAN;
  const auto canceled = [&]() {
    return !rclcpp::ok() || stopped_.load() || pending.handle->is_canceling() ||
           !pending.handle->is_active() || (!planning && !execution_active_.load());
  };
  if (!endpoint.preparer->action_server_is_ready() || canceled()) {
    error = "Posture action unavailable: " + endpoint.prepare_action; return false;
  }
  PrepareAction::Goal goal;
  setTrackingGoal(goal, pending, reference_frame_, endpoint.task_id);
  goal.operation = operation;
  goal.preparation_id = planning ? 0 : pending.proposal.preparation_id;
  goal.baseline_validation_id = planning ? pending.baseline_validation_id : 0;
  goal.baseline_failed = planning && !pending.baseline.baseline_feasible;
  goal.full_trajectory = pending.wants_nominal;
  goal.budget = std::max(0.0, std::chrono::duration<double>(
    deadline - std::chrono::steady_clock::now()).count());
  if (planning && goal.full_trajectory) {goal.nominal_budget = nominal_budget_;}
  const auto reply_deadline = deadline + std::chrono::duration<double>(goal.nominal_budget);
  rclcpp_action::ClientGoalHandle<PrepareAction>::WrappedResult wrapped;
  if (!controllerRequest<PrepareAction>(endpoint.preparer, goal, reply_deadline, canceled, wrapped, error)) {return false;}
  if (preflight_rejected && wrapped.result) {*preflight_rejected = wrapped.result->preflight_rejected;}
  if (operation == PrepareAction::Goal::APPLY && wrapped.result) {
    pending.proposal.transition_motion_seconds = wrapped.result->proposal.transition_motion_seconds;
    pending.proposal.transition_settle_seconds = wrapped.result->proposal.transition_settle_seconds;
  }
  if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result || !wrapped.result->success ||
      !wrapped.result->proposal.preparation_id) {
    error = wrapped.result ? wrapped.result->message : "Missing posture result"; return false;
  }
  if (!planning) {return true;}
  if (wrapped.result->initial_posture.level == "ip" &&
    std::isfinite(wrapped.result->initial_posture.cost) && wrapped.result->initial_posture.cost < pending.baseline.cost)
  {pending.initial_posture = wrapped.result->initial_posture;}
  const auto & proposal = wrapped.result->proposal;
  const auto & incumbent = pending.initial_posture.level == "ip" ? pending.initial_posture : pending.baseline;
  WholeBodyNominal nominal;
  const bool whole_trajectory = proposal.level == "wt" && nominalImproves(proposal, incumbent) &&
    nominal.init(wrapped.result->nominal_joints, wrapped.result->nominal_base, error) &&
    nominal.frame() == reference_frame_;
  pending.wants_nominal = whole_trajectory;
  if (whole_trajectory) {
    pending.nominal_progress = wrapped.result->nominal_progress;
    pending.nominal = std::move(nominal);
    pending.nominal_joints = wrapped.result->nominal_joints;
    pending.nominal_base = wrapped.result->nominal_base;
    pending.plan.joint_trajectory = pending.nominal_joints;
    pending.plan.base_trajectory = pending.nominal_base;
    visualization_->publishPoseNominal(pending.nominal_joints, pending.nominal_base, pending.views);
    feedback(pending.handle, 0.5F, "nominal_planned",
      "Whole-body nominal (" + wrapped.result->nominal_method + ", cost " +
      std::to_string(wrapped.result->nominal_cost) + ", " + std::to_string(pending.nominal_joints.points.size()) +
      " knots over " + std::to_string(pending.nominal.duration()) + " s)", &wrapped.result->proposal);
  }
  if (whole_trajectory || (proposal.level == "ip" && std::isfinite(proposal.cost) &&
      proposal.cost <= incumbent.cost && proposal.cost < pending.baseline.cost))
  {
    pending.proposal = proposal;
  } else {
    if (pending.initial_posture.level == "ip") {pending.proposal = pending.initial_posture;}
    copyIpSearchMetrics(proposal, pending.proposal);
    if (proposal.level != "wt") {copyNominalMetrics(proposal, pending.proposal);}
    pending.proposal.kept_reason = proposal.kept_reason.empty() ?
      "No lower-cost posture or nominal passed validation" : proposal.kept_reason;
  }
  return true;
}

bool PlanCartesianTrajectoryActionServer::checkPoseTrajectory(
  PendingPlan & pending, uint64_t & validation_id, bool & retryable, std::string & error,
  std::optional<PlanningDeadline> planning_deadline)
{
  const bool planning = planning_deadline.has_value();
  retryable = true;
  const auto client = pose_endpoints_.at(pending.arm.name).checker;
  const auto canceled = [this, &pending, planning]() {
      return !rclcpp::ok() || stopped_.load() || (!planning && !execution_active_.load()) ||
        pending.handle->is_canceling() || !pending.handle->is_active();
    };
  const PlanningDeadline usual_deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(stpik_timeout_);
  const auto deadline = planning ? std::min(*planning_deadline, usual_deadline) : usual_deadline;
  while (!client->action_server_is_ready()) {
    if (canceled()) {error = "STPIK canceled"; return false;}
    if (std::chrono::steady_clock::now() >= deadline) {
      error = "STPIK checker unavailable: " + pose_endpoints_.at(pending.arm.name).check_action; return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  CheckAction::Goal goal;
  setTrackingGoal(goal, pending, reference_frame_, pose_endpoints_.at(pending.arm.name).task_id);
  goal.validation_id = validation_id;
  goal.planning_only = planning;
  goal.budget = std::max(0.0, std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count());
  if (!planning && pending.wants_nominal) {
    goal.nominal_joints = pending.nominal_joints;
    goal.nominal_base = pending.nominal_base;
  }
  CheckHandle::WrappedResult wrapped;
  if (!controllerRequest<CheckAction>(client, goal, deadline, canceled, wrapped, error)) {return false;}
  if (!wrapped.result) {error = "STPIK returned no diagnostic"; return false;}
  const auto & report = *wrapped.result;
  if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
    report.outcome == CheckAction::Result::SUCCESS && report.validation_id != 0)
  {
    if (validation_id == 0 && (planning || pending.proposal.level.empty())) {
      copyStpikMetrics(report, pending.proposal);
      pending.proposal.level = "stpik";
      pending.proposal.baseline_feasible = true;
      pending.proposal.baseline_cost = report.cost;
      pending.proposal.incumbent_task_costs = report.task_costs;
    }
    validation_id = report.validation_id;
    return true;
  }
  retryable = report.outcome != CheckAction::Result::FAIL;
  std::ostringstream detail;
  detail << "STPIK " << report.code << " at t=" << report.time_from_start << " s: " << report.message;
  if (!report.task_id.empty()) {detail << "; task=" << report.task_id;}
  if (!report.constraint.empty()) {detail << "; constraint=" << report.constraint;}
  detail << "; q=[";
  for (size_t i = 0; i < report.joint_positions.size(); ++i) {
    if (i) {detail << ", ";}
    if (i < report.joint_names.size()) {detail << report.joint_names[i] << '=';}
    detail << report.joint_positions[i];
  }
  detail << "]; tip_error=[";
  for (size_t i = 0; i < report.tracking_error.size(); ++i) {
    if (i) {detail << ", ";} detail << report.tracking_error[i];
  }
  detail << "]; min_clearance=" << report.minimum_clearance
         << "; max_velocity_ratio=" << report.maximum_velocity_ratio;
  error = detail.str();
  if (report.outcome == CheckAction::Result::FAIL && !canceled()) {
    auto output = std::make_shared<Action::Feedback>();
    output->progress = 0.8F;
    output->current_stage = "stpik_failed";
    output->message = error;
    std::copy(report.tracking_error.begin(), report.tracking_error.end(), output->tip_error.begin());
    try {pending.handle->publish_feedback(output);}
    catch (const std::exception & exception) {
      RCLCPP_DEBUG(get_logger(), "STPIK failure feedback unavailable: %s", exception.what());
    }
  }
  return false;
}

bool PlanCartesianTrajectoryActionServer::executePredictive(const PendingPlan & pending,
  msg::RobotNominalReference & last, std::string & error)
{
  const auto & endpoint = pose_endpoints_.at(pending.arm.name);
  const auto & path = pending.pose_path;
  const Eigen::Matrix3d axes = pending.goal.world_from_tolerance.rotation();
  const auto tolerance = Eigen::Map<const BaseCoordinates>(pending.tracking_tolerances.tip_path.data());
  CheckAction::Goal request_template;
  setTrackingGoal(request_template, pending, reference_frame_, endpoint.task_id);
  request_template.nominal_joints = pending.nominal_joints;
  request_template.nominal_base = pending.nominal_base;
  request_template.prediction.global_progress = pending.nominal_progress;

  PredictiveReference reference;
  reference.initial_progress = path.duration() == 0 ? 1.0 : 0.0;
  reference.duration = path.duration();
  reference.goal_time_tolerance = rclcpp::Duration(pending.tracking_tolerances.goal_time_tolerance).seconds();
  reference.nominal_phase = [&](double elapsed) {
      const double u = path.duration() > 0.0 ? std::clamp(elapsed / path.duration(), 0.0, 1.0) : 1.0;
      const double rate = u > 0.0 && u < 1.0 ? 30.0 * u * u * (1-u) * (1-u) / path.duration() : 0.0;
      return PathPhase{path.timedProgress(elapsed), rate};
    };
  reference.now = [this] {return now();};
  reference.canceled = [&] {
      return stopped_.load() || !execution_active_.load() ||
        pending.handle->is_canceling() || !pending.handle->is_active();
    };
  reference.measure = [&](double, ToolPoses & measured, std::string & reason) {
      return readTipPose(pending, measured.left, reason);
    };
  reference.confirm = [&](double confirmed, const ToolPoses & measured) {
      return measuredProgress(path, confirmed, measured.left, axes, pending.pose_activation, tolerance, 1.0);
    };
  reference.track = [&](double s, double, const ToolPoses & measured, BaseCoordinates & tracking,
      std::string & reason) {
      tracking = poseError(path.atProgress(s), measured.left, axes, pending.pose_activation);
      if (within(tracking, pending.tracking_tolerances.tip_path)) {return true;}
      reason = "Measured tip left the Cartesian tracking tube"; return false;
    };
  reference.allows = [&](double s, double confirmed, const ToolPoses & measured) {
      const auto desired = path.atProgress(s);
      return within(poseError(desired, measured.left, axes, pending.pose_activation), pending.tracking_tolerances.tip_path) &&
        within(poseError(desired, path.atProgress(confirmed), axes, pending.pose_activation),
          pending.tracking_tolerances.tip_path);
    };
  reference.reached_goal = [&](const ToolPoses & measured) {
      return within(poseError(path.atProgress(1), measured.left, axes, pending.pose_activation),
        pending.tracking_tolerances.tip_goal);
    };
  reference.rejoined = [&](const ToolPoses & measured, PathPhase phase,
      const WholeBodyNominalSample &, double position, double orientation) {
      return posesWithin(path.atProgress(phase.s), measured.left, position, orientation);
    };
  reference.publish = [&](PathPhase phase, const rclcpp::Time & stamp, msg::RobotNominalReference & nominal) {
      auto ref = poseMessage(path.atProgress(phase.s), reference_frame_, stamp);
      geometry_msgs::msg::TwistStamped ff;
      ff.header = ref.header;
      const BaseCoordinates velocity = path.progressTangent() * phase.rate;
      ff.twist = baseTwist(velocity.head<3>(), velocity.tail<3>());
      endpoint.target->publish(ref); endpoint.feedforward->publish(ff); endpoint.nominal->publish(nominal);
    };
  reference.disturbance_target = [&](msg::DisturbanceAnchor & anchor) {
      anchor.pose_task = endpoint.task_id;
      anchor.pose_target = poseMessage(path.atProgress(anchor.progress), reference_frame_, now()).pose;
    };
  reference.tracking_feedback = [&](double s, const BaseCoordinates & tracking) {
      auto update = std::make_shared<Action::Feedback>();
      update->current_stage = "local_tracking";
      update->progress = static_cast<float>(s);
      std::copy_n(tracking.data(), 6, update->tip_error.begin());
      pending.handle->publish_feedback(update);
    };
  reference.feedback = [&](float s, const std::string & stage, const std::string & message) {
      feedback(pending.handle, s, stage, message);
    };
  return sura_manipulation_actions::executePredictive(
    {*context_, *moveit_node_, endpoint.checker, predictive_paths_, local_planner_, base_frame_,
      state_timeout_, state_max_age_, stpik_timeout_, start_joint_tolerance_,
      base_position_tolerance_, base_orientation_tolerance_, endpoint.check_action},
    reference, std::move(request_template), last, error);
}

void PlanCartesianTrajectoryActionServer::executePosePlan(const std::shared_ptr<PendingPlan> & pending)
{
  std::string error;
  bool auto_update = true;
  bool touched = false;
  bool success = false;
  Eigen::Isometry3d measured = pending->pose_start;
  const auto & endpoint = pose_endpoints_.at(pending->arm.name);
  const auto parameter_name = "tasks." + endpoint.task_id + ".auto_update_target_pose";
  rclcpp::Client<SetParameters>::SharedPtr setter;
  const auto canceled = [this, &pending]() {
      return !rclcpp::ok() || stopped_.load() || !execution_active_.load() ||
        pending->handle->is_canceling() || !pending->handle->is_active();
    };
  msg::RobotNominalReference last_predictive_reference;
  bool predictive = pending->use_predictive_local_planner;
  double last_nominal_time = 0.0;
  const auto publish_zero = [&]() {
      geometry_msgs::msg::TwistStamped zero;
      zero.header.frame_id = reference_frame_; zero.header.stamp = now();
      endpoint.feedforward->publish(zero);
    };
  try {
    double recheck_seconds = 0.0;
    const auto measure_recheck = [&](const auto & check) {
        const auto start = std::chrono::steady_clock::now();
        const bool passed = check();
        recheck_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        pending->proposal.pre_execution_stpik_seconds = recheck_seconds;
        return passed;
      };
    const auto select_earlier_plan = [&] {
        if (pending->wants_nominal && pending->initial_posture.level == "ip") {
          pending->proposal = pending->initial_posture;
        } else if (pending->baseline.baseline_feasible) {
          pending->proposal = pending->baseline;
        } else {
          return false;
        }
        pending->proposal.kept_reason = "Selected at preflight from the validated plans";
        pending->proposal.pre_execution_stpik_seconds = recheck_seconds;
        pending->wants_nominal = false;
        pending->use_predictive_local_planner = false;
        pending->nominal = {};
        pending->nominal_joints = trajectory_msgs::msg::JointTrajectory();
        pending->nominal_base = trajectory_msgs::msg::MultiDOFJointTrajectory();
        pending->nominal_progress.clear();
        pending->plan.joint_trajectory = pending->nominal_joints;
        pending->plan.base_trajectory = pending->nominal_base;
        return true;
      };
    bool prepared = false;
    while (!canceled()) {
      const bool refined = pending->proposal.level == "ip" || pending->wants_nominal;
      if (!poseBackendReady(*pending, auto_update, error)) {
        if (refined) {
          if (select_earlier_plan()) {continue;}
          finish(pending, false, error); return;
        }
        if (canceled()) {finish(pending, false, "Pose execution canceled");}
        else {retain(pending, error + "; plan retained. Check the pose task and retry execution");}
        return;
      }
      if (!validatePosePending(*pending, error)) {finish(pending, false, error); return;}
      if (!refined) {break;}
      const auto deadline = [&] {
          return std::chrono::steady_clock::now() + std::chrono::duration<double>(stpik_timeout_);
        };
      if (measure_recheck([&] {return preparePosture(*pending, PrepareAction::Goal::RECHECK, deadline(), error);})) {
        bool preflight_rejected = false;
        if (preparePosture(*pending, PrepareAction::Goal::APPLY, deadline(), error, &preflight_rejected)) {
          prepared = true;
          break;
        }
        if (!preflight_rejected) {finish(pending, false, error); return;}
      }
      if (!select_earlier_plan()) {finish(pending, false, error); return;}
    }
    if (canceled()) {finish(pending, false, "Pose execution canceled"); return;}
    predictive = pending->use_predictive_local_planner;
    if (!prepared && pending->handle->get_goal()->use_stpik) {
      // This gate precedes ALL target/feedforward publications and parameter writes.
      uint64_t validation_id = 0;
      bool retryable = false;
      feedback(pending->handle, 0.8F, "stpik_check", "Validating the trajectory with isolated Task Priority simulation");
      if (!measure_recheck([&] {return checkPoseTrajectory(*pending, validation_id, retryable, error);})) {
        if (canceled()) {finish(pending, false, "Pose execution canceled during STPIK");}
        else if (retryable) {retain(pending, error + "; plan retained; retry execution");}
        else {finish(pending, false, error);}
        return;
      }
      // The hardware and effective task settings can change while checking.
      if (!poseBackendReady(*pending, auto_update, error)) {
        if (canceled()) {finish(pending, false, "Pose execution canceled");}
        else {retain(pending, error + "; plan retained; retry execution");}
        return;
      }
      if (!validatePosePending(*pending, error)) {finish(pending, false, error); return;}
      if (!measure_recheck([&] {return checkPoseTrajectory(*pending, validation_id, retryable, error);})) {
        if (canceled()) {finish(pending, false, "Pose execution canceled during STPIK revalidation");}
        else if (retryable) {retain(pending, error + "; plan retained; retry execution");}
        else {finish(pending, false, error);}
        return;
      }
    }
    setter = moveit_node_->create_client<SetParameters>(endpoint.controller_node + "/set_parameters_atomically");
    if (canceled()) {throw std::runtime_error("Pose execution canceled");}
    if (!readTipPose(*pending, measured, error)) {throw std::runtime_error(error);}
    // A response can time out after a remote change; always attempt restoration.
    touched = true;
    publish_zero();
    endpoint.target->publish(poseMessage(measured, reference_frame_, now()));
    if (!setAutoUpdate(setter, parameter_name, false, execution_options_.controller_wait_timeout, error)) {
      throw std::runtime_error("Cannot disable automatic pose capture: " + error);
    }
    if (canceled()) {throw std::runtime_error("Pose execution canceled");}
    if (!validatePosePending(*pending, error)) {throw std::runtime_error(error);}
    predictive_paths_.clear(reference_frame_, now());
    if (predictive) {
      success = executePredictive(*pending,last_predictive_reference,error);
    } else {
      const auto start = now();
      auto previous = start;
      auto next_tick = std::chrono::steady_clock::now();
      const double duration = pending->pose_path.duration();
      const double allowance = rclcpp::Duration(pending->tracking_tolerances.goal_time_tolerance).seconds();
      while (!canceled()) {
        const auto time = now();
        if (time < previous) {error = "ROS time moved backwards during pose execution"; break;}
        const bool advancing = time > previous;
        previous = time;
        const double elapsed = (time - start).seconds();
        if (!readTipPose(*pending, measured, error)) {break;}
        const auto desired = pending->pose_path.sample(elapsed);
        auto velocity = pending->pose_path.sampleVelocity(elapsed);
        if (!advancing) {velocity.setZero();}
        geometry_msgs::msg::TwistStamped feedforward;
        feedforward.header.frame_id = reference_frame_;
        feedforward.header.stamp = time;
        feedforward.twist.linear.x = velocity(0);
        feedforward.twist.linear.y = velocity(1);
        feedforward.twist.linear.z = velocity(2);
        feedforward.twist.angular.x = velocity(3);
        feedforward.twist.angular.y = velocity(4);
        feedforward.twist.angular.z = velocity(5);
        endpoint.target->publish(poseMessage(desired, reference_frame_, time));
        endpoint.feedforward->publish(feedforward);
        if (pending->wants_nominal) {
          msg::RobotNominalReference reference;
          if (!pending->nominal.reference(elapsed, time, reference, error, !advancing)) {
            error = "Nominal sampling failed: " + error; break;
          }
          endpoint.nominal->publish(reference);
          last_nominal_time = elapsed;
        }
        const auto tracking = poseError(desired, measured, pending->goal.world_from_tolerance.rotation());
        const auto active_tracking = poseError(desired, measured,
          pending->goal.world_from_tolerance.rotation(), pending->pose_activation);
        auto output = std::make_shared<Action::Feedback>();
        output->progress = static_cast<float>(0.8 + 0.2 * (duration > 0.0 ? std::clamp(elapsed / duration, 0.0, 1.0) : 1.0));
        output->current_stage = elapsed >= duration ? "converging_pose" : "tracking_pose";
        output->message = "Streaming Cartesian references to " + endpoint.task_id;
        std::copy(tracking.data(), tracking.data() + 6, output->tip_error.begin());
        pending->handle->publish_feedback(output);
        if (elapsed >= duration && within(active_tracking, pending->tracking_tolerances.tip_goal)) {
          success = true; error = "Cartesian pose target reached"; break;
        }
        if (elapsed < duration && !within(active_tracking, pending->tracking_tolerances.tip_path)) {
          error = "Cartesian pose path tracking tolerance violated"; break;
        }
        if (elapsed > duration + allowance) {error = "Cartesian pose goal tracking tolerance timed out"; break;}
        // Wall scheduling remains cancelable when ROS/simulation time is paused.
        next_tick = std::max(next_tick + std::chrono::milliseconds(10), std::chrono::steady_clock::now());
        std::this_thread::sleep_until(next_tick);
      }
    }
    if (canceled()) {success = false; error = "Pose execution canceled or controller deactivated";}
  } catch (const std::exception & exception) {success = false; error = exception.what();}

  if (touched) {
    try {
      publish_zero();
      std::string measured_error;
      // On TF loss, retain the last valid measurement rather than a future target.
      readTipPose(*pending, measured, measured_error);
      endpoint.target->publish(poseMessage(measured, reference_frame_, now()));
      if (pending->wants_nominal) {
        // Stop the stream at rest; synchronized holds keep this last reference.
        msg::RobotNominalReference reference;
        std::string nominal_error;
        if (predictive && !last_predictive_reference.positions.empty()) {
          last_predictive_reference.base_twist = geometry_msgs::msg::Twist();
          std::fill(last_predictive_reference.velocities.begin(),last_predictive_reference.velocities.end(),0.0);
          last_predictive_reference.header.stamp = now();
          endpoint.nominal->publish(last_predictive_reference);
        } else if (!predictive && pending->nominal.reference(last_nominal_time, now(), reference, nominal_error, true)) {
          endpoint.nominal->publish(reference);
        }
      }
      std::string restore_error;
      if (!setAutoUpdate(setter, parameter_name, auto_update, execution_options_.controller_wait_timeout, restore_error)) {
        success = false; error += "; restoring auto_update_target_pose failed: " + restore_error;
      }
    } catch (const std::exception & exception) {
      success = false; error += "; pose cleanup failed: " + std::string(exception.what());
    }
  }
  finish(pending, success, error);
}

}  // namespace sura_manipulation_actions
