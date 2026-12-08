#include "sura_manipulation_actions/predictive_execution.hpp"
#include "controller_action_request.hpp"
#include "predictive_pose_messages.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <limits>
#include <sstream>
#include <thread>

namespace sura_manipulation_actions
{
namespace
{
using CheckAction = action::CheckCartesianTrajectory;
using CheckHandle = rclcpp_action::ClientGoalHandle<CheckAction>;
using Clock = std::chrono::steady_clock;
using Deadline = std::chrono::time_point<Clock, std::chrono::duration<double>>;

struct StaleRetries
{
  Deadline deadline = Deadline::max();
  uint32_t attempts = 0;
  bool exhausted = false;
  std::string reason;
};

bool stalePrediction(const std::string & reason)
{
  return reason.find("STALE_SNAPSHOT:") == 0 || reason.find("STALE_SCENE:") == 0;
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

visualization_msgs::msg::MarkerArray exploredMarkers(const std_msgs::msg::Header & header,
  const std::vector<msg::LocalCandidatePath> & paths = {})
{
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray markers;
  auto & clear = markers.markers.emplace_back();
  clear.header = header;
  clear.action = Marker::DELETEALL;
  const auto append = [&](const auto & poses, bool rejoined, bool right) {
    if (poses.empty()) {return;}
    auto & marker = markers.markers.emplace_back();
    marker.header = header;
    marker.ns = right ? "explored_right_paths" : "explored_paths";
    marker.id = static_cast<int32_t>(markers.markers.size() - 1);
    marker.type = poses.size() == 1 ? Marker::SPHERE_LIST : Marker::LINE_STRIP;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.003;
    marker.color.r = rejoined ? 0.15F : 1.0F;
    marker.color.g = rejoined ? 0.8F : 0.55F;
    marker.color.b = rejoined ? 1.0F : 0.1F;
    marker.color.a = 0.85F;
    marker.points.reserve(poses.size());
    for (const auto & pose : poses) {marker.points.push_back(pose.position);}
  };
  for (const auto & path : paths) {
    append(path.poses, path.rejoined, false);
    append(path.right_poses, path.rejoined, true);
  }
  return markers;
}

}  // namespace

bool LocalPlannerSettings::load(rclcpp_lifecycle::LifecycleNode & node, std::string & error)
{
  enabled = parameter<bool>(node, "local_planner.enabled", false);
  period = parameter<double>(node, "local_planner.period", 0.25);
  auto & settings = prediction;
  settings.explore = parameter<bool>(node, "local_planner.explore", true);
  settings.progress_rate_scale = parameter<double>(node, "local_planner.progress_rate_scale", 1.0);
  settings.horizon = parameter<double>(node, "local_planner.horizon", settings.horizon);
  settings.budget = parameter<double>(node, "local_planner.budget", settings.budget);
  settings.visualization_budget = parameter<double>(node, "local_planner.visualization_budget", 0.0);
  stale_retry_timeout = parameter<double>(node, "local_planner.stale_retry_timeout", 5.0);
  if (!std::isfinite(stale_retry_timeout) || stale_retry_timeout <= 0.0 ||
    !std::isfinite(settings.visualization_budget) || settings.visualization_budget < 0.0)
  {
    error = "Local planner retry timeout must be finite and positive, and visualization budget finite and nonnegative";
    return false;
  }
  settings.retreat_window = parameter<double>(node, "local_planner.retreat_window", settings.retreat_window);
  settings.gain = parameter<double>(node, "local_planner.gain", settings.gain);
  settings.amplitude = parameter<double>(node, "local_planner.amplitude", settings.amplitude);
  settings.position_scale = parameter<double>(node, "local_planner.position_scale", settings.position_scale);
  settings.angle_scale = parameter<double>(node, "local_planner.angle_scale", settings.angle_scale);
  settings.recovery_threshold = parameter<double>(node, "local_planner.recovery_threshold", settings.recovery_threshold);
  settings.improvement = parameter<double>(node, "local_planner.improvement", settings.improvement);
  settings.strategies = parameter<std::vector<std::string>>(node, "local_planner.strategies",
    settings.strategies);
  settings.adaptive = parameter<bool>(node, "local_planner.adaptive", settings.adaptive);
  settings.posture_offsets = parameter<std::vector<double>>(node, "local_planner.posture_offsets",
    settings.posture_offsets);
  for (const auto & entry : {
      std::make_pair("random_count", &settings.random_count),
      std::make_pair("random_seed", &settings.random_seed),
      std::make_pair("combination_count", &settings.combination_count),
      std::make_pair("svd_count", &settings.svd_count),
      std::make_pair("stale_retries", &stale_retries),
      std::make_pair("rejoin_periods", &settings.rejoin_periods)})
  {
    const auto value = parameter<int64_t>(node, std::string("local_planner.") + entry.first,
      *entry.second);
    if (value < 0 || value > std::numeric_limits<uint32_t>::max()) {
      error = std::string("local_planner.") + entry.first + " requires an unsigned 32-bit integer";
      return false;
    }
    *entry.second = static_cast<uint32_t>(value);
  }
  settings.weights = parameter<std::vector<double>>(node, "local_planner.weights", settings.weights);
  if ((settings.weights.size() != 6 && settings.weights.size() != 8) ||
    std::any_of(settings.weights.begin(), settings.weights.end(),
      [](double w) {return !std::isfinite(w) || w < 0;}))
  {
    error = "local_planner.weights requires six or eight finite nonnegative weights"; return false;
  }
  return true;
}

void PredictivePaths::configure(const rclcpp::Node::SharedPtr & node, const std::string & prefix, bool bimanual)
{
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  explored = node->create_publisher<visualization_msgs::msg::MarkerArray>(prefix + "/local_path", qos);
  base = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_base_path", qos);
  predicted = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_predicted_path", qos);
  if (bimanual) {right = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_predicted_right_path", qos);}
}

void PredictivePaths::clear(const std::string & frame, const rclcpp::Time & stamp) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame;
  path.header.stamp = stamp;
  explored->publish(exploredMarkers(path.header));
  base->publish(path);
  predicted->publish(path);
  if (right) {right->publish(path);}
}

bool executePredictive(const PredictiveExecutionContext & context, const PredictiveReference & reference,
  CheckAction::Goal request_template, msg::RobotNominalReference & last, std::string & error)
{
  const auto & frame = request_template.trajectory.header.frame_id;
  const bool facing = !request_template.facing_path.points.empty();
  ProgressNominal global;
  auto progress = std::move(request_template.prediction.global_progress);
  if (!global.init(request_template.nominal_joints, request_template.nominal_base, progress, error, facing)) {return false;}
  request_template.prediction = context.settings.prediction;
  request_template.prediction.global_progress = std::move(progress);
  if (!context.parameter_node.get_parameter("robot_description", request_template.prediction.robot_description) ||
    !context.parameter_node.get_parameter("robot_description_semantic", request_template.prediction.robot_description_semantic))
  {error = "Local prediction needs the planning URDF and SRDF"; return false;}

  std::atomic_bool stop{false};
  const auto canceled = [&] {
      return stop.load() || !rclcpp::ok() || reference.canceled();
    };
  struct Reply {
    CheckAction::Result report;
    double requested = 0;
    bool at_boundary = false;
    bool ok = false;
    std::string reason;
    StaleRetries stale;
  };
  const auto clock = Clock::now;
  StaleRetries stale;
  const auto retry = [&](StaleRetries & retries, double progress, const std::string & reason) {
      retries.reason = reason;
      if (retries.deadline == Deadline::max()) {
        retries.deadline = clock() + std::chrono::duration<double>(context.settings.stale_retry_timeout);
      }
      retries.exhausted = retries.attempts >= context.settings.stale_retries || clock() >= retries.deadline;
      if (retries.exhausted) {return false;}
      reference.feedback(static_cast<float>(progress), "local_prediction_retry",
        "attempt=" + std::to_string(++retries.attempts) + " " + reason);
      return true;
    };
  std::future<Reply> worker;
  struct CancelOnExit {
    std::atomic_bool & flag;
    ~CancelOnExit() {flag.store(true);}
  } cancel_on_exit{stop};  // Cancel the remote goal before waiting for the future.
  auto next_request = clock();
  auto previous = reference.now();
  const auto start = previous;
  double s = reference.initial_progress;
  double confirmed = s, maximum = s, local = 0.0;
  double no_progress = 0.0;
  msg::LocalSegment active;
  WholeBodyNominal sampler;
  auto fail = [&](const std::string & reason) {
      error = reason;
      // Hold the measured whole body when available. Retaining a future
      // configuration here could keep driving the synchronized arm holds.
      planning_scene::PlanningScenePtr scene;
      std::string unavailable;
      if (context.moveit.snapshot(request_template.nominal_joints.joint_names,0.02,context.state_max_age,scene,unavailable,canceled)) {
        const auto & state = scene->getCurrentState();
        last.header.frame_id = frame;
        last.base_pose = poseMessage(state.getGlobalLinkTransform(context.base_frame),frame,reference.now()).pose;
        last.joint_names = request_template.nominal_joints.joint_names;
        last.positions.clear();
        for (const auto & joint : last.joint_names) {last.positions.push_back(state.getVariablePosition(joint));}
        last.velocities.assign(last.positions.size(),0.0);
        last.base_twist = geometry_msgs::msg::Twist();
      }
      reference.feedback(static_cast<float>(s),"local_replan_required",error);
      return false;
    };
  while (!canceled()) {
    const auto stamp = reference.now();
    const double dt = (stamp-previous).seconds();
    if (dt < 0) {return fail("Local prediction invalidated by backward ROS time jump");}
    previous = stamp;
    ToolPoses measured;
    if (!reference.measure(s, measured, error)) {return fail(error);}
    confirmed = reference.confirm(confirmed, measured);
    BaseCoordinates tracking;
    if (!reference.track(s, (stamp - start).seconds(), measured, tracking, error)) {return fail(error);}
    const bool boundary = sampler.empty() || local >= sampler.duration()-1e-9;
    if (worker.valid() && worker.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto reply = worker.get();
      stale = std::move(reply.stale);
      bool retry_now = stalePrediction(reply.reason);
      if (!retry_now && !reply.report.explored_paths.empty()) {
        std_msgs::msg::Header header;
        header.frame_id = frame;
        header.stamp = stamp;
        context.paths.explored->publish(exploredMarkers(header, reply.report.explored_paths));
      }
      if (reply.ok) {
        const auto & report = reply.report;
        WholeBodyNominal candidate;
        if (report.segment.progress.size() < 2 || report.segment.progress.size() != report.segment.joints.points.size() ||
          !candidate.init(report.segment.joints,report.segment.base,error)) {return fail("Invalid local segment: "+error);}
        const bool improvement = !std::isfinite(report.continuation_cost) ||
          report.segment_cost < report.continuation_cost-context.settings.prediction.improvement;
        bool continuous = std::abs(s-report.segment.progress.front()) <= 1e-6;
        WholeBodyNominalSample first;
        if (!candidate.sample(0.0,first,error)) {return fail(error);}
        if (!last.positions.empty()) {
          const auto prev_joints = Eigen::Map<const Eigen::VectorXd>(last.positions.data(),last.positions.size());
          const auto & p = last.base_pose.position;
          const auto & q = last.base_pose.orientation;
          continuous = continuous && first.joints.size() == prev_joints.size() &&
            (first.joints-prev_joints).lpNorm<Eigen::Infinity>() <= context.joint_tolerance &&
            (facing || ((first.pose.translation()-Eigen::Vector3d(p.x,p.y,p.z)).norm() <= context.base_position_tolerance &&
            Eigen::Quaterniond(first.pose.rotation()).angularDistance(Eigen::Quaterniond(q.w,q.x,q.y,q.z)) <= context.base_orientation_tolerance));
        }
        std::ostringstream log;
        log << "selected_strategy=" << report.selected_strategy << " rho=[";
        for (size_t i = 0; i < report.rho.size(); ++i) {
          if (i) {log << ',';}
          log << report.rho[i];
        }
        log << "] sigma_min=";
        if (report.projected_singular_values.empty()) {log << "unavailable";}
        else {log << report.projected_singular_values.back();}
        log << " requested=" << reply.requested << " confirmed=" << confirmed << " cost=" << report.segment_cost
            << " incumbent=" << report.continuation_cost << " rank=" << report.hierarchy_rank
            << " configuration_error=" << report.configuration_error << " clearance=" << report.minimum_clearance
            << " candidates=" << report.candidates << " compute_s=" << report.compute_seconds << " constraints=";
        for (const auto & id : report.active_constraints) {log << id << ',';}
        auto & history = request_template.prediction;
        const bool switching = history.rejoin_periods > 0 && !history.incumbent_strategy.empty() &&
          history.incumbent_strategy != "nominal";
        const bool rejoining = switching && report.rejoin_streak >= history.rejoin_periods;
        const bool hysteresis_preference = switching &&
          (rejoining ? report.selected_strategy == "nominal" : report.selected_strategy != "nominal");
        history.rejoin_streak = report.rejoin_streak;
        const bool accepted = continuous && (boundary || improvement || hysteresis_preference);
        if (accepted) {
          history.strategy_names = report.strategy_names;
          history.strategy_successes = report.strategy_successes;
          if (!switching || rejoining || report.selected_strategy != "nominal") {
            history.incumbent_strategy = report.selected_strategy;
          }
          active = report.segment; sampler = std::move(candidate); local = 0;
          nav_msgs::msg::Path base_path;
          base_path.header.frame_id = frame;
          base_path.header.stamp = stamp;
          for (size_t i = 0; i < active.progress.size(); ++i) {
            base_path.poses.push_back(poseMessage(
              transformPose(active.base.points[i].transforms.front()), frame, stamp));
          }
          context.paths.base->publish(base_path);
          nav_msgs::msg::Path predicted_path;
          predicted_path.header = base_path.header;
          if (facing && !report.left_path.poses.empty()) {
            const auto publish = [&](const auto & publisher, const auto & path) {
                if (!publisher) {return;}
                predicted_path.poses = path.poses;
                for (auto & pose : predicted_path.poses) {pose.header = predicted_path.header;}
                publisher->publish(predicted_path);
              };
            publish(context.paths.predicted, report.left_path);
            publish(context.paths.right, report.right_path);
          } else {
            for (const auto & sample : report.trace) {
              geometry_msgs::msg::PoseStamped pose;
              pose.header = predicted_path.header;
              pose.pose = sample.tip_pose;
              predicted_path.poses.push_back(pose);
            }
            context.paths.predicted->publish(predicted_path);
            if (facing && context.paths.right) {
              for (size_t i = 0; i < report.trace.size(); ++i) {
                predicted_path.poses[i].pose = report.trace[i].right_tool_pose;
              }
              context.paths.right->publish(predicted_path);
            }
          }
        }
        reference.feedback(static_cast<float>(s),accepted ? "local_segment_accepted" : "local_segment_retained",log.str());
        if (continuous) {
          stale = {};
        } else if (!stale.reason.empty()) {
          reply.reason = "Local segment cannot reconnect continuously";
          retry_now = true;
        } else if (boundary && reply.at_boundary) {
          return fail("Local segment cannot reconnect continuously");
        }
      } else if (!stale.reason.empty()) {
        // The hierarchy may keep changing while the robot settles at the hold.
        retry_now = true;
      } else if (!retry_now) {
        request_template.prediction.rejoin_streak = 0;
        if ((reply.at_boundary && boundary) || reply.reason.find("NO_LOCAL_CONTINUATION") == 0) {
          return fail(reply.reason);
        }
        // A validated prefix may finish while a prediction based on an older
        // moving state is in flight. Retry once from its actual endpoint.
        reference.feedback(static_cast<float>(s),"local_prediction_rejected",reply.reason);
      }
      if (retry_now) {
        request_template.prediction.rejoin_streak = 0;
        if (!stale.exhausted) {retry(stale, s, reply.reason);}
      }
      next_request = clock();
      if (!retry_now) {
        next_request += std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(context.settings.period));
      }
    }
    const bool exhausted = sampler.empty() || local >= sampler.duration()-1e-9;
    const bool stale_limit = stale.exhausted || clock() >= stale.deadline;
    if (exhausted && stale_limit) {return fail(stale.reason + "; local prediction retry limit reached");}
    if (!worker.valid() && !stale_limit && (exhausted || clock() >= next_request)) {
      auto goal = request_template;
      goal.prediction.incumbent = active;
      goal.prediction.incumbent_elapsed = local;
      goal.prediction.start_progress = s;
      goal.prediction.maximum_progress = maximum;
      worker = std::async(std::launch::async,
        [&, goal = std::move(goal), exhausted, retries = stale]() mutable {
          Reply reply;
          reply.requested = goal.prediction.start_progress;
          reply.at_boundary = exhausted;
          reply.stale = std::move(retries);
          const auto & joint_names = goal.nominal_joints.joint_names;
          const auto attempt_canceled = [&] {return canceled() || clock() >= reply.stale.deadline;};
          const auto snapshot = [&](auto & scene) {
              return context.moveit.snapshot(joint_names, context.state_timeout, context.state_max_age,
                scene, reply.reason, attempt_canceled);
            };
          while (!attempt_canceled()) {
            goal.validation_id = 0;
            reply.reason.clear();
            reply.report = CheckAction::Result();
            planning_scene::PlanningScenePtr before, after;
            if (!snapshot(before)) {break;}
            before->getPlanningSceneMsg(goal.prediction.scene);
            const auto deadline = std::min<Deadline>(reply.stale.deadline,
              clock() + std::chrono::duration<double>(context.check_timeout));
            CheckHandle::WrappedResult result;
            if (!controllerRequest<CheckAction>(
                context.checker, goal, deadline, attempt_canceled, result, reply.reason)) {break;}
            if (result.result) {reply.report = std::move(*result.result);}
            if (!result.result || result.code != rclcpp_action::ResultCode::SUCCEEDED ||
              reply.report.outcome != CheckAction::Result::SUCCESS || !reply.report.validation_id)
            {
              reply.reason = result.result ? reply.report.code + ": " + reply.report.message :
                "Missing local prediction";
              break;
            }
            if (!snapshot(after)) {break;}
            moveit_msgs::msg::PlanningScene fresh;
            after->getPlanningSceneMsg(fresh);
            const auto & original = goal.prediction.scene;
            if (original.world != fresh.world ||
              original.allowed_collision_matrix != fresh.allowed_collision_matrix ||
              original.fixed_frame_transforms != fresh.fixed_frame_transforms ||
              original.link_padding != fresh.link_padding || original.link_scale != fresh.link_scale ||
              original.robot_state.attached_collision_objects != fresh.robot_state.attached_collision_objects)
            {
              reply.reason = "STALE_SCENE: collision geometry changed";
              break;
            }
            for (const auto * joint : after->getRobotModel()->getActiveJointModels()) {
              if (joint->getVariableCount() != 1) {continue;}
              const auto & name = joint->getVariableNames().front();
              if (std::find(joint_names.begin(), joint_names.end(), name) == joint_names.end() &&
                std::abs(after->getCurrentState().getVariablePosition(name) -
                before->getCurrentState().getVariablePosition(name)) > context.passive_joint_tolerance)
              {
                reply.reason = "STALE_SCENE: passive joint changed";
                return reply;
              }
            }
            goal.validation_id = reply.report.validation_id;
            if (!controllerRequest<CheckAction>(
                context.checker, goal, deadline, attempt_canceled, result, reply.reason)) {break;}
            reply.ok = result.result && result.code == rclcpp_action::ResultCode::SUCCEEDED &&
              result.result->outcome == CheckAction::Result::SUCCESS &&
              result.result->validation_id == goal.validation_id;
            if (attempt_canceled()) {
              reply.ok = false;
              break;
            }
            if (reply.ok) {return reply;}
            if (!result.result || result.result->code != "STALE_SNAPSHOT") {
              reply.reason = result.result ? result.result->code + ": " + result.result->message :
                "Missing local prediction revalidation";
              break;
            }
            reply.reason = result.result->code + ": " + result.result->message;
            if (!retry(reply.stale, reply.requested, reply.reason)) {break;}
            goal.prediction.rejoin_streak = 0;
            // Revalidate a new simulation and token from a fresh controller and scene snapshot.
          }
          if (clock() >= reply.stale.deadline) {
            reply.stale.exhausted = true;
            reply.reason = reply.stale.reason;
          }
          return reply;
        });
    }
    if (!sampler.empty()) {
      const double next = std::min(sampler.duration(),local+dt);
      const auto phase = segmentPhase(active,next);
      if (!reference.allows(phase.s, confirmed, measured)) {
        return fail(facing ? "Validated progress no longer agrees with the measured facing geometry" :
          "Validated progress no longer agrees with the measured tip");
      }
      const bool moving = dt > 0 && next > local;
      local = next; s = phase.s;
      double gained = s-maximum;
      maximum = std::max(maximum,s);
      no_progress = gained > 1e-8 ? 0.0 : no_progress+dt;
      if (!sampler.reference(local, stamp, last, error, !moving)) {return fail(error);}
      reference.publish({s, moving ? phase.rate : 0.0}, stamp, last);
      reference.tracking_feedback(s, tracking);
      if (s >= 1.0-1e-9 && reference.reached_goal(measured)) {
        const auto nominal = global.sample(1,0);
        planning_scene::PlanningScenePtr current;
        if (!context.moveit.snapshot(request_template.nominal_joints.joint_names,context.state_timeout,context.state_max_age,current,error,canceled))
        {return fail(error);}
        const auto & state = current->getCurrentState();
        double squared = 0.0;
        if (!facing) {
          const auto base_error = cartesianTrackingError(
            nominal.pose, state.getGlobalLinkTransform(context.base_frame), Eigen::Matrix3d::Identity());
          squared = base_error.head<3>().squaredNorm()/std::pow(context.settings.prediction.position_scale,2) +
            base_error.tail<3>().squaredNorm()/std::pow(context.settings.prediction.angle_scale,2);
        }
        for (size_t i = 0; i < request_template.nominal_joints.joint_names.size(); ++i) {
          squared += std::pow((state.getVariablePosition(request_template.nominal_joints.joint_names[i])-nominal.joints(i))/
            context.settings.prediction.angle_scale,2);
        }
        if (std::sqrt(squared) <= context.settings.prediction.recovery_threshold) {
          error = facing ? "Measured facing geometry and arms reached global endpoint" :
            "Measured tip and whole body reached global endpoint"; return true;
        }
      }
      if (no_progress > context.check_timeout && stale.reason.empty() &&
        (!exhausted || !worker.valid()))
      {
        return fail("No sustained local recovery; global replanning required");
      }
    } else if (facing) {
      reference.publish({s, 0.0}, stamp, last);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  error = "Predictive execution canceled"; return false;
}

}  // namespace sura_manipulation_actions
