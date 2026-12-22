#include "sura_manipulation_actions/predictive_execution.hpp"
#include "controller_action_request.hpp"
#include "predictive_pose_messages.hpp"
#include "sura_manipulation_actions/msg/disturbance_status.hpp"
#include <moveit/robot_model/revolute_joint_model.h>

#include <rclcpp/expand_topic_or_service_name.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <iomanip>
#include <locale>
#include <limits>
#include <optional>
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

void jsonNumber(std::ostream & out, double value)
{
  if (std::isfinite(value)) {out << value;} else {out << "null";}
}

void jsonString(std::ostream & out, const std::string & value)
{
  constexpr char hex[] = "0123456789abcdef";
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') {out << '\\' << static_cast<char>(c);}
    else if (c < 0x20) {out << "\\u00" << hex[c >> 4] << hex[c & 0x0f];}
    else {out << static_cast<char>(c);}
  }
  out << '"';
}

template<class Sample>
void jsonDiagnostics(std::ostream & out, const Sample & sample)
{
  out << '{';
  const std::pair<const char *, double> fields[] = {
    {"e_h_norm", sample.e_h_norm}, {"e_g_norm", sample.e_g_norm},
    {"e_t_norm", sample.e_t_norm}, {"e_n_norm", sample.e_n_norm},
    {"operational_coupling", sample.operational_coupling}, {"progress_predictor", sample.progress_predictor},
    {"d_rec", sample.d_rec}, {"rho", sample.rho}, {"r_g", sample.r_g}, {"sigma_min", sample.sigma_min}};
  bool first = true;
  for (const auto & [name, value] : fields) {
    if (!first) {out << ',';}
    first = false;
    out << '"' << name << "\":";
    jsonNumber(out, value);
  }
  out << '}';
}

bool stalePrediction(const std::string & reason)
{
  return reason.find("STALE_SNAPSHOT:") == 0 ||
    reason.find("PREDICTION_TIMEOUT:") == 0 || reason.find("CHECK_TIMEOUT:") == 0 || reason.find("CANCELED:") == 0;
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

void publishToolPaths(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & left_publisher,
  const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & right_publisher,
  const nav_msgs::msg::Path & left, const nav_msgs::msg::Path & right,
  const std_msgs::msg::Header & header)
{
  const auto publish = [&](const auto & publisher, auto path) {
      if (!publisher || path.poses.empty()) {return;}
      path.header = header;
      for (auto & pose : path.poses) {pose.header = path.header;}
      publisher->publish(path);
    };
  publish(left_publisher, left);
  publish(right_publisher, right);
}

void scaleSampleRate(WholeBodyNominalSample & sample, double scale)
{
  sample.joint_velocities *= scale;
  sample.base_rates *= scale;
  auto & twist = sample.twist;
  twist.linear.x *= scale;
  twist.linear.y *= scale;
  twist.linear.z *= scale;
  twist.angular.x *= scale;
  twist.angular.y *= scale;
  twist.angular.z *= scale;
}

struct StreamSample
{
  WholeBodyNominalSample body;
  PathPhase phase{};
};

struct Splice
{
  // Hermite correction matches the incoming position and velocity at t=0,
  // then removes both offsets at the end of the window.
  WholeBodyNominalSample offset;
  PathPhase phase{};
  double duration = 0.0;

  void start(const StreamSample & from, const StreamSample & to, double time)
  {
    duration = time;
    phase = {from.phase.s - to.phase.s, from.phase.rate - to.phase.rate};
    offset.joints = from.body.joints - to.body.joints;
    offset.joint_velocities = from.body.joint_velocities - to.body.joint_velocities;
    offset.base = baseCoordinates(from.body.pose, to.body.base) - to.body.base;
    offset.base_rates = from.body.base_rates - to.body.base_rates;
  }

  void apply(double elapsed, StreamSample & sample) const
  {
    if (elapsed >= duration) {return;}
    const auto [p, d, pd, dd] = spliceWeights(elapsed, duration);
    sample.body.joints += p * offset.joints + d * offset.joint_velocities;
    sample.body.joint_velocities += pd * offset.joints + dd * offset.joint_velocities;
    sample.body.base += p * offset.base + d * offset.base_rates;
    sample.body.base_rates += pd * offset.base + dd * offset.base_rates;
    const auto base = baseTrajectoryPoint(
      sample.body.base, sample.body.base_rates, BaseCoordinates::Zero(), nominalDuration(0));
    sample.body.pose = transformPose(base.transforms.front());
    sample.body.twist = base.velocities.front();
    sample.phase.s += p * phase.s + d * phase.rate;
    sample.phase.rate += pd * phase.s + dd * phase.rate;
    if (sample.phase.s < 0.0 || sample.phase.s > 1.0) {
      sample.phase.s = std::clamp(sample.phase.s, 0.0, 1.0);
      sample.phase.rate = 0.0;
    }
  }
};

struct LocalStream
{
  msg::LocalSegment segment;
  WholeBodyNominal sampler;
  std::vector<msg::PredictionSample> recovery_trace;
  bool terminal_rejoins = false;
  double start = 0.0;
};

enum class StreamSource {Nominal, Local, Hold};

struct Stream
{
  StreamSource source = StreamSource::Nominal;
  double origin = 0.0;
  double nominal_time = 0.0;
  double rate_scale = 1.0;

  std::shared_ptr<const LocalStream> local;
  StreamSample hold;
  Splice splice;

  double nominalTime(double time) const
  {
    return rate_scale == 1.0 ? nominal_time + time - origin :
      nominal_time + (time - origin) * rate_scale;
  }

  bool sample(double time, const WholeBodyNominal & nominal, const PredictiveReference & reference,
    StreamSample & value, std::string & error, bool keep_end_tangent = false) const
  {
    const double elapsed = std::max(0.0, time - origin);
    if (source == StreamSource::Hold) {
      value = hold;
    } else if (source == StreamSource::Local) {
      const double end = local->sampler.duration();
      const double local_time = local->start + elapsed;
      if (keep_end_tangent && local_time >= end) {
        // The control tick can straddle the endpoint. Seed a handoff with the
        // outgoing trajectory's left-hand tangent before considering a hold.
        if (!local->sampler.sample(end, value.body, error)) {return false;}
        value.phase = segmentPhase(local->segment, std::nextafter(end, 0.0));
        value.phase.s = local->segment.progress.back();
      } else {
        if (!local->sampler.sample(local_time, value.body, error)) {return false;}
        value.phase = segmentPhase(local->segment, local_time);
      }
    } else {
      const double global_time = nominal_time + elapsed * rate_scale;
      if (!nominal.sample(global_time, value.body, error)) {return false;}
      value.phase = reference.nominal_phase(global_time);
      if (global_time >= reference.duration) {value.phase.rate = 0.0;}
      if (rate_scale != 1.0) {
        value.phase.rate *= rate_scale;
        scaleSampleRate(value.body, rate_scale);
      }
    }
    splice.apply(elapsed, value);
    return true;
  }
};

void stopSample(StreamSample & sample)
{
  sample.body.joint_velocities.setZero();
  sample.body.base_rates.setZero();
  sample.body.twist = geometry_msgs::msg::Twist();
  sample.phase.rate = 0.0;
}

void referenceMessage(const StreamSample & sample, const WholeBodyNominal & nominal,
  const rclcpp::Time & stamp, msg::RobotNominalReference & message)
{
  message.header.frame_id = nominal.frame();
  message.header.stamp = stamp;
  message.base_pose = poseMessage(sample.body.pose, nominal.frame(), stamp).pose;
  message.base_twist = sample.body.twist;
  message.joint_names = nominal.joint_names();
  message.positions.assign(sample.body.joints.data(), sample.body.joints.data() + sample.body.joints.size());
  message.velocities.assign(sample.body.joint_velocities.data(),
    sample.body.joint_velocities.data() + sample.body.joint_velocities.size());
}

bool sampleWindow(const Stream & stream, const WholeBodyNominal & nominal,
  const PredictiveReference & reference, double start, double duration,
  msg::LocalSegment & segment, std::string & error)
{
  segment.joints.header.frame_id = segment.base.header.frame_id = nominal.frame();
  segment.joints.joint_names = nominal.joint_names();
  segment.base.joint_names = {"floating_base"};
  const int count = static_cast<int>(std::clamp(std::ceil(duration / 0.02), 1.0, 1000.0));
  for (int i = 0; i <= count; ++i) {
    const double time = duration * i / count;
    StreamSample sample;
    if (!stream.sample(start + time, nominal, reference, sample, error)) {return false;}
    auto & joint = segment.joints.points.emplace_back();
    joint.time_from_start = nominalDuration(time);
    joint.positions.assign(sample.body.joints.data(), sample.body.joints.data() + sample.body.joints.size());
    joint.velocities.assign(sample.body.joint_velocities.data(),
      sample.body.joint_velocities.data() + sample.body.joint_velocities.size());
    auto base = baseTrajectoryPoint(sample.body.base, sample.body.base_rates,
      BaseCoordinates::Zero(), joint.time_from_start);
    base.accelerations.clear();
    segment.base.points.push_back(std::move(base));
    segment.progress.push_back(sample.phase.s);
    segment.progress_rates.push_back(sample.phase.rate);
  }
  return true;
}

bool followsRecovery(const LocalStream & local, double elapsed, const ToolPoses & measured,
  double position, double orientation, bool facing)
{
  const auto & trace = local.recovery_trace;
  if (trace.empty()) {return false;}
  const auto sample = std::lower_bound(trace.begin(), trace.end(), local.start + elapsed,
    [](const auto & point, double time) {return point.elapsed < time;});
  const auto & expected = sample == trace.end() ? trace.back() : *sample;
  const auto close = [&](const auto & pose, const auto & actual) {
      const auto & p = pose.position;
      const auto & q = pose.orientation;
      return (Eigen::Vector3d(p.x, p.y, p.z) - actual.translation()).norm() <= position &&
        Eigen::Quaterniond(q.w, q.x, q.y, q.z).angularDistance(Eigen::Quaterniond(actual.rotation())) <= orientation;
    };
  return close(expected.tip_pose, measured.left) &&
    (!facing || close(expected.right_tool_pose, measured.right));
}

double timeAtProgress(const PredictiveReference & reference, double progress)
{
  if (progress <= reference.initial_progress) {return 0.0;}
  if (progress >= 1.0) {return reference.duration;}
  double low = 0.0, high = reference.duration;
  for (int i = 0; i < 44; ++i) {
    const double mid = (low + high) / 2.0;
    if (reference.nominal_phase(mid).s < progress) {low = mid;}
    else {high = mid;}
  }
  return high;
}

struct SampleOffset
{
  double joint = std::numeric_limits<double>::infinity();
  double position = 0.0, orientation = 0.0;
};

SampleOffset sampleOffset(const StreamSample & a, const StreamSample & b, bool facing)
{
  SampleOffset offset;
  if (a.body.joints.size() != b.body.joints.size()) {return offset;}
  offset.joint = (a.body.joints - b.body.joints).lpNorm<Eigen::Infinity>();
  if (!facing) {
    offset.position = (a.body.pose.translation() - b.body.pose.translation()).norm();
    offset.orientation = Eigen::Quaterniond(a.body.pose.rotation()).angularDistance(
      Eigen::Quaterniond(b.body.pose.rotation()));
  }
  return offset;
}

bool continuous(const StreamSample & a, const StreamSample & b, const PredictiveExecutionContext & context,
  bool facing)
{
  const auto offset = sampleOffset(a, b, facing);
  return offset.joint <= context.joint_tolerance && offset.position <= context.base_position_tolerance &&
    offset.orientation <= context.base_orientation_tolerance;
}

// A held local endpoint can differ from the global nominal in the null space.
// The splice removes that offset, so it only has to be small enough to blend.
bool rejoinable(const StreamSample & a, const StreamSample & b, const PredictiveExecutionContext & context,
  bool facing)
{
  const auto & settings = context.settings;
  const auto limit = [](double value, double inherited) {return value > 0.0 ? value : inherited;};
  const auto offset = sampleOffset(a, b, facing);
  return offset.joint <= limit(settings.rejoin_joint_tolerance, context.joint_tolerance) &&
    offset.position <= limit(settings.rejoin_base_position_tolerance, context.base_position_tolerance) &&
    offset.orientation <= limit(settings.rejoin_base_orientation_tolerance, context.base_orientation_tolerance);
}

}  // namespace

bool LocalPlannerSettings::load(rclcpp_lifecycle::LifecycleNode & node, std::string & error)
{
  enabled = parameter<bool>(node, "local_planner.enabled", false);
  period = parameter<double>(node, "local_planner.period", 0.5);
  auto & settings = prediction;
  settings.explore = parameter<bool>(node, "local_planner.explore", true);
  settings.progress_policy = parameter<std::string>(node, "local_planner.progress_policy", "full");
  if (settings.progress_policy != "full" && settings.progress_policy != "monotone" &&
    settings.progress_policy != "hold")
  {
    error = "Unknown local_planner.progress_policy '" + settings.progress_policy +
      "': expected full, monotone or hold";
    return false;
  }
  const auto baseline_name = parameter<std::string>(node, "local_planner.baseline", "none");
  if (baseline_name == "none") {baseline = LocalPlannerBaseline::None;}
  else if (baseline_name == "nominal_wt") {baseline = LocalPlannerBaseline::StpikNominal;}
  else if (baseline_name == "slowed") {baseline = LocalPlannerBaseline::Slowed;}
  else if (baseline_name == "stop_and_recover") {baseline = LocalPlannerBaseline::StopAndRecover;}
  else {
    error = "Unknown local_planner.baseline '" + baseline_name +
      "': expected none, nominal_wt, slowed or stop_and_recover";
    return false;
  }
  if (baseline != LocalPlannerBaseline::None) {settings.explore = false;}
  slowed_rate_scale = parameter<double>(node, "local_planner.slowed.rate_scale", 0.5);
  slowed_error_threshold = parameter<double>(node, "local_planner.slowed.error_threshold", 0.15);
  nominal_tolerance = parameter<double>(node, "local_planner.stop_and_recover.nominal_tolerance", 0.15);
  operational_tolerance = parameter<double>(node, "local_planner.stop_and_recover.operational_tolerance", 0.05);
  rejoin_joint_tolerance = parameter<double>(node, "local_planner.rejoin_joint_tolerance", 0.0);
  rejoin_base_position_tolerance = parameter<double>(node, "local_planner.rejoin_base_position_tolerance", 0.0);
  rejoin_base_orientation_tolerance =
    parameter<double>(node, "local_planner.rejoin_base_orientation_tolerance", 0.0);
  rejoin_joint_speed = parameter<double>(node, "local_planner.rejoin_joint_speed", 0.0);
  rejoin_linear_speed = parameter<double>(node, "local_planner.rejoin_linear_speed", 0.0);
  rejoin_angular_speed = parameter<double>(node, "local_planner.rejoin_angular_speed", 0.0);
  recovery_timeout = parameter<double>(node, "local_planner.recovery_timeout", 0.0);
  if (!std::isfinite(slowed_rate_scale) || slowed_rate_scale < 0.0 || slowed_rate_scale >= 1.0) {
    error = "local_planner.slowed.rate_scale must be finite and in [0, 1)";
    return false;
  }
  for (const auto & [name, value] : {
      std::make_pair("slowed.error_threshold", slowed_error_threshold),
      std::make_pair("stop_and_recover.nominal_tolerance", nominal_tolerance),
      std::make_pair("stop_and_recover.operational_tolerance", operational_tolerance),
      std::make_pair("rejoin_joint_tolerance", rejoin_joint_tolerance),
      std::make_pair("rejoin_base_position_tolerance", rejoin_base_position_tolerance),
      std::make_pair("rejoin_base_orientation_tolerance", rejoin_base_orientation_tolerance),
      std::make_pair("rejoin_joint_speed", rejoin_joint_speed),
      std::make_pair("rejoin_linear_speed", rejoin_linear_speed),
      std::make_pair("rejoin_angular_speed", rejoin_angular_speed),
      std::make_pair("recovery_timeout", recovery_timeout)})
  {
    if (!std::isfinite(value) || value < 0.0) {
      error = std::string("local_planner.") + name + " must be finite and nonnegative";
      return false;
    }
  }
  settings.progress_rate_scale = parameter<double>(node, "local_planner.progress_rate_scale", 1.0);
  settings.dt = parameter<double>(node, "local_planner.dt", settings.dt);
  settings.horizon = parameter<double>(node, "local_planner.horizon", 1.0);
  settings.budget = parameter<double>(node, "local_planner.budget", 0.25);
  settings.recovery_budget = parameter<double>(node, "local_planner.recovery_budget", settings.recovery_budget);
  blend_time = parameter<double>(node, "local_planner.blend_time", 0.2);
  lookahead = parameter<double>(node, "local_planner.lookahead", 0.0);
  if (!std::isfinite(blend_time) || blend_time <= 0.0 ||
    !std::isfinite(lookahead) || lookahead < 0.0 ||
    !std::isfinite(settings.horizon) || settings.horizon <= 0.0 ||
    !std::isfinite(period) || period <= 0.0)
  {
    error = "Local planner blend time, period and horizon must be finite and positive, and lookahead finite and nonnegative";
    return false;
  }
  if (!std::isfinite(settings.dt) || settings.dt < 1e-6 ||
    settings.horizon / settings.dt > 10000)
  {
    error = "Local planner dt must be at least 1e-6 s, with at most 10000 horizon steps";
    return false;
  }
  if (!std::isfinite(settings.budget) || settings.budget <= 0.0 ||
    !std::isfinite(settings.recovery_budget) || settings.recovery_budget <= 0.0)
  {
    error = "Local planner budget and recovery budget must be finite and positive";
    return false;
  }
  if (lookahead == 0.0) {lookahead = settings.horizon;}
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
  settings.allow_region_recovery =
    parameter<bool>(node, "local_planner.allow_region_recovery", settings.allow_region_recovery);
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

double LocalPlannerSettings::rejoinBlendTime(
  double joint, double position, double orientation, double minimum) const
{
  // The cubic splice peaks at 1.5 times its mean speed.
  double duration = minimum;
  for (const auto & [offset, speed] : {std::make_pair(joint, rejoin_joint_speed),
      std::make_pair(position, rejoin_linear_speed), std::make_pair(orientation, rejoin_angular_speed)})
  {
    if (speed > 0.0) {duration = std::max(duration, 1.5 * offset / speed);}
  }
  return duration;
}

double LocalPlannerSettings::baselineRate(
  const msg::RecoveryDiagnostics & diagnostics, double current_rate) const
{
  if (baseline == LocalPlannerBaseline::Slowed) {
    if (!std::isfinite(diagnostics.e_g_norm)) {return current_rate;}
    return diagnostics.e_g_norm > slowed_error_threshold ? slowed_rate_scale : 1.0;
  }
  if (baseline == LocalPlannerBaseline::StopAndRecover) {
    return std::isfinite(diagnostics.e_g_norm) && diagnostics.e_g_norm <= nominal_tolerance &&
           std::isfinite(diagnostics.e_h_norm) && diagnostics.e_h_norm <= operational_tolerance ?
           1.0 : 0.0;
  }
  return 1.0;
}

struct PredictivePaths::VisualizationState
{
  std::mutex mutex, publish_mutex;
  uint64_t accepted = 0;
  std_msgs::msg::Header header;
  Visualization::ConstSharedPtr latest;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr explored;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr left, right;

  void publish()
  {
    std::scoped_lock publish_lock(publish_mutex);
    Visualization::ConstSharedPtr paths;
    std_msgs::msg::Header stamp;
    {
      std::scoped_lock lock(mutex);
      if (!latest || latest->id != accepted) {return;}
      paths = std::move(latest);
      stamp = header;
    }
    explored->publish(exploredMarkers(stamp, paths->explored_paths));
    publishToolPaths(left, right, paths->left_path, paths->right_path, stamp);
  }
};

void PredictivePaths::configure(const rclcpp::Node::SharedPtr & node, const std::string & prefix, bool bimanual)
{
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  explored = node->create_publisher<visualization_msgs::msg::MarkerArray>(prefix + "/local_path", qos);
  base = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_base_path", qos);
  predicted = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_predicted_path", qos);
  if (bimanual) {right = node->create_publisher<nav_msgs::msg::Path>(prefix + "/local_predicted_right_path", qos);}
  subscription_.reset();
  visualization_ = std::make_shared<VisualizationState>();
  visualization_->explored = explored;
  visualization_->left = predicted;
  visualization_->right = right;
  visualization_timer_ = node->create_wall_timer(std::chrono::milliseconds(20),
    [state = visualization_] {state->publish();});
}

void PredictivePaths::clear(const std::string & frame, const rclcpp::Time & stamp) const
{
  std::scoped_lock publish_lock(visualization_->publish_mutex);
  {
    std::scoped_lock lock(visualization_->mutex);
    visualization_->accepted = 0;
    visualization_->latest.reset();
  }
  nav_msgs::msg::Path path;
  path.header.frame_id = frame;
  path.header.stamp = stamp;
  explored->publish(exploredMarkers(path.header));
  base->publish(path);
  predicted->publish(path);
  if (right) {right->publish(path);}
}

void PredictivePaths::watch(rclcpp::Node & node, const std::string & checker_action) const
{
  const auto action_name = rclcpp::expand_topic_or_service_name(
    checker_action, node.get_name(), node.get_namespace());
  const auto topic = action_name + "/local_prediction_visualization";
  if (subscription_ && visualization_topic_ == topic) {return;}
  visualization_topic_ = topic;
  subscription_ = node.create_subscription<Visualization>(topic, rclcpp::QoS(4),
    [state = visualization_](Visualization::ConstSharedPtr message) {
      std::scoped_lock lock(state->mutex);
      if (state->accepted && message->id < state->accepted) {return;}
      state->latest = std::move(message);
    });
}

void PredictivePaths::acceptVisualization(
  uint64_t id, const std::string & frame, const rclcpp::Time & stamp) const
{
  std::scoped_lock lock(visualization_->mutex);
  visualization_->accepted = id;
  visualization_->header.frame_id = frame;
  visualization_->header.stamp = stamp;
}

void emitLocalDiagnostics(const PredictiveReference & reference, double time, double progress,
  bool recovering, uint64_t disturbance_id, const CheckAction::Result * report,
  bool validated, const std::string & reason)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(std::numeric_limits<double>::max_digits10) << "{\"time\":";
  jsonNumber(out, time);
  out << ",\"s\":"; jsonNumber(out, progress);
  out << ",\"mode\":\"" << (recovering ? "recovery" : "nominal") << "\",\"disturbance_id\":" << disturbance_id
      << ",\"validated\":" << (validated ? "true" : "false") << ",\"selected_strategy\":";
  if (report && !report->selected_strategy.empty()) {jsonString(out, report->selected_strategy);}
  else {out << "null";}
  out << ",\"outcome\":";
  if (report) {out << static_cast<unsigned>(report->outcome);} else {out << "null";}
  out << ",\"code\":"; jsonString(out, report ? report->code : "NO_RESULT");
  out << ",\"recovery_required\":";
  if (report) {out << (report->recovery_required ? "true" : "false");} else {out << "null";}
  out << ",\"reason\":"; jsonString(out, reason);
  // The predictor fills rho at measureInitial, together with the decision
  // diagnostics. Early action errors can carry a default-initialized result.
  const bool decision = report && !report->rho.empty();
  const bool trace = report && !report->trace.empty();
  const bool computed = report && (decision || trace || report->nominal_checked);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  out << ",\"continuation_cost\":"; jsonNumber(out, computed ? report->continuation_cost : nan);
  out << ",\"segment_cost\":"; jsonNumber(out, computed ? report->segment_cost : nan);
  out << ",\"compute_seconds\":"; jsonNumber(out, computed ? report->compute_seconds : nan);
  out << ",\"first\":";
  if (decision) {jsonDiagnostics(out, report->decision_diagnostics);}
  else if (trace) {jsonDiagnostics(out, report->trace.front());}
  else {out << "null";}
  out << ",\"last\":";
  if (trace) {jsonDiagnostics(out, report->trace.back());}
  else if (decision) {jsonDiagnostics(out, report->decision_diagnostics);}
  else {out << "null";}
  out << '}';
  reference.feedback(static_cast<float>(progress), "local_diagnostics", out.str());
}

bool executePredictive(const PredictiveExecutionContext & context, const PredictiveReference & reference,
  CheckAction::Goal request_template, msg::RobotNominalReference & last, std::string & error)
{
  const auto & frame = request_template.trajectory.header.frame_id;
  const bool facing = !request_template.facing_path.points.empty();
  WholeBodyNominal nominal;
  if (!nominal.init(request_template.nominal_joints, request_template.nominal_base, error)) {return false;}
  auto progress = std::move(request_template.prediction.global_progress);
  request_template.prediction = context.settings.prediction;
  auto & history = request_template.prediction;
  history.global_progress = std::move(progress);
  history.blend_time = context.settings.blend_time;
  const auto baseline = context.settings.baseline;
  if (baseline != LocalPlannerBaseline::None) {history.explore = false;}
  const bool hold_policy = history.progress_policy == "hold";
  const bool restricted_progress = hold_policy || history.progress_policy == "monotone";
  const bool stop_baseline = baseline == LocalPlannerBaseline::StopAndRecover;
  const bool adaptive_rate = stop_baseline || baseline == LocalPlannerBaseline::Slowed;
  double nominal_rate_scale = stop_baseline ? 0.0 : 1.0;

  context.paths.watch(context.parameter_node, context.checker_action);

  using DisturbanceStatus = msg::DisturbanceStatus;
  using DisturbanceAnchor = msg::DisturbanceAnchor;
  const auto transport = rclcpp::expand_topic_or_service_name(context.checker_action,
    context.parameter_node.get_name(), context.parameter_node.get_namespace()) + "/disturbance";
  auto latest_status = std::make_shared<DisturbanceStatus::ConstSharedPtr>();
  const auto disturbance_status = context.parameter_node.create_subscription<DisturbanceStatus>(
    transport + "/status", rclcpp::QoS(1).reliable().transient_local(),
    [latest_status](DisturbanceStatus::ConstSharedPtr status) {
      std::atomic_store(latest_status.get(), std::move(status));
    });
  struct FrozenDisturbance
  {
    rclcpp::Publisher<DisturbanceAnchor>::SharedPtr publisher;
    DisturbanceAnchor anchor;
    StreamSample command;
    Clock::time_point deadline;

    ~FrozenDisturbance()
    {
      if (!anchor.id || !rclcpp::ok()) {return;}
      try {
        anchor.cancel = true;
        publisher->publish(anchor);
      } catch (const std::exception &) {}
    }
  } disturbance;
  std::atomic<uint64_t> prediction_epoch{0};
  uint64_t handled_disturbance = 0;
  auto disturbed_prediction_deadline = Deadline::max();
  double paused = 0.0;


  struct Reply
  {
    CheckAction::Result report;
    double requested = 0.0;
    double dispatched = 0.0;
    double apply_at = 0.0;
    uint64_t id = 0, epoch = 0, disturbance_id = 0;
    bool ok = false, tracking_recovery = false, retryable = false, has_report = false, in_recovery = false;
    double snapshot_seconds = 0.0, check_seconds = 0.0, revalidation_seconds = 0.0;
    std::string reason;
    std::string timings() const
    {
      std::ostringstream out;
      out << "snapshot_s=" << snapshot_seconds << " controller_check_s=" << check_seconds
          << " revalidation_s=" << revalidation_seconds;
      return out.str();
    }
  };
  std::atomic_bool stop{false};
  const auto canceled = [&] {return stop.load() || !rclcpp::ok() || reference.canceled();};
  std::future<Reply> worker;
  struct CancelOnExit
  {
    std::atomic_bool & flag;
    ~CancelOnExit() {flag.store(true);}
  } cancel_on_exit{stop};
  std::optional<Reply> pending;
  StaleRetries stale;
  uint64_t nominal_retries = 0;
  auto next_tick = Clock::now();
  auto next_request = next_tick;
  const auto start = reference.now();
  auto previous = start;
  double previous_time = 0.0;
  double s = reference.initial_progress, confirmed = s, maximum = s;
  double stall_anchor = confirmed, stalled_for = 0.0, goal_wait = 0.0;
  double latency = 0.0, since_progress = 0.0;
  const double horizon = history.horizon;
  const double blend_time = std::min(context.settings.blend_time, horizon);
  const double recovery_timeout = context.settings.recovery_timeout > 0.0 ?
    context.settings.recovery_timeout : context.check_timeout;
  bool recovering = false, global_valid = true, global_healthy = true, local_valid = false;
  double rejoin_position = 0.005, rejoin_orientation = 0.01;
  Stream stream;
  stream.rate_scale = nominal_rate_scale;
  StreamSample previous_command;
  auto fail = [&](const std::string & reason) {
      error = reason;
      std::vector<double> positions;
      Eigen::Isometry3d base_pose;
      std::string unavailable;
      const auto & names = nominal.joint_names();
      if (context.moveit.observedState(names, frame, context.base_frame, 0.0,
          context.state_max_age, positions, base_pose, unavailable, canceled))
      {
        last.header.frame_id = frame;
        last.base_pose = poseMessage(base_pose, frame, reference.now()).pose;
        last.joint_names = names;
        last.positions = std::move(positions);
        last.velocities.assign(last.positions.size(), 0.0);
        last.base_twist = geometry_msgs::msg::Twist();
      }
      reference.feedback(static_cast<float>(s), "local_replan_required", error);
      return false;
    };
  const auto enter_recovery = [&](const std::string & reason) {
      if (recovering) {return;}
      recovering = true;
      reference.feedback(static_cast<float>(s), "local_mode_recovery", reason);
    };
  const auto rejoin = [&] {
      recovering = false;
      stale = {};
      history.incumbent_strategy.clear();
      history.rejoin_streak = 0;
      reference.feedback(static_cast<float>(s), "local_rejoined", "Global trajectory rejoined");
      reference.feedback(static_cast<float>(s), "local_mode_nominal", "Streaming the global trajectory");
    };
  const auto begin_splice = [&](Stream target, double time, const StreamSample & from) {
      StreamSample to;
      if (!target.sample(time, nominal, reference, to, error)) {return false;}
      double duration = blend_time;
      if (target.source == StreamSource::Nominal) {
        const auto offset = sampleOffset(from, to, facing);
        duration = context.settings.rejoinBlendTime(
          offset.joint, offset.position, offset.orientation, blend_time);
      }
      target.splice.start(from, to, duration);
      if (restricted_progress || adaptive_rate) {target.splice.phase = {};}
      stream = std::move(target);
      return true;
    };
  const auto global_at = [&](double time, const StreamSample & command) {
      Stream target;
      target.origin = time;
      target.nominal_time = stream.source == StreamSource::Nominal ?
        stream.nominalTime(time) : timeAtProgress(reference, command.phase.s);
      target.rate_scale = nominal_rate_scale;
      return target;
    };
  const auto retry_limited = [&] {return recovering || stream.source == StreamSource::Hold;};
  const auto retry = [&](const Reply & reply) {
      history.rejoin_streak = 0;
      if (!retry_limited()) {
        reference.feedback(static_cast<float>(s), "local_prediction_retry",
          "attempt=" + std::to_string(++nominal_retries) + " " + reply.reason + " " + reply.timings());
        return;
      }
      stale.reason = reply.reason;
      if (stale.deadline == Deadline::max()) {
        stale.deadline = Clock::now() + std::chrono::duration<double>(context.settings.stale_retry_timeout);
      }
      stale.exhausted = stale.attempts >= context.settings.stale_retries || Clock::now() >= stale.deadline;
      if (!stale.exhausted) {
        reference.feedback(static_cast<float>(s), "local_prediction_retry",
          "attempt=" + std::to_string(++stale.attempts) + " " + reply.reason + " " + reply.timings());
      }
    };

  reference.feedback(static_cast<float>(s), "local_mode_nominal", "Streaming the global trajectory");
  while (!canceled()) {
    const auto stamp = reference.now();
    double time = (stamp - start).seconds() - paused;
    const double dt = (stamp - previous).seconds();
    if (dt < 0.0) {return fail("Local prediction invalidated by backward ROS time jump");}
    previous = stamp;

    const auto injection = std::atomic_load(latest_status.get());
    if (disturbance.anchor.id) {
      paused += dt;
      time -= dt;
      if (!injection || injection->id < disturbance.anchor.id ||
        (injection->id == disturbance.anchor.id && !injection->finished))
      {
        if (Clock::now() >= disturbance.deadline) {return fail("Disturbance application timed out");}
        referenceMessage(disturbance.command, nominal, stamp, last);
        reference.publish(disturbance.command.phase, stamp, last);
        disturbance.publisher->publish(disturbance.anchor);
        next_tick = std::max(next_tick + std::chrono::milliseconds(10), Clock::now());
        std::this_thread::sleep_until(next_tick);
        continue;
      }
      const bool applied = injection->id > disturbance.anchor.id || injection->applied;
      disturbance.anchor.id = 0;
      if (applied) {
        // A pre-disturbance prediction describes a different initial state.
        // Restart the global clock at this phase and evaluate the measured state.
        stream = global_at(time, disturbance.command);
        stream.nominal_time = timeAtProgress(reference, disturbance.command.phase.s);
        global_valid = global_healthy = true;
        local_valid = false;
        stale = {};
        stalled_for = goal_wait = since_progress = 0.0;
        history.incumbent_strategy.clear();
        history.rejoin_streak = 0;
        next_request = Clock::now();
        disturbed_prediction_deadline = next_request + std::chrono::duration<double>(context.check_timeout);
      }
    }
    const bool awaiting_disturbed_prediction = disturbed_prediction_deadline != Deadline::max();

    StreamSample command;
    if (!stream.sample(time, nominal, reference, command, error, true)) {return fail(error);}
    if (injection && injection->id > handled_disturbance && !injection->finished &&
      reference.disturbance_target && command.phase.s >= injection->trigger_progress)
    {
      const double trigger = injection->trigger_progress;
      // Select the crossing rather than the next executor tick when the
      // currently sampled stream brackets the requested progress.
      if (trigger >= 0.0 && time > previous_time) {
        StreamSample before;
        if (!stream.sample(previous_time, nominal, reference, before, error)) {return fail(error);}
        if (before.phase.s < trigger) {
          double lo = previous_time, hi = time;
          for (int i = 0; i < 32; ++i) {
            const double mid = (lo + hi) / 2.0;
            StreamSample sampled;
            if (!stream.sample(mid, nominal, reference, sampled, error)) {return fail(error);}
            if (sampled.phase.s < trigger) {lo = mid;} else {hi = mid;}
          }
          if (!stream.sample(hi, nominal, reference, command, error)) {return fail(error);}
          command.phase.s = trigger;
          paused += time - hi;
          time = hi;
        }
      }
      stopSample(command);
      ProgressNominal geometric;
      if (!geometric.init(request_template.nominal_joints, request_template.nominal_base,
          history.global_progress, error, facing)) {return fail(error);}
      std::vector<size_t> continuous;
      if (const auto & model = context.moveit.model()) {
        for (size_t i = 0; i < nominal.joint_names().size(); ++i) {
          const auto * joint = dynamic_cast<const moveit::core::RevoluteJointModel *>(
            model->getJointOfVariable(nominal.joint_names()[i]));
          if (joint && joint->isContinuous()) {continuous.push_back(i);}
        }
      }
      geometric.unwrapContinuous(continuous);
      if (!disturbance.publisher) {
        disturbance.publisher = context.parameter_node.create_publisher<DisturbanceAnchor>(
          transport + "/anchor", rclcpp::QoS(1).reliable());
      }
      disturbance.command = command;
      disturbance.deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(35.0 + injection->settle_timeout));
      disturbance.anchor = DisturbanceAnchor();
      auto & anchor = disturbance.anchor;
      anchor.id = handled_disturbance = injection->id;
      anchor.progress = s = command.phase.s;
      anchor.position_scale = history.position_scale;
      anchor.angle_scale = history.angle_scale;
      anchor.fixed_base = facing;
      referenceMessage(command, nominal, stamp, anchor.command);
      referenceMessage({geometric.sample(s, 0.0), {s, 0.0}}, nominal, stamp, anchor.nominal);
      reference.disturbance_target(anchor);
      referenceMessage(command, nominal, stamp, last);
      reference.publish(command.phase, stamp, last);
      disturbance.publisher->publish(anchor);
      previous_command = command;
      previous_time = time;
      ++prediction_epoch;
      pending.reset();
      next_tick = std::max(next_tick + std::chrono::milliseconds(10), Clock::now());
      std::this_thread::sleep_until(next_tick);
      continue;
    }
    previous_time = time;
    ToolPoses measured;
    if (!reference.measure(command.phase.s, measured, error)) {return fail(error);}
    confirmed = reference.confirm(confirmed, measured);
    BaseCoordinates tracking;
    std::string tracking_reason;
    const bool tracking_ok = reference.track(command.phase.s, time, measured, tracking, tracking_reason);
    const bool tracking_progress = std::abs(confirmed - stall_anchor) > 1e-3;
    // A tool within the rejoin tolerance of its reference is tracking it. Near the end
    // of a path the projected progress can lag slightly without the motion being stuck.
    const bool on_reference = tracking_ok &&
      reference.rejoined(measured, command.phase, command.body, rejoin_position, rejoin_orientation);
    if (tracking_progress || on_reference || std::abs(command.phase.s - confirmed) <= 1e-4) {
      stalled_for = 0.0;
      stall_anchor = confirmed;
    } else if (command.phase.s < 1.0 && std::abs(command.phase.rate) > 1e-6) {
      stalled_for += dt;
    }
    const bool stalled = stalled_for >= std::max(1.0, horizon);
    if (!tracking_ok || stalled) {
      enter_recovery(stalled ? "Measured progress stalled" : tracking_reason);
    }

    if (worker.valid() && worker.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      pending = worker.get();
      if (pending->epoch != prediction_epoch.load()) {pending.reset();}
      else {
        emitLocalDiagnostics(reference, time, pending->requested, pending->in_recovery,
          pending->disturbance_id, pending->has_report ? &pending->report : nullptr,
          pending->ok, pending->reason.empty() && pending->has_report &&
          pending->report.outcome != CheckAction::Result::SUCCESS ? pending->report.message : pending->reason);
        if (pending->ok) {
          const double observed = time - pending->dispatched;
          latency = std::max(observed, 0.8 * latency + 0.2 * observed);
        }
      }
    }
    const bool exhausted = stream.source == StreamSource::Local &&
      time - stream.origin + stream.local->start >= stream.local->sampler.duration() - 1e-9;
    if (pending && (!pending->ok || time + 1e-9 >= pending->apply_at ||
      (!recovering && !pending->report.recovery_required && std::isfinite(pending->report.continuation_cost))))
    {
      auto reply = std::move(*pending);
      pending.reset();
      auto & report = reply.report;
      if (!reply.ok) {
        if (reply.retryable || stalePrediction(reply.reason) || !stale.reason.empty()) {
          retry(reply);
        } else {
          history.rejoin_streak = 0;
          reference.feedback(static_cast<float>(s), "local_prediction_rejected", reply.reason);
        }
      } else {
        disturbed_prediction_deadline = Deadline::max();
        stale = {};
        nominal_retries = 0;
        reference.feedback(static_cast<float>(s), "local_prediction_latency", reply.timings());
        if (adaptive_rate) {
          const double rate = context.settings.baselineRate(report.decision_diagnostics, nominal_rate_scale);
          if (rate != nominal_rate_scale && stream.source == StreamSource::Nominal) {
            // Keep the nominal clock continuous and any body splice in progress.
            stream.nominal_time += (time - stream.origin) * (stream.rate_scale - rate);
            stream.rate_scale = rate;
          }
          nominal_rate_scale = rate;
        }
        global_valid = std::isfinite(report.continuation_cost);
        global_healthy = global_valid && !report.recovery_required;
        if (report.nominal_checked) {
          rejoin_position = report.rejoin_position_tolerance;
          rejoin_orientation = report.rejoin_orientation_tolerance;
        }
        const bool needs_recovery = report.recovery_required || !global_valid;
        if (needs_recovery) {enter_recovery("Predicted nominal continuation is infeasible or stuck");}
        history.rejoin_streak = report.rejoin_streak;
        const bool rejoining = history.rejoin_periods == 0 ||
          report.rejoin_streak >= history.rejoin_periods || history.incumbent_strategy.empty();
        if (recovering && !needs_recovery && tracking_ok && !stalled && rejoining &&
          stream.source != StreamSource::Local && time - stream.origin >= stream.splice.duration)
        {
          if (stream.source == StreamSource::Hold) {
            auto target = global_at(time, command);
            StreamSample joined;
            if (!target.sample(time, nominal, reference, joined, error)) {return fail(error);}
            if (rejoinable(command, joined, context, facing) &&
              reference.rejoined(measured, joined.phase, joined.body, rejoin_position, rejoin_orientation))
            {
              if (!begin_splice(std::move(target), time, command)) {return fail(error);}
              if (hold_policy) {rejoin();}
            }
          }
        }
        if (recovering && report.outcome == CheckAction::Result::SUCCESS &&
          !report.segment.progress.empty() &&
          (report.selected_strategy != "nominal" ||
          (hold_policy && report.segment.progress.front() == report.segment.progress.back())))
        {
          auto candidate = std::make_shared<LocalStream>();
          candidate->segment = report.segment;
          candidate->terminal_rejoins = report.segment_rejoined;
          if (candidate->segment.progress.size() < 2 ||
            candidate->segment.progress.size() != candidate->segment.joints.points.size() ||
            candidate->segment.joints.joint_names != nominal.joint_names() ||
            !candidate->sampler.init(candidate->segment.joints, candidate->segment.base, error))
          {return fail("Invalid local segment: " + error);}
          Stream target;
          target.source = StreamSource::Local;
          target.origin = time;
          target.local = candidate;
          StreamSample joined;
          // Prefer the forecast splice point. Trim elapsed trusted motion only
          // when the late candidate matches the command that actually ran.
          if (!target.sample(time, nominal, reference, joined, error)) {return fail(error);}
          const auto connects = [&] {
              const double phase_tolerance = 1e-6 + 0.025 *
                std::max(std::abs(command.phase.rate), std::abs(joined.phase.rate));
              const double phase_delta = joined.phase.s - command.phase.s;
              const bool phase_matches = hold_policy ? std::abs(phase_delta) <= 1e-9 :
                std::abs(phase_delta) <= phase_tolerance && (!restricted_progress || phase_delta >= 0.0);
              return phase_matches &&
                continuous(command, joined, context, facing);
            };
          if (!connects()) {
            candidate->start = std::max(0.0, time - reply.apply_at);
            if (!target.sample(time, nominal, reference, joined, error)) {return fail(error);}
          }
          const bool switching = !history.incumbent_strategy.empty() && history.rejoin_periods > 0;
          const bool improvement = report.segment_cost < report.continuation_cost - history.improvement;
          const bool accepted = connects() &&
            candidate->start + blend_time <= candidate->sampler.duration() + 1e-9 &&
            (stream.source != StreamSource::Local || exhausted || improvement || (switching && !rejoining));
          std::ostringstream details;
          details << "selected_strategy=" << report.selected_strategy << " rho=[";
          for (double rho : report.rho) {details << rho << ',';}
          details << "] sigma_min=";
          if (report.projected_singular_values.empty()) {details << "unavailable";}
          else {details << report.projected_singular_values.back();}
          details << " requested=" << reply.requested << " confirmed=" << confirmed
                  << " cost=" << report.segment_cost << " incumbent=" << report.continuation_cost
                  << " rank=" << report.hierarchy_rank << " configuration_error=" << report.configuration_error
                  << " clearance=" << report.minimum_clearance << " candidates=" << report.candidates
                  << " compute_s=" << report.compute_seconds << " constraints=";
          for (const auto & constraint : report.active_constraints) {details << constraint << ',';}
          reference.feedback(static_cast<float>(s),
            accepted ? "local_segment_accepted" : "local_segment_retained", details.str());
          if (accepted) {
            history.strategy_names = report.strategy_names;
            history.strategy_successes = report.strategy_successes;
            history.incumbent_strategy = report.selected_strategy;
            local_valid = true;
            if (reply.tracking_recovery) {candidate->recovery_trace = report.trace;}
            if (!begin_splice(std::move(target), time, command)) {return fail(error);}
          }
        }
        if (report.outcome == CheckAction::Result::SUCCESS && !report.segment.progress.empty()) {
          nav_msgs::msg::Path base_path, left, right;
          base_path.header.frame_id = frame;
          base_path.header.stamp = stamp;
          for (const auto & point : report.segment.base.points) {
            base_path.poses.push_back(poseMessage(transformPose(point.transforms.front()), frame, stamp));
          }
          context.paths.base->publish(base_path);
          left = report.left_path;
          right = report.right_path;
          if (left.poses.empty()) {
            for (const auto & sample : report.trace) {
              left.poses.emplace_back().pose = sample.tip_pose;
              if (facing) {right.poses.emplace_back().pose = sample.right_tool_pose;}
            }
          }
          publishToolPaths(context.paths.predicted, context.paths.right, left, right, base_path.header);
        } else if (report.outcome != CheckAction::Result::SUCCESS) {
          reference.feedback(static_cast<float>(s), "local_prediction_rejected", reply.reason);
        }
        context.paths.acceptVisualization(reply.id, frame, stamp);
      }
    }

    // Forecasts may arrive while a recovery prefix is still running. Once it
    // ends, the checked global continuation can carry execution through the gap.
    const bool nearing_local_end = stream.source == StreamSource::Local &&
      time - stream.origin + stream.local->start + blend_time >= stream.local->sampler.duration() - 1e-9;
    const bool global_allowed = global_valid && tracking_ok && !stalled &&
      reference.allows(command.phase.s, confirmed, measured);
    const bool rejoining = history.incumbent_strategy.empty() ||
      history.rejoin_streak >= history.rejoin_periods;
    const bool early_rejoin = stream.source == StreamSource::Local && stream.local->terminal_rejoins &&
      global_healthy && rejoining && time - stream.origin >= stream.splice.duration;
    if ((nearing_local_end || early_rejoin) && global_allowed && stream.origin != time &&
      (!hold_policy || (global_healthy && rejoining)))
    {
      auto target = global_at(time, command);
      StreamSample joined;
      if (!target.sample(time, nominal, reference, joined, error)) {return fail(error);}
      if (rejoinable(command, joined, context, facing) &&
        ((nearing_local_end && !hold_policy) ||
        reference.rejoined(measured, joined.phase, joined.body, rejoin_position, rejoin_orientation)))
      {
        if (!begin_splice(std::move(target), time, command)) {return fail(error);}
        if (hold_policy) {rejoin();}
      }
    }
    const bool diagnostic_hold = stop_baseline && nominal_rate_scale == 0.0;
    if (diagnostic_hold) {enter_recovery("Waiting for nominal and operational errors to settle");}
    if (recovering && !diagnostic_hold && !hold_policy &&
      stream.source == StreamSource::Nominal && global_allowed && global_healthy &&
      rejoining && time - stream.origin >= stream.splice.duration &&
      reference.rejoined(measured, command.phase, command.body, rejoin_position, rejoin_orientation))
    {rejoin();}

    const bool local_running = stream.source == StreamSource::Local &&
      time - stream.origin + stream.local->start < stream.local->sampler.duration() - 1e-9;
    const bool local_allowed = local_valid && local_running &&
      ((tracking_ok && reference.allows(command.phase.s, confirmed, measured)) ||
      followsRecovery(*stream.local, time - stream.origin, measured, rejoin_position, rejoin_orientation, facing) ||
      stream.origin == time);
    if ((stream.source == StreamSource::Nominal && recovering && !diagnostic_hold &&
      (hold_policy || !global_allowed)) ||
      (stream.source == StreamSource::Local && !local_allowed))
    {
      Stream hold;
      hold.source = StreamSource::Hold;
      hold.origin = time;
      hold.hold = previous_command.body.joints.size() ? previous_command : command;
      stopSample(hold.hold);
      stream = std::move(hold);
      next_request = Clock::now();
      command = stream.hold;
    }
    if (!stream.sample(time, nominal, reference, command, error)) {return fail(error);}
    if (dt <= 0.0) {stopSample(command);}
    s = command.phase.s;
    since_progress = s > maximum + 1e-8 ? 0.0 : since_progress + dt;
    maximum = std::max(maximum, s);
    referenceMessage(command, nominal, stamp, last);
    reference.publish(command.phase, stamp, last);
    reference.tracking_feedback(s, tracking);
    previous_command = command;

    const bool nominal_ended = stream.source == StreamSource::Nominal &&
      !diagnostic_hold && stream.nominalTime(time) >= reference.duration;
    if (nominal_ended && !recovering && !awaiting_disturbed_prediction && reference.reached_goal(measured)) {
      error = facing ? "Facing goal reached" : "Cartesian pose target reached";
      return true;
    }
    if (Clock::now() >= disturbed_prediction_deadline) {
      return fail("No validated prediction after disturbance application");
    }
    goal_wait = nominal_ended && !awaiting_disturbed_prediction ? goal_wait + dt : 0.0;
    if (nominal_ended && goal_wait > reference.goal_time_tolerance && !recovering) {
      return fail("Goal tracking tolerance timed out");
    }
    if (retry_limited() && (stale.exhausted || Clock::now() >= stale.deadline) &&
      stream.source != StreamSource::Local)
    {
      return fail(stale.reason + "; local prediction retry limit reached");
    }
    if (recovering && since_progress > recovery_timeout) {
      return fail("No sustained local recovery; global replanning required");
    }

    if (!worker.valid() && !pending && !stale.exhausted && Clock::now() < stale.deadline &&
      Clock::now() >= next_request)
    {
      const double ahead = std::max(context.settings.lookahead, latency + 0.04);
      // Leave room to blend out of a moving local segment. Anchoring the check
      // at its endpoint would postpone a ready continuation until the prefix
      // has already finished. A held segment can splice immediately.
      double offset = ahead;
      if (stream.source == StreamSource::Local) {
        offset = std::clamp(stream.local->sampler.duration() - stream.local->start -
          (time - stream.origin) - blend_time, 0.0, ahead);
      } else if (stream.source == StreamSource::Hold || nominal_rate_scale == 0.0) {
        offset = 0.0;
      }
      if (awaiting_disturbed_prediction) {offset = 0.0;}
      StreamSample anchor;
      if (!stream.sample(time + offset, nominal, reference, anchor, error)) {return fail(error);}
      auto goal = request_template;
      goal.prediction.start_progress = anchor.phase.s;
      goal.prediction.maximum_progress = std::max(maximum, anchor.phase.s);
      goal.prediction.application_offset = offset;
      goal.prediction.streamed_stamp = stamp;
      goal.prediction.force_recovery = !tracking_ok || stalled;
      goal.prediction.in_recovery = recovering || stream.source == StreamSource::Hold;
      goal.prediction.visualization_id = static_cast<uint64_t>(Clock::now().time_since_epoch().count());
      const Stream global_stream = global_at(time + offset, anchor);
      const auto stale_deadline = stale.deadline;
      next_request = Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(context.settings.period));
      worker = std::async(std::launch::async,
        [&, goal = std::move(goal), predicted = stream, global_stream, time, offset, ahead, horizon,
        stale_deadline, frame, epoch = prediction_epoch.load(), disturbance_id = handled_disturbance]() mutable {
          Reply reply;
          reply.epoch = epoch;
          reply.requested = goal.prediction.start_progress;
          reply.dispatched = time;
          reply.apply_at = time + offset;
          reply.id = goal.prediction.visualization_id;
          reply.disturbance_id = disturbance_id;
          reply.in_recovery = goal.prediction.in_recovery;
          reply.tracking_recovery = goal.prediction.force_recovery;
          if (context.settings.prediction_in_flight->load()) {
            reply.reason = "Previous controller action still awaiting a terminal response";
            reply.retryable = true;
            return reply;
          }
          const auto attempt_canceled = [&] {
              return canceled() || epoch != prediction_epoch.load() || Clock::now() >= stale_deadline;
            };
          if (!sampleWindow(predicted, nominal, reference, time, ahead + horizon,
              goal.prediction.streamed_prefix, reply.reason) ||
            !sampleWindow(global_stream, nominal, reference, time + offset, horizon,
              goal.prediction.global_continuation, reply.reason))
          {return reply;}
          // Check state freshness here. The controller captures and compares its own
          // task/model snapshot for the rollout and the validation token.
          const auto observed = [&] {
              std::vector<double> positions;
              Eigen::Isometry3d base_pose;
              return context.moveit.observedState(goal.nominal_joints.joint_names, frame,
                context.base_frame, context.state_timeout, context.state_max_age, positions,
                base_pose, reply.reason, attempt_canceled);
            };
          const auto snapshot_start = Clock::now();
          const bool captured = observed();
          reply.snapshot_seconds = std::chrono::duration<double>(Clock::now() - snapshot_start).count();
          if (!captured) {reply.retryable = true; return reply;}
          // Leave one period for transport, snapshot revalidation and the fine replay.
          const double budget = goal.prediction.in_recovery ?
            goal.prediction.recovery_budget : goal.prediction.budget;
          const double check_window = std::min(context.check_timeout, budget + context.settings.period);
          const auto check_start = Clock::now();
          const auto deadline = std::min<Deadline>(stale_deadline,
            check_start + std::chrono::duration<double>(check_window));
          CheckHandle::WrappedResult result;
          const auto request = [&] {
              return controllerRequest<CheckAction>(context.checker, goal, deadline, attempt_canceled,
                result, reply.reason, context.settings.prediction_in_flight);
            };
          const bool received = request();
          reply.check_seconds = std::chrono::duration<double>(Clock::now() - check_start).count();
          if (!received) {reply.retryable = true; return reply;}
          if (result.result) {
            reply.has_report = true;
            reply.report = std::move(*result.result);
            if (!reply.report.code.empty()) {reply.reason = reply.report.code + ": " + reply.report.message;}
          }
          if (!result.result || !reply.report.validation_id ||
            (reply.report.outcome != CheckAction::Result::SUCCESS && !reply.report.nominal_checked))
          {
            if (reply.reason.empty()) {reply.reason = "Missing local prediction";}
            reply.retryable = !result.result || result.code == rclcpp_action::ResultCode::CANCELED ||
              (reply.report.outcome == CheckAction::Result::SUCCESS && !reply.report.validation_id);
            return reply;
          }
          const auto revalidation_start = Clock::now();
          const auto revalidate = [&] {
              if (!observed()) {reply.retryable = true; return;}
              goal.validation_id = reply.report.validation_id;
              if (!request()) {reply.retryable = true; return;}
              reply.ok = !attempt_canceled() && result.result &&
                result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                result.result->outcome == CheckAction::Result::SUCCESS &&
                result.result->validation_id == goal.validation_id;
              if (!reply.ok) {
                reply.retryable = attempt_canceled() || !result.result ||
                  result.code == rclcpp_action::ResultCode::CANCELED;
                reply.reason = result.result ? result.result->code + ": " + result.result->message :
                  "Missing local prediction revalidation";
              }
            };
          revalidate();
          reply.revalidation_seconds =
            std::chrono::duration<double>(Clock::now() - revalidation_start).count();
          return reply;
        });
    }
    next_tick = std::max(next_tick + std::chrono::milliseconds(10), Clock::now());
    std::this_thread::sleep_until(next_tick);
  }
  error = "Predictive execution canceled";
  return false;
}

}  // namespace sura_manipulation_actions
