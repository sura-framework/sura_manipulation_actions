#include "sura_manipulation_actions/bimanual_cartesian_planner.hpp"
#include "sura_manipulation_actions/cartesian_trajectory_timing.hpp"
#include "sura_manipulation_actions/single_arm_cartesian_planner.hpp"
#include "sura_manipulation_actions/base_trajectory_sampling.hpp"

#include <moveit/robot_model/joint_model_group.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include "sura_manipulation_actions/dense_qp.hpp"

#include <Eigen/Cholesky>
#include <Eigen/SVD>

#include <algorithm>
#include <random>
#include <array>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace sura_manipulation_actions::bimanual_cartesian
{
Eigen::Isometry3d controlledTip(
  const Eigen::Isometry3d & tool, const std::optional<Eigen::Isometry3d> & offset,
  Eigen::MatrixXd * jacobian)
{
  if (!offset) {return tool;}
  if (jacobian) {
    const Eigen::Vector3d shift = tool.linear() * offset->translation();
    for (Eigen::Index i = 0; i < jacobian->cols(); ++i) {
      jacobian->col(i).head<3>() += jacobian->col(i).tail<3>().cross(shift);
    }
  }
  return tool * *offset;
}

bool InitialPostureOptions::valid() const
{
  for (double weight : {movement_weight, joint_weight, clearance_weight}) {
    if (!std::isfinite(weight) || weight < 0.0) {return false;}
  }
  for (double value : {joint_buffer, clearance_buffer, budget}) {
    if (!std::isfinite(value) || value <= 0.0) {return false;}
  }
  const double max_budget = std::chrono::duration<double>(
    std::chrono::steady_clock::duration::max() / 2).count();
  return candidates > 0 && stpik_candidates > 0 && budget < max_budget;
}

void InitialPostureProposal::select(const Candidate & candidate)
{
  facing = candidate.facing;
  repositioning = candidate.repositioning;
  proposed_cost = candidate.cost;
  largest_joint_move = candidate.largest_joint_move;
  minimum_joint_margin = candidate.minimum_joint_margin;
  minimum_clearance = candidate.minimum_clearance;
}

std::string InitialPostureProposal::summary() const
{
  std::ostringstream out;
  out.precision(5);
  out << "Measured cost " << measured_cost << ", proposed cost " << proposed_cost
      << ", largest joint move " << largest_joint_move
      << ", minimum joint margin " << minimum_joint_margin
      << ", minimum clearance " << minimum_clearance << " m";
  if (facing.trajectory && !repositioning.trajectory) {out << " (measured posture selected)";}
  return out.str();
}

msg::FacingPhases facingPhases(
  const facing::Reference & from, const facing::Reference & to, double stage,
  double stage_distance, const FacingGoal & goal, const Options & options)
{
  msg::FacingPhases phases;
  phases.stage = stage;
  if (stage <= 0.0) {return phases;}
  const double margin = options.facing_phase_distance_margin;
  phases.min_distance = std::max(options.facing_min_distance,
    std::min(from.distance, stage_distance) - margin);
  phases.max_distance = std::max(from.distance, stage_distance) + margin;
  if (options.facing_phase_max_distance > 0.0) {
    phases.max_distance = std::max(options.facing_min_distance,
      std::min(phases.max_distance, options.facing_phase_max_distance));
    phases.min_distance = std::min(phases.min_distance, phases.max_distance);
  }
  const auto between = [](const Eigen::Vector3d & a, const Eigen::Vector3d & b) {
      return std::atan2(a.cross(b).norm(), a.dot(b));
    };
  const auto & ramp = options.facing_ramp;
  const double pointing = ramp.apply(goal.pointing_tolerance, stage_distance, stage);
  phases.left_angle = options.facing_phase_pointing_margin +
    std::max(between(from.left_axis, to.left_axis), pointing);
  phases.right_angle = options.facing_phase_pointing_margin +
    std::max(between(from.right_axis, to.right_axis), pointing);
  // Roll errors between the initial one and zero, the short way round.
  const double initial = facing::wrapAngle(to.roll - from.roll);
  phases.roll_center = 0.5 * initial;
  phases.roll_half = 0.5 * std::abs(initial) + options.facing_phase_roll_margin +
    ramp.apply(goal.roll_tolerance, stage_distance, stage);
  return phases;
}

namespace
{
using Vector6 = Eigen::Matrix<double, 6, 1>;
using timing::seconds;
using timing::duration;
using timing::polynomial;
using timing::extrema;
using timing::validMessage;
using timing::interpolateSegment;
bool growSampleCount(double requested, int cap, int & count, std::string & error)
{
  if (!std::isfinite(requested) || requested < 0.0 || requested > cap) {
    error = "Segment exceeds the bounded interpolation validation budget";
    return false;
  }
  count = std::max(count, static_cast<int>(std::ceil(requested)));
  return true;
}

using qp::solveQp;

struct Waypoint
{
  Eigen::VectorXd q;
  double progress = 0.0;
};

struct Evaluation
{
  Eigen::Isometry3d arm_a = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d arm_b = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d relative = Eigen::Isometry3d::Identity();
  Eigen::MatrixXd arm_a_jacobian;
  Eigen::MatrixXd arm_b_jacobian;
  Eigen::MatrixXd relative_jacobian;
};

struct PostureMargins
{
  double joints = std::numeric_limits<double>::infinity();
  double joint_reserve = std::numeric_limits<double>::infinity();
  double clearance = std::numeric_limits<double>::infinity();
};

bool controllerSafety(const Options & options, bool single_arm = false)
{
  return !single_arm && options.self_collision_model != "moveit";
}

std::pair<double, double> positionBounds(
  const moveit::core::VariableBounds & bounds, const Options & options, const std::string & name,
  bool single_arm = false)
{
  double lower = bounds.position_bounded_ ? bounds.min_position_ : -OSQP_INFTY;
  double upper = bounds.position_bounded_ ? bounds.max_position_ : OSQP_INFTY;
  const auto tightened = options.tightened_limits.find(name);
  if (tightened != options.tightened_limits.end()) {
    lower = std::max(lower, tightened->second.first);
    upper = std::min(upper, tightened->second.second);
  }
  if (controllerSafety(options, single_arm)) {
    const auto task = options.tp_joint_limits.find(name);
    if (task != options.tp_joint_limits.end()) {
      const double margin = options.tp_joint_alpha + options.tp_activation_buffer;
      lower = std::max(lower, task->second.first + margin);
      upper = std::min(upper, task->second.second - margin);
    }
  }
  return {lower, upper};
}

bool collisionFree(
  const planning_scene::PlanningScene & scene, moveit::core::RobotState & state,
  const Options & options, bool single_arm, const char * subject, std::string * error = nullptr)
{
  if (controllerSafety(options, single_arm)) {
    if (options.controller_collision.capsules.empty()) {
      if (error) {*error = "Task Priority collision checking requires configured capsules";}
      return false;
    }
    if (!options.controller_collision.outsideActivation(state, options.tp_activation_buffer)) {
      if (error) {
        std::string pair;
        options.controller_collision.outsideActivation(state, options.tp_activation_buffer, &pair);
        *error = std::string(subject) + " violates Task Priority collision clearance: " + pair;
      }
      return false;
    }
    if (options.self_collision_model == "controller") {
      if (scene.getWorld()->size() == 0) {return true;}
      collision_detection::CollisionResult result;
      state.updateCollisionBodyTransforms();
      scene.getCollisionEnv()->checkRobotCollision(
        collision_detection::CollisionRequest(), result, state, scene.getAllowedCollisionMatrix());
      if (!result.collision) {return true;}
      if (error) {*error = std::string(subject) + " intersects the planning scene world";}
      return false;
    }
  }
  if (!scene.isStateColliding(state)) {return true;}
  if (error) {*error = std::string(subject) + " intersects the planning scene";}
  return false;
}

bool insidePhaseLimits(
  const Eigen::Isometry3d & left, const Eigen::Isometry3d & right,
  const facing::PureAxis & left_goal, const facing::PureAxis & right_goal, double roll,
  const msg::FacingPhases & phases, const Options & options, std::string & error)
{
  const auto distance = (right.translation() - left.translation()).norm();
  facing::Reference reference{left_goal.vector(), right_goal.vector(), roll, distance};
  const auto rows = facing::evaluate(left, right, {}, {},
    left_goal, right_goal, reference, options.facing_min_distance);
  if (!rows.valid) {error = "Tools are closer than the facing minimum distance"; return false;}
  if (!rows.roll_valid) {error = "Facing roll is undefined along the path"; return false;}
  if (distance < phases.min_distance - options.position_epsilon ||
    distance > phases.max_distance + options.position_epsilon)
  {error = "Tool distance leaves the orientation-phase limits"; return false;}
  if (rows.left_angle > phases.left_angle || rows.right_angle > phases.right_angle) {
    error = "Tool pointing leaves the orientation-phase limits"; return false;
  }
  if (std::abs(facing::wrapAngle(rows.error(4) - phases.roll_center)) > phases.roll_half) {
    error = "Relative roll leaves the orientation-phase limits"; return false;
  }
  return true;
}

class PlanningContext
{
public:
  PlanningContext(
    const planning_scene::PlanningSceneConstPtr & scene_input,
    const moveit::core::RobotState & start_input,
    const Arm & arm_a_input, const Arm & arm_b_input, const Pair & pair_input,
    const GoalSpec & goal_input, const Options & options_input,
    const BimanualCartesianPlanner::CancelCheck & cancel_input,
    const BimanualCartesianPlanner::Progress & progress_input, bool single_arm_input = false)
  : scene(scene_input), start(start_input), arm_a(arm_a_input), arm_b(arm_b_input),
    pair(pair_input), goal(goal_input), options(options_input), canceled(cancel_input),
    feedback(progress_input), single_arm(single_arm_input), deadline(std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(std::max(0.0, goal.planning_time)))) {}

  bool initialize(std::string & error)
  {
    if (!scene || scene->getRobotModel().get() != start.getRobotModel().get()) {
      error = "Planning scene and initial state must use the same robot model";
      return false;
    }
    if (!single_arm && (arm_a.name == arm_b.name || arm_a.group_name == arm_b.group_name)) {
      error = "Arm A and arm B must be distinct manipulators";
      return false;
    }
    const auto model = start.getRobotModel();
    trajectory_group_name = pair.group_name;
    if (single_arm) {
      const auto * candidate = model->hasJointModel(options.base_joint_name) ?
        model->getJointModel(options.base_joint_name) : nullptr;
      if (candidate && candidate->getType() == moveit::core::JointModel::FLOATING) {
        base_joint = candidate;
        base_link = model->getLinkModel(options.base_frame);
        if (!base_link || base_link->getParentJointModel() != base_joint ||
          base_joint->getParentLinkModel() != nullptr)
        {error = "Configured floating joint must be the vehicle root"; return false;}
        base_offset = 6;
        trajectory_group_name = arm_b.whole_body_group_name.empty() ?
          "base_" + arm_b.group_name : arm_b.whole_body_group_name;
        const auto * whole_body = model->getJointModelGroup(trajectory_group_name);
        if (!whole_body || !whole_body->hasJointModel(options.base_joint_name))
        {error = "Selected arm needs a whole-body group containing the floating root"; return false;}
      }
    }
    if (!Eigen::Map<const Eigen::VectorXd>(start.getVariablePositions(),
      static_cast<Eigen::Index>(start.getVariableCount())).allFinite())
    {error = "Initial robot state contains non-finite joint positions"; return false;}
    const auto * arm_a_group = single_arm ? nullptr : model->getJointModelGroup(arm_a.group_name);
    const auto * arm_b_group = model->getJointModelGroup(arm_b.group_name);
    const auto * joint_group = model->getJointModelGroup(pair.group_name);
    if ((!single_arm && (!arm_a_group || !arm_a_group->isChain())) ||
      !arm_b_group || !joint_group || !arm_b_group->isChain())
    {
      error = "Unknown planning group or manipulator group is not a serial chain";
      return false;
    }
    arm_a_tip = single_arm ? nullptr : model->getLinkModel(arm_a.tip_frame);
    arm_b_tip = model->getLinkModel(arm_b.tip_frame);
    if ((!single_arm && !arm_a_tip) || !arm_b_tip) {
      error = "Unknown manipulator tip frame";
      return false;
    }
    reference_frame = goal.reference_frame.empty() ? model->getModelFrame() : goal.reference_frame;
    if (reference_frame != model->getModelFrame()) {
      const auto * reference = model->getLinkModel(reference_frame);
      if (!reference || joint_group->getUpdatedLinkModelsSet().count(reference)) {
        error = "Relative reference frame must be a model link independent of the commanded arms";
        return false;
      }
      start.update();
      model_from_reference = start.getGlobalLinkTransform(reference);
    }
    auto active_names = [](const moveit::core::JointModelGroup * group) {
        std::set<std::string> out;
        for (const auto * joint : group->getActiveJointModels()) {out.insert(joint->getName());}
        return out;
      };
    const auto arm_a_names = single_arm ? std::set<std::string>() : active_names(arm_a_group);
    const auto arm_b_names = active_names(arm_b_group);
    if ((!single_arm && arm_a_names.empty()) || arm_b_names.empty()) {
      error = single_arm ? "Selected manipulator group must contain active joints" :
        "Both selected manipulator groups must contain active joints";
      return false;
    }
    const auto tip_contains = [](const moveit::core::LinkModel * tip,
      const std::set<std::string> & required) {
        std::set<std::string> ancestors;
        for (auto link = tip; link; link = link->getParentLinkModel()) {
          if (link->getParentJointModel()) {ancestors.insert(link->getParentJointModel()->getName());}
        }
        return std::includes(ancestors.begin(), ancestors.end(), required.begin(), required.end());
      };
    if ((!single_arm && !tip_contains(arm_a_tip, arm_a_names)) || !tip_contains(arm_b_tip, arm_b_names)) {
      error = "Configured tip must be downstream of every active joint of its manipulator";
      return false;
    }
    for (const auto * tip : {arm_a_tip, arm_b_tip}) {
      for (auto link = tip; link; link = link->getParentLinkModel()) {
        const auto * joint = link->getParentJointModel();
        if (joint && joint->getMimic()) {
          error = "Mimic joints inside an arm's tip chain are not supported: " + joint->getName();
          return false;
        }
      }
    }
    for (const auto * arm : {&arm_a, &arm_b}) {
      if (single_arm && arm == &arm_a) {continue;}
      const auto & expected = arm == &arm_a ? arm_a_names : arm_b_names;
      if (!arm->joint_names.empty() &&
        (std::set<std::string>(arm->joint_names.begin(), arm->joint_names.end()) != expected ||
        arm->joint_names.size() != expected.size()))
      {
        error = "Configured arm joints do not match the MoveIt group: " + arm->name;
        return false;
      }
    }
    for (const auto & name : arm_a_names) {
      if (arm_b_names.count(name)) {
        error = "Manipulator groups share an active joint: " + name;
        return false;
      }
    }
    std::set<std::string> combined = arm_a_names;
    combined.insert(arm_b_names.begin(), arm_b_names.end());
    if (combined.empty() || combined != active_names(joint_group)) {
      error = "Combined planning group must contain exactly the selected arms' active joints";
      return false;
    }
    if (base_offset) {
      auto expected = combined;
      expected.insert(options.base_joint_name);
      if (active_names(model->getJointModelGroup(trajectory_group_name)) != expected)
      {error = "Whole-body group must contain exactly the root and selected arm joints"; return false;}
      is_prismatic = {true, true, true, false, false, false};
    }
    for (const auto * joint : joint_group->getActiveJointModels()) {
      if (joint->isPassive()) {
        error = "Passive joints cannot be commanded by a Cartesian arm trajectory: " + joint->getName();
        return false;
      }
      if (joint->getVariableCount() != 1 ||
        (joint->getType() != moveit::core::JointModel::REVOLUTE &&
        joint->getType() != moveit::core::JointModel::PRISMATIC))
      {
        error = "Only independent revolute/prismatic arm joints are supported: " + joint->getName();
        return false;
      }
      joints.push_back(joint);
      joint_names.push_back(joint->getVariableNames().front());
      is_prismatic.push_back(joint->getType() == moveit::core::JointModel::PRISMATIC);
    }
    const Eigen::Index size = base_offset + static_cast<Eigen::Index>(joints.size());
    if (!options.weights.empty() && options.weights.size() != joints.size()) {
      error = "planning.weights must match the combined group's active joint count";
      return false;
    }
    joint_weights = Eigen::VectorXd::Zero(size);
    for (std::size_t i = 0; i < options.weights.size(); ++i) {
      joint_weights(base_offset + static_cast<Eigen::Index>(i)) = options.weights[i];
    }
    q0.resize(size); qnom.resize(size); lower.resize(size); upper.resize(size);
    vmax.resize(size); amax.resize(size);
    if (single_arm) {
      available_dofs = goal.available_dofs;
      if (available_dofs.empty()) {
        available_dofs.assign(6 + joints.size(), true);
        std::fill(available_dofs.begin(), available_dofs.begin() + 6, false);
      }
      if (available_dofs.size() != 6 + joints.size())
      {error = "available_dofs must contain six base axes followed by the selected arm joints"; return false;}
      if (!base_offset && std::any_of(available_dofs.begin(), available_dofs.begin() + 6,
        [](bool enabled) {return enabled;}))
      {error = "Base motion requires a floating vehicle joint in the robot model"; return false;}
    }
    if (base_offset) {
      start.update();
      base_reference_pose = start.getGlobalLinkTransform(base_link);
      q0.head<6>() = baseCoordinates(base_reference_pose);
      qnom.head<6>() = q0.head<6>();
      const auto & velocities = goal.base_velocity_limits.empty() ? options.base_velocity_limits : goal.base_velocity_limits;
      const auto & accelerations = goal.base_acceleration_limits.empty() ? options.base_acceleration_limits : goal.base_acceleration_limits;
      if ((!goal.base_lower_limits.empty() && goal.base_lower_limits.size() != 6) ||
        (!goal.base_upper_limits.empty() && goal.base_upper_limits.size() != 6) ||
        velocities.size() != 6 || accelerations.size() != 6 || options.base_weights.size() != 6)
      {error = "Base limits and movement weights must have six entries"; return false;}
      const double pitch_bound = std::acos(1.0e-4) - 1.0e-8;
      for (Eigen::Index axis = 0; axis < 6; ++axis) {
        const size_t index = static_cast<size_t>(axis);
        lower(axis) = goal.base_lower_limits.empty() ? -OSQP_INFTY : goal.base_lower_limits[index];
        upper(axis) = goal.base_upper_limits.empty() ? OSQP_INFTY : goal.base_upper_limits[index];
        if (axis == 4) {lower(axis) = std::max(lower(axis), -pitch_bound); upper(axis) = std::min(upper(axis), pitch_bound);}
        vmax(axis) = velocities[index] * options.velocity_scaling;
        amax(axis) = accelerations[index] * options.acceleration_scaling;
        joint_weights(axis) = options.base_weights[index];
        if (!std::isfinite(lower(axis)) || !std::isfinite(upper(axis)) || lower(axis) > upper(axis) ||
          q0(axis) < lower(axis) || q0(axis) > upper(axis) || !std::isfinite(vmax(axis)) ||
          !std::isfinite(amax(axis)) || vmax(axis) <= 0.0 || amax(axis) <= 0.0 ||
          !std::isfinite(joint_weights(axis)) || joint_weights(axis) < 0.0)
        {error = "Invalid base bounds, dynamic limits or initial pose"; return false;}
        if (!available_dofs[index]) {lower(axis) = upper(axis) = q0(axis);}
      }
    }
    for (Eigen::Index joint_index = 0; joint_index < static_cast<Eigen::Index>(joints.size()); ++joint_index) {
      const Eigen::Index i = base_offset + joint_index;
      const auto & name = joint_names[static_cast<std::size_t>(joint_index)];
      const auto & bounds = model->getVariableBounds(name);
      q0(i) = start.getVariablePosition(name);
      const auto tightened = options.tightened_limits.find(name);
      if (tightened != options.tightened_limits.end() &&
        (!std::isfinite(tightened->second.first) || !std::isfinite(tightened->second.second)))
      {
        error = "Non-finite configured position bounds: " + name; return false;
      }
      std::tie(lower(i), upper(i)) = positionBounds(bounds, options, name, single_arm);
      if (lower(i) > upper(i) || !std::isfinite(q0(i)) || q0(i) < lower(i) || q0(i) > upper(i)) {
        error = "Initial state is outside the effective position bounds: " + name; return false;
      }
      if (!bounds.velocity_bounded_ || !bounds.acceleration_bounded_ ||
        !std::isfinite(bounds.max_velocity_) || !std::isfinite(bounds.max_acceleration_) ||
        bounds.max_velocity_ <= 0.0 || bounds.max_acceleration_ <= 0.0)
      {
        error = "Robot model is missing positive velocity/acceleration limits: " + name; return false;
      }
      vmax(i) = bounds.max_velocity_ * options.velocity_scaling;
      amax(i) = bounds.max_acceleration_ * options.acceleration_scaling;
      if (!std::isfinite(vmax(i)) || !std::isfinite(amax(i)) || vmax(i) <= 0.0 || amax(i) <= 0.0) {
        error = "Scaled dynamic joint limits cannot be represented: " + name; return false;
      }
      qnom(i) = q0(i);
      const auto nominal = options.nominal_positions.find(name);
      if (nominal != options.nominal_positions.end()) {
        if (!std::isfinite(nominal->second) || nominal->second < lower(i) || nominal->second > upper(i)) {
          error = "Nominal joint posture is outside position bounds: " + name; return false;
        }
        qnom(i) = nominal->second;
      }
      if (single_arm && !available_dofs[6 + static_cast<size_t>(joint_index)]) {
        lower(i) = upper(i) = q0(i);
        qnom(i) = q0(i);
      }
    }
    start.update();
    const auto current = evaluate(q0);
    arm_a0 = current.arm_a;
    relative0 = current.relative;
    if (!single_arm && !initializeFacing(current, error)) {return false;}
    if (!valid(q0, 0.0, error)) {error = "Invalid initial state: " + error; return false;}
    return true;
  }

  // The reference starts at the measured geometry, so the initial error is zero.
  bool initializeFacing(const Evaluation & current, std::string & error)
  {
    const auto & request = goal.facing;
    if (!facing::pureAxis(request.left_pointing_axis, left_goal, error)) {
      error = "left_pointing_axis: " + error; return false;
    }
    if (!facing::pureAxis(request.right_pointing_axis, right_goal, error)) {
      error = "right_pointing_axis: " + error; return false;
    }
    if (!facing::endpoints(current.arm_a, current.arm_b, left_goal, right_goal, request.roll,
      request.distance, options.facing_min_distance, facing_start, facing_goal, error))
    {return false;}
    buildFacingPath();
    return preparePhase(error);
  }

  // The staged reference between facing_start and facing_goal.
  void buildFacingPath()
  {
    std::string ignored;
    // The joint-space phase needs an exact reference at the stage boundary.
    facing_path.init(facing::stagedKnots(facing_start, facing_goal,
      options.facing_orientation_fraction, &facing_stage, options.angular_step, 0.002, 8,
      options.facing_joint_phase ? phaseDistance() : goal.facing.orientation_phase_distance), ignored);
  }

  double phaseDistance() const
  {
    return goal.facing.orientation_phase_distance > 0.0 ?
      goal.facing.orientation_phase_distance : facing_start.distance;
  }

  bool preparePhase(std::string & error)
  {
    const double target = phaseDistance();
    phases = facingPhases(facing_start, facing_goal, facing_stage, target, goal.facing, options);
    if (!options.facing_joint_phase || facing_stage <= 0.0) {return true;}
    double unused = 0.0, angle = 0.0;
    facing::changes(facing_start, facing_goal, unused, angle);
    if (angle < options.angular_step && std::abs(target - facing_start.distance) < 0.002) {return true;}
    if (options.facing_phase_max_distance > 0.0 &&
      std::max(facing_start.distance, target) > options.facing_phase_max_distance)
    {
      error = "The start or orientation-phase distance exceeds planning.facing_phase_max_distance";
      return false;
    }
    phases.joint_phase = true;
    return true;
  }

  void prepareRepositioning()
  {
    repositioning = true;
    const double stage = options.facing_orientation_fraction > 0.0 ?
      options.facing_orientation_fraction : 1.0;
    phases = facingPhases(facing_start, facing_goal, stage, phaseDistance(), goal.facing, options);
    if (options.facing_phase_max_distance > 0.0) {
      phases.max_distance = std::min(phases.max_distance, options.facing_phase_max_distance);
    }
    facing_stage = phases.stage = 1.0;
    phases.joint_phase = true;
  }

  facing::Rows facingRows(const Evaluation & current, double progress, bool jacobians) const
  {
    static const Eigen::MatrixXd empty;
    return facing::evaluate(current.arm_a, current.arm_b,
      jacobians ? current.arm_a_jacobian : empty, jacobians ? current.arm_b_jacobian : empty,
      left_goal, right_goal, facing_path.sample(progress), options.facing_min_distance);
  }

  // Row tolerances and weights of the six task rows (slack/merit form).
  Vector6 rowTolerances(double progress) const
  {
    Vector6 out;
    if (single_arm) {
      out.head<3>() = goal.relative_position_tolerance;
      out.tail<3>() = goal.relative_orientation_tolerance;
    } else {
      out.head<4>().setConstant(goal.facing.pointing_tolerance / std::sqrt(2.0));
      out(4) = goal.facing.roll_tolerance;
      out(5) = goal.facing.distance_tolerance;
      out = options.facing_ramp.apply(out, facing_path.sample(progress).distance, progress, 5);
    }
    return out;
  }

  Vector6 rowWeights() const
  {
    Vector6 out;
    if (single_arm) {
      out.head<3>().setConstant(options.position_weight);
      out.tail<3>().setConstant(options.orientation_weight);
    } else {
      out.head<5>().setConstant(options.orientation_weight);
      out(5) = options.position_weight;
    }
    return out;
  }

  bool stopped(std::string & error) const
  {
    if (canceled && canceled()) {error = "Planning canceled"; return true;}
    if (std::chrono::steady_clock::now() >= deadline) {error = "Planning time budget exhausted"; return true;}
    return false;
  }

  Evaluation evaluate(const Eigen::VectorXd & q, bool jacobians = false) const
  {
    auto state = stateAt(q);
    Evaluation result;
    result.arm_a = single_arm ? model_from_reference : arm_a.controlledPose(state);
    result.arm_b = arm_b.controlledPose(state);
    result.relative = BimanualCartesianPlanner::relativePoseInReference(
      result.arm_a, result.arm_b, model_from_reference);
    if (!jacobians) {return result;}
    result.arm_a_jacobian = Eigen::MatrixXd::Zero(6, q.size());
    if (!single_arm) {result.arm_a_jacobian = jacobian(state, arm_a_tip, arm_a);}
    result.arm_b_jacobian = jacobian(state, arm_b_tip, arm_b);
    const Eigen::MatrixXd & arm_b_jacobian = result.arm_b_jacobian;
    result.relative_jacobian = Eigen::MatrixXd::Zero(6, q.size());
    const Eigen::Matrix3d rotation = model_from_reference.rotation().transpose();
    result.relative_jacobian.topRows(3) = rotation * (arm_b_jacobian.topRows(3) -
      result.arm_a_jacobian.topRows(3));
    // Spatial angular velocity of R_B R_A^T is omega_B - (R_B R_A^T) omega_A.
    const Eigen::Matrix3d delta = result.arm_b.rotation() * result.arm_a.rotation().transpose();
    result.relative_jacobian.bottomRows(3) = rotation *
      (arm_b_jacobian.bottomRows(3) - delta * result.arm_a_jacobian.bottomRows(3));
    if (single_arm && reference_frame == start.getRobotModel()->getModelFrame()) {
      const Eigen::Matrix3d tolerance_from_reference =
        goal.world_from_tolerance.rotation().transpose() * model_from_reference.rotation();
      result.relative_jacobian.topRows(3) = tolerance_from_reference * result.relative_jacobian.topRows(3).eval();
      result.relative_jacobian.bottomRows(3) = tolerance_from_reference * result.relative_jacobian.bottomRows(3).eval();
    }
    return result;
  }

  moveit::core::RobotState stateAt(const Eigen::VectorXd & q) const
  {
    auto state = start;
    if (base_offset) {state.setJointPositions(base_joint, basePose(q.head<6>()));}
    for (size_t i = 0; i < joint_names.size(); ++i) {
      state.setVariablePosition(joint_names[i], q(base_offset + static_cast<Eigen::Index>(i)));
    }
    state.updateLinkTransforms();
    return state;
  }

  Vector6 errorAt(const Evaluation & current, double progress) const
  {
    if (!single_arm) {return facingRows(current, progress, false).error;}
    const auto target = BimanualCartesianPlanner::interpolateRelativePose(
      relative0, goal.relative_target, progress);
    Vector6 error;
    error.head<3>() = target.translation() - current.relative.translation();
    error.tail<3>() = BimanualCartesianPlanner::orientationError(
      target.rotation(), current.relative.rotation());
    if (single_arm && reference_frame == start.getRobotModel()->getModelFrame()) {
      const Eigen::Matrix3d tolerance_from_reference =
        goal.world_from_tolerance.rotation().transpose() * model_from_reference.rotation();
      error.head<3>() = tolerance_from_reference * error.head<3>().eval();
      error.tail<3>() = tolerance_from_reference * error.tail<3>().eval();
    }
    return error;
  }

  // interpolated: a sample of the timed curve between waypoints, which may use the facing
  // interpolation tolerances instead of the goal ones.
  bool valid(
    const Eigen::VectorXd & q, double progress, std::string & error, bool interpolated = false,
    const msg::FacingPhases * repositioning_phases = nullptr) const
  {
    if (q.size() != q0.size() || !q.allFinite() ||
      (q.array() < lower.array() - 1.0e-9).any() || (q.array() > upper.array() + 1.0e-9).any())
    {error = "Joint position limits exceeded"; return false;}
    const auto current = evaluate(q);
    if (single_arm) {
      const auto residual = errorAt(current, progress);
      if ((residual.head<3>().cwiseAbs().array() >
        goal.relative_position_tolerance.array() + options.position_epsilon).any() ||
        (residual.tail<3>().cwiseAbs().array() >
        goal.relative_orientation_tolerance.array() + options.orientation_epsilon).any())
      {error = "Tool pose is outside the Cartesian tolerances"; return false;}
    } else if (repositioning_phases || repositioning ||
      (phases.joint_phase && progress < facing_stage - 1.0e-9))
    {
      if (!insidePhaseLimits(current.arm_a, current.arm_b, left_goal, right_goal,
          facing_goal.roll, repositioning_phases ? *repositioning_phases : phases, options, error))
      {return false;}
    } else {
      const auto rows = facingRows(current, progress, false);
      if (!rows.valid) {error = "Tools are closer than the facing minimum distance"; return false;}
      if (!rows.roll_valid) {error = "Facing roll is undefined along the path"; return false;}
      const double distance = facing_path.sample(progress).distance;
      const double pointing = options.facing_ramp.apply(goal.facing.pointing_tolerance, distance, progress) +
        options.orientation_epsilon;
      const double roll = options.facing_ramp.apply(goal.facing.roll_tolerance, distance, progress) +
        options.orientation_epsilon;
      const bool strict = rows.left_angle <= pointing && rows.right_angle <= pointing &&
        std::abs(rows.error(4)) <= roll &&
        std::abs(rows.error(5)) <= goal.facing.distance_tolerance + options.position_epsilon;
      const auto & relaxed = options.facing_interpolation_tolerance;
      const bool tracking = interpolated && relaxed.size() == 6 &&
        (rows.error.cwiseAbs().array() <= options.facing_ramp.apply(
          Vector6(Eigen::Map<const Vector6>(relaxed.data())), distance, progress, 5).array()).all();
      if (!strict && !tracking) {
        error = interpolated && relaxed.size() == 6 ?
          "Facing interpolation is outside the tracking tolerances" :
          "Facing geometry is outside the tolerances";
        return false;
      }
    }
    auto state = stateAt(q);
    return collisionFree(*scene, state, options, single_arm, "Trajectory", &error);
  }

  bool segmentValid(const Waypoint & a, const Waypoint & b, std::string & error) const
  {
    int samples = 4;
    for (Eigen::Index i = 0; i < a.q.size(); ++i) {
      const double resolution = is_prismatic[static_cast<std::size_t>(i)] ?
        options.validation_prismatic_step : options.validation_joint_step;
      if (!growSampleCount(std::abs(b.q(i) - a.q(i)) / resolution, 4096, samples, error)) {return false;}
    }
    if (samples > 4096) {error = "Segment exceeds the bounded continuity validation budget"; return false;}
    for (int i = 0; i <= samples; ++i) {
      if (stopped(error)) {return false;}
      const double u = static_cast<double>(i) / samples;
      const Eigen::VectorXd q = a.q + u * (b.q - a.q);
      const double s = i == 0 ? a.progress :
        (i == samples ? b.progress : projectedProgress(q, a.progress, b.progress));
      if (!valid(q, s, error)) {
        return false;
      }
    }
    return true;
  }

  bool solveWaypoint(
    double progress, const Eigen::VectorXd & previous, const Eigen::VectorXd & seed,
    Eigen::VectorXd & solution, std::string & error) const
  {
    Eigen::VectorXd q = seed.cwiseMax(lower).cwiseMin(upper);
    const Eigen::Index n = q.size();
    double trust = 1.0;
    double slack_weight = 1.0e4;
    for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
      if (stopped(error)) {return false;}
      const auto current = evaluate(q, true);
      if (valid(q, progress, error)) {solution = q; return true;}
      Vector6 residual;
      Eigen::MatrixXd task_jacobian;
      if (single_arm) {
        residual = errorAt(current, progress);
        task_jacobian = current.relative_jacobian;
      } else {
        const auto rows = facingRows(current, progress, true);
        if (!rows.valid) {error = "Tools are closer than the facing minimum distance"; return false;}
        residual = rows.error;
        task_jacobian = rows.jacobian;
      }
      const int variables = static_cast<int>(n) + 6;
      const int count = static_cast<int>(n) + 18;
      Eigen::MatrixXd h = Eigen::MatrixXd::Zero(variables, variables);
      Eigen::VectorXd g = Eigen::VectorXd::Zero(variables);
      const Vector6 weights = rowWeights();
      h.topLeftCorner(n, n) = 2.0 * task_jacobian.transpose() *
        weights.asDiagonal() * task_jacobian;
      g.head(n) = -2.0 * task_jacobian.transpose() * weights.asDiagonal() * residual;
      for (Eigen::Index i = 0; i < n; ++i) {
        const double joint_weight = joint_weights(i);
        const double regularization = options.continuity_weight + joint_weight + options.nominal_weight;
        h(i, i) += 2.0 * regularization + options.damping * options.damping;
        g(i) += 2.0 * (options.continuity_weight * (q(i) - previous(i)) +
          joint_weight * (q(i) - q0(i)) + options.nominal_weight * (q(i) - qnom(i)));
      }
      // Slack is exclusively an internal SQP restoration aid. Final acceptance
      // always checks the original nonlinear constraints without slack.
      h.bottomRightCorner(6, 6).diagonal().setConstant(2.0 * slack_weight);
      Eigen::MatrixXd a = Eigen::MatrixXd::Zero(count, variables);
      Eigen::VectorXd l = Eigen::VectorXd::Constant(count, -OSQP_INFTY);
      Eigen::VectorXd u = Eigen::VectorXd::Constant(count, OSQP_INFTY);
      int row = 0;
      for (Eigen::Index i = 0; i < n; ++i, ++row) {
        a(row, i) = 1.0;
        const double step = trust * (is_prismatic[static_cast<std::size_t>(i)] ?
          options.max_prismatic_step : options.max_joint_step);
        l(row) = std::max(lower(i) - q(i), -step);
        u(row) = std::min(upper(i) - q(i), step);
      }
      const Vector6 tolerances = rowTolerances(progress);
      for (int axis = 0; axis < 6; ++axis) {
        a.block(row, 0, 1, n) = task_jacobian.row(axis);
        a(row, n + axis) = 1.0;
        l(row++) = residual(axis) - tolerances(axis);
        a.block(row, 0, 1, n) = task_jacobian.row(axis);
        a(row, n + axis) = -1.0;
        u(row++) = residual(axis) + tolerances(axis);
        a(row, n + axis) = 1.0;
        l(row++) = 0.0;
      }
      Eigen::VectorXd increment;
      const double remaining = std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count();
      if (!solveQp(h, g, a, l, u, remaining, increment)) {
        trust *= 0.5;
        if (trust < 1.0e-4) {error = "Local constrained IK could not solve its quadratic subproblem"; return false;}
        continue;
      }
      const double old_merit = merit(q, previous, progress, slack_weight);
      bool accepted = false;
      for (int line = 0; line < 12; ++line) {
        if (stopped(error)) {return false;}
        Eigen::VectorXd candidate = q + std::ldexp(1.0, -line) * increment.head(n);
        candidate = candidate.cwiseMax(lower).cwiseMin(upper);
        auto state = stateAt(candidate);
        if (!collisionFree(*scene, state, options, single_arm, "Trajectory")) {continue;}
        if (valid(candidate, progress, error) || merit(candidate, previous, progress, slack_weight) < old_merit - 1.0e-12) {
          q = std::move(candidate);
          accepted = true;
          break;
        }
      }
      if (!accepted) {
        // At a slack-penalized optimum the remaining residual can still exceed
        // a strict zero tolerance. Increase restoration pressure before
        // interpreting that plateau as an exhausted geometric trust region.
        if (slack_weight < 1.0e9) {slack_weight = std::min(1.0e9, slack_weight * 10.0);}
        else {
          trust *= 0.5;
          if (trust < 1.0e-4) {break;}
        }
      } else {
        trust = std::min(1.0, trust * 1.25);
      }
    }
    if (valid(q, progress, error)) {solution = q; return true;}
    error = "No valid local constrained IK solution found: " + error;
    return false;
  }

  bool appendSegment(std::vector<Waypoint> & points, double target_progress, int depth, std::string & error) const
  {
    if (stopped(error)) {return false;}
    if (points.size() >= static_cast<std::size_t>(options.max_waypoints)) {
      error = "Maximum trajectory waypoint count reached"; return false;
    }
    const Waypoint previous = points.back();
    for (int seed = 0; seed <= options.recovery_seeds; ++seed) {
      if (stopped(error)) {return false;}
      Eigen::VectorXd initial = previous.q;
      if (seed > 0) {
        const Eigen::Index joint = ((seed - 1) / 2) % previous.q.size();
        const double sign = seed % 2 ? 1.0 : -1.0;
        const double max_offset = is_prismatic[static_cast<std::size_t>(joint)] ? 0.005 : 0.05;
        const double range = upper(joint) - lower(joint);
        initial(joint) += sign * std::min(max_offset, 0.02 * range);
      }
      Eigen::VectorXd result;
      if (solveWaypoint(target_progress, previous.q, initial, result, error)) {
        Waypoint waypoint{result, target_progress};
        if (segmentValid(previous, waypoint, error)) {points.push_back(std::move(waypoint)); return true;}
      }
    }
    if (depth >= options.max_subdivision_depth || target_progress - previous.progress < 1.0e-7) {
      error = "No valid continuous segment found after bounded local recovery: " + error;
      return false;
    }
    const double midpoint = 0.5 * (previous.progress + target_progress);
    return appendSegment(points, midpoint, depth + 1, error) &&
           appendSegment(points, target_progress, depth + 1, error);
  }

  // Joint-space orientation phase followed by the distance phase on the facing path. Each
  // candidate posture at the stage boundary must complete the distance phase first and then
  // be connected to the start inside the phase limits.
  bool planTwoPhases(std::vector<Waypoint> & points, std::string & error)
  {
    const auto final_deadline = deadline;
    std::mt19937 random(7U);
    const double distance = std::abs(facing_goal.distance - phaseDistance());
    const int count = std::max(1, static_cast<int>(std::ceil(distance / goal.cartesian_step)));
    if (count >= options.max_waypoints) {
      error = "Requested Cartesian resolution exceeds the maximum waypoint count"; return false;
    }
    int postures = 0, completed = 0;
    std::string posture_error = "none solved", distance_error, path_error;
    for (int attempt = 0; attempt < 200; ++attempt) {
      deadline = final_deadline;
      if (stopped(error)) {break;}
      if (feedback) {
        feedback(0.1 + 0.6 * std::min(1.0, attempt / 20.0), "searching_orientation_phase_posture");
      }
      // One failing candidate must not consume the whole budget.
      const auto now = std::chrono::steady_clock::now();
      deadline = std::min(final_deadline, now + std::max<std::chrono::steady_clock::duration>(
          (final_deadline - now) / 4, std::chrono::seconds(1)));
      const Eigen::VectorXd seed = attempt == 0 ? q0 : randomPosture(random);
      Eigen::VectorXd boundary;
      if (!boundaryPosture(seed, boundary, posture_error)) {continue;}
      ++postures;
      std::vector<Waypoint> second{{boundary, facing_stage}};
      bool reached = true;
      for (int i = 1; i <= count && reached; ++i) {
        const double s = i == count ? 1.0 : facing_stage + (1.0 - facing_stage) * i / count;
        reached = appendSegment(second, s, 0, distance_error);
      }
      if (!reached) {continue;}
      ++completed;
      deadline = final_deadline;
      std::vector<Eigen::VectorXd> path;
      if (!connectJoints(q0, boundary, random, path, path_error)) {continue;}
      if (!phaseWaypoints(path, points, error)) {return false;}
      points.insert(points.end(), second.begin() + 1, second.end());
      return true;
    }
    deadline = final_deadline;
    if (canceled && canceled()) {error = "Planning canceled"; return false;}
    const std::string reason = postures == 0 ?
      "no posture reaches the goal orientation at the orientation-phase distance (" + posture_error + ")" :
      completed == 0 ? "the distance phase is blocked from every candidate posture (" + distance_error + ")" :
      "no joint path inside the orientation-phase limits (" + path_error + ")";
    const bool expired = std::chrono::steady_clock::now() >= final_deadline;
    error = std::string(expired ? "Planning time budget exhausted: " : "Two-phase planning failed: ") +
      reason + "; candidate postures " + std::to_string(postures) + ", completing the distance phase " +
      std::to_string(completed);
    return false;
  }

  // Damped least squares from a distant seed onto the stage-boundary reference. Joints
  // pushed against a limit are frozen for that step. The local QP of solveWaypoint is
  // meant for small residuals and does not converge from arbitrary postures.
  bool boundaryPosture(const Eigen::VectorXd & seed, Eigen::VectorXd & solution, std::string & error) const
  {
    Eigen::VectorXd q = seed.cwiseMax(lower).cwiseMin(upper);
    const Vector6 weights = rowWeights().cwiseSqrt();
    const Vector6 tolerances = rowTolerances(facing_stage);
    double damping = 1.0e-2;
    for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
      if (stopped(error)) {return false;}
      const auto rows = facingRows(evaluate(q, true), facing_stage, true);
      if (!rows.valid) {error = "Tools are closer than the facing minimum distance"; return false;}
      // Aim well inside the tolerances, so the stage reference has almost no offset.
      if ((rows.error.cwiseAbs().array() <= 0.25 * tolerances.array() + options.position_epsilon).all()) {break;}
      const Eigen::MatrixXd jacobian = weights.asDiagonal() * rows.jacobian;
      const Vector6 residual = weights.asDiagonal() * rows.error;
      std::vector<bool> frozen(static_cast<std::size_t>(q.size()), false);
      Eigen::VectorXd delta;
      for (int pass = 0; pass < 3; ++pass) {
        Eigen::MatrixXd free = jacobian;
        for (Eigen::Index i = 0; i < q.size(); ++i) {
          if (frozen[static_cast<std::size_t>(i)]) {free.col(i).setZero();}
        }
        Eigen::MatrixXd gram = free * free.transpose();
        gram.diagonal().array() += damping;
        delta = free.transpose() * gram.ldlt().solve(residual);
        bool changed = false;
        for (Eigen::Index i = 0; i < q.size(); ++i) {
          if ((q(i) <= lower(i) + 1.0e-9 && delta(i) < 0.0) || (q(i) >= upper(i) - 1.0e-9 && delta(i) > 0.0)) {
            frozen[static_cast<std::size_t>(i)] = true; changed = true;
          }
        }
        if (!changed) {break;}
      }
      if (!delta.allFinite()) {break;}
      const double largest = delta.cwiseAbs().maxCoeff();
      if (largest > 0.2) {delta *= 0.2 / largest;}
      const Eigen::VectorXd next = (q + delta).cwiseMax(lower).cwiseMin(upper);
      const auto after = facingRows(evaluate(next), facing_stage, false);
      if (after.valid && (weights.asDiagonal() * after.error).squaredNorm() < residual.squaredNorm()) {
        q = next;
        damping = std::max(1.0e-6, 0.5 * damping);
      } else {
        damping *= 4.0;
        if (damping > 1.0e4) {break;}
      }
    }
    if (!valid(q, facing_stage, error)) {return false;}
    solution = std::move(q);
    return true;
  }

  Eigen::VectorXd randomPosture(std::mt19937 & random) const
  {
    Eigen::VectorXd q(q0.size());
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      const double low = lower(i) > -OSQP_INFTY ? lower(i) : q0(i) - 3.14159;
      const double high = upper(i) < OSQP_INFTY ? upper(i) : q0(i) + 3.14159;
      q(i) = low < high ? std::uniform_real_distribution<double>(low, high)(random) : low;
    }
    return q;
  }

  // Straight joint segment inside the phase limits.
  bool phaseSegment(const Eigen::VectorXd & a, const Eigen::VectorXd & b, std::string & error) const
  {
    return segmentValid(Waypoint{a, 0.0}, Waypoint{b, 0.0}, error);
  }

  // Straight line, or RRT-Connect inside the phase limits followed by shortcuts.
  bool connectJoints(
    const Eigen::VectorXd & from, const Eigen::VectorXd & to, std::mt19937 & random,
    std::vector<Eigen::VectorXd> & path, std::string & error) const
  {
    if (phaseSegment(from, to, error)) {path = {from, to}; return true;}
    struct Node {Eigen::VectorXd q; int parent;};
    std::vector<Node> trees[2] = {{{from, -1}}, {{to, -1}}};
    constexpr double step = 0.15;
    // Returns the new node index, or -1 when the step towards the target is invalid.
    const auto extend = [&](std::vector<Node> & tree, const Eigen::VectorXd & target) {
        std::size_t near = 0;
        for (std::size_t i = 1; i < tree.size(); ++i) {
          if ((tree[i].q - target).squaredNorm() < (tree[near].q - target).squaredNorm()) {near = i;}
        }
        const Eigen::VectorXd delta = target - tree[near].q;
        const double largest = delta.cwiseAbs().maxCoeff();
        if (largest < 1.0e-9) {return static_cast<int>(near);}
        const Eigen::VectorXd next = tree[near].q + delta * std::min(1.0, step / largest);
        std::string ignored;
        if (!phaseSegment(tree[near].q, next, ignored)) {return -1;}
        tree.push_back({next, static_cast<int>(near)});
        return static_cast<int>(tree.size() - 1);
      };
    for (int iteration = 0; iteration < 3000; ++iteration) {
      if (stopped(error)) {return false;}
      const int active = iteration % 2;
      const int added = extend(trees[active], randomPosture(random));
      if (added < 0) {continue;}
      const Eigen::VectorXd target = trees[active][static_cast<std::size_t>(added)].q;
      int reached = extend(trees[1 - active], target);
      while (reached >= 0 &&
        (trees[1 - active][static_cast<std::size_t>(reached)].q - target).cwiseAbs().maxCoeff() > 1.0e-9)
      {
        if (stopped(error)) {return false;}
        reached = extend(trees[1 - active], target);
      }
      if (reached < 0) {continue;}
      const auto branch = [](const std::vector<Node> & tree, int index) {
          std::vector<Eigen::VectorXd> out;
          for (; index >= 0; index = tree[static_cast<std::size_t>(index)].parent) {
            out.push_back(tree[static_cast<std::size_t>(index)].q);
          }
          return out;
        };
      path = branch(trees[0], active == 0 ? added : reached);
      std::reverse(path.begin(), path.end());
      const auto tail = branch(trees[1], active == 1 ? added : reached);
      path.insert(path.end(), tail.begin() + 1, tail.end());
      for (int i = 0; i < 200 && path.size() > 2; ++i) {
        if (stopped(error)) {return false;}
        std::uniform_int_distribution<std::size_t> pick(0, path.size() - 1);
        std::size_t first = pick(random), last = pick(random);
        if (first > last) {std::swap(first, last);}
        std::string ignored;
        if (last - first < 2 || !phaseSegment(path[first], path[last], ignored)) {continue;}
        path.erase(path.begin() + static_cast<std::ptrdiff_t>(first + 1),
          path.begin() + static_cast<std::ptrdiff_t>(last));
      }
      return true;
    }
    error = "joint path search exhausted";
    return false;
  }

  // Densifies the joint path; its progress is the travelled share of the first phase.
  bool phaseWaypoints(
    const std::vector<Eigen::VectorXd> & path, std::vector<Waypoint> & points, std::string & error) const
  {
    std::vector<Eigen::VectorXd> dense{path.front()};
    for (std::size_t i = 1; i < path.size(); ++i) {
      const int pieces = std::max(1, static_cast<int>(std::ceil(
        (path[i] - path[i - 1]).cwiseAbs().maxCoeff() / options.angular_step)));
      if (dense.size() + static_cast<std::size_t>(pieces) >= static_cast<std::size_t>(options.max_waypoints)) {
        error = "Maximum trajectory waypoint count reached"; return false;
      }
      for (int k = 1; k <= pieces; ++k) {
        dense.push_back(path[i - 1] + (path[i] - path[i - 1]) * k / pieces);
      }
    }
    std::vector<double> travelled{0.0};
    for (std::size_t i = 1; i < dense.size(); ++i) {
      travelled.push_back(travelled.back() + std::max(1.0e-9, (dense[i] - dense[i - 1]).norm()));
    }
    points = {{dense.front(), 0.0}};
    for (std::size_t i = 1; i < dense.size(); ++i) {
      points.push_back({dense[i], i + 1 == dense.size() ?
        facing_stage : facing_stage * travelled[i] / travelled.back()});
    }
    return true;
  }

  // The facing reference actually followed in the joint-space phase, by forward kinematics
  // along the timed curve with the executor's progress (linear in time per segment),
  // followed by the distance-phase knots.
  std::vector<facing::Knot> derivedFacingPath(const PlannedTrajectory & plan) const
  {
    const auto & msg = plan.joint_trajectory;
    std::vector<facing::Knot> out;
    constexpr int samples = 4;
    trajectory_msgs::msg::JointTrajectoryPoint sample;
    const auto measured = [&](const trajectory_msgs::msg::JointTrajectoryPoint & point) {
        auto state = start;
        for (std::size_t j = 0; j < msg.joint_names.size(); ++j) {
          state.setVariablePosition(msg.joint_names[j], point.positions[j]);
        }
        state.update();
        const Eigen::Isometry3d left = arm_a.controlledPose(state);
        const Eigen::Isometry3d right = arm_b.controlledPose(state);
        static const Eigen::MatrixXd empty;
        const auto rows = facing::evaluate(left, right, empty, empty, left_goal, right_goal,
          facing_goal, options.facing_min_distance);
        facing::Reference reference;
        reference.left_axis = (left.rotation().transpose() * rows.direction).normalized();
        reference.right_axis = (right.rotation().transpose() * -rows.direction).normalized();
        reference.roll = rows.roll;
        reference.distance = (right.translation() - left.translation()).norm();
        return reference;
      };
    // The boundary posture meets the stage reference only within tolerance: spread that
    // offset over the end of the phase so the streamed reference has no jump.
    const auto exact = facing_path.sample(facing_stage);
    auto boundary = exact;
    for (std::size_t i = 0; i < msg.points.size(); ++i) {
      if (plan.progress_values[i] >= facing_stage - 1.0e-9) {boundary = measured(msg.points[i]); break;}
    }
    for (std::size_t i = 1; i < msg.points.size(); ++i) {
      const double s0 = plan.progress_values[i - 1], s1 = plan.progress_values[i];
      if (s0 >= facing_stage - 1.0e-9) {break;}
      const double span = seconds(msg.points[i].time_from_start) - seconds(msg.points[i - 1].time_from_start);
      for (int k = 0; k < samples; ++k) {
        const double u = static_cast<double>(k) / samples;
        const double s = s0 + u * (s1 - s0);
        if (!out.empty() && s <= out.back().progress + 1.0e-9) {continue;}
        interpolateSegment(msg.points[i - 1], msg.points[i], u, span, sample);
        auto reference = measured(sample);
        const double w = repositioning ? 0.0 : std::clamp((s / facing_stage - 0.8) / 0.2, 0.0, 1.0);
        reference.left_axis = (reference.left_axis + w * (exact.left_axis - boundary.left_axis)).normalized();
        reference.right_axis = (reference.right_axis + w * (exact.right_axis - boundary.right_axis)).normalized();
        reference.roll = facing::wrapAngle(reference.roll + w * facing::wrapAngle(exact.roll - boundary.roll));
        reference.distance += w * (exact.distance - boundary.distance);
        out.push_back({s, reference});
      }
    }
    if (repositioning) {
      out.push_back({1.0, measured(msg.points.back())});
      return out;
    }
    for (const auto & knot : facing_path.knots()) {
      if (knot.progress >= facing_stage - 1.0e-9) {out.push_back(knot);}
    }
    return out;
  }

  void recordReferences(PlannedTrajectory & plan) const
  {
    plan.initial_arm_a_pose = arm_a0;
    plan.reference_frame = reference_frame;
    plan.model_from_reference = model_from_reference;
    plan.initial_relative_pose = relative0;
    plan.relative_target = goal.relative_target;
    if (single_arm) {
      plan.available_dofs = available_dofs;
      plan.base_reference_pose = base_reference_pose;
      return;
    }
    plan.facing_left_goal = left_goal;
    plan.facing_right_goal = right_goal;
    plan.facing_start = facing_start;
    plan.facing_phases = phases;
    plan.facing_path = phases.joint_phase ? derivedFacingPath(plan) : facing_path.knots();
    plan.facing_repositioning = repositioning;
    plan.facing_target = repositioning ? plan.facing_path.back().reference : facing_goal;
  }

  void smooth(std::vector<Waypoint> & points, std::string & error) const
  {
    if (!options.optimize_trajectory || options.smoothness_weight == 0.0) {return;}
    for (int pass = 0; pass < options.smoothing_passes; ++pass) {
      for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        if (stopped(error)) {return;}
        const auto midpoint = 0.5 * (points[i - 1].q + points[i + 1].q);
        const double strength = options.smoothness_weight / (1.0 + options.smoothness_weight);
        const Eigen::VectorXd seed = points[i].q + strength * (midpoint - points[i].q);
        Eigen::VectorXd q;
        if (!solveWaypoint(points[i].progress, midpoint, seed, q, error)) {continue;}
        Waypoint candidate{q, points[i].progress};
        const double old_cost = (points[i + 1].q - 2.0 * points[i].q + points[i - 1].q).squaredNorm();
        const double new_cost = (points[i + 1].q - 2.0 * q + points[i - 1].q).squaredNorm();
        if (new_cost < old_cost && segmentValid(points[i - 1], candidate, error) &&
          segmentValid(candidate, points[i + 1], error)) {points[i] = std::move(candidate);}
      }
    }
  }

  bool generalizedTrajectory(
    const std::vector<Waypoint> & points, trajectory_msgs::msg::JointTrajectory & msg,
    std::string & error) const
  {
    robot_trajectory::RobotTrajectory arm_timing(start.getRobotModel(), arm_b.group_name);
    for (const auto & point : points) {arm_timing.addSuffixWayPoint(stateAt(point.q), 0.0);}
    if (!timing::parameterize(arm_timing, joint_names, options.velocity_scaling,
      options.acceleration_scaling, error)) {return false;}
    moveit_msgs::msg::RobotTrajectory robot_message;
    arm_timing.getRobotTrajectoryMsg(robot_message, joint_names);
    const auto & arm = robot_message.joint_trajectory;
    if (!validMessage(arm, error) || arm.points.size() != points.size()) {return false;}
    std::vector<size_t> order;
    for (const auto & name : joint_names) {
      const auto found = std::find(arm.joint_names.begin(), arm.joint_names.end(), name);
      if (found == arm.joint_names.end()) {error = "IPTP omitted a selected arm joint"; return false;}
      order.push_back(static_cast<size_t>(std::distance(arm.joint_names.begin(), found)));
    }
    msg = trajectory_msgs::msg::JointTrajectory();
    msg.joint_names = {"base_x", "base_y", "base_z", "base_roll", "base_pitch", "base_yaw"};
    msg.joint_names.insert(msg.joint_names.end(), joint_names.begin(), joint_names.end());
    std::vector<double> intervals(points.size(), 0.0);
    double common_dilation = 1.0;
    for (size_t i = 1; i < points.size(); ++i) {
      intervals[i] = seconds(arm.points[i].time_from_start) - seconds(arm.points[i - 1].time_from_start);
      if (!std::isfinite(intervals[i]) || intervals[i] <= 0.0)
      {error = "Arm timing returned an invalid whole-body interval"; return false;}
      for (Eigen::Index axis = 0; axis < 6; ++axis) {
        const double displacement = std::abs(points[i].q(axis) - points[i - 1].q(axis));
        const double base_duration = std::max(1.875 * displacement / vmax(axis),
          std::sqrt(5.774 * displacement / amax(axis)));
        common_dilation = std::max(common_dilation, base_duration / intervals[i]);
      }
    }
    for (auto & interval : intervals) {interval *= common_dilation;}
    for (size_t i = 0; i < points.size(); ++i) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(points[i].q.data(), points[i].q.data() + points[i].q.size());
      point.velocities.assign(static_cast<size_t>(q0.size()), 0.0);
      point.accelerations.assign(static_cast<size_t>(q0.size()), 0.0);
      if (arm.points[i].velocities.size() != joint_names.size() ||
        arm.points[i].accelerations.size() != joint_names.size())
      {error = "IPTP omitted arm boundary derivatives"; return false;}
      for (size_t joint = 0; joint < joint_names.size(); ++joint) {
        point.velocities[joint + 6] = arm.points[i].velocities[order[joint]] / common_dilation;
        point.accelerations[joint + 6] = arm.points[i].accelerations[order[joint]] /
          (common_dilation * common_dilation);
      }
      point.time_from_start = duration(seconds(arm.points[i].time_from_start) * common_dilation);
      msg.points.push_back(std::move(point));
    }
    // Shared nonzero boundary slopes give C2 motion through monotone waypoints.
    // Reversals and stationary axes have zero slope, avoiding bound overshoot.
    for (size_t i = 1; i + 1 < points.size(); ++i) {
      for (Eigen::Index axis = 0; axis < 6; ++axis) {
        const double before = (points[i].q(axis) - points[i - 1].q(axis)) / intervals[i];
        const double after = (points[i + 1].q(axis) - points[i].q(axis)) / intervals[i + 1];
        if (before * after > 0.0) {
          msg.points[i].velocities[static_cast<size_t>(axis)] =
            std::copysign(std::min(std::abs(before), std::abs(after)), before);
        }
      }
    }
    return true;
  }

  void splitWholeBody(
    const trajectory_msgs::msg::JointTrajectory & generalized, PlannedTrajectory & output) const
  {
    output.joint_trajectory.joint_names = joint_names;
    output.base_trajectory.header.frame_id = start.getRobotModel()->getModelFrame();
    output.base_trajectory.joint_names = {options.base_joint_name};
    output.available_dofs = available_dofs;
    output.base_reference_pose = base_reference_pose;
    output.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      start.getRobotModel(), trajectory_group_name);
    double previous_time = 0.0;
    for (const auto & full : generalized.points) {
      trajectory_msgs::msg::JointTrajectoryPoint joints_point;
      joints_point.positions.assign(full.positions.begin() + 6, full.positions.end());
      joints_point.velocities.assign(full.velocities.begin() + 6, full.velocities.end());
      joints_point.accelerations.assign(full.accelerations.begin() + 6, full.accelerations.end());
      joints_point.time_from_start = full.time_from_start;
      output.joint_trajectory.points.push_back(std::move(joints_point));
      const Eigen::Map<const BaseCoordinates> coordinates(full.positions.data());
      const Eigen::Map<const BaseCoordinates> velocity(full.velocities.data());
      const Eigen::Map<const BaseCoordinates> acceleration(full.accelerations.data());
      output.base_trajectory.points.push_back(baseTrajectoryPoint(
        coordinates, velocity, acceleration, full.time_from_start));
      const Eigen::Map<const Eigen::VectorXd> q(full.positions.data(), q0.size());
      auto state = stateAt(q);
      for (size_t i = 0; i < joint_names.size(); ++i) {
        state.setVariableVelocity(joint_names[i], full.velocities[i + 6]);
        state.setVariableAcceleration(joint_names[i], full.accelerations[i + 6]);
      }
      const double time = seconds(full.time_from_start);
      output.trajectory->addSuffixWayPoint(state, time - previous_time);
      previous_time = time;
    }
  }

  bool mergeWholeBody(
    const PlannedTrajectory & plan, trajectory_msgs::msg::JointTrajectory & generalized,
    std::vector<BaseTrajectoryKnot> & base_knots, std::string & error) const
  {
    const auto & arms = plan.joint_trajectory;
    if (!validMessage(arms, error) || !prepareBaseTrajectory(plan.base_trajectory, base_knots, error) ||
      arms.joint_names != joint_names || arms.points.size() != base_knots.size() ||
      plan.base_trajectory.header.frame_id != start.getRobotModel()->getModelFrame() ||
      plan.base_trajectory.joint_names != std::vector<std::string>{options.base_joint_name})
    {error = "Stored arm/base trajectories have inconsistent joints, dimensions or frames: " + error; return false;}
    generalized = trajectory_msgs::msg::JointTrajectory();
    generalized.joint_names = {"base_x", "base_y", "base_z", "base_roll", "base_pitch", "base_yaw"};
    generalized.joint_names.insert(generalized.joint_names.end(), joint_names.begin(), joint_names.end());
    for (size_t i = 0; i < arms.points.size(); ++i) {
      const auto & a = arms.points[i];
      const auto & b = base_knots[i];
      if (std::abs(seconds(a.time_from_start) - b.time) > 1.0e-9 ||
        a.velocities.size() != joint_names.size() || a.accelerations.size() != joint_names.size() ||
        !b.has_velocity || !b.has_acceleration)
      {error = "Arm and base need common times and complete boundary derivatives"; return false;}
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(b.coordinates.data(), b.coordinates.data() + 6);
      point.velocities.assign(b.velocity.data(), b.velocity.data() + 6);
      point.accelerations.assign(b.acceleration.data(), b.acceleration.data() + 6);
      point.positions.insert(point.positions.end(), a.positions.begin(), a.positions.end());
      point.velocities.insert(point.velocities.end(), a.velocities.begin(), a.velocities.end());
      point.accelerations.insert(point.accelerations.end(), a.accelerations.begin(), a.accelerations.end());
      point.time_from_start = a.time_from_start;
      generalized.points.push_back(std::move(point));
    }
    return validMessage(generalized, error);
  }

  bool checkWholeBody(
    const PlannedTrajectory & plan, double & stretch, size_t & bad_segment, std::string & error) const
  {
    trajectory_msgs::msg::JointTrajectory msg;
    std::vector<BaseTrajectoryKnot> base_knots;
    if (!mergeWholeBody(plan, msg, base_knots, error) || plan.progress_values.size() != msg.points.size() ||
      msg.points.size() < 2 || seconds(msg.points.front().time_from_start) != 0.0 ||
      plan.progress_values.front() != 0.0 || plan.progress_values.back() != 1.0)
    {error = "Stored whole-body trajectory has inconsistent times or progress: " + error; return false;}
    for (size_t i = 0; i < plan.progress_values.size(); ++i) {
      if (!std::isfinite(plan.progress_values[i]) || plan.progress_values[i] < 0.0 ||
        plan.progress_values[i] > 1.0 || (i && plan.progress_values[i] <= plan.progress_values[i - 1]))
      {error = "Stored whole-body progress must be strictly increasing"; return false;}
    }
    stretch = 1.0;
    bad_segment = msg.points.size();
    for (size_t segment = 1; segment < msg.points.size(); ++segment) {
      if (stopped(error)) {return false;}
      const auto & a = msg.points[segment - 1];
      const auto & b = msg.points[segment];
      const double begin = seconds(a.time_from_start), span = seconds(b.time_from_start) - begin;
      int samples = 4;
      if (!growSampleCount(span / options.validation_time_step, 20000, samples, error)) {return false;}
      for (Eigen::Index axis = 0; axis < q0.size(); ++axis) {
        const auto c = polynomial(a, b, static_cast<size_t>(axis), span);
        const auto positions = extrema(c, 1), velocities = extrema(c, 2), accelerations = extrema(c, 3);
        if (positions.empty() || velocities.empty() || accelerations.empty())
        {error = "Could not calculate whole-body polynomial extrema"; return false;}
        for (const double u : positions) {
          const double value = timing::evaluate(c, u);
          if (value < lower(axis) - 1.0e-9 || value > upper(axis) + 1.0e-9) {
            bad_segment = segment; error = "Whole-body interpolation exceeds pose/joint bounds";
          }
        }
        double peak_velocity = 0.0;
        for (const double u : velocities) {
          peak_velocity = std::max(peak_velocity, std::abs(timing::evaluate(c, u, 1) / span));
        }
        stretch = std::max(stretch, peak_velocity / vmax(axis));
        for (const double u : accelerations) {
          stretch = std::max(stretch, std::sqrt(std::abs(timing::evaluate(c, u, 2) / (span * span)) / amax(axis)));
        }
        const double resolution = is_prismatic[static_cast<size_t>(axis)] ?
          options.validation_prismatic_step : options.validation_joint_step;
        if (!growSampleCount(peak_velocity * span / resolution, 20000, samples, error)) {return false;}
      }
      if (bad_segment != msg.points.size()) {return true;}
      trajectory_msgs::msg::JointTrajectoryPoint arm_sample;
      BaseTrajectorySample base_sample;
      for (int index = 0; index <= samples; ++index) {
        if (stopped(error)) {return false;}
        const double u = static_cast<double>(index) / samples;
        interpolateSegment(plan.joint_trajectory.points[segment - 1],
          plan.joint_trajectory.points[segment], u, span, arm_sample);
        if (!sampleBaseTrajectory(base_knots, begin + u * span, base_sample, error)) {return false;}
        Eigen::VectorXd q(q0.size());
        q.head<6>() = base_sample.coordinates;
        for (size_t joint = 0; joint < joint_names.size(); ++joint) {
          q(6 + static_cast<Eigen::Index>(joint)) = arm_sample.positions[joint];
        }
        if (segment == 1 && index == 0 && (q - q0).cwiseAbs().maxCoeff() > 1.0e-9)
        {error = "Stored whole-body trajectory does not begin at the measured state"; return false;}
        const double s = index == 0 ? plan.progress_values[segment - 1] :
          (index == samples ? plan.progress_values[segment] : projectedProgress(q,
          plan.progress_values[segment - 1], plan.progress_values[segment]));
        if (!valid(q, s, error)) {bad_segment = segment; return true;}
      }
    }
    return true;
  }

  bool timeWholeBody(std::vector<Waypoint> & points, PlannedTrajectory & output, std::string & error) const
  {
    for (int refinement = 0; refinement <= options.max_timing_refinements; ++refinement) {
      if (stopped(error)) {return false;}
      trajectory_msgs::msg::JointTrajectory generalized;
      if (!generalizedTrajectory(points, generalized, error)) {return false;}
      PlannedTrajectory candidate;
      splitWholeBody(generalized, candidate);
      for (const auto & point : points) {candidate.progress_values.push_back(point.progress);}
      double stretch;
      size_t bad_segment;
      if (!checkWholeBody(candidate, stretch, bad_segment, error)) {return false;}
      if (bad_segment == points.size()) {
        if (stretch > 1.0 + 1.0e-8) {
          stretch *= 1.001;
          for (auto & point : generalized.points) {
            point.time_from_start = duration(seconds(point.time_from_start) * stretch);
            for (auto & value : point.velocities) {value /= stretch;}
            for (auto & value : point.accelerations) {value /= stretch * stretch;}
          }
          candidate = PlannedTrajectory();
          splitWholeBody(generalized, candidate);
          for (const auto & point : points) {candidate.progress_values.push_back(point.progress);}
        }
        if (!validateWholeBodyTimed(candidate, error)) {return false;}
        output = std::move(candidate);
        return true;
      }
      if (refinement == options.max_timing_refinements ||
        points.size() >= static_cast<size_t>(options.max_waypoints))
      {error = "Whole-body interpolation remains invalid after refinement: " + error; return false;}
      const auto before = points[bad_segment - 1];
      const auto after = points[bad_segment];
      Waypoint midpoint{0.5 * (before.q + after.q), 0.5 * (before.progress + after.progress)};
      if (!valid(midpoint.q, midpoint.progress, error)) {
        Eigen::VectorXd replacement;
        if (!solveWaypoint(midpoint.progress, before.q, midpoint.q, replacement, error)) {return false;}
        midpoint.q = std::move(replacement);
      }
      if (!segmentValid(before, midpoint, error) || !segmentValid(midpoint, after, error)) {return false;}
      points.insert(points.begin() + static_cast<std::ptrdiff_t>(bad_segment), std::move(midpoint));
    }
    error = "Whole-body time parameterization failed";
    return false;
  }

  bool validateWholeBodyTimed(const PlannedTrajectory & plan, std::string & error) const
  {
    double stretch;
    size_t bad_segment;
    if (!checkWholeBody(plan, stretch, bad_segment, error)) {return false;}
    if (bad_segment != plan.joint_trajectory.points.size()) {return false;}
    if (stretch > 1.0 + 1.0e-6)
    {error = "Stored whole-body trajectory exceeds velocity or acceleration bounds"; return false;}
    return true;
  }

  bool timeAndValidate(
    std::vector<Waypoint> & points, PlannedTrajectory & output, std::string & error,
    bool follows_repositioning = false) const
  {
    if (base_offset) {return timeWholeBody(points, output, error);}
    for (int refinement = 0; refinement <= options.max_timing_refinements; ++refinement) {
      if (stopped(error)) {return false;}
      auto trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(start.getRobotModel(), pair.group_name);
      for (const auto & waypoint : points) {
        auto state = stateAt(waypoint.q);
        trajectory->addSuffixWayPoint(state, 0.0);
      }
      if (!timing::parameterize(*trajectory, joint_names, options.velocity_scaling,
        options.acceleration_scaling, error)) {return false;}
      moveit_msgs::msg::RobotTrajectory robot_message;
      trajectory->getRobotTrajectoryMsg(robot_message, joint_names);
      auto & msg = robot_message.joint_trajectory;
      if (!validMessage(msg, error) || msg.points.size() != points.size()) {return false;}
      // Both segments use the same boundary derivatives at the join.
      if (repositioning || follows_repositioning) {
        auto & join = repositioning ? msg.points.back() : msg.points.front();
        std::fill(join.velocities.begin(), join.velocities.end(), 0.0);
        std::fill(join.accelerations.begin(), join.accelerations.end(), 0.0);
      }
      std::vector<Eigen::Index> order;
      for (const auto & name : msg.joint_names) {
        const auto found = std::find(joint_names.begin(), joint_names.end(), name);
        if (found == joint_names.end()) {error = "Time parameterization returned an unexpected joint"; return false;}
        order.push_back(std::distance(joint_names.begin(), found));
      }
      if (order.size() != joint_names.size()) {error = "Time parameterization dropped active joints"; return false;}
      double stretch = 1.0;
      std::size_t bad_segment = points.size();
      for (std::size_t segment = 1; segment < points.size(); ++segment) {
        if (stopped(error)) {return false;}
        const auto & a = msg.points[segment - 1];
        const auto & b = msg.points[segment];
        if (a.velocities.size() != order.size() || a.accelerations.size() != order.size() ||
          b.velocities.size() != order.size() || b.accelerations.size() != order.size())
        {error = "Time parameterization omitted velocity/acceleration values"; return false;}
        const double span = seconds(b.time_from_start) - seconds(a.time_from_start);
        // Geometric resolution only: the joint displacement bound below fixes the samples,
        // so a slower timing of the same curve does not multiply the collision checks.
        int samples = 4;
        for (std::size_t j = 0; j < order.size(); ++j) {
          const auto c = polynomial(a, b, j, span);
          const auto position_extrema = extrema(c, 1);
          const auto velocity_extrema = extrema(c, 2);
          const auto acceleration_extrema = extrema(c, 3);
          if (position_extrema.empty() || velocity_extrema.empty() || acceleration_extrema.empty()) {
            error = "Could not compute interpolation extrema"; return false;
          }
          for (const double u : position_extrema) {
            const double position = timing::evaluate(c, u);
            if (position < lower(order[j]) - 1.0e-9 || position > upper(order[j]) + 1.0e-9) {
              bad_segment = segment; error = "Quintic interpolation exceeds joint position bounds";
            }
          }
          double maximum_velocity = 0.0;
          for (const double u : velocity_extrema) {maximum_velocity = std::max(maximum_velocity, std::abs(timing::evaluate(c, u, 1) / span));}
          for (const double u : acceleration_extrema) {
            stretch = std::max(stretch, std::sqrt(std::abs(timing::evaluate(c, u, 2) / (span * span)) / amax(order[j])));
          }
          stretch = std::max(stretch, maximum_velocity / vmax(order[j]));
          const double resolution = is_prismatic[static_cast<std::size_t>(order[j])] ?
            options.validation_prismatic_step : options.validation_joint_step;
          if (!growSampleCount(maximum_velocity * span / resolution, 20000, samples, error)) {return false;}
        }
        if (samples > 20000) {error = "Timed segment exceeds the bounded validation budget"; return false;}
        trajectory_msgs::msg::JointTrajectoryPoint sample;
        for (int sample_index = 0; sample_index <= samples; ++sample_index) {
          if (stopped(error)) {return false;}
          const double u = static_cast<double>(sample_index) / samples;
          interpolateSegment(a, b, u, span, sample);
          Eigen::VectorXd q(q0.size());
          for (std::size_t j = 0; j < order.size(); ++j) {q(order[j]) = sample.positions[j];}
          const double s = sample_index == 0 ? points[segment - 1].progress :
            (sample_index == samples ? points[segment].progress :
            projectedProgress(q, points[segment - 1].progress, points[segment].progress));
          if (!valid(q, s, error, true)) {bad_segment = segment; break;}
        }
        if (bad_segment != points.size()) {break;}
      }
      if (bad_segment == points.size()) {
        // Uniform dilation preserves every boundary polynomial in normalized time.
        if (stretch > 1.0 + 1.0e-8) {
          stretch *= 1.001;
          for (auto & point : msg.points) {
            point.time_from_start = duration(seconds(point.time_from_start) * stretch);
            for (auto & value : point.velocities) {value /= stretch;}
            for (auto & value : point.accelerations) {value /= stretch * stretch;}
          }
        }
        if (!validMessage(msg, error)) {return false;}
        trajectory->setRobotTrajectoryMsg(start, msg);
        output.trajectory = std::move(trajectory);
        output.joint_trajectory = msg;
        output.progress_values.clear();
        for (const auto & point : points) {output.progress_values.push_back(point.progress);}
        return true;
      }
      if (refinement == options.max_timing_refinements ||
        points.size() >= static_cast<std::size_t>(options.max_waypoints))
      {error = "Timed trajectory remains invalid after bounded refinement: " + error; return false;}
      const auto & before = points[bad_segment - 1];
      const auto & after = points[bad_segment];
      Waypoint midpoint{0.5 * (before.q + after.q), 0.5 * (before.progress + after.progress)};
      if (!valid(midpoint.q, midpoint.progress, error)) {
        Eigen::VectorXd replacement;
        if (!solveWaypoint(midpoint.progress, before.q, midpoint.q, replacement, error)) {return false;}
        midpoint.q = std::move(replacement);
      }
      if (!segmentValid(before, midpoint, error) || !segmentValid(midpoint, after, error)) {return false;}
      points.insert(points.begin() + static_cast<std::ptrdiff_t>(bad_segment), std::move(midpoint));
    }
    error = "Time parameterization validation failed";
    return false;
  }

  // geometry=false keeps the consistency and dynamic-bound checks but skips the samples:
  // right after timeAndValidate they repeat the pass it already made, because its uniform
  // time dilation leaves every curve unchanged in normalized time.
  bool validateTimed(
    const PlannedTrajectory & plan, std::string & error, bool geometry = true,
    PostureMargins * margins = nullptr) const
  {
    // timeWholeBody already ends with this complete validation.
    if (base_offset) {return !geometry || validateWholeBodyTimed(plan, error);}
    const auto & msg = plan.joint_trajectory;
    if (!validMessage(msg, error) || plan.progress_values.size() != msg.points.size() ||
      plan.progress_values.size() < 2 || seconds(msg.points.front().time_from_start) != 0.0 ||
      plan.progress_values.front() != 0.0 || plan.progress_values.back() != 1.0)
    {error = "Stored plan has inconsistent trajectory times or nominal-path parameters: " + error; return false;}
    std::vector<Eigen::Index> order;
    for (const auto & name : msg.joint_names) {
      const auto found = std::find(joint_names.begin(), joint_names.end(), name);
      if (found == joint_names.end()) {error = "Stored plan contains an unexpected joint"; return false;}
      order.push_back(std::distance(joint_names.begin(), found));
    }
    if (order.size() != joint_names.size()) {error = "Stored plan omits active joints"; return false;}
    for (std::size_t i = 0; i < plan.progress_values.size(); ++i) {
      const auto s = plan.progress_values[i];
      if (!std::isfinite(s) || s < 0.0 || s > 1.0 ||
        (i > 0 && s <= plan.progress_values[i - 1]))
      {error = "Stored plan nominal-path parameters are not strictly increasing"; return false;}
    }
    const double split = plan.repositioning_end_progress;
    for (std::size_t segment = 1; segment < msg.points.size(); ++segment) {
      if (stopped(error)) {return false;}
      const auto & a = msg.points[segment - 1];
      const auto & b = msg.points[segment];
      const double span = seconds(b.time_from_start) - seconds(a.time_from_start);
      if (a.velocities.size() != order.size() || b.velocities.size() != order.size() ||
        a.accelerations.size() != order.size() || b.accelerations.size() != order.size())
      {error = "Stored plan is missing quintic boundary derivatives"; return false;}
      int samples = 4;
      // Geometric resolution only, as in timeAndValidate.
      for (std::size_t j = 0; j < order.size(); ++j) {
        const auto c = polynomial(a, b, j, span);
        const auto p_roots = extrema(c, 1), v_roots = extrema(c, 2), a_roots = extrema(c, 3);
        if (p_roots.empty() || v_roots.empty() || a_roots.empty()) {
          error = "Could not determine stored interpolation extrema"; return false;
        }
        double margin_lower = lower(order[j]), margin_upper = upper(order[j]);
        double activation = 0.0;
        if (margins && controllerSafety(options, single_arm)) {
          const auto task = options.tp_joint_limits.find(msg.joint_names[j]);
          if (task != options.tp_joint_limits.end()) {
            std::tie(margin_lower, margin_upper) = task->second;
            activation = options.tp_joint_alpha;
          }
        }
        for (double u : p_roots) {
          const double q = timing::evaluate(c, u);
          if (q < lower(order[j]) - 1.0e-9 || q > upper(order[j]) + 1.0e-9) {
            error = "Stored quintic curve violates joint position bounds"; return false;
          }
          if (margins) {
            const double margin = std::min(
              margin_lower > -OSQP_INFTY ? q - margin_lower : std::numeric_limits<double>::infinity(),
              margin_upper < OSQP_INFTY ? margin_upper - q : std::numeric_limits<double>::infinity());
            margins->joints = std::min(margins->joints, margin);
            margins->joint_reserve = std::min(margins->joint_reserve, margin - activation);
          }
        }
        double peak = 0.0;
        for (double u : v_roots) {
          const double velocity = std::abs(timing::evaluate(c, u, 1) / span);
          if (velocity > vmax(order[j]) * (1.0 + 1.0e-6)) {
            error = "Stored quintic curve violates joint velocity bounds"; return false;
          }
          peak = std::max(peak, velocity);
        }
        for (double u : a_roots) {
          if (std::abs(timing::evaluate(c, u, 2) / (span * span)) > amax(order[j]) * (1.0 + 1.0e-6)) {
            error = "Stored quintic curve violates joint acceleration bounds"; return false;
          }
        }
        const double resolution = is_prismatic[static_cast<std::size_t>(order[j])] ?
          options.validation_prismatic_step : options.validation_joint_step;
        if (!growSampleCount(peak * span / resolution, 20000, samples, error)) {return false;}
      }
      if (samples > 20000) {error = "Stored segment exceeds the bounded validation budget"; return false;}
      if (!geometry && !margins) {continue;}
      const auto * repositioning_phases = plan.progress_values[segment] <= split ?
        &plan.repositioning_phases : nullptr;
      const double before = repositioning_phases ? 0.0 :
        (plan.progress_values[segment - 1] - split) / (1.0 - split);
      const double after = repositioning_phases ? 0.0 :
        (plan.progress_values[segment] - split) / (1.0 - split);
      trajectory_msgs::msg::JointTrajectoryPoint sample;
      for (int k = 0; k <= samples; ++k) {
        if (stopped(error)) {return false;}
        const double u = static_cast<double>(k) / samples;
        interpolateSegment(a, b, u, span, sample);
        Eigen::VectorXd q(q0.size());
        for (std::size_t j = 0; j < order.size(); ++j) {q(order[j]) = sample.positions[j];}
        if (segment == 1 && k == 0 && (q - q0).cwiseAbs().maxCoeff() > 1.0e-10) {
          error = "Stored trajectory does not begin at its recorded initial state"; return false;
        }
        if (geometry) {
          const double s = k == 0 || repositioning_phases ? before :
            (k == samples ? after : projectedProgress(q, before, after));
          if (!valid(q, s, error, true, repositioning_phases)) {return false;}
        }
        if (margins) {
          auto state = stateAt(q);
          double clearance;
          if (controllerSafety(options, single_arm)) {
            clearance = options.controller_collision.distance(state);
          } else {
            state.updateCollisionBodyTransforms();
            clearance = std::min(scene->distanceToCollision(state),
              scene->getCollisionEnvUnpadded()->distanceSelf(state, scene->getAllowedCollisionMatrix()));
          }
          if (clearance < std::numeric_limits<double>::max()) {
            margins->clearance = std::min(margins->clearance, clearance);
          }
        }
      }
    }
    return true;
  }

  planning_scene::PlanningSceneConstPtr scene;
  moveit::core::RobotState start;
  const Arm & arm_a;
  const Arm & arm_b;
  const Pair & pair;
  const GoalSpec & goal;
  const Options & options;
  const BimanualCartesianPlanner::CancelCheck & canceled;
  const BimanualCartesianPlanner::Progress & feedback;
  bool single_arm;
  bool repositioning = false;
  Eigen::Index base_offset = 0;
  const moveit::core::JointModel * base_joint = nullptr;
  const moveit::core::LinkModel * base_link = nullptr;
  std::string trajectory_group_name;
  std::vector<bool> available_dofs;
  Eigen::Isometry3d base_reference_pose = Eigen::Isometry3d::Identity();
  std::chrono::steady_clock::time_point deadline;
  const moveit::core::LinkModel * arm_a_tip = nullptr;
  const moveit::core::LinkModel * arm_b_tip = nullptr;
  std::vector<const moveit::core::JointModel *> joints;
  std::vector<std::string> joint_names;
  std::vector<bool> is_prismatic;
  Eigen::VectorXd q0, qnom, lower, upper, vmax, amax, joint_weights;
  Eigen::Isometry3d arm_a0 = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d relative0 = Eigen::Isometry3d::Identity();
  facing::PureAxis left_goal, right_goal;
  facing::Reference facing_start, facing_goal;
  facing::Path facing_path;
  double facing_stage = 0.0;
  msg::FacingPhases phases;
  std::string reference_frame;
  Eigen::Isometry3d model_from_reference = Eigen::Isometry3d::Identity();

private:
  double projectedProgress(const Eigen::VectorXd & q, double before, double after) const
  {
    if (!q.allFinite()) {return before;}
    const auto current = evaluate(q);
    if (!single_arm) {
      // The whole joint-space phase has the same limits; keep its progress below the stage.
      if (repositioning ||
        (phases.joint_phase && before < facing_stage - 1.0e-9 && after <= facing_stage + 1.0e-9))
      {return before;}
      return projectedFacingProgress(current, before, after);
    }
    const Eigen::Vector3d translation = goal.relative_target.translation() - relative0.translation();
    double progress = 0.5 * (before + after);
    if (translation.squaredNorm() > 1.0e-24) {
      progress = (current.relative.translation() - relative0.translation()).dot(translation) /
        translation.squaredNorm();
    } else {
      const Eigen::Vector3d desired_rotation = BimanualCartesianPlanner::orientationError(
        relative0.rotation().transpose() * goal.relative_target.rotation(), Eigen::Matrix3d::Identity());
      if (desired_rotation.squaredNorm() > 1.0e-24) {
        const Eigen::Vector3d actual_rotation = BimanualCartesianPlanner::orientationError(
          relative0.rotation().transpose() * current.relative.rotation(), Eigen::Matrix3d::Identity());
        progress = actual_rotation.dot(desired_rotation) / desired_rotation.squaredNorm();
      }
    }
    return std::isfinite(progress) ? std::clamp(progress, before, after) : before;
  }

  // Progress along the facing path that best matches the current geometry, searched in
  // [before, after] with the same metre/radian normalisation as the waypoint count.
  double projectedFacingProgress(const Evaluation & current, double before, double after) const
  {
    bool valid = true;
    const auto mismatch = [&](double s) {
        const auto rows = facingRows(current, s, false);
        valid = valid && rows.valid;
        return std::pow(std::max(rows.left_angle, rows.right_angle) / options.angular_step, 2) +
               std::pow(rows.error(4) / options.angular_step, 2) +
               std::pow(rows.error(5) / goal.cartesian_step, 2);
      };
    // Coarse grid, then golden-section refinement around the best sample.
    constexpr int samples = 16;
    double best = before, best_error = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= samples; ++i) {
      const double s = before + (after - before) * i / samples;
      const double error = mismatch(s);
      if (error < best_error) {best_error = error; best = s;}
    }
    if (!valid) {return before;}
    const double step = (after - before) / samples;
    double a = std::max(before, best - step), b = std::min(after, best + step);
    constexpr double ratio = 0.6180339887498949;
    for (int iteration = 0; iteration < 40 && b - a > 1e-12; ++iteration) {
      const double c = b - ratio * (b - a), d = a + ratio * (b - a);
      if (mismatch(c) <= mismatch(d)) {b = d;} else {a = c;}
    }
    const double refined = 0.5 * (a + b);
    return mismatch(refined) <= best_error ? refined : best;
  }

  Eigen::MatrixXd jacobian(
    const moveit::core::RobotState & state, const moveit::core::LinkModel * tip,
    const Arm & arm) const
  {
    const auto & group_name = arm.group_name;
    const auto * group = state.getJointModelGroup(group_name);
    Eigen::MatrixXd local;
    if (!group || group->getJointModels().empty() ||
      !state.getJacobian(group, tip, Eigen::Vector3d::Zero(), local, false) ||
      local.rows() != 6 || local.cols() != static_cast<Eigen::Index>(group->getVariableNames().size()) ||
      !local.allFinite())
    {throw std::runtime_error("MoveIt could not compute the manipulator Jacobian: " + group_name);}
    // Humble RobotState::getJacobian uses the parent link of
    // group->getJointModels().front() as its reference. Rotate both twist blocks
    // into the common model frame before assembling the joint-relative task.
    const auto * reference = group->getJointModels().front()->getParentLinkModel();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    if (reference) {rotation = state.getGlobalLinkTransform(reference).rotation();}
    const auto & tool = state.getGlobalLinkTransform(tip);
    Eigen::MatrixXd result = Eigen::MatrixXd::Zero(6, q0.size());
    if (base_offset) {
      const auto base = baseCoordinates(state.getGlobalLinkTransform(base_link));
      const auto angular_map = baseAngularVelocityMap(base);
      const Eigen::Vector3d offset = tool.translation() - base.head<3>();
      result.topLeftCorner<3, 3>().setIdentity();
      for (Eigen::Index axis = 0; axis < 3; ++axis) {
        result.block<3, 1>(0, axis + 3) = angular_map.col(axis).cross(offset);
        result.block<3, 1>(3, axis + 3) = angular_map.col(axis);
      }
    }
    const auto & variables = group->getVariableNames();
    for (std::size_t i = 0; i < variables.size(); ++i) {
      const auto found = std::find(joint_names.begin(), joint_names.end(), variables[i]);
      if (found == joint_names.end()) {continue;}
      const Eigen::Index column = base_offset + std::distance(joint_names.begin(), found);
      result.col(column).head<3>() = rotation * local.col(static_cast<Eigen::Index>(i)).head<3>();
      result.col(column).tail<3>() = rotation * local.col(static_cast<Eigen::Index>(i)).tail<3>();
    }
    controlledTip(tool, arm.tip_offset, &result);
    return result;
  }

  double merit(const Eigen::VectorXd & q, const Eigen::VectorXd & previous, double s, double penalty) const
  {
    const auto current = evaluate(q);
    if (!single_arm && !facingRows(current, s, false).valid) {
      return std::numeric_limits<double>::infinity();
    }
    const auto residual = errorAt(current, s);
    double result = residual.dot(rowWeights().asDiagonal() * residual) +
      options.continuity_weight * (q - previous).squaredNorm() +
      options.nominal_weight * (q - qnom).squaredNorm();
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      result += joint_weights(i) * std::pow(q(i) - q0(i), 2);
    }
    const Vector6 excess = (residual.cwiseAbs() - rowTolerances(s)).cwiseMax(0.0);
    return result + penalty * excess.squaredNorm();
  }

};

bool validOptions(
  const GoalSpec & goal, const Options & options, bool single_arm, std::string & error)
{
  const auto finite_positive = [](double value) {return std::isfinite(value) && value > 0.0;};
  if (!single_arm) {
    if (options.self_collision_model != "controller" && options.self_collision_model != "moveit" &&
      options.self_collision_model != "both")
    {error = "Unknown self_collision_model: " + options.self_collision_model; return false;}
    if (controllerSafety(options) &&
      (options.controller_collision.capsules.empty() || !std::isfinite(options.tp_activation_buffer) ||
      options.tp_activation_buffer < 0.0))
    {error = "Task Priority collision checking requires capsules and a valid activation buffer"; return false;}
    const auto & request = goal.facing;
    facing::PureAxis axis;
    if (!facing::pureAxis(request.left_pointing_axis, axis, error)) {
      error = "left_pointing_axis: " + error; return false;
    }
    if (!facing::pureAxis(request.right_pointing_axis, axis, error)) {
      error = "right_pointing_axis: " + error; return false;
    }
    if (std::isinf(request.roll)) {error = "Facing roll must be finite or NaN"; return false;}
    if (!finite_positive(options.facing_min_distance) || !std::isfinite(request.distance) ||
      request.distance < options.facing_min_distance)
    {error = "Facing distance must be finite and at least the minimum distance"; return false;}
    if (!std::isfinite(request.orientation_phase_distance) || (request.orientation_phase_distance >= 0.0 &&
      request.orientation_phase_distance < options.facing_min_distance))
    {error = "Orientation-phase distance must be negative or at least the minimum distance"; return false;}
    if (!options.facing_ramp.valid()) {error = "Invalid facing tolerance ramp"; return false;}
    for (const double value : {options.facing_phase_distance_margin, options.facing_phase_max_distance,
      options.facing_phase_pointing_margin, options.facing_phase_roll_margin})
    {
      if (!std::isfinite(value) || value < 0.0)
      {error = "Orientation-phase limits must be finite and non-negative"; return false;}
    }
    for (const double value : {request.pointing_tolerance, request.roll_tolerance,
      request.distance_tolerance})
    {
      if (!std::isfinite(value) || value < 0.0) {
        error = "Facing tolerances must be finite and non-negative"; return false;
      }
    }
  }
  if (!goal.relative_target.matrix().allFinite() ||
    (goal.relative_target.rotation().transpose() * goal.relative_target.rotation() - Eigen::Matrix3d::Identity()).norm() > 1.0e-6 ||
    std::abs(goal.relative_target.rotation().determinant() - 1.0) > 1.0e-6 ||
    (goal.relative_target.matrix().row(3) - Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)).norm() > 1.0e-9)
  {error = "Relative target is not a finite rigid transform"; return false;}
  if (!goal.world_from_tolerance.matrix().allFinite() ||
    (goal.world_from_tolerance.rotation().transpose() * goal.world_from_tolerance.rotation() -
    Eigen::Matrix3d::Identity()).norm() > 1.0e-6 ||
    std::abs(goal.world_from_tolerance.rotation().determinant() - 1.0) > 1.0e-6)
  {error = "Cartesian tolerance frame is not a finite rigid transform"; return false;}
  for (const auto * values : {&goal.relative_position_tolerance, &goal.relative_orientation_tolerance})
  {
    if (!values->allFinite() || (values->array() < 0.0).any()) {
      error = "Cartesian tolerances must be finite and non-negative"; return false;
    }
  }
  if (!finite_positive(goal.planning_time) || goal.planning_time > 3600.0 ||
    !finite_positive(goal.cartesian_step) ||
    options.max_iterations <= 0 || options.max_waypoints < 2 ||
    options.max_subdivision_depth < 0 || options.recovery_seeds < 0 ||
    options.smoothing_passes < 0 || options.max_timing_refinements < 0)
  {error = "Invalid planning time, resolution or iteration budget"; return false;}
  for (double value : {options.angular_step, options.position_weight, options.orientation_weight,
    options.damping, options.max_joint_step, options.max_prismatic_step,
    options.validation_joint_step, options.validation_prismatic_step, options.validation_time_step,
    options.velocity_scaling, options.acceleration_scaling, options.position_epsilon, options.orientation_epsilon})
  {
    if (!finite_positive(value)) {error = "Planner resolution, weights, scaling and numerical epsilon must be positive"; return false;}
  }
  for (double value : {options.continuity_weight, options.nominal_weight, options.smoothness_weight})
  {
    if (!std::isfinite(value) || value < 0.0) {error = "Optimization weights must be finite and non-negative"; return false;}
  }
  for (const double weight : options.weights) {
    if (!std::isfinite(weight) || weight < 0.0) {
      error = "planning.weights must be finite and non-negative";
      return false;
    }
  }
  if (options.velocity_scaling > 1.0 || options.acceleration_scaling > 1.0) {
    error = "Velocity and acceleration scaling must be in (0,1]"; return false;
  }
  return true;
}
}  // namespace

Eigen::Vector3d BimanualCartesianPlanner::orientationError(
  const Eigen::Matrix3d & target, const Eigen::Matrix3d & current)
{
  Eigen::Quaterniond error(target * current.transpose());
  error.normalize();
  if (error.w() < 0.0) {error.coeffs() *= -1.0;}
  if (error.vec().norm() < 1.0e-12) {return 2.0 * error.vec();}
  const Eigen::AngleAxisd axis_angle(error);
  return axis_angle.axis() * axis_angle.angle();
}

Eigen::Isometry3d BimanualCartesianPlanner::interpolateRelativePose(
  const Eigen::Isometry3d & initial, const Eigen::Isometry3d & target, double progress)
{
  const double u = std::clamp(progress, 0.0, 1.0);
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = initial.translation() + u * (target.translation() - initial.translation());
  result.linear() = Eigen::Quaterniond(initial.rotation()).slerp(u, Eigen::Quaterniond(target.rotation())).normalized().toRotationMatrix();
  return result;
}

Eigen::Isometry3d BimanualCartesianPlanner::relativePoseInReference(
  const Eigen::Isometry3d & model_from_arm_a,
  const Eigen::Isometry3d & model_from_arm_b,
  const Eigen::Isometry3d & model_from_reference)
{
  const Eigen::Matrix3d reference_from_model = model_from_reference.rotation().transpose();
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = reference_from_model *
    (model_from_arm_b.translation() - model_from_arm_a.translation());
  result.linear() = reference_from_model * model_from_arm_b.rotation() *
    model_from_arm_a.rotation().transpose() * model_from_reference.rotation();
  return result;
}

bool BimanualCartesianPlanner::sampleTrajectory(
  const trajectory_msgs::msg::JointTrajectory & trajectory, double elapsed,
  trajectory_msgs::msg::JointTrajectoryPoint & sample, std::string & message)
{
  if (!std::isfinite(elapsed) || !validMessage(trajectory, message)) {return false;}
  if (elapsed <= seconds(trajectory.points.front().time_from_start)) {sample = trajectory.points.front(); return true;}
  if (elapsed >= seconds(trajectory.points.back().time_from_start)) {sample = trajectory.points.back(); return true;}
  for (std::size_t i = 1; i < trajectory.points.size(); ++i) {
    const double finish = seconds(trajectory.points[i].time_from_start);
    if (elapsed > finish) {continue;}
    const double begin = seconds(trajectory.points[i - 1].time_from_start);
    const double span = finish - begin;
    interpolateSegment(trajectory.points[i - 1], trajectory.points[i], (elapsed - begin) / span, span, sample);
    sample.time_from_start = duration(elapsed);
    return true;
  }
  message = "No interpolation segment found";
  return false;
}

namespace
{
bool planCartesian(
  const planning_scene::PlanningSceneConstPtr & scene, const moveit::core::RobotState & start,
  const Arm & arm_a, const Arm & arm_b, const Pair & pair, const GoalSpec & goal,
  const Options & options, PlannedTrajectory & output, std::string & message,
  const BimanualCartesianPlanner::CancelCheck & canceled,
  const BimanualCartesianPlanner::Progress & progress, bool single_arm,
  PostureMargins * margins = nullptr, bool follows_repositioning = false)
{
  output = PlannedTrajectory();
  if (!validOptions(goal, options, single_arm, message)) {return false;}
  try {
    PlanningContext context(scene, start, arm_a, arm_b, pair, goal, options, canceled, progress, single_arm);
    if (context.stopped(message) || !context.initialize(message)) {return false;}
    double distance = 0.0, angle = 0.0;
    if (single_arm) {
      distance = (goal.relative_target.translation() - context.relative0.translation()).norm();
      angle = BimanualCartesianPlanner::orientationError(
        goal.relative_target.rotation(), context.relative0.rotation()).norm();
    } else {
      facing::changes(context.facing_start, context.facing_goal, distance, angle);
    }
    double required = std::max(distance / goal.cartesian_step, angle / options.angular_step);
    if (!single_arm && context.facing_stage > 0.0) {
      // Each stage keeps the nominal resolution over its own share of the progress.
      const double middle = context.phaseDistance();
      required = std::max({angle / options.angular_step / context.facing_stage,
        std::abs(middle - context.facing_start.distance) / goal.cartesian_step / context.facing_stage,
        std::abs(context.facing_goal.distance - middle) / goal.cartesian_step / (1.0 - context.facing_stage)});
    }
    if (context.phases.joint_phase) {required = 1.0;}
    if (!std::isfinite(required) || required > options.max_waypoints - 1) {
      message = "Requested Cartesian resolution exceeds the maximum waypoint count"; return false;
    }
    const int count = std::max(1, static_cast<int>(std::ceil(required)));
    std::vector<Waypoint> waypoints{{context.q0, 0.0}};
    if (context.phases.joint_phase && !context.planTwoPhases(waypoints, message)) {return false;}
    for (int i = 1; !context.phases.joint_phase && i <= count; ++i) {
      const double s = static_cast<double>(i) / count;
      if (progress) {progress(0.1 + 0.65 * s, single_arm ? "solving_constrained_cartesian_ik" : "solving_constrained_bimanual_ik");}
      if (!context.appendSegment(waypoints, s, 0, message)) {
        if (!single_arm && context.facing_stage > 0.0) {
          message += s <= context.facing_stage + 1e-9 ? " (orientation stage: pointing and roll)" :
            " (distance stage)";
        }
        return false;
      }
    }
    if (progress) {progress(0.8, "smoothing_and_validating_segments");}
    context.smooth(waypoints, message);
    if (context.stopped(message)) {return false;}
    if (progress) {progress(0.9, "time_parameterization_and_interpolation_validation");}
    PlannedTrajectory completed;
    if (!context.timeAndValidate(waypoints, completed, message, follows_repositioning)) {return false;}
    if (!context.validateTimed(completed, message, false, margins)) {return false;}
    if (context.stopped(message)) {return false;}
    context.recordReferences(completed);
    output = std::move(completed);
    message = single_arm ? "Valid single-arm Cartesian joint trajectory planned" :
      "Valid end-effectors facing joint trajectory planned";
    return true;
  } catch (const std::exception & exception) {
    message = std::string("Cartesian planning failed: ") + exception.what();
    return false;
  }
}

bool validateCartesian(
  const planning_scene::PlanningSceneConstPtr & scene, const Arm & arm_a,
  const Arm & arm_b, const Pair & pair, const GoalSpec & goal, const Options & options,
  const PlannedTrajectory & plan, std::string & message,
  const BimanualCartesianPlanner::CancelCheck & canceled, bool single_arm)
{
  if (!validOptions(goal, options, single_arm, message) || !plan.trajectory ||
    plan.trajectory->getWayPointCount() == 0)
  {message = "Cannot validate an empty or malformed stored plan: " + message; return false;}
  try {
    if (!scene || scene->getRobotModel().get() != plan.trajectory->getRobotModel().get()) {
      message = "Stored plan and current planning scene use different robot models"; return false;
    }
    // Retain planned arm starts, but use live non-commanded joints (grippers,
    // other arms, torso) when checking collisions against the updated scene.
    auto baseline = scene->getCurrentState();
    const auto * group = scene->getRobotModel()->getJointModelGroup(pair.group_name);
    if (!group) {message = "Stored combined planning group no longer exists"; return false;}
    for (const auto * joint : group->getActiveJointModels()) {
      for (const auto & name : joint->getVariableNames()) {
        baseline.setVariablePosition(name, plan.trajectory->getFirstWayPoint().getVariablePosition(name));
      }
    }
    if (single_arm && !plan.base_trajectory.points.empty() &&
      scene->getRobotModel()->getRootJoint()->getType() == moveit::core::JointModel::FLOATING) {
      const auto * base = scene->getRobotModel()->getJointModel(options.base_joint_name);
      if (!base || base->getType() != moveit::core::JointModel::FLOATING)
      {message = "Stored base trajectory no longer has a floating robot root"; return false;}
      for (const auto & name : base->getVariableNames()) {
        baseline.setVariablePosition(name, plan.trajectory->getFirstWayPoint().getVariablePosition(name));
      }
    }
    baseline.update();
    const BimanualCartesianPlanner::Progress progress;
    PlanningContext context(scene, baseline, arm_a, arm_b,
      pair, goal, options, canceled, progress, single_arm);
    if (context.stopped(message) || !context.initialize(message)) {return false;}
    // Check snapshot integrity against the recorded start, not the live base.
    // Base/mount drift is bounded by the action server before revalidation;
    // even admissible drift changes these poses in model coordinates.
    auto recorded_start = plan.trajectory->getFirstWayPoint();
    recorded_start.update();
    const Eigen::Isometry3d recorded_reference =
      context.reference_frame == scene->getRobotModel()->getModelFrame() ?
      Eigen::Isometry3d::Identity() : recorded_start.getGlobalLinkTransform(context.reference_frame);
    const Eigen::Isometry3d recorded_arm_a = single_arm ? recorded_reference :
      arm_a.controlledPose(recorded_start);
    const auto recorded_relative = BimanualCartesianPlanner::relativePoseInReference(
      recorded_arm_a, arm_b.controlledPose(recorded_start), recorded_reference);
    if (context.reference_frame != plan.reference_frame ||
      (recorded_reference.matrix() - plan.model_from_reference.matrix()).norm() > 1.0e-8 ||
      (recorded_arm_a.matrix() - plan.initial_arm_a_pose.matrix()).norm() > 1.0e-8 ||
      (recorded_relative.matrix() - plan.initial_relative_pose.matrix()).norm() > 1.0e-8 ||
      (single_arm &&
      (goal.relative_target.matrix() - plan.relative_target.matrix()).norm() > 1.0e-8))
    {message = "Stored plan pose references no longer match its initial state or goal"; return false;}
    if (!single_arm) {
      const auto differs = [](const facing::Reference & a, const facing::Reference & b) {
          return (a.left_axis - b.left_axis).norm() > 1.0e-6 ||
                 (a.right_axis - b.right_axis).norm() > 1.0e-6 ||
                 std::abs(facing::wrapAngle(a.roll - b.roll)) > 1.0e-6 ||
                 std::abs(a.distance - b.distance) > 1.0e-6;
        };
      // The start was measured at the recorded arm joints; a requested NaN roll
      // resolves to that measured value.
      auto expected_goal = context.facing_goal;
      if (std::isnan(goal.facing.roll)) {expected_goal.roll = plan.facing_start.roll;}
      if (differs(context.facing_start, plan.facing_start) ||
        (!plan.facing_repositioning && differs(expected_goal, plan.facing_target)))
      {message = "Stored facing references no longer match the initial state or goal"; return false;}
      context.facing_start = plan.facing_start;
      if (plan.facing_repositioning) {
        context.facing_goal = expected_goal;
        context.prepareRepositioning();
      } else {
        const double split = plan.repositioning_end_progress;
        if (split != 0.0) {
          const auto knot = std::find_if(plan.facing_path.begin(), plan.facing_path.end(),
            [split](const facing::Knot & point) {return point.progress == split;});
          if (!(split > 0.0 && split < 1.0) || knot == plan.facing_path.end() ||
            std::find(plan.progress_values.begin(), plan.progress_values.end(), split) == plan.progress_values.end())
          {message = "Stored plan has an invalid repositioning boundary"; return false;}
          context.facing_start = knot->reference;
        }
        context.facing_goal = plan.facing_target;
        context.buildFacingPath();
        if (!context.preparePhase(message)) {return false;}
      }
    }
    // Keep the original nominal path while checking FK/collisions with the live
    // non-commanded joints and the current transform of the reference frame.
    context.relative0 = plan.initial_relative_pose;
    if (!context.validateTimed(plan, message)) {return false;}
    message = "Stored quintic trajectory is valid in the current planning scene";
    return true;
  } catch (const std::exception & exception) {
    message = std::string("Stored trajectory validation failed: ") + exception.what();
    return false;
  }
}

}  // namespace

bool BimanualCartesianPlanner::optimizeInitialPosture(
  const planning_scene::PlanningSceneConstPtr & scene, const moveit::core::RobotState & start,
  const Arm & arm_a, const Arm & arm_b, const Pair & pair, const GoalSpec & goal,
  const Options & options, const InitialPostureOptions & search, InitialPostureProposal & output,
  std::string & message, const CancelCheck & canceled, const Progress & progress) const
{
  output = InitialPostureProposal();
  if (!search.valid()) {message = "Invalid initial posture search parameters"; return false;}
  if (!validOptions(goal, options, false, message)) {return false;}
  try {
    auto target = goal;
    target.planning_time = std::min(goal.planning_time, search.budget);
    PlanningContext context(scene, start, arm_a, arm_b, pair, target, options, canceled, progress);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(search.budget));
    context.deadline = deadline;
    if (context.stopped(message) || !context.initialize(message)) {return false;}
    target.facing.roll = context.facing_goal.roll;
    const auto penalty = [](double margin, double buffer) {
        const double deficit = std::max(0.0, 1.0 - margin / buffer);
        return deficit * deficit;
      };
    const auto evaluate = [&](const Eigen::VectorXd & posture, PlannedTrajectory repositioning,
        PostureMargins margins, bool measured, std::string & error) {
        auto trial_goal = target;
        trial_goal.planning_time = std::min(goal.planning_time,
          std::chrono::duration<double>(context.deadline - std::chrono::steady_clock::now()).count());
        PlannedTrajectory facing_plan;
        if (trial_goal.planning_time <= 0.0 ||
          !planCartesian(scene, context.stateAt(posture), arm_a, arm_b, pair, trial_goal, options,
            facing_plan, error, canceled, {}, false, &margins, !measured) || context.stopped(error)) {return;}
        const Eigen::VectorXd movement = (posture - context.q0).cwiseAbs();
        double normalized = 0.0;
        for (Eigen::Index i = 0; i < movement.size(); ++i) {
          const double range = context.lower(i) > -OSQP_INFTY && context.upper(i) < OSQP_INFTY ?
            context.upper(i) - context.lower(i) : 2.0 * std::acos(-1.0);
          if (range > 0.0) {normalized += std::pow(movement(i) / range, 2);}
        }
        const double clearance_reserve = margins.clearance -
          (controllerSafety(options) ? options.controller_collision.activation_distance : 0.0);
        const double cost = search.movement_weight * normalized +
          search.joint_weight * penalty(margins.joint_reserve, search.joint_buffer) +
          search.clearance_weight * penalty(clearance_reserve, search.clearance_buffer);
        if (measured) {output.measured_cost = cost;}
        auto & candidates = output.alternatives;
        const auto position = std::upper_bound(candidates.begin(), candidates.end(), cost,
          [](double value, const InitialPostureProposal::Candidate & candidate) {
            return value < candidate.cost;
          });
        candidates.insert(position, InitialPostureProposal::Candidate{
          std::move(facing_plan), std::move(repositioning), cost,
          movement.maxCoeff(), margins.joints, margins.clearance});
        if (candidates.size() > static_cast<std::size_t>(search.stpik_candidates)) {
          // Keep the measured plan as a fallback whenever there is room for it.
          auto last = std::prev(candidates.end());
          if (search.stpik_candidates > 1 && !last->repositioning.trajectory) {--last;}
          candidates.erase(last);
        }
      };
    const auto search_more = [&]() {
        return output.alternatives.size() < static_cast<std::size_t>(search.stpik_candidates) ||
          output.alternatives.back().cost > 1.0e-9;
      };

    if (progress) {progress(0.0, "evaluating_measured_posture");}
    std::string baseline_error = "Planning time budget exhausted";
    if (search.candidates > 1) {
      const auto now = std::chrono::steady_clock::now();
      context.deadline = now + (deadline - now) / 2;
    }
    evaluate(context.q0, PlannedTrajectory(), PostureMargins(), true, baseline_error);
    context.deadline = deadline;
    if (search.candidates > 1 && search_more()) {
      context.prepareRepositioning();
      std::string error;
      // A start outside the protection envelope rules out every repositioning path.
      if (context.valid(context.q0, 0.0, error)) {
        std::mt19937 random(7U), path_random(7U);
        const auto local_slice = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(std::min(search.budget, std::max(1.0, 0.5 * goal.planning_time))));
        for (int i = 1; i < search.candidates && search_more(); ++i) {
          context.deadline = deadline;
          if (context.stopped(error)) {break;}
          if (progress) {progress(static_cast<double>(i) / search.candidates, "searching_initial_posture");}
          const auto now = std::chrono::steady_clock::now();
          // Leave room for later candidates while giving the local planner time to
          // finish a path even when the configured number of samples is large.
          context.deadline = std::min(deadline,
            now + std::max(local_slice, (deadline - now) / (search.candidates - i)));
          const Eigen::VectorXd sampled = context.randomPosture(random);
          Eigen::VectorXd posture = context.q0 + (sampled - context.q0) * (i % 2 ? 0.15 : 0.45);
          if (i == 1) {
            // First try a small step towards the interior of the effective joint limits.
            Eigen::VectorXd inward = context.q0;
            for (Eigen::Index j = 0; j < posture.size(); ++j) {
              if (context.lower(j) > -OSQP_INFTY && context.upper(j) < OSQP_INFTY) {
                const double middle = 0.5 * (context.lower(j) + context.upper(j));
                const double step = context.is_prismatic[static_cast<std::size_t>(j)] ? 0.01 : 0.10;
                inward(j) += std::clamp(middle - context.q0(j), -step, step);
              }
            }
            if ((inward - context.q0).cwiseAbs().maxCoeff() > 1.0e-6) {posture = std::move(inward);}
          } else if (i % 4 == 0) {
            // Project a seed onto the requested orientation-phase boundary, then try
            // part of that move as a start for the full Cartesian planner.
            const double saved_stage = context.facing_stage;
            // The staged path and boundary solver use the original stage reference.
            context.buildFacingPath();
            context.repositioning = false;
            Eigen::VectorXd boundary;
            if (context.facing_stage > 0.0 && context.boundaryPosture(sampled, boundary, error)) {
              posture = context.q0 + 0.5 * (boundary - context.q0);
            }
            context.repositioning = true;
            context.facing_stage = saved_stage;
          }
          if ((posture - context.q0).cwiseAbs().maxCoeff() <= 1.0e-6 ||
            !context.valid(posture, 1.0, error)) {continue;}
          std::vector<Eigen::VectorXd> path;
          std::vector<Waypoint> waypoints;
          PlannedTrajectory repositioning;
          PostureMargins margins;
          if (!context.connectJoints(context.q0, posture, path_random, path, error) ||
            !context.phaseWaypoints(path, waypoints, error) ||
            !context.timeAndValidate(waypoints, repositioning, error) ||
            !context.validateTimed(repositioning, error, false, &margins)) {continue;}
          context.recordReferences(repositioning);
          evaluate(posture, std::move(repositioning), margins, false, error);
        }
      } else if (output.alternatives.empty()) {
        baseline_error += ". Repositioning unavailable: " + error;
      }
    }
    if (canceled && canceled()) {
      output = InitialPostureProposal();
      message = "Initial posture planning canceled";
      return false;
    }
    if (!output.alternatives.empty()) {
      output.select(output.alternatives.front());
      message = output.summary();
      return true;
    }
    message = output.summary();
    message = "No feasible initial posture found. Measured posture: " + baseline_error + ". " + message;
    return false;
  } catch (const std::exception & exception) {
    output = InitialPostureProposal();
    message = std::string("Initial posture planning failed: ") + exception.what();
    return false;
  }
}

bool BimanualCartesianPlanner::validateRepositioningState(
  const planning_scene::PlanningSceneConstPtr & scene, const Arm & arm_a, const Arm & arm_b,
  const FacingGoal & goal, const Options & options, const PlannedTrajectory & plan, std::string & error)
{
  auto state = scene->getCurrentState();
  state.updateLinkTransforms();
  for (const auto & name : plan.joint_trajectory.joint_names) {
    const auto [lower, upper] = positionBounds(state.getRobotModel()->getVariableBounds(name), options, name);
    const double value = state.getVariablePosition(name);
    if (!std::isfinite(value) || value < lower - 1.0e-9 || value > upper + 1.0e-9) {
      error = "Measured joint position limits exceeded: " + name; return false;
    }
  }
  const double roll = std::isnan(goal.roll) ? plan.facing_start.roll : facing::wrapAngle(goal.roll);
  const auto & phases = plan.repositioning_end_progress > 0.0 ? plan.repositioning_phases : plan.facing_phases;
  if (!insidePhaseLimits(arm_a.controlledPose(state),
      arm_b.controlledPose(state), plan.facing_left_goal, plan.facing_right_goal,
      roll, phases, options, error)) {return false;}
  return collisionFree(*scene, state, options, false, "Measured posture", &error);
}

bool BimanualCartesianPlanner::plan(
  const planning_scene::PlanningSceneConstPtr & scene, const moveit::core::RobotState & start,
  const Arm & arm_a, const Arm & arm_b, const Pair & pair, const GoalSpec & goal,
  const Options & options, PlannedTrajectory & output, std::string & message,
  const CancelCheck & canceled, const Progress & progress) const
{
  return planCartesian(scene, start, arm_a, arm_b, pair, goal, options, output, message, canceled, progress, false);
}

bool BimanualCartesianPlanner::validatePlan(
  const planning_scene::PlanningSceneConstPtr & scene, const Arm & arm_a, const Arm & arm_b,
  const Pair & pair, const GoalSpec & goal, const Options & options, const PlannedTrajectory & plan,
  std::string & message, const CancelCheck & canceled) const
{
  return validateCartesian(scene, arm_a, arm_b, pair, goal, options, plan, message, canceled, false);
}

bool SingleArmCartesianPlanner::plan(
  const planning_scene::PlanningSceneConstPtr & scene, const moveit::core::RobotState & start,
  const Arm & arm, const GoalSpec & goal, const Options & options, PlannedTrajectory & output,
  std::string & message, const CancelCheck & canceled, const Progress & progress) const
{
  Pair group;
  group.group_name = arm.group_name;
  return planCartesian(scene, start, Arm{}, arm, group, goal, options, output, message, canceled, progress, true);
}

bool SingleArmCartesianPlanner::validatePlan(
  const planning_scene::PlanningSceneConstPtr & scene, const Arm & arm, const GoalSpec & goal,
  const Options & options, const PlannedTrajectory & plan, std::string & message,
  const CancelCheck & canceled) const
{
  Pair group;
  group.group_name = arm.group_name;
  return validateCartesian(scene, Arm{}, arm, group, goal, options, plan, message, canceled, true);
}

}  // namespace sura_manipulation_actions::bimanual_cartesian
