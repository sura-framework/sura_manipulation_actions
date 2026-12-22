#include "sura_manipulation_actions/cartesian_plan.hpp"

#include <gtest/gtest.h>
#include <moveit/robot_model/joint_model_group.h>
#include <moveit/planning_scene/planning_scene.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace sura_manipulation_actions::bimanual_cartesian
{
namespace
{

struct SyntheticRobot
{
  moveit::core::RobotModelPtr model;
  planning_scene::PlanningScenePtr scene;
  Arm left, right;

  explicit SyntheticRobot(int left_dofs = 4, int right_dofs = 6)
  {
    std::ostringstream urdf;
    urdf << "<robot name='synthetic'><link name='world'/>"
         << "<link name='reference'/><joint name='reference_joint' type='fixed'>"
         << "<parent link='world'/><child link='reference'/>"
         << "<origin xyz='1.2 -0.7 0.3' rpy='0.4 -0.3 0.5'/></joint>";
    auto add_arm = [&](const std::string & name, int count, double x) {
        Arm arm;
        arm.name = name;
        arm.group_name = name;
        arm.tip_frame = name + "_tip";
        urdf << "<link name='" << name << "_mount'/><joint name='" << name
             << "_mount_joint' type='fixed'><parent link='world'/><child link='" << name
             << "_mount'/><origin xyz='" << x << " 0 0'/></joint>";
        std::string parent = name + "_mount";
        for (int i = 0; i < count; ++i) {
          const std::string child = i + 1 == count ? arm.tip_frame : name + "_link_" + std::to_string(i);
          const std::string joint = name + "_joint_" + std::to_string(i);
          arm.joint_names.push_back(joint);
          urdf << "<link name='" << child << "'>";
          if (i + 1 == count) {
            urdf << "<collision><geometry><sphere radius='0.004'/></geometry></collision>";
          }
          urdf << "</link><joint name='" << joint << "' type='"
               << (i < 3 ? "prismatic" : "revolute") << "'><parent link='" << parent
               << "'/><child link='" << child << "'/><axis xyz='";
          if (i == 0 || i == 5) {urdf << "1 0 0";}
          else if (i == 1 || i == 4) {urdf << "0 1 0";}
          else {urdf << "0 0 1";}
          urdf << "'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>";
          parent = child;
        }
        return arm;
      };
    left = add_arm("left", left_dofs, -0.3);
    right = add_arm("right", right_dofs, 0.3);
    urdf << "</robot>";
    const auto urdf_model = urdf::parseURDF(urdf.str());
    if (!urdf_model) {throw std::runtime_error("Synthetic URDF could not be parsed");}
    auto semantic = std::make_shared<srdf::Model>();
    std::string srdf =
      "<robot name='synthetic'><group name='left'><chain base_link='left_mount' tip_link='left_tip'/></group>"
      "<group name='right'><chain base_link='right_mount' tip_link='right_tip'/></group>"
      "<group name='both'><group name='left'/><group name='right'/></group>";
    srdf += "</robot>";
    if (!semantic->initString(*urdf_model, srdf)) {throw std::runtime_error("Synthetic SRDF could not be parsed");}
    model = std::make_shared<moveit::core::RobotModel>(urdf_model, semantic);
    scene = std::make_shared<planning_scene::PlanningScene>(model);
    scene->getCurrentStateNonConst().setToDefaultValues();
    for (const auto & name : model->getVariableNames()) {
      scene->getCurrentStateNonConst().setVariablePosition(name, 0.0);
    }
    scene->getCurrentStateNonConst().update();
  }

  // Facing goal that changes the measured tool distance by x. The mounts sit on the
  // world X axis, so +x of the left tool and -x of the right tool face each other.
  GoalSpec goal(double x = 0.02) const
  {
    const auto & state = scene->getCurrentState();
    GoalSpec goal;
    goal.reference_frame = model->getModelFrame();
    goal.facing.left_pointing_axis = Eigen::Vector3d::UnitX();
    goal.facing.right_pointing_axis = -Eigen::Vector3d::UnitX();
    goal.facing.distance = (state.getGlobalLinkTransform(right.tip_frame).translation() -
      state.getGlobalLinkTransform(left.tip_frame).translation()).norm() + x;
    return goal;
  }

  static Options options()
  {
    Options options;
    options.velocity_scaling = 0.5;
    options.acceleration_scaling = 0.5;
    return options;
  }
};

TEST(GeometricFacingPlan, TimesEachPhaseWithinScaledLimitsForAnUnreachableGoal)
{
  // Two prismatic joints on each arm cannot realize the requested orientations or distance.
  SyntheticRobot robot(2, 2);
  auto goal = robot.goal();
  goal.facing.left_pointing_axis = -Eigen::Vector3d::UnitX();
  goal.facing.right_pointing_axis = Eigen::Vector3d::UnitZ();
  goal.facing.roll = 0.1;
  goal.facing.distance = 5.0;
  auto options = robot.options();
  options.velocity_scaling = 0.5;
  options.acceleration_scaling = 0.25;
  const facing::MotionLimits limits;
  for (const double phase_distance : {-1.0, 0.8}) {
    goal.facing.orientation_phase_distance = phase_distance;
    PlannedTrajectory plan;
    std::string error;
    ASSERT_TRUE(planGeometricFacing(robot.scene->getCurrentState(), robot.left, robot.right,
      goal, options, limits, plan, error)) << error;
    EXPECT_TRUE(plan.joint_trajectory.points.empty());
    ASSERT_TRUE(plan.facing_timing);
    ASSERT_EQ(plan.facing_path.size(), 3U);
    const auto & stage = plan.facing_path[1];
    EXPECT_DOUBLE_EQ(stage.progress, options.facing_orientation_fraction);
    EXPECT_DOUBLE_EQ(stage.reference.distance, phase_distance < 0.0 ? 0.6 : phase_distance);
    EXPECT_TRUE(stage.reference.left_axis.isApprox(plan.facing_target.left_axis));
    EXPECT_TRUE(stage.reference.right_axis.isApprox(plan.facing_target.right_axis));
    EXPECT_DOUBLE_EQ(stage.reference.roll, plan.facing_target.roll);
    EXPECT_TRUE(std::is_sorted(plan.progress_values.begin(), plan.progress_values.end()));
    ASSERT_EQ(plan.facing_right_poses.size(), plan.progress_values.size());
    EXPECT_DOUBLE_EQ(plan.progress_values.front(), 0.0);
    EXPECT_DOUBLE_EQ(plan.progress_values.back(), 1.0);
    const auto final = facing::evaluate(plan.initial_arm_a_pose, plan.facing_right_poses.back(),
      {}, {}, plan.facing_left_goal, plan.facing_right_goal, plan.facing_target,
      options.facing_min_distance);
    ASSERT_TRUE(final.valid);
    ASSERT_TRUE(final.roll_valid);
    EXPECT_LT(final.error.norm(), 1e-10);

    facing::Path path;
    ASSERT_TRUE(path.init(plan.facing_path, error)) << error;
    const auto & timing = *plan.facing_timing;
    ASSERT_EQ(timing.phases().size(), 2U);
    double rate = -1.0;
    EXPECT_DOUBLE_EQ(timing.progress(timing.phases().front().duration, &rate), stage.progress);
    EXPECT_DOUBLE_EQ(rate, 0.0);
    double previous_s = 0.0, previous_linear = 0.0, previous_angular = 0.0;
    const int steps = 10000;
    const double dt = timing.duration() / steps;
    for (int i = 0; i <= steps; ++i) {
      const double s = timing.progress(i * dt, &rate);
      ASSERT_GE(s, previous_s);
      facing::ReferenceRate tangent;
      path.sample(s, &tangent);
      const double linear = rate * tangent.distance;
      const double angular = rate * std::max({
        tangent.left_axis.norm(), tangent.right_axis.norm(), std::abs(tangent.roll)});
      ASSERT_LE(std::abs(linear), limits.linear_velocity * options.velocity_scaling + 1e-10);
      ASSERT_LE(angular, limits.angular_velocity * options.velocity_scaling + 1e-10);
      ASSERT_LE(std::abs(linear - previous_linear) / dt,
        limits.linear_acceleration * options.acceleration_scaling + 1e-10);
      ASSERT_LE(std::abs(angular - previous_angular) / dt,
        limits.angular_acceleration * options.acceleration_scaling + 1e-10);
      previous_s = s;
      previous_linear = linear;
      previous_angular = angular;
    }
    EXPECT_DOUBLE_EQ(previous_s, 1.0);
    EXPECT_NEAR(rate, 0.0, 1e-12);
  }
}

TEST(GeometricFacingPlan, UsesTheOffsetTips)
{
  SyntheticRobot robot(6, 6);
  const Eigen::AngleAxisd mounting_rotation(-std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitY());
  for (auto * arm : {&robot.left, &robot.right}) {
    arm->tip_offset = Eigen::Isometry3d::Identity();
    arm->tip_offset->linear() = mounting_rotation.toRotationMatrix();
  }
  robot.left.tip_offset->translation() = Eigen::Vector3d(0.08, 0.02, 0.0);
  robot.right.tip_offset->translation() = Eigen::Vector3d(-0.06, -0.02, 0.0);
  auto goal = robot.goal();
  goal.facing.left_pointing_axis = -Eigen::Vector3d::UnitZ();
  goal.facing.right_pointing_axis = Eigen::Vector3d::UnitZ();
  goal.facing.distance = 0.40;
  PlannedTrajectory plan;
  std::string error;
  ASSERT_TRUE(planGeometricFacing(robot.scene->getCurrentState(), robot.left, robot.right,
    goal, robot.options(), {}, plan, error)) << error;
  EXPECT_NEAR(plan.facing_start.distance, std::hypot(0.46, 0.04), 1.0e-9);
  const Eigen::Vector3d separation =
    plan.facing_right_poses.back().translation() - plan.initial_arm_a_pose.translation();
  EXPECT_NEAR(separation.norm(), goal.facing.distance, 1.0e-9);
}

TEST(GeometricFacingPlan, HandlesZeroMotionAndSimultaneousTiming)
{
  SyntheticRobot robot;
  auto options = robot.options();
  auto goal = robot.goal(0.0);
  PlannedTrajectory plan;
  std::string error;
  ASSERT_TRUE(planGeometricFacing(robot.scene->getCurrentState(), robot.left, robot.right,
    goal, options, {}, plan, error)) << error;
  ASSERT_TRUE(plan.facing_timing);
  EXPECT_DOUBLE_EQ(plan.facing_timing->duration(), 0.0);
  double rate = -1.0;
  EXPECT_DOUBLE_EQ(plan.facing_timing->progress(0.0, &rate), 1.0);
  EXPECT_DOUBLE_EQ(rate, 0.0);

  options.facing_orientation_fraction = 0.0;
  goal.facing.roll = 0.0;
  goal.facing.distance = 0.7;
  ASSERT_TRUE(planGeometricFacing(robot.scene->getCurrentState(), robot.left, robot.right,
    goal, options, {}, plan, error)) << error;
  ASSERT_TRUE(plan.facing_timing);
  EXPECT_EQ(plan.facing_timing->phases().size(), 1U);
  EXPECT_NEAR(plan.facing_timing->progress(plan.facing_timing->duration() / 2.0), 0.5, 1e-12);
}

TEST(BimanualFacingGeometry, ToleranceRampRelaxesOnlyCloseToolsAndEndsStrict)
{
  facing::ToleranceRamp ramp;
  EXPECT_DOUBLE_EQ(ramp.apply(0.01, 0.03, 0.5), 0.01);
  ramp.ramp = 1.0;
  ramp.max_tolerance = 2.0;
  EXPECT_NEAR(ramp.apply(0.01, 0.03, 0.5), 1.0, 1e-12);
  EXPECT_NEAR(ramp.apply(0.01, 0.01, 0.5), 1.0, 1e-12);
  EXPECT_NEAR(ramp.apply(0.01, 0.165, 0.5), 0.505, 1e-12);
  EXPECT_NEAR(ramp.apply(0.01, 0.3, 0.5), 0.01, 1e-12);
  EXPECT_NEAR(ramp.apply(0.01, 0.03, 1.0), 0.01, 1e-12);
  EXPECT_NEAR(ramp.apply(0.01, 0.03, 0.95), 0.505, 1e-12);
  ramp.ramp = 0.5;
  EXPECT_NEAR(ramp.apply(0.01, 0.03, 0.5), 0.505, 1e-12);
  ramp.max_tolerance = 0.2;
  EXPECT_DOUBLE_EQ(ramp.apply(0.01, 0.03, 0.5), 0.2);
  // A base above the ceiling is never reduced; the distance row never changes.
  EXPECT_DOUBLE_EQ(ramp.apply(0.4, 0.03, 0.5), 0.4);
  const auto rows = ramp.apply(facing::Vector6::Constant(0.01), 0.03, 0.5, 5);
  EXPECT_DOUBLE_EQ(rows(4), 0.2);
  EXPECT_DOUBLE_EQ(rows(5), 0.01);
  ramp.ramp = 1.5;
  EXPECT_FALSE(ramp.valid());
}

TEST(BimanualFacingGeometry, StagedKnotsReachTheRequestedStageDistance)
{
  facing::Reference from, to;
  from.distance = 0.4;
  to = from;
  to.distance = 0.3;
  double used = -1.0;
  facing::Path path;
  std::string error;
  ASSERT_TRUE(path.init(facing::stagedKnots(from, to, 0.4, &used, 0.05, 0.002, 8, 0.5), error)) << error;
  EXPECT_DOUBLE_EQ(used, 0.4);
  EXPECT_NEAR(path.sample(0.4).distance, 0.5, 1e-12);
  EXPECT_NEAR(path.sample(1.0).distance, 0.3, 1e-12);
}

TEST(BimanualFacingGeometry, StagedKnotsOrientBeforeChangingTheDistance)
{
  facing::Reference from, to;
  from.left_axis = Eigen::Vector3d(1.0, 0.3, 0.0).normalized();
  from.right_axis = -Eigen::Vector3d::UnitX();
  from.roll = 0.2;
  from.distance = 0.4;
  to.left_axis = Eigen::Vector3d::UnitX();
  to.right_axis = -Eigen::Vector3d::UnitX();
  to.roll = -0.1;
  to.distance = 0.3;
  double used = -1.0;
  const auto knots = facing::stagedKnots(from, to, 0.4, &used);
  EXPECT_DOUBLE_EQ(used, 0.4);
  facing::Path path;
  std::string error;
  ASSERT_TRUE(path.init(knots, error)) << error;
  const auto middle = path.sample(0.4);
  EXPECT_NEAR(middle.distance, 0.4, 1e-12);
  EXPECT_NEAR(middle.roll, -0.1, 1e-12);
  EXPECT_LT((middle.left_axis - to.left_axis).norm(), 1e-12);
  EXPECT_NEAR(path.sample(0.2).distance, 0.4, 1e-12);
  EXPECT_NEAR(path.sample(1.0).distance, 0.3, 1e-12);
  EXPECT_NEAR(path.sample(0.7).roll, -0.1, 1e-12);
  // Eased stages: almost no change in the first part of each stage.
  EXPECT_LT(std::abs(path.sample(0.4 + 0.6 / 8).distance - 0.4), 0.01);
  // Zero fraction, or a single kind of change, keeps the simultaneous path.
  EXPECT_EQ(facing::stagedKnots(from, to, 0.0, &used).size(), 2u);
  EXPECT_DOUBLE_EQ(used, 0.0);
  auto distance_only = from;
  distance_only.distance = 0.3;
  EXPECT_EQ(facing::stagedKnots(from, distance_only, 0.4).size(), 2u);
  // An angular change below the threshold does not get its own stage.
  auto almost = distance_only;
  almost.roll = from.roll + 0.02;
  EXPECT_EQ(facing::stagedKnots(from, almost, 0.4, &used, 0.05).size(), 2u);
}

TEST(BimanualFacingGeometry, JacobianMatchesFiniteDifferences)
{
  for (const bool use_offsets : {false, true}) {
    SCOPED_TRACE(use_offsets);
    Eigen::Isometry3d left = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d right = Eigen::Isometry3d::Identity();
    left.linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d(0.2, 0.5, 1.0).normalized()).toRotationMatrix();
    right.translation() = Eigen::Vector3d(0.5, 0.1, -0.2);
    right.linear() = Eigen::AngleAxisd(-0.9, Eigen::Vector3d(1.0, 0.3, 0.4).normalized()).toRotationMatrix();
    facing::PureAxis left_goal{0, 1.0}, right_goal{0, -1.0};
    std::optional<Eigen::Isometry3d> left_offset, right_offset;
    if (use_offsets) {
      left_offset = Eigen::Isometry3d::Identity();
      left_offset->translation() = Eigen::Vector3d(0.04, 0.03, -0.01);
      right_offset = Eigen::Isometry3d::Identity();
      right_offset->translation() = Eigen::Vector3d(-0.05, 0.02, 0.01);
      right_offset->linear() = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }
    Eigen::MatrixXd left_jacobian = Eigen::MatrixXd::Zero(6, 12), right_jacobian = left_jacobian;
    left_jacobian.leftCols(6).setIdentity();
    right_jacobian.rightCols(6).setIdentity();
    const auto shift = [](Eigen::MatrixXd & jacobian, const Eigen::Isometry3d & tool,
        const std::optional<Eigen::Isometry3d> & offset) {
        if (!offset) {return;}
        const Eigen::Vector3d arm = tool.linear() * offset->translation();
        for (Eigen::Index i = 0; i < jacobian.cols(); ++i) {
          jacobian.col(i).head<3>() += jacobian.col(i).tail<3>().cross(arm);
        }
      };
    shift(left_jacobian, left, left_offset);
    shift(right_jacobian, right, right_offset);
    const auto left_tip = controlledTip(left, left_offset);
    const auto right_tip = controlledTip(right, right_offset);
    const Eigen::Vector3d d = (right_tip.translation() - left_tip.translation()).normalized();
    // References aligned with the current geometry, so the pointing error is zero.
    facing::Reference reference;
    reference.left_axis = left_tip.rotation().transpose() * d;
    reference.right_axis = right_tip.rotation().transpose() * -d;
    reference.distance = 0.4;
    const auto rows = facing::evaluate(left_tip, right_tip, left_jacobian, right_jacobian,
      left_goal, right_goal, reference, 0.02);
    ASSERT_TRUE(rows.valid);
    ASSERT_TRUE(rows.roll_valid);
    const auto moved = [](Eigen::Isometry3d pose, const Eigen::VectorXd & twist) {
        pose.translation() += twist.head<3>();
        const Eigen::Vector3d w = twist.tail<3>();
        if (w.norm() > 0.0) {
          pose.linear() = Eigen::AngleAxisd(w.norm(), w.normalized()) * pose.linear();
        }
        return pose;
      };
    const double h = 1.0e-6;
    for (int column = 0; column < 12; ++column) {
      Eigen::VectorXd step = Eigen::VectorXd::Zero(12);
      step(column) = h;
      const auto plus = facing::evaluate(
        controlledTip(moved(left, step.head(6)), left_offset),
        controlledTip(moved(right, step.tail(6)), right_offset), {}, {},
        left_goal, right_goal, reference, 0.02);
      const auto minus = facing::evaluate(
        controlledTip(moved(left, -step.head(6)), left_offset),
        controlledTip(moved(right, -step.tail(6)), right_offset), {}, {},
        left_goal, right_goal, reference, 0.02);
      const facing::Vector6 numeric = -(plus.error - minus.error) / (2.0 * h);
      EXPECT_LT((numeric - rows.jacobian.col(column)).cwiseAbs().maxCoeff(), 1.0e-4) << column;
    }
  }
}

TEST(BimanualFacingGeometry, FeedforwardKeepsAMovingPointingReference)
{
  Eigen::Isometry3d left = Eigen::Isometry3d::Identity(), right = left;
  right.translation().x() = 0.5;
  facing::Reference from, to;
  from.left_axis = Eigen::Vector3d(1.0, 0.2, 0.1).normalized();
  from.right_axis = -Eigen::Vector3d::UnitX();
  to = from;
  to.left_axis = Eigen::Vector3d::UnitX();
  facing::ReferenceRate rate;
  const auto reference = facing::interpolate(from, to, 0.0, &rate);
  const auto rows = facing::feedforwardRows(reference, rate);
  // Rotating the left EE with the commanded rate keeps R a on the line as a moves.
  Eigen::Vector3d u1, u2;
  facing::pointingBasis(reference.left_axis, u1, u2);
  const Eigen::Vector3d omega = rows(0) * u1 + rows(1) * u2;
  const double h = 1.0e-5;
  const auto next = facing::interpolate(from, to, h);
  const Eigen::Matrix3d start = Eigen::Quaterniond::FromTwoVectors(
    reference.left_axis, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d moved = Eigen::AngleAxisd(
    h * omega.norm(), (start * omega).normalized()).toRotationMatrix() * start;
  EXPECT_LT((moved * next.left_axis - Eigen::Vector3d::UnitX()).norm(), 1.0e-8);
}

}  // namespace
}  // namespace sura_manipulation_actions::bimanual_cartesian
