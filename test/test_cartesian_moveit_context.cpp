#include "sura_manipulation_actions/cartesian_moveit_context.hpp"

#include <chrono>
#include <thread>

#include <gtest/gtest.h>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

namespace sura_manipulation_actions
{
namespace
{

constexpr auto kLeft = "girona500/bravo_left/joint_1";
constexpr auto kRight = "girona500/bravo_right/joint_1";
constexpr auto kPassive = "girona500/bravo_left/push_rod";
constexpr auto kTopic = "/girona500/bravo/joint_states";
constexpr double kMaxAge = 2.0;

constexpr auto kUrdf =
  R"(
<robot name="passive_joint_fixture">
  <link name="base"/>
  <link name="left_tip"/>
  <link name="right_tip"/>
  <link name="rod"/>
  <joint name="girona500/bravo_left/joint_1" type="prismatic">
    <parent link="base"/><child link="left_tip"/>
    <origin xyz="-1 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.5" velocity="1" effort="10"/>
  </joint>
  <joint name="girona500/bravo_right/joint_1" type="prismatic">
    <parent link="base"/><child link="right_tip"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.5" velocity="1" effort="10"/>
  </joint>
  <joint name="girona500/bravo_left/push_rod" type="prismatic">
    <parent link="left_tip"/><child link="rod"/><axis xyz="1 0 0"/>
    <limit lower="0.002" upper="0.016" velocity="1" effort="10"/>
  </joint>
</robot>)";

constexpr auto kSrdf =
  R"(
<robot name="passive_joint_fixture">
  <virtual_joint name="root_joint" type="floating" parent_frame="world" child_link="base"/>
  <group name="left"><joint name="girona500/bravo_left/joint_1"/></group>
  <passive_joint name="girona500/bravo_left/push_rod"/>
</robot>)";

class CartesianMoveItContextTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(CartesianMoveItContextTest, DefaultsOnlyUnobservedPassiveJointsInFloatingScene)
{
  auto node = std::make_shared<rclcpp::Node>(
    "passive_joint_context", rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true)
    .parameter_overrides(
      {
        rclcpp::Parameter("robot_description", kUrdf),
        rclcpp::Parameter("robot_description_semantic", kSrdf)}));
  CartesianMoveItContext context(node);
  std::string error;
  ASSERT_TRUE(context.start(kTopic, "scene_input", "scene_output", "display", 10.0, error))
    << error;
  ASSERT_TRUE(context.model()->getJointModel(kPassive)->isPassive());

  auto source = std::make_shared<rclcpp::Node>("passive_joint_source");
  auto publisher = source->create_publisher<sensor_msgs::msg::JointState>(
    kTopic, rclcpp::SensorDataQoS());
  tf2_ros::StaticTransformBroadcaster tf(source);
  geometry_msgs::msg::TransformStamped base;
  base.header.frame_id = "world";
  base.child_frame_id = "base";
  base.transform.translation.x = 2.0;
  base.transform.rotation.w = 1.0;
  tf.sendTransform(base);

  sensor_msgs::msg::JointState joints;
  const auto publishUntil = [&](const auto & ready) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      do {
        publisher->publish(joints);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (ready()) {return true;}
      } while (std::chrono::steady_clock::now() < deadline);
      return false;
    };

  joints.name = {kLeft};
  joints.position = {0.1};
  std::vector<double> positions;
  ASSERT_TRUE(
    publishUntil(
      [&]() {
        return context.jointPositions({kLeft}, kMaxAge, positions, error);
      })) << error;
  planning_scene::PlanningScenePtr scene;
  EXPECT_FALSE(context.snapshot({kLeft}, 0.0, kMaxAge, scene, error));
  EXPECT_NE(error.find(kRight), std::string::npos) << error;
  EXPECT_EQ(error.find(kPassive), std::string::npos) << error;

  joints.name.push_back(kRight);
  joints.position.push_back(-0.2);
  rclcpp::Time joint_stamp;
  ASSERT_TRUE(
    publishUntil(
      [&]() {
        return context.snapshot({kLeft, kPassive}, 0.0, kMaxAge, scene, error, {}, &joint_stamp);
      })) << error;
  EXPECT_DOUBLE_EQ(scene->getCurrentState().getVariablePosition(kLeft), 0.1);
  EXPECT_DOUBLE_EQ(scene->getCurrentState().getVariablePosition(kRight), -0.2);
  EXPECT_DOUBLE_EQ(
    scene->getCurrentState().getGlobalLinkTransform("base").translation().x(), 2.0);
  double expected_default;
  context.model()->getJointModel(kPassive)->getVariableDefaultPositions(&expected_default);
  EXPECT_GT(expected_default, 0.0);
  EXPECT_DOUBLE_EQ(scene->getCurrentState().getVariablePosition(kPassive), expected_default);
  EXPECT_GT(joint_stamp.nanoseconds(), 0);

  Eigen::Isometry3d base_pose;
  ASSERT_TRUE(
    context.observedState(
      {kLeft, kPassive}, "world", "base", 0.0, kMaxAge, positions, base_pose, error)) << error;
  ASSERT_EQ(positions.size(), 2u);
  EXPECT_DOUBLE_EQ(positions.back(), expected_default);
  EXPECT_DOUBLE_EQ(base_pose.translation().x(), 2.0);

  joints.name.push_back(kPassive);
  joints.position.push_back(0.012);
  ASSERT_TRUE(
    publishUntil(
      [&]() {
        return context.snapshot({kLeft}, 0.0, kMaxAge, scene, error) &&
        scene->getCurrentState().getVariablePosition(kPassive) == joints.position.back();
      })) << error;

  joints.name = {kPassive};
  joints.position = {0.009};
  joints.header.stamp = node->now() - rclcpp::Duration::from_seconds(5.0);
  ASSERT_TRUE(
    publishUntil(
      [&]() {
        return !context.jointPositions({kPassive}, kMaxAge, positions, error);
      }));
  EXPECT_FALSE(context.snapshot({kLeft}, 0.0, kMaxAge, scene, error));
  EXPECT_NE(error.find(kPassive), std::string::npos) << error;
}

}  // namespace
}  // namespace sura_manipulation_actions
