#include "sura_manipulation_actions/controller_collision_model.hpp"

#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <limits>
#include <memory>

namespace sura_manipulation_actions::bimanual_cartesian
{
namespace
{
class ControllerCollisionModelTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto urdf_model = urdf::parseURDF(R"(
<robot name="capsules">
  <link name="base"/>
  <link name="end"/><joint name="j1" type="fixed">
    <parent link="base"/><child link="end"/><origin xyz="2 0 0"/>
  </joint>
  <link name="parallel_start"/><joint name="j2" type="fixed">
    <parent link="base"/><child link="parallel_start"/><origin xyz="0 1 0"/>
  </joint>
  <link name="parallel_end"/><joint name="j3" type="fixed">
    <parent link="base"/><child link="parallel_end"/><origin xyz="2 1 0"/>
  </joint>
  <link name="cross_start"/><joint name="j4" type="fixed">
    <parent link="base"/><child link="cross_start"/><origin xyz="1 -1 0"/>
  </joint>
  <link name="cross_end"/><joint name="j5" type="fixed">
    <parent link="base"/><child link="cross_end"/><origin xyz="1 1 0"/>
  </joint>
  <link name="incline_start"/><joint name="j6" type="fixed">
    <parent link="base"/><child link="incline_start"/><origin xyz="-2 0 0"/>
  </joint>
  <link name="incline_end"/><joint name="j7" type="fixed">
    <parent link="base"/><child link="incline_end"/><origin xyz="0 0 2"/>
  </joint>
  <link name="outside"/><joint name="j8" type="fixed">
    <parent link="base"/><child link="outside"/><origin xyz="1.3 0 -2"/>
  </joint>
</robot>)");
    ASSERT_TRUE(urdf_model);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf_model, "<robot name='capsules'/>"));
    state = std::make_unique<moveit::core::RobotState>(
      std::make_shared<moveit::core::RobotModel>(urdf_model, srdf));
    state->setToDefaultValues();
    state->update();
  }

  std::unique_ptr<moveit::core::RobotState> state;
};

TEST_F(ControllerCollisionModelTest, ParallelCrossingAndDegenerateSegments)
{
  ControllerCollisionModel model;
  model.capsules = {{"first", "base", "end", 0.1},
    {"second", "parallel_start", "parallel_end", 0.2}};
  model.capsule_pairs = {{0, 1}};
  std::string pair;
  EXPECT_NEAR(model.distance(*state, &pair), 0.7, 1e-12);
  EXPECT_EQ(pair, "first,second");

  model.capsules[1].start_frame = "cross_start";
  model.capsules[1].end_frame = "cross_end";
  EXPECT_NEAR(model.distance(*state), -0.3, 1e-12);
  EXPECT_FALSE(model.outsideActivation(*state, 0.0));

  model.capsules[1].start_frame = "cross_end";
  EXPECT_NEAR(model.distance(*state), 0.7, 1e-12);
  EXPECT_TRUE(model.outsideActivation(*state, 0.0));
  model.degenerate_axis_distance = 1.01;
  EXPECT_FALSE(model.outsideActivation(*state, 0.0));
}

TEST_F(ControllerCollisionModelTest, OmittedPairIsIgnored)
{
  ControllerCollisionModel model;
  model.capsules = {{"first", "base", "end", 0.1}, {"ignored", "cross_start", "cross_end", 0.2},
    {"parallel", "parallel_start", "parallel_end", 0.2}};
  model.capsule_pairs = {{0, 2}};
  std::string pair;
  EXPECT_NEAR(model.distance(*state, &pair), 0.7, 1e-12);
  EXPECT_EQ(pair, "first,parallel");
}

TEST_F(ControllerCollisionModelTest, PlaneClipsToExpandedBoundsAndUsesAllowedSide)
{
  ControllerCollisionModel model;
  model.capsules = {{"arm", "incline_start", "incline_end", 0.2}};
  model.planes = {{"guard", "base", 2, 0.0, 1.0,
    Eigen::Vector2d(-1.0, -1.0), Eigen::Vector2d(1.0, 1.0)}};
  model.plane_pairs = {{0, 0}};
  std::string pair;
  EXPECT_NEAR(model.distance(*state, &pair), 0.6, 1e-12);
  EXPECT_EQ(pair, "arm,guard");
  model.planes.front().allowed_sign = -1.0;
  EXPECT_NEAR(model.distance(*state), -2.2, 1e-12);

  model.capsules.front().start_frame = "outside";
  model.capsules.front().end_frame = "outside";
  EXPECT_EQ(model.distance(*state, &pair), std::numeric_limits<double>::infinity());
  EXPECT_TRUE(pair.empty());
}
}  // namespace
}  // namespace sura_manipulation_actions::bimanual_cartesian
