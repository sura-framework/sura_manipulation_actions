#include <gtest/gtest.h>

#include "sura_manipulation_actions/facing_tracking.hpp"

namespace facing = sura_manipulation_actions::facing;

namespace
{
constexpr double degrees(double angle) {return angle * facing::kPi / 180.0;}

// The roll cases below check the band itself; the margin above it has its own test.
facing::TrackingParameters withoutRollMargin()
{
  facing::TrackingParameters out;
  out.roll_band_margin = 0.0;
  return out;
}

class FacingTrackingTest : public ::testing::Test
{
protected:
  facing::TrackingParameters parameters = withoutRollMargin();
  facing::Vector6 path = (facing::Vector6() << 0.2, 0.2, 0.2, 0.2, 0.2, 0.05).finished();
  facing::Vector6 goal = (facing::Vector6() << 0.05, 0.05, 0.05, 0.05, 0.1, 0.01).finished();
  facing::FacingTracking checker{parameters, {}, path, goal, 8.0, degrees(25.0)};
  facing::Rows rows;

  void SetUp() override {rows.valid = rows.roll_valid = true;}

  facing::TrackingResult check(double time, bool gate = false, bool ended = false)
  {
    return checker.check(rows, ended ? 1.0 : 0.5, gate, time, ended);
  }
};

TEST_F(FacingTrackingTest, DistanceCanDriftDuringAlignmentAndRecoverAfterwards)
{
  rows.error(0) = 0.3;
  rows.error(5) = 0.08;
  EXPECT_FALSE(check(0.0).failure);
  EXPECT_FALSE(check(0.8).failure);
  rows.error(0) = 0.0;
  EXPECT_FALSE(check(0.9).failure);
  EXPECT_FALSE(check(3.3).failure);
  rows.error(5) = 0.02;
  EXPECT_FALSE(check(3.4).failure);
}

TEST_F(FacingTrackingTest, ReportsDistanceThatDoesNotSettle)
{
  rows.error(0) = 0.3;
  rows.error(5) = 0.08;
  EXPECT_FALSE(check(0.0).failure);
  rows.error(0) = 0.0;
  EXPECT_FALSE(check(0.5).failure);
  EXPECT_FALSE(check(2.9).failure);
  const auto result = check(3.0, false, true);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->code, "PATH_TRACKING");
  EXPECT_STREQ(result.failure->phase, "distance settle");
  EXPECT_EQ(result.failure->row, 5);
  EXPECT_DOUBLE_EQ(result.failure->value, 0.08);
  EXPECT_DOUBLE_EQ(result.failure->limit, 0.05);
}

TEST_F(FacingTrackingTest, RejectsTooMuchDriftEvenDuringPointingRecovery)
{
  rows.error(2) = 0.3;
  rows.error(5) = -0.11;
  const auto result = check(0.0);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->phase, "distance drift");
  EXPECT_EQ(result.failure->row, 5);
  EXPECT_DOUBLE_EQ(result.failure->limit, 0.10);
}

TEST_F(FacingTrackingTest, MaximumDistanceGuardIsIndependentOfTrackingError)
{
  EXPECT_FALSE(checker.checkDistanceLimit(0.4, 0.4));
  const auto result = checker.checkDistanceLimit(0.41, 0.4);
  ASSERT_TRUE(result);
  EXPECT_STREQ(result->code, "FACING_DISTANCE_LIMIT");
  EXPECT_DOUBLE_EQ(result->value, 0.41);
}

TEST_F(FacingTrackingTest, RollCanStartAtEightyDegreesAndConverge)
{
  for (int time = 0; time <= 5; ++time) {
    rows.error(4) = degrees(std::max(24.0, 80.0 - 13.5 * time));
    // Distance can drift while the roll is outside its band.
    rows.error(5) = 0.08;
    EXPECT_FALSE(check(time, true).failure) << time;
  }
  rows.error(4) = degrees(24.0);
  rows.error(5) = 0.0;
  EXPECT_TRUE(check(6.0, true, true).reached_goal);
}

TEST_F(FacingTrackingTest, RejectsRollThatDoesNotDecreaseWithTheWindow)
{
  rows.error(4) = degrees(-80.0);
  EXPECT_FALSE(check(0.0, true).failure);
  EXPECT_FALSE(check(1.0, true).failure);
  const auto result = check(2.0, true, true);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->phase, "roll window");
  EXPECT_EQ(result.failure->row, 4);
  EXPECT_NEAR(result.failure->limit, degrees(67.12), 1e-12);
}

TEST_F(FacingTrackingTest, RollGateHasHysteresisAndReopeningRestartsTheWindow)
{
  facing::RollGate gate;
  rows.error(4) = degrees(80.0);
  rows.left_angle = degrees(22.0);
  EXPECT_FALSE(gate.update(rows));
  rows.left_angle = degrees(19.0);
  EXPECT_TRUE(gate.update(rows));
  EXPECT_FALSE(check(0.0, gate.open).failure);
  rows.left_angle = degrees(22.0);
  EXPECT_TRUE(gate.update(rows));
  EXPECT_FALSE(check(1.0, gate.open).failure);
  rows.right_angle = degrees(26.0);
  EXPECT_FALSE(gate.update(rows));
  EXPECT_FALSE(check(4.0, gate.open).failure);
  rows.left_angle = rows.right_angle = degrees(19.0);
  EXPECT_TRUE(gate.update(rows));
  EXPECT_FALSE(check(4.1, gate.open).failure);
  EXPECT_TRUE(check(6.1, gate.open).failure);
}

TEST_F(FacingTrackingTest, PointingCanRecoverAndGetsAFreshAllowanceOnTheNextExcursion)
{
  rows.error(2) = 0.21;
  EXPECT_FALSE(check(0.0).failure);
  EXPECT_FALSE(check(0.8).failure);
  rows.error(2) = 0.1;
  EXPECT_FALSE(check(0.9).failure);
  rows.error(2) = 0.21;
  EXPECT_FALSE(check(1.0).failure);
  const auto result = check(2.0);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->phase, "pointing recovery");
  EXPECT_EQ(result.failure->row, 2);
}

TEST_F(FacingTrackingTest, GoalRequiresRollEvenWhenTheGateIsClosed)
{
  rows.error(4) = degrees(35.0);
  EXPECT_FALSE(check(7.5, false, true).failure);
  EXPECT_FALSE(check(7.5, false, true).reached_goal);
  const auto result = check(8.0, false, true);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->code, "GOAL_TOLERANCE");
  EXPECT_EQ(result.failure->row, 4);
  EXPECT_DOUBLE_EQ(result.failure->limit, degrees(25.0));
}

TEST_F(FacingTrackingTest, PointingRampRelaxesPathButKeepsGoalStrict)
{
  facing::ToleranceRamp ramp;
  ramp.ramp = 1.0;
  ramp.final_window = 0.0;
  facing::FacingTracking ramped(parameters, ramp, path, goal, 8.0);
  rows.distance = 0.05;
  rows.error(0) = 0.3;
  EXPECT_FALSE(ramped.check(rows, 0.5, true, 0.0, false).failure);
  EXPECT_FALSE(ramped.check(rows, 0.8, true, 2.0, false).failure);
  const auto result = ramped.check(rows, 1.0, true, 8.0, true);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->code, "GOAL_TOLERANCE");
  EXPECT_DOUBLE_EQ(result.failure->limit, 0.05);
}

TEST_F(FacingTrackingTest, EqualityRollUsesTheGoalTolerance)
{
  facing::FacingTracking equality(parameters, {}, path, goal, 8.0);
  rows.error(4) = 0.15;
  EXPECT_FALSE(equality.check(rows, 1.0, true, 7.5, true).failure);
  const auto result = equality.check(rows, 1.0, true, 8.0, true);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->code, "GOAL_TOLERANCE");
  EXPECT_DOUBLE_EQ(result.failure->limit, 0.1);
}
}  // namespace

TEST(FacingTrackingRollMargin, SetBasedRollMayGoPastItsBandByTheMargin)
{
  facing::TrackingParameters parameters;  // default margin: 60 deg above the band
  const facing::Vector6 path = (facing::Vector6() << 0.2, 0.2, 0.2, 0.2, 0.2, 0.05).finished();
  const facing::Vector6 goal = (facing::Vector6() << 0.05, 0.05, 0.05, 0.05, 0.1, 0.01).finished();
  facing::FacingTracking checker{parameters, {}, path, goal, 8.0, degrees(25.0)};
  facing::Rows rows;
  rows.valid = rows.roll_valid = true;
  // The set-based roll touches its activation edge (25 deg) before acting: not a failure.
  rows.error(4) = degrees(25.03);
  for (double time = 0.0; time <= 7.0; time += 1.0) {
    EXPECT_FALSE(checker.check(rows, 0.5, true, time, false).failure) << time;
  }
  EXPECT_TRUE(checker.check(rows, 1.0, true, 7.5, true).reached_goal);
  // Beyond band + margin (85 deg) once the window closed: rejected.
  rows.error(4) = degrees(86.0);
  const auto result = checker.check(rows, 0.5, true, 7.6, false);
  ASSERT_TRUE(result.failure);
  EXPECT_STREQ(result.failure->phase, "roll window");
  EXPECT_NEAR(result.failure->limit, degrees(85.0), 1e-12);
}
