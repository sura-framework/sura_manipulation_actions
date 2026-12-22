#include <gtest/gtest.h>

#include <limits>
#include <tuple>

#include "sura_manipulation_actions/predictive_execution.hpp"

namespace sura_manipulation_actions
{
TEST(LocalPlannerBaselineTest, NominalWtUsesTheCruisingRate)
{
  LocalPlannerSettings settings;
  settings.baseline = LocalPlannerBaseline::StpikNominal;
  msg::RecoveryDiagnostics diagnostics;
  diagnostics.e_g_norm = 1.0;
  diagnostics.e_h_norm = 1.0;
  EXPECT_DOUBLE_EQ(settings.baselineRate(diagnostics, 1.0), 1.0);
}

TEST(LocalPlannerBaselineTest, SlowsOnlyAboveTheNominalErrorThreshold)
{
  LocalPlannerSettings settings;
  settings.baseline = LocalPlannerBaseline::Slowed;
  msg::RecoveryDiagnostics diagnostics;
  diagnostics.e_g_norm = settings.slowed_error_threshold + 0.01;
  EXPECT_DOUBLE_EQ(settings.baselineRate(diagnostics, 1.0), settings.slowed_rate_scale);
  diagnostics.e_g_norm = settings.slowed_error_threshold;
  EXPECT_DOUBLE_EQ(settings.baselineRate(diagnostics, settings.slowed_rate_scale), 1.0);
  diagnostics.e_g_norm = settings.slowed_error_threshold - 0.01;
  diagnostics.e_h_norm = 1.0;
  EXPECT_DOUBLE_EQ(settings.baselineRate(diagnostics, 1.0), 1.0);
}

TEST(LocalPlannerBaselineTest, StopsUntilBothTolerancesAreMetAndThenResumes)
{
  LocalPlannerSettings settings;
  settings.baseline = LocalPlannerBaseline::StopAndRecover;
  msg::RecoveryDiagnostics diagnostics;
  diagnostics.e_g_norm = settings.nominal_tolerance + 0.01;
  diagnostics.e_h_norm = settings.operational_tolerance + 0.01;
  double rate = settings.baselineRate(diagnostics, 1.0);
  EXPECT_DOUBLE_EQ(rate, 0.0);
  diagnostics.e_h_norm = settings.operational_tolerance;
  rate = settings.baselineRate(diagnostics, rate);
  EXPECT_DOUBLE_EQ(rate, 0.0);
  diagnostics.e_g_norm = settings.nominal_tolerance;
  diagnostics.e_h_norm = settings.operational_tolerance + 0.01;
  rate = settings.baselineRate(diagnostics, rate);
  EXPECT_DOUBLE_EQ(rate, 0.0);
  diagnostics.e_h_norm = settings.operational_tolerance;
  rate = settings.baselineRate(diagnostics, rate);
  EXPECT_DOUBLE_EQ(rate, 1.0);
  diagnostics.e_h_norm = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(settings.baselineRate(diagnostics, rate), 0.0);
}

TEST(LocalPlannerRejoinTest, BlendKeepsThePeakReferenceSpeedBelowTheLimit)
{
  LocalPlannerSettings settings;
  // Without speed limits the configured blend time is kept.
  EXPECT_DOUBLE_EQ(settings.rejoinBlendTime(0.066, 0.2, 0.3, 0.2), 0.2);
  settings.rejoin_joint_speed = 0.2;
  settings.rejoin_linear_speed = 0.1;
  settings.rejoin_angular_speed = 0.2;
  EXPECT_DOUBLE_EQ(settings.rejoinBlendTime(0.005, 0.0, 0.0, 0.2), 0.2);
  for (const auto & [joint, position, orientation] : {
      std::make_tuple(0.066, 0.0, 0.0), std::make_tuple(0.35, 0.0, 0.0),
      std::make_tuple(0.01, 0.2, 0.0), std::make_tuple(0.01, 0.02, 0.4)})
  {
    const double duration = settings.rejoinBlendTime(joint, position, orientation, 0.2);
    EXPECT_LE(1.5 * joint / duration, 0.2 + 1e-12);
    EXPECT_LE(1.5 * position / duration, 0.1 + 1e-12);
    EXPECT_LE(1.5 * orientation / duration, 0.2 + 1e-12);
  }
}

TEST(LocalDiagnosticsTest, EmitsNominalDecisionAndRolloutWithoutASelectedRecoverySegment)
{
  PredictiveReference reference;
  std::string stage, message;
  float progress = 0.0F;
  reference.feedback = [&](float s, const std::string & name, const std::string & payload) {
      stage = name; message = payload; progress = s;
    };
  action::CheckCartesianTrajectory::Result report;
  report.outcome = report.SUCCESS;
  report.nominal_checked = true;
  report.selected_strategy = "nominal";
  report.rho = {0.5};
  report.continuation_cost = 0.25;
  report.segment_cost = 0.125;
  report.decision_diagnostics.e_h_norm = 0.125;
  report.decision_diagnostics.e_g_norm = 0.5;
  report.decision_diagnostics.rho = std::numeric_limits<double>::quiet_NaN();
  report.trace.emplace_back().e_g_norm = 0.25;
  ASSERT_TRUE(report.segment.progress.empty());
  emitLocalDiagnostics(reference, 1.0, 0.5, false, 7, &report, true, "");
  EXPECT_EQ(stage, "local_diagnostics");
  EXPECT_FLOAT_EQ(progress, 0.5F);
  for (const char * expected : {"\"time\":1", "\"s\":0.5", "\"mode\":\"nominal\"", "\"disturbance_id\":7",
      "\"selected_strategy\":\"nominal\"", "\"validated\":true", "\"outcome\":0",
      "\"continuation_cost\":0.25", "\"segment_cost\":0.125", "\"first\":{\"e_h_norm\":0.125,\"e_g_norm\":0.5",
      "\"rho\":null", "\"last\":{\"e_h_norm\":0,\"e_g_norm\":0.25", "\"sigma_min\":"})
  {
    EXPECT_NE(message.find(expected), std::string::npos) << expected << " in " << message;
  }
  EXPECT_EQ(message.find('\n'), std::string::npos);
}

TEST(LocalDiagnosticsTest, EmitsFailedAndMissingPredictionsWithUnavailableValues)
{
  PredictiveReference reference;
  std::vector<std::string> messages;
  reference.feedback = [&](float, const std::string & stage, const std::string & payload) {
      EXPECT_EQ(stage, "local_diagnostics");
      messages.push_back(payload);
    };
  action::CheckCartesianTrajectory::Result report;
  report.outcome = report.FAIL;
  report.code = "NO_LOCAL_CONTINUATION";
  report.rho = {0.5};
  report.decision_diagnostics.e_g_norm = 0.25;
  report.continuation_cost = report.segment_cost = std::numeric_limits<double>::infinity();
  emitLocalDiagnostics(reference, 2.0, 0.5, true, 7, &report, false, "Rejected \"candidate\"\n");
  emitLocalDiagnostics(reference, 3.0, 0.5, true, 7, nullptr, false, "Controller unavailable");
  ASSERT_EQ(messages.size(), 2u);
  for (const char * expected : {"\"mode\":\"recovery\"", "\"selected_strategy\":null", "\"validated\":false",
      "\"outcome\":1", "\"continuation_cost\":null", "\"segment_cost\":null", "\"e_g_norm\":0.25",
      "Rejected \\\"candidate\\\"\\u000a"})
  {
    EXPECT_NE(messages[0].find(expected), std::string::npos) << expected << " in " << messages[0];
  }
  EXPECT_EQ(messages[0].find('\n'), std::string::npos);
  EXPECT_NE(messages[1].find("\"outcome\":null"), std::string::npos);
  EXPECT_NE(messages[1].find("\"first\":null,\"last\":null"), std::string::npos);
}

class LocalPlannerParameterTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  bool load(const std::vector<rclcpp::Parameter> & parameters,
    LocalPlannerSettings & settings, std::string & error)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    rclcpp_lifecycle::LifecycleNode node("local_planner_parameters", options);
    return settings.load(node, error);
  }
};

TEST_F(LocalPlannerParameterTest, EveryBaselineDisablesExploration)
{
  LocalPlannerSettings settings;
  std::string error;
  ASSERT_TRUE(load({}, settings, error)) << error;
  EXPECT_TRUE(settings.prediction.explore);
  EXPECT_EQ(settings.prediction.progress_policy, "full");
  EXPECT_EQ(settings.baseline, LocalPlannerBaseline::None);
  for (const auto & [name, baseline] : {
      std::make_pair("nominal_wt", LocalPlannerBaseline::StpikNominal),
      std::make_pair("slowed", LocalPlannerBaseline::Slowed),
      std::make_pair("stop_and_recover", LocalPlannerBaseline::StopAndRecover)})
  {
    ASSERT_TRUE(load({rclcpp::Parameter("local_planner.baseline", name),
      rclcpp::Parameter("local_planner.explore", true)}, settings, error)) << error;
    EXPECT_EQ(settings.baseline, baseline);
    EXPECT_FALSE(settings.prediction.explore);
  }
}

TEST_F(LocalPlannerParameterTest, RejoinLimitsInheritByDefaultAndRejectNegativeValues)
{
  LocalPlannerSettings settings;
  std::string error;
  ASSERT_TRUE(load({}, settings, error)) << error;
  for (double value : {settings.rejoin_joint_tolerance, settings.rejoin_base_position_tolerance,
      settings.rejoin_base_orientation_tolerance, settings.rejoin_joint_speed,
      settings.rejoin_linear_speed, settings.rejoin_angular_speed, settings.recovery_timeout})
  {
    EXPECT_DOUBLE_EQ(value, 0.0);
  }
  ASSERT_TRUE(load({rclcpp::Parameter("local_planner.rejoin_joint_tolerance", 0.35),
    rclcpp::Parameter("local_planner.recovery_timeout", 90.0)}, settings, error)) << error;
  EXPECT_DOUBLE_EQ(settings.rejoin_joint_tolerance, 0.35);
  EXPECT_DOUBLE_EQ(settings.recovery_timeout, 90.0);
  EXPECT_FALSE(load({rclcpp::Parameter("local_planner.rejoin_joint_tolerance", -0.1)}, settings, error));
  EXPECT_NE(error.find("rejoin_joint_tolerance"), std::string::npos);
}

TEST_F(LocalPlannerParameterTest, RejectsUnknownPoliciesAndBaselinesAndInvalidScale)
{
  for (const char * name : {"local_planner.progress_policy", "local_planner.baseline"}) {
    LocalPlannerSettings settings;
    std::string error;
    EXPECT_FALSE(load({rclcpp::Parameter(name, "invalid")}, settings, error));
    EXPECT_NE(error.find(name), std::string::npos);
    EXPECT_NE(error.find("invalid"), std::string::npos);
    if (std::string(name) == "local_planner.baseline") {
      EXPECT_NE(error.find("expected none, nominal_wt, slowed or stop_and_recover"), std::string::npos);
    }
  }
  LocalPlannerSettings settings;
  std::string error;
  EXPECT_FALSE(load({rclcpp::Parameter("local_planner.slowed.rate_scale", 1.0)}, settings, error));
  EXPECT_NE(error.find("local_planner.slowed.rate_scale"), std::string::npos);
}
}  // namespace sura_manipulation_actions
