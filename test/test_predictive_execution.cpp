#include <gtest/gtest.h>

#include <limits>

#include "sura_manipulation_actions/predictive_execution.hpp"

namespace sura_manipulation_actions
{
TEST(LocalPlannerBaselineTest, StpikNominalUsesTheCruisingRate)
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
      std::make_pair("stpik_nominal", LocalPlannerBaseline::StpikNominal),
      std::make_pair("slowed", LocalPlannerBaseline::Slowed),
      std::make_pair("stop_and_recover", LocalPlannerBaseline::StopAndRecover)})
  {
    ASSERT_TRUE(load({rclcpp::Parameter("local_planner.baseline", name),
      rclcpp::Parameter("local_planner.explore", true)}, settings, error)) << error;
    EXPECT_EQ(settings.baseline, baseline);
    EXPECT_FALSE(settings.prediction.explore);
  }
}

TEST_F(LocalPlannerParameterTest, RejectsUnknownPoliciesAndBaselinesAndInvalidScale)
{
  for (const char * name : {"local_planner.progress_policy", "local_planner.baseline"}) {
    LocalPlannerSettings settings;
    std::string error;
    EXPECT_FALSE(load({rclcpp::Parameter(name, "invalid")}, settings, error));
    EXPECT_NE(error.find(name), std::string::npos);
    EXPECT_NE(error.find("invalid"), std::string::npos);
  }
  LocalPlannerSettings settings;
  std::string error;
  EXPECT_FALSE(load({rclcpp::Parameter("local_planner.slowed.rate_scale", 1.0)}, settings, error));
  EXPECT_NE(error.find("local_planner.slowed.rate_scale"), std::string::npos);
}
}  // namespace sura_manipulation_actions
