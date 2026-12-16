#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace sura_manipulation_actions
{
// Both Cartesian actions report the controller's aggregate rollout metrics.
template<class Report, class Summary>
void copyStpikMetrics(const Report & report, Summary & summary)
{
  summary.cost = report.cost;
  summary.minimum_clearance = report.minimum_clearance;
  summary.minimum_joint_margin = report.minimum_joint_margin;
  summary.peak_tilt = report.peak_tilt;
  summary.set_based_tasks = report.set_based_tasks;
  summary.set_based_activations = report.set_based_activations;
  summary.set_based_active_percent = report.set_based_active_percent;
  summary.smooth_activation_seconds = report.smooth_activation_seconds;
  summary.task_costs = report.task_costs;
}

template<class Summary>
void copyIpSearchMetrics(const Summary & from, Summary & to)
{
  to.samples_evaluated = from.samples_evaluated;
  to.ip_candidates_validated = from.ip_candidates_validated;
  to.ip_sampling_seconds = from.ip_sampling_seconds;
  to.ip_refinement_seconds = from.ip_refinement_seconds;
  to.ip_validation_seconds = from.ip_validation_seconds;
}

// A positive result indicates why the candidate wins the nominal comparison.
enum class NominalPreference {Keep, Activation, Cost};
inline NominalPreference preferNominal(
  double activation, double cost, double incumbent_activation,
  double incumbent_cost, double activation_tolerance)
{
  if (!std::isfinite(cost) || !std::isfinite(activation)) {return NominalPreference::Keep;}
  if (!std::isfinite(incumbent_cost) || activation < incumbent_activation - activation_tolerance) {
    return NominalPreference::Activation;
  }
  if (activation <= incumbent_activation + activation_tolerance && cost < incumbent_cost) {
    return NominalPreference::Cost;
  }
  return NominalPreference::Keep;
}

template<class Costs, class Ids>
double stage1Activation(const Costs & costs, const Ids & ids)
{
  double seconds = 0.0;
  for (const auto & task : costs) {
    if (std::find(ids.begin(), ids.end(), task.task_id) != ids.end()) {
      seconds += task.smooth_activation_seconds;
    }
  }
  return seconds;
}

template<class Summary>
bool nominalImproves(const Summary & proposal, const Summary & incumbent)
{
  return preferNominal(
    stage1Activation(proposal.task_costs, proposal.prevention_task_ids),
    proposal.cost, stage1Activation(incumbent.task_costs, proposal.prevention_task_ids),
    incumbent.cost, proposal.activation_tie_tolerance) != NominalPreference::Keep;
}

template<class Summary>
void copyNominalMetrics(const Summary & from, Summary & to)
{
  to.prevention_task_ids = from.prevention_task_ids;
  to.prevention_before = from.prevention_before;
  to.prevention_after = from.prevention_after;
  to.planned_stage1_activation = from.planned_stage1_activation;
  to.incumbent_stage1_activation = from.incumbent_stage1_activation;
  to.activation_tie_tolerance = from.activation_tie_tolerance;
  to.nominal_selection_reason = from.nominal_selection_reason;
  to.nominal_seed = from.nominal_seed;
  to.nominal_relaxation_step = from.nominal_relaxation_step;
  to.nominal_path_band_fraction = from.nominal_path_band_fraction;
  to.nominal_hold_band = from.nominal_hold_band;
  to.nominal_seed_seconds = from.nominal_seed_seconds;
  to.nominal_sqp_seconds = from.nominal_sqp_seconds;
  to.nominal_validation_seconds = from.nominal_validation_seconds;
}

// Task activation selects world-frame axes. Project there before expressing
// the error in the (possibly rotated) tolerance frame.
inline Eigen::Matrix<double, 6, 1> cartesianTrackingError(
  const Eigen::Isometry3d & desired, const Eigen::Isometry3d & measured,
  const Eigen::Matrix3d & tolerance_axes,
  const Eigen::Matrix<double, 6, 1> & activation = Eigen::Matrix<double, 6, 1>::Ones())
{
  Eigen::Matrix<double, 6, 1> result;
  const Eigen::Vector3d position = desired.translation() - measured.translation();
  const Eigen::AngleAxisd rotation(desired.rotation() * measured.rotation().transpose());
  const Eigen::Vector3d angular = rotation.axis() * rotation.angle();
  result.head<3>() = tolerance_axes.transpose() * position.cwiseProduct(activation.head<3>());
  result.tail<3>() = tolerance_axes.transpose() * angular.cwiseProduct(activation.tail<3>());
  return result;
}
}  // namespace sura_manipulation_actions
