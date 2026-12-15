#pragma once

#include <Eigen/Geometry>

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
