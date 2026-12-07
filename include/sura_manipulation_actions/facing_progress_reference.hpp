#pragma once

#include <algorithm>
#include <cmath>

#include "sura_manipulation_actions/facing_messages.hpp"
#include "sura_manipulation_actions/facing_tracking.hpp"

namespace sura_manipulation_actions
{
struct ToolPoses
{
  Eigen::Isometry3d left = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d right = Eigen::Isometry3d::Identity();
};

namespace facing
{
// Geometric reference shared by the controller rollout and the measured execution.
class ProgressGeometry
{
public:
  template<class Goal>
  bool init(const Goal & goal, double min_distance, std::optional<double> roll_band,
    double epsilon, std::string & error)
  {
    min_distance_ = min_distance;
    epsilon_ = epsilon;
    parameters_ = TrackingParameters::fromGoal(goal);
    roll_band_ = roll_band;
    ramp_ = rampFromMessage(goal.facing_path);
    path_tolerance_ = Eigen::Map<const Vector6>(goal.path_tolerance.data());
    goal_tolerance_ = Eigen::Map<const Vector6>(goal.goal_tolerance.data());
    if (!parameters_.valid() || !path_tolerance_.allFinite() || !goal_tolerance_.allFinite() ||
      (path_tolerance_.array() < 0.0).any() || (goal_tolerance_.array() < 0.0).any())
    {error = "Invalid facing tracking parameters or tolerances"; return false;}
    return fromMessage(goal.facing_path, left_goal_, right_goal_, path_, error);
  }

  Reference sample(double progress, ReferenceRate * rate = nullptr) const
  {
    return path_.sample(progress, rate);
  }

  msg::FacingReference command(double progress, double rate) const
  {
    return referenceMessage(left_goal_, right_goal_, path_, progress, rate);
  }

  Rows error(double progress, const ToolPoses & measured) const
  {
    return evaluate(measured.left, measured.right, {}, {}, left_goal_, right_goal_,
      sample(progress), min_distance_);
  }

  Vector6 tolerance(double progress) const
  {
    auto limit = ramp_.apply(path_tolerance_, sample(progress).distance, progress, 5);
    if (roll_band_) {limit(4) = *roll_band_ + parameters_.roll_band_margin;}
    return limit;
  }

  double normalizedErrorSquared(double progress, const Vector6 & rows) const
  {
    return rows.cwiseQuotient(tolerance(progress).cwiseMax(1e-6)).squaredNorm();
  }

  bool rejoined(double progress, const ToolPoses & measured) const
  {
    const auto rows = error(progress, measured);
    return rows.valid && rows.roll_valid && within(rows.error, tolerance(progress));
  }

  bool reachedGoal(const ToolPoses & measured) const
  {
    const auto rows = error(1.0, measured);
    auto limit = goal_tolerance_;
    if (roll_band_) {limit(4) = *roll_band_ + parameters_.roll_band_margin;}
    return rows.valid && rows.roll_valid && within(rows.error, limit);
  }

  FacingTracking tracking(double goal_deadline) const
  {
    return FacingTracking(parameters_, ramp_, path_tolerance_, goal_tolerance_,
      goal_deadline, roll_band_, epsilon_);
  }

  bool withinLead(double progress, double confirmed) const
  {
    const auto desired = sample(progress);
    const auto observed = sample(confirmed);
    Vector6 residual;
    const auto pointing = [&](const Eigen::Vector3d & from, const Eigen::Vector3d & to, int row) {
        Eigen::Vector3d u, v;
        pointingBasis(from, u, v);
        const auto axis = from.cross(to);
        const double magnitude = axis.norm();
        const double dot = from.dot(to);
        const Eigen::Vector3d turn = magnitude > kAlignedEpsilon ?
          (axis * (std::atan2(magnitude, dot) / magnitude)).eval() :
          ((dot < 0.0 ? kPi : 0.0) * u).eval();
        residual.segment<2>(row) << u.dot(turn), v.dot(turn);
      };
    pointing(desired.left_axis, observed.left_axis, 0);
    pointing(desired.right_axis, observed.right_axis, 2);
    residual(4) = wrapAngle(desired.roll - observed.roll);
    residual(5) = desired.distance - observed.distance;
    return within(residual, tolerance(progress));
  }

  double measuredProgress(double previous, const ToolPoses & measured) const
  {
    // Stay on the local branch of the path. Follow adjacent intervals only
    // when they explain the measured geometry better.
    const auto & knots = path_.knots();
    const auto next = std::upper_bound(knots.begin(), knots.end(), previous,
      [](double s, const Knot & knot) {return s < knot.progress;});
    size_t interval = std::clamp<size_t>(next - knots.begin(), 1, knots.size() - 1);
    const auto initial = error(previous, measured);
    if (!initial.valid || !initial.error.allFinite()) {return previous;}
    const Vector6 scale = tolerance(previous).cwiseMax(1e-6).cwiseInverse();
    const auto cost = [&](double s) {
        const auto rows = error(s, measured);
        Vector6 residual = rows.error;
        if (!initial.roll_valid) {residual(4) = 0.0;}
        return residual.cwiseProduct(scale).squaredNorm();
      };
    double best = previous, best_cost = cost(previous);
    const auto project = [&](size_t i, double seed) {
        const double a = knots[i - 1].progress, b = knots[i].progress;
        double s = std::clamp(seed, a, b);
        double value = cost(s);
        // Project in tolerance coordinates, using the reference tangent in
        // the same rows as the tracking error, then check the actual residual.
        for (int step = 0; step < 4; ++step) {
          ReferenceRate rate;
          const auto reference = sample(std::clamp(s, std::nextafter(a, b), b), &rate);
          Vector6 tangent = feedforwardRows(reference, rate);
          Vector6 residual = error(s, measured).error;
          if (!initial.roll_valid) {tangent(4) = residual(4) = 0.0;}
          tangent = tangent.cwiseProduct(scale);
          if (tangent.squaredNorm() < 1e-14) {break;}
          const double proposed = std::clamp(s - tangent.dot(residual.cwiseProduct(scale)) /
            tangent.squaredNorm(), a, b);
          const double proposed_cost = cost(proposed);
          if (!(proposed_cost < value)) {break;}
          s = proposed;
          value = proposed_cost;
        }
        if (value < best_cost) {best = s; best_cost = value;}
      };
    project(interval, previous);
    while (interval + 1 < knots.size()) {
      project(interval + 1, knots[interval].progress);
      if (best <= knots[interval].progress) {break;}
      ++interval;
    }
    while (interval > 1) {
      project(interval - 1, knots[interval - 1].progress);
      if (best >= knots[interval - 1].progress) {break;}
      --interval;
    }
    return best;
  }

private:
  bool within(const Vector6 & rows, const Vector6 & limits) const
  {
    return (rows.cwiseAbs().array() <= limits.array() + epsilon_).all();
  }

  Path path_;
  PureAxis left_goal_, right_goal_;
  ToleranceRamp ramp_;
  TrackingParameters parameters_;
  Vector6 path_tolerance_, goal_tolerance_;
  std::optional<double> roll_band_;
  double min_distance_ = 0.0, epsilon_ = 0.0;
};
}  // namespace facing
}  // namespace sura_manipulation_actions
