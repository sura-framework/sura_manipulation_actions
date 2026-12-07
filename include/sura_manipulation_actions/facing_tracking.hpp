#pragma once

#include <optional>
#include <string_view>

#include "sura_manipulation_actions/facing_geometry.hpp"

namespace sura_manipulation_actions::facing
{

struct TrackingParameters
{
  double facing_recovery_time = 1.0;  // s
  double roll_window_margin = 10.0 * kPi / 180.0;  // rad
  double roll_window_time = 5.0;  // s
  double distance_settle_time = 2.5;  // s
  double distance_drift_limit = 0.10;  // m
  // Extra room above the roll band (activate_at) before a set-based roll is rejected: the task
  // only acts once the roll reaches activate_at, so it always touches the band edge.
  double roll_band_margin = 60.0 * kPi / 180.0;  // rad

  bool valid() const
  {
    for (double value : {facing_recovery_time, roll_window_margin, roll_window_time,
        distance_settle_time, distance_drift_limit, roll_band_margin})
    {
      if (!std::isfinite(value) || value < 0.0) {return false;}
    }
    return true;
  }

  template<typename Goal>
  void write(Goal & goal) const
  {
    goal.facing_recovery_time = facing_recovery_time;
    goal.roll_window_margin = roll_window_margin;
    goal.roll_window_time = roll_window_time;
    goal.distance_settle_time = distance_settle_time;
    goal.distance_drift_limit = distance_drift_limit;
    goal.roll_band_margin = roll_band_margin;
  }

  template<typename Goal>
  static TrackingParameters fromGoal(const Goal & goal)
  {
    return {goal.facing_recovery_time, goal.roll_window_margin, goal.roll_window_time,
      goal.distance_settle_time, goal.distance_drift_limit, goal.roll_band_margin};
  }
};

struct RollGate
{
  double align_activate = 20.0 * kPi / 180.0;
  double align_release = 25.0 * kPi / 180.0;
  bool open = false;

  bool update(const Rows & rows)
  {
    const double misalignment = std::max(rows.left_angle, rows.right_angle);
    if (!rows.valid || !rows.roll_valid || misalignment > align_release) {open = false;}
    else if (misalignment < align_activate) {open = true;}
    return open;
  }
};

struct TrackingFailure
{
  const char * code;
  const char * phase;
  int row;
  double value;
  double limit;

  std::string message() const
  {
    static constexpr const char * names[] = {
      "left pointing 1", "left pointing 2", "right pointing 1", "right pointing 2", "roll", "distance"};
    std::ostringstream out;
    out << phase << ", row " << row << " " << names[row]
        << (code == std::string_view("FACING_DISTANCE_LIMIT") ? " " : " error ")
        << value << " (limit " << limit << ")";
    return out.str();
  }
};

struct TrackingResult
{
  std::optional<TrackingFailure> failure;
  bool reached_goal = false;
};

// One instance per trajectory. Times use the same clock as the progress profile.
class FacingTracking
{
public:
  FacingTracking(
    const TrackingParameters & parameters, const ToleranceRamp & ramp,
    const Vector6 & path_tolerance, const Vector6 & goal_tolerance, double goal_deadline,
    std::optional<double> roll_band = std::nullopt, double epsilon = 0.0)
  : parameters_(parameters), ramp_(ramp), path_tolerance_(path_tolerance),
    goal_tolerance_(goal_tolerance), goal_deadline_(goal_deadline), roll_band_(roll_band),
    epsilon_(epsilon) {}

  static std::optional<TrackingFailure> checkDistanceLimit(
    double measured_distance, double limit)
  {
    if (limit > 0.0 && measured_distance > limit) {
      return TrackingFailure{"FACING_DISTANCE_LIMIT", "maximum distance guard", 5,
        measured_distance, limit};
    }
    return std::nullopt;
  }

  Vector6 pathBands(const Rows & rows, double progress) const
  {
    return ramp_.apply(path_tolerance_, rows.distance + rows.error(5), progress, 5);
  }

  TrackingResult check(const Rows & rows, double progress, bool roll_gate_open, double elapsed,
    bool path_ended)
  {
    if (!rows.valid) {
      return {TrackingFailure{"FACING_UNDEFINED", "tools too close", 5, rows.distance, 0.0}};
    }
    for (int row = 0; row < 6; ++row) {
      if (!std::isfinite(rows.error(row))) {
        return {TrackingFailure{"NONFINITE_TRACKING", "invalid tracking error", row,
          rows.error(row), 0.0}};
      }
    }

    auto path = pathBands(rows, progress);
    // Roll acceptance: band + margin for a set-based roll, else its tolerance.
    const double roll_band = roll_band_.value_or(path(4));
    path(4) = roll_band_ ? *roll_band_ + parameters_.roll_band_margin : path(4);
    const auto exceeds = [&](int row, double limit) {
        return std::abs(rows.error(row)) > limit + epsilon_;
      };
    const auto failure = [&](const char * code, const char * phase, int row, double limit) {
        return TrackingResult{TrackingFailure{code, phase, row, rows.error(row), limit}};
      };

    bool reached_goal = false;
    if (path_ended) {
      auto goal = goal_tolerance_;
      if (roll_band_) {goal(4) = *roll_band_ + parameters_.roll_band_margin;}
      int row = 0;
      while (row < 6 && (row != 4 || rows.roll_valid) && !exceeds(row, goal(row))) {++row;}
      reached_goal = row == 6;
      if (!reached_goal && elapsed >= goal_deadline_) {
        const auto phase = row == 4 && !rows.roll_valid ? "goal roll undefined" : "goal tolerance";
        return failure("GOAL_TOLERANCE", phase, row, goal(row));
      }
    }

    int pointing_row = 0;
    while (pointing_row < 4 && !exceeds(pointing_row, path(pointing_row))) {++pointing_row;}
    const bool pointing_within = pointing_row == 4;
    if (pointing_within) {
      pointing_outside_since_ = kNotStarted;
    } else {
      if (pointing_outside_since_ == kNotStarted) {pointing_outside_since_ = elapsed;}
      if (!path_ended && elapsed - pointing_outside_since_ >= parameters_.facing_recovery_time) {
        return failure("PATH_TRACKING", "pointing recovery", pointing_row, path(pointing_row));
      }
    }

    bool roll_within = true;
    if (roll_gate_open) {
      if (!rows.roll_valid) {
        return failure("FACING_UNDEFINED", "roll undefined", 4, path(4));
      }
      if (roll_opened_at_ == kNotStarted) {
        roll_opened_at_ = elapsed;
        roll_initial_limit_ = std::max(std::abs(rows.error(4)) + parameters_.roll_window_margin,
          path(4));
      }
      const double fraction = parameters_.roll_window_time > 0.0 ?
        std::clamp((elapsed - roll_opened_at_) / parameters_.roll_window_time, 0.0, 1.0) : 1.0;
      const double blend = fraction * fraction * (3.0 - 2.0 * fraction);
      const double window = path(4) + (1.0 - blend) * std::max(0.0, roll_initial_limit_ - path(4));
      if (exceeds(4, window)) {return failure("PATH_TRACKING", "roll window", 4, window);}
      roll_within = !exceeds(4, roll_band);
    } else {
      roll_opened_at_ = kNotStarted;
    }

    if (!pointing_within || !roll_within) {
      distance_outside_since_ = kNotStarted;
      if (exceeds(5, parameters_.distance_drift_limit)) {
        return failure("PATH_TRACKING", "distance drift", 5, parameters_.distance_drift_limit);
      }
    } else if (exceeds(5, path(5))) {
      if (distance_outside_since_ == kNotStarted) {distance_outside_since_ = elapsed;}
      if (elapsed - distance_outside_since_ >= parameters_.distance_settle_time) {
        return failure("PATH_TRACKING", "distance settle", 5, path(5));
      }
    } else {
      distance_outside_since_ = kNotStarted;
    }
    return {std::nullopt, reached_goal};
  }

private:
  TrackingParameters parameters_;
  ToleranceRamp ramp_;
  Vector6 path_tolerance_;
  Vector6 goal_tolerance_;
  double goal_deadline_;
  std::optional<double> roll_band_;
  double epsilon_;
  // Elapsed times are nonnegative in both trajectory clocks.
  static constexpr double kNotStarted = -1.0;
  double pointing_outside_since_ = kNotStarted;
  double roll_opened_at_ = kNotStarted;
  double roll_initial_limit_ = 0.0;
  double distance_outside_since_ = kNotStarted;
};

}  // namespace sura_manipulation_actions::facing
