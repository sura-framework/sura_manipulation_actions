#pragma once

#include <limits>

#include "sura_manipulation_actions/facing_geometry.hpp"
#include "sura_manipulation_actions/msg/facing_phase_timing.hpp"

namespace sura_manipulation_actions::facing
{

// A geometric facing plan only streams a joint transition for a changed posture.
inline bool requiresJointTransition(double maximum_joint_move)
{
  return maximum_joint_move > 1e-8;
}

// Shared progress watchdog for a streamed nominal target. Time is elapsed seconds.
class TransitionProgress
{
public:
  bool stalled(double error, double elapsed)
  {
    const double progress = std::clamp(0.01 * best_error_, 1e-6, 0.001);
    if (error < best_error_ - progress) {
      best_error_ = error;
      last_progress_ = elapsed;
    }
    return elapsed - last_progress_ >= 3.0;
  }

private:
  double best_error_ = std::numeric_limits<double>::infinity();
  double last_progress_ = 0.0;
};

struct MotionLimits
{
  double angular_velocity = 0.2;
  double linear_velocity = 0.02;
  double angular_acceleration = 0.2;
  double linear_acceleration = 0.02;

  bool valid() const
  {
    for (double value : {angular_velocity, linear_velocity, angular_acceleration, linear_acceleration}) {
      if (!std::isfinite(value) || value <= 0.0) {return false;}
    }
    return true;
  }
};

inline msg::FacingPhaseTiming phaseTiming(
  const Knot & from, const Knot & to, const MotionLimits & limits)
{
  double distance = 0.0, angle = 0.0;
  changes(from.reference, to.reference, distance, angle);
  const double velocity_time = std::max(
    distance / limits.linear_velocity, angle / limits.angular_velocity);
  const double acceleration_time_squared = std::max(
    distance / limits.linear_acceleration, angle / limits.angular_acceleration);
  msg::FacingPhaseTiming phase;
  phase.end_progress = to.progress;
  if (velocity_time > 0.0) {
    // The local progress travels one unit. Reach cruise speed only if the
    // acceleration and deceleration ramps fit within that unit.
    phase.acceleration_time = std::min(
      std::sqrt(acceleration_time_squared), acceleration_time_squared / velocity_time);
    phase.duration = phase.acceleration_time + std::max(phase.acceleration_time, velocity_time);
  }
  return phase;
}

class Timing
{
public:
  bool init(const std::vector<msg::FacingPhaseTiming> & phases, std::string & error)
  {
    double end_progress = 0.0;
    double duration = 0.0;
    for (const auto & phase : phases) {
      duration += phase.duration;
      if (!std::isfinite(phase.end_progress) || phase.end_progress <= end_progress ||
        phase.end_progress > 1.0 || !std::isfinite(duration) || phase.duration < 0.0 ||
        !std::isfinite(phase.acceleration_time) || phase.acceleration_time < 0.0 ||
        phase.acceleration_time > phase.duration / 2.0 ||
        (phase.duration > 0.0 && phase.acceleration_time == 0.0))
      {
        error = "Invalid facing phase timing"; return false;
      }
      end_progress = phase.end_progress;
    }
    if (end_progress != 1.0) {error = "Facing timing must cover progress 0 to 1"; return false;}
    phases_ = phases;
    duration_ = duration;
    return true;
  }

  double duration() const {return duration_;}
  const std::vector<msg::FacingPhaseTiming> & phases() const {return phases_;}

  double progress(double elapsed, double * rate = nullptr) const
  {
    if (rate) {*rate = 0.0;}
    if (elapsed < 0.0) {return 0.0;}
    double begin = 0.0, start_time = 0.0;
    for (const auto & phase : phases_) {
      const double end_time = start_time + phase.duration;
      if (elapsed < end_time) {
        const double time = elapsed - start_time;
        const double ramp = phase.acceleration_time;
        const double cruise = 1.0 / (phase.duration - ramp);
        const double span = phase.end_progress - begin;
        const double remaining = end_time - elapsed;
        if (time < ramp) {
          if (rate) {*rate = span * cruise * (time / ramp);}
          return begin + 0.5 * span * cruise * time * (time / ramp);
        }
        if (remaining < ramp) {
          if (rate) {*rate = span * cruise * (remaining / ramp);}
          return phase.end_progress - 0.5 * span * cruise * remaining * (remaining / ramp);
        }
        if (rate) {*rate = span * cruise;}
        return begin + span * cruise * (time - 0.5 * ramp);
      }
      begin = phase.end_progress;
      start_time = end_time;
    }
    return 1.0;
  }

private:
  std::vector<msg::FacingPhaseTiming> phases_;
  double duration_ = 0.0;
};

inline bool geometricPath(
  const Reference & start, const Reference & target, double orientation_fraction,
  double angular_step, double orientation_phase_distance, const MotionLimits & limits,
  Path & path, Timing & timing, std::string & error)
{
  if (!limits.valid()) {error = "Facing motion limits must be finite and positive"; return false;}
  if (!path.init(stagedKnots(start, target, orientation_fraction, nullptr, angular_step, 0.002, 1,
      orientation_phase_distance), error))
  {return false;}
  std::vector<msg::FacingPhaseTiming> phases;
  const auto & knots = path.knots();
  for (std::size_t i = 1; i < knots.size(); ++i) {
    phases.push_back(phaseTiming(knots[i - 1], knots[i], limits));
  }
  return timing.init(phases, error);
}

}  // namespace sura_manipulation_actions::facing
