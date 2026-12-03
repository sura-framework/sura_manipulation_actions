#pragma once

#include <limits>
#include <optional>

#include "sura_manipulation_actions/facing_geometry.hpp"

namespace sura_manipulation_actions::facing
{

struct RollTracking
{
  std::optional<double> align_activate;
  std::optional<double> activate_at;

  bool applies(const Rows & rows) const
  {
    return !align_activate || (rows.roll_valid &&
           rows.left_angle < *align_activate && rows.right_angle < *align_activate);
  }

  void apply(const Rows & rows, Vector6 & tolerance) const
  {
    if (!applies(rows)) {tolerance(4) = std::numeric_limits<double>::infinity();}
    else if (activate_at) {tolerance(4) = *activate_at;}
  }
};

}  // namespace sura_manipulation_actions::facing
