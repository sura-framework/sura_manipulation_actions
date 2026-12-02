#pragma once

#include <moveit/robot_state/robot_state.h>

#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace sura_manipulation_actions::bimanual_cartesian
{

struct ControllerCollisionModel
{
  struct Capsule
  {
    std::string name, start_frame, end_frame;
    double radius;
  };

  struct Plane
  {
    std::string name, reference_frame;
    int normal_axis;
    double position, allowed_sign;
    Eigen::Vector2d bounds_min, bounds_max;
  };

  std::vector<Capsule> capsules;
  std::vector<Plane> planes;
  // Indices of the pairs checked by the controller (ignored pairs are omitted).
  std::vector<std::array<std::size_t, 2>> capsule_pairs, plane_pairs;
  double safe_distance = 0.05;
  double activation_distance = 0.12;
  double release_distance = 0.13;
  double parallel_epsilon = 1e-8;
  double segment_length_epsilon = 1e-9;
  double degenerate_axis_distance = 1e-6;

  // The state must have current link transforms. No applicable pair gives +infinity.
  double distance(const moveit::core::RobotState & state, std::string * pair = nullptr) const;
  bool outsideActivation(
    const moveit::core::RobotState & state, double buffer, std::string * pair = nullptr) const;

private:
  double distance(
    const moveit::core::RobotState & state, std::string * pair, bool reject_degenerate) const;
};

}  // namespace sura_manipulation_actions::bimanual_cartesian
