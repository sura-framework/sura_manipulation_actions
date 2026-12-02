#include "sura_manipulation_actions/controller_collision_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace sura_manipulation_actions::bimanual_cartesian
{
namespace
{
constexpr double infinity = std::numeric_limits<double>::infinity();

// Same interior and edge candidates as the Task Priority capsule geometry.
long double axisDistance(
  const Eigen::Vector3d & a, const Eigen::Vector3d & b, const Eigen::Vector3d & c,
  const Eigen::Vector3d & d, double parallel_epsilon, double length_epsilon)
{
  using Vector = Eigen::Matrix<long double, 3, 1>;
  const Vector u = b.cast<long double>() - a.cast<long double>();
  const Vector v = d.cast<long double>() - c.cast<long double>();
  const Vector w = a.cast<long double>() - c.cast<long double>();
  const long double aa = u.dot(u), bb = u.dot(v), cc = v.dot(v);
  const long double dd = u.dot(w), ee = v.dot(w);
  const long double eps2 = static_cast<long double>(length_epsilon) * length_epsilon;
  const auto clamp = [](long double t) {return std::clamp(t, 0.0L, 1.0L);};
  long double best = std::numeric_limits<long double>::infinity();
  const auto consider = [&](long double s, long double t) {
      best = std::min(best, (w + s * u - t * v).squaredNorm());
    };
  if (aa <= eps2 && cc <= eps2) {
    consider(0, 0);
  } else if (aa <= eps2) {
    consider(0, clamp(ee / cc));
  } else if (cc <= eps2) {
    consider(clamp(-dd / aa), 0);
  } else {
    const long double denominator = u.cross(v).squaredNorm();
    if (denominator / (aa * cc) > parallel_epsilon) {
      const long double s = (bb * ee - cc * dd) / denominator;
      const long double t = (aa * ee - bb * dd) / denominator;
      if (s >= 0 && s <= 1 && t >= 0 && t <= 1) {consider(s, t);}
    }
    consider(0, clamp(ee / cc));
    consider(1, clamp((ee + bb) / cc));
    consider(clamp(-dd / aa), 0);
    consider(clamp((bb - dd) / aa), 1);
  }
  return std::sqrt(best);
}

double planeClearance(
  const Eigen::Vector3d & a, const Eigen::Vector3d & b, double radius,
  const ControllerCollisionModel::Plane & plane)
{
  if (!a.allFinite() || !b.allFinite() || plane.normal_axis < 0 || plane.normal_axis > 2) {
    return -infinity;
  }
  // Clip to the radius-expanded rectangle in ascending tangential axis order.
  long double lower = 0, upper = 1;
  for (int axis = 0, tangent = 0; axis < 3; ++axis) {
    if (axis == plane.normal_axis) {continue;}
    const long double start = a(axis);
    const long double delta = static_cast<long double>(b(axis)) - start;
    const long double minimum = static_cast<long double>(plane.bounds_min(tangent)) - radius;
    const long double maximum = static_cast<long double>(plane.bounds_max(tangent)) + radius;
    ++tangent;
    if (delta == 0) {
      if (start < minimum || start > maximum) {return infinity;}
      continue;
    }
    long double entry = (minimum - start) / delta;
    long double exit = (maximum - start) / delta;
    if (entry > exit) {std::swap(entry, exit);}
    lower = std::max(lower, entry);
    upper = std::min(upper, exit);
    if (lower > upper) {return infinity;}
  }
  const int normal = plane.normal_axis;
  const long double delta = static_cast<long double>(b(normal)) - a(normal);
  const long double s = plane.allowed_sign * delta >= 0 ? lower : upper;
  const long double clearance = plane.allowed_sign *
    ((1 - s) * a(normal) + s * b(normal) - plane.position) - radius;
  return std::abs(clearance) <= std::numeric_limits<double>::max() ?
    static_cast<double>(clearance) : -infinity;
}
}  // namespace

double ControllerCollisionModel::distance(
  const moveit::core::RobotState & state, std::string * pair) const
{
  return distance(state, pair, false);
}

bool ControllerCollisionModel::outsideActivation(
  const moveit::core::RobotState & state, double buffer, std::string * pair) const
{
  return distance(state, pair, true) >= activation_distance + buffer;
}

double ControllerCollisionModel::distance(
  const moveit::core::RobotState & state, std::string * pair, bool reject_degenerate) const
{
  if (pair) {pair->clear();}
  const auto & model = state.getRobotModel();
  std::vector<std::array<Eigen::Vector3d, 2>> endpoints;
  endpoints.reserve(capsules.size());
  for (const auto & capsule : capsules) {
    const auto * a = model->getLinkModel(capsule.start_frame);
    const auto * b = model->getLinkModel(capsule.end_frame);
    if (!a || !b) {
      if (pair) {*pair = capsule.name;}
      return -infinity;
    }
    endpoints.push_back({state.getGlobalLinkTransform(a).translation(),
      state.getGlobalLinkTransform(b).translation()});
    if (!endpoints.back()[0].allFinite() || !endpoints.back()[1].allFinite()) {
      if (pair) {*pair = capsule.name;}
      return -infinity;
    }
  }

  double minimum = infinity;
  const auto consider = [&](double clearance, const std::string & first, const std::string & second) {
      if (clearance < minimum) {
        minimum = clearance;
        if (pair) {*pair = first + "," + second;}
      }
    };
  for (const auto & [i, j] : capsule_pairs) {
    const auto & [a, b] = endpoints.at(i);
    const auto & [c, d] = endpoints.at(j);
    const long double axis = axisDistance(a, b, c, d, parallel_epsilon, segment_length_epsilon);
    if (reject_degenerate && static_cast<double>(axis) <= degenerate_axis_distance) {
      if (pair) {*pair = capsules[i].name + "," + capsules[j].name;}
      return -infinity;
    }
    constexpr long double limit = std::numeric_limits<double>::max();
    const double clearance = static_cast<double>(std::clamp(
      axis - capsules[i].radius - capsules[j].radius, -limit, limit));
    consider(clearance, capsules[i].name, capsules[j].name);
  }

  std::vector<const Eigen::Isometry3d *> plane_frames;
  plane_frames.reserve(planes.size());
  for (const auto & plane : planes) {
    const auto * link = model->getLinkModel(plane.reference_frame);
    if (!link) {
      if (pair) {*pair = plane.name;}
      return -infinity;
    }
    plane_frames.push_back(&state.getGlobalLinkTransform(link));
  }
  for (const auto & [i, j] : plane_pairs) {
    const auto & [a, b] = endpoints.at(i);
    const auto & frame = *plane_frames.at(j);
    const auto local = frame.linear().transpose();
    const double clearance = planeClearance(local * (a - frame.translation()),
      local * (b - frame.translation()), capsules[i].radius, planes[j]);
    consider(clearance, capsules[i].name, planes[j].name);
  }
  return minimum;
}

}  // namespace sura_manipulation_actions::bimanual_cartesian
