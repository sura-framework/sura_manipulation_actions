#pragma once

#include <stdexcept>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/time.hpp>

namespace sura_manipulation_actions
{
inline Eigen::Isometry3d transformPose(const geometry_msgs::msg::Transform & value)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() << value.translation.x, value.translation.y, value.translation.z;
  Eigen::Quaterniond rotation(value.rotation.w, value.rotation.x, value.rotation.y, value.rotation.z);
  if (!result.translation().allFinite() || !rotation.coeffs().allFinite() || rotation.norm() < 1e-12) {
    throw std::runtime_error("Non-finite pose or invalid quaternion in TF");
  }
  result.linear() = rotation.normalized().toRotationMatrix();
  return result;
}

inline geometry_msgs::msg::PoseStamped poseMessage(
  const Eigen::Isometry3d & value, const std::string & frame, const rclcpp::Time & time)
{
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = frame; result.header.stamp = time;
  result.pose.position.x = value.translation().x();
  result.pose.position.y = value.translation().y();
  result.pose.position.z = value.translation().z();
  const Eigen::Quaterniond q(value.rotation());
  result.pose.orientation.x = q.x(); result.pose.orientation.y = q.y();
  result.pose.orientation.z = q.z(); result.pose.orientation.w = q.w();
  return result;
}

inline bool posesWithin(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b,
  double position, double orientation)
{
  return (a.translation() - b.translation()).norm() <= position &&
    Eigen::Quaterniond(a.rotation()).angularDistance(Eigen::Quaterniond(b.rotation())) <= orientation;
}

}  // namespace sura_manipulation_actions
