#ifndef SURA_MANIPULATION_ACTIONS__CONFIGURED_ARM_JOINTS_HPP_
#define SURA_MANIPULATION_ACTIONS__CONFIGURED_ARM_JOINTS_HPP_

#include <stdexcept>
#include <string>
#include <vector>

#include "moveit/robot_model/robot_model.h"

namespace sura_manipulation_actions
{

inline std::vector<std::string> activeGroupJoints(
  const moveit::core::RobotModel & model, const std::string & group_name)
{
  std::vector<std::string> names;
  const auto * group = model.getJointModelGroup(group_name);
  if (!group || group->getActiveJointModels().empty()) {
    throw std::invalid_argument("No active joints in MoveIt group '" + group_name + "'");
  }
  for (const auto * joint : group->getActiveJointModels()) {
    const auto & variables = joint->getVariableNames();
    names.insert(names.end(), variables.begin(), variables.end());
  }
  return names;
}

template<typename NodeT>
std::vector<std::string> configuredArmJoints(
  NodeT & node, const moveit::core::RobotModel & model, const std::string & parameter,
  const std::string & group_name)
{
  if (group_name.empty()) {
    return {};
  }
  using JointNames = std::vector<std::string>;
  auto names = node.has_parameter(parameter) ?
    node.get_parameter(parameter).template get_value<JointNames>() :
    node.template declare_parameter<JointNames>(parameter, JointNames{});
  return names.empty() ? activeGroupJoints(model, group_name) : names;
}

}  // namespace sura_manipulation_actions

#endif  // SURA_MANIPULATION_ACTIONS__CONFIGURED_ARM_JOINTS_HPP_
