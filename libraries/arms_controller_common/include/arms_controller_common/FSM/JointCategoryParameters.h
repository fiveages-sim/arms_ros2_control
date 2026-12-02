#pragma once

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>
#include <vector>

namespace arms_controller_common
{

bool jointNameMatchesCategory(const std::string& joint_name, const std::string& category);

std::string implicitCategoryForController(const std::string& controller_name);

void resolveJointCategoryParameters(
    rclcpp_lifecycle::LifecycleNode& node,
    const std::vector<std::string>& joint_names);

}  // namespace arms_controller_common
