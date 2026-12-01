#include "arms_controller_common/FSM/JointCategoryParameters.h"

#include <algorithm>
#include <cctype>
#include <rclcpp/parameter.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <unordered_map>
#include <utility>

namespace arms_controller_common
{
namespace
{
struct CategoryParameter
{
    const char* name;
    const char* category;
};

constexpr CategoryParameter kCategoryParameters[] = {
    {"head_joints", "head"},
    {"body_joints", "body"},
    {"left_joints", "left"},
    {"right_joints", "right"},
};

std::vector<std::string> readNameList(rclcpp_lifecycle::LifecycleNode& node, const char* parameter_name)
{
    std::vector<std::string> names;
    if (!node.get_parameter(parameter_name, names))
    {
        return {};
    }
    std::vector<std::string> filtered;
    filtered.reserve(names.size());
    for (const auto& name : names)
    {
        if (!name.empty())
        {
            filtered.push_back(name);
        }
    }
    return filtered;
}
}  // namespace

bool jointNameMatchesCategory(const std::string& joint_name, const std::string& category)
{
    if (category == "body")
    {
        return joint_name == "lift_joint" ||
               joint_name.find("body") == 0 ||
               joint_name.find("waist") == 0;
    }
    if (category == "head")
    {
        return joint_name.find("head") == 0 ||
               joint_name.find("neck") == 0;
    }
    return joint_name.find(category) == 0;
}

std::string implicitCategoryForController(const std::string& controller_name)
{
    std::string lower = controller_name;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (lower.find("left_hand") != std::string::npos)
    {
        return "left_hand";
    }
    if (lower.find("right_hand") != std::string::npos)
    {
        return "right_hand";
    }
    const bool is_multi =
        lower.find("ocs2_wbc_controller") != std::string::npos ||
        lower.find("ocs2_arm_controller") != std::string::npos;
    if (!is_multi && lower.find("head") != std::string::npos)
    {
        return "head";
    }
    if (!is_multi && lower.find("body") != std::string::npos)
    {
        return "body";
    }
    return {};
}

void resolveJointCategoryParameters(
    rclcpp_lifecycle::LifecycleNode& node,
    const std::vector<std::string>& joint_names)
{
    std::unordered_map<std::string, std::string> claimed;
    bool explicit_list[4] = {};

    for (size_t index = 0; index < 4; ++index)
    {
        const auto& spec = kCategoryParameters[index];
        const auto names = readNameList(node, spec.name);
        explicit_list[index] = !names.empty();
        for (const auto& name : names)
        {
            const auto existing = claimed.find(name);
            if (existing != claimed.end() && existing->second != spec.category)
            {
                RCLCPP_WARN(
                    node.get_logger(),
                    "Joint '%s' is listed as both '%s' and '%s'; keeping '%s'",
                    name.c_str(), existing->second.c_str(), spec.category, spec.category);
            }
            claimed[name] = spec.category;
        }
    }

    const std::string implicit = implicitCategoryForController(node.get_name());
    if (implicit == "left_hand" || implicit == "right_hand")
    {
        return;
    }

    std::string summary;
    auto fill_unclaimed = [&](const CategoryParameter& spec, bool require_name_match) {
        if (explicit_list[&spec - kCategoryParameters])
        {
            return;
        }
        std::vector<std::string> filled;
        for (const auto& joint_name : joint_names)
        {
            if (joint_name.empty() || claimed.count(joint_name) != 0)
            {
                continue;
            }
            if (require_name_match && !jointNameMatchesCategory(joint_name, spec.category))
            {
                continue;
            }
            filled.push_back(joint_name);
            claimed[joint_name] = spec.category;
        }
        if (filled.empty())
        {
            return;
        }
        node.set_parameter(rclcpp::Parameter(spec.name, filled));
        if (!summary.empty())
        {
            summary += ", ";
        }
        summary += spec.name;
        summary += "=";
        summary += std::to_string(filled.size());
    };

    if (implicit == "head" || implicit == "body")
    {
        for (const auto& spec : kCategoryParameters)
        {
            if (spec.category == implicit)
            {
                fill_unclaimed(spec, false);
            }
        }
    }
    else
    {
        for (const auto& spec : kCategoryParameters)
        {
            fill_unclaimed(spec, true);
        }
    }
    if (!summary.empty())
    {
        RCLCPP_INFO(node.get_logger(), "Filled %s", summary.c_str());
    }
}

}  // namespace arms_controller_common
