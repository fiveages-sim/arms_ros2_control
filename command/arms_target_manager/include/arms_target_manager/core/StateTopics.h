// 状态类话题的 QoS、话题名与字符串参数读取辅助。
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace arms_ros2_control::command
{
    /** 状态话题 QoS：transient_local 确保晚加入的订阅者能收到最新状态。 */
    inline rclcpp::QoS stateTopicQos()
    {
        return rclcpp::QoS(1).reliable().transient_local();
    }

    /** @brief WBC 控制器的模式状态话题。 */
    inline std::string wbcStateTopic(const std::string& controller)
    {
        return controller + "/current_state";
    }

    /** @brief WBC 控制器的能力声明话题。 */
    inline std::string wbcCapabilityTopic(const std::string& controller)
    {
        return controller + "/wbc_capabilities";
    }

    /** 读取字符串参数；未声明时使用 fallback 声明后返回。 */
    inline std::string stringParam(rclcpp::Node* node, const std::string& key,
                                   const std::string& fallback)
    {
        if (!node->has_parameter(key))
        {
            node->declare_parameter(key, fallback);
        }
        return node->get_parameter(key).as_string();
    }

} // namespace arms_ros2_control::command
