//
// StateTopics.h - 机器人状态类话题的 QoS、话题名与参数读取的单一出处。
//
// 为什么需要它：
//   fsm_state / <controller>/current_state / <controller>/wbc_capabilities 三条话题
//   的订阅读法完全一样，而控制器只在状态**变化**时发一帧（on_activate 会补发初始帧）。
//   订阅端只要漏掉 transient_local，就会一直停在默认值上，而且不会有任何报错。
//   早先这一点由 FsmClient / HumanoidModeClient 两个类各自兜住；删掉那两个类之后，
//   如果每个订阅点各写一遍，这个坑迟早会被踩到，所以把 QoS 与话题名收在这里。
//
// 注意：
//   这里只有常量与参数名，没有状态缓存、没有观察者、也没有发布器——
//   状态由各自的消费者自己持有。
//
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace arms_ros2_control::command
{
    /**
     * @brief 状态类话题的 QoS
     *
     * transient_local：控制器只在变化时发一帧，晚加入的订阅者必须能立刻
     * 拿到最后一帧，否则会一直用默认值。
     */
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

    /**
     * @brief 读一个字符串参数；尚未声明时先用 fallback 声明
     *
     * 让"参数由谁声明"不再是隐式契约：装配根可以提前声明，
     * 单元测试也可以先声明自己的值，再构造被测对象。
     */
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
