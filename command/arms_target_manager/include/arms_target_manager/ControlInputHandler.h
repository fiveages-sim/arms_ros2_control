// 手柄/键盘 control_input 适配层，输出速度流与手部命令。
#pragma once


#include <memory>
#include <vector>
#include <string>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <arms_ros2_control_msgs/msg/inputs.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include "arms_target_manager/core/HandCommandBus.h"

namespace arms_ros2_control::command
{
    class ArmsTargetManager;

    class ControlInputHandler
    {
    public:
        /** linearScale / angularScale 为满杆最大线/角速度（m/s, rad/s）。 */
        ControlInputHandler(
            rclcpp::Node::SharedPtr node,
            ArmsTargetManager* targetManager,
            double linearScale = 0.1,
            double angularScale = 0.25,
            double controlInputRate = 50.0,
            const std::vector<std::string>& handControllers = {});

        ~ControlInputHandler() = default;

        void processControlInput(arms_ros2_control_msgs::msg::Inputs::ConstSharedPtr msg);

    private:
        void processHandCommand(int32_t target, float hand_command);

        std::string resolveHandControllerName(int32_t target) const;

        rclcpp::Node::SharedPtr node_;
        ArmsTargetManager* target_manager_;

        double linear_scale_;
        double angular_scale_;
        double control_input_rate_;

        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr left_twist_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr right_twist_publisher_;

        std::vector<std::string> hand_controllers_;
        HandCommandBus hand_bus_;
    };
} // namespace arms_ros2_control::command
