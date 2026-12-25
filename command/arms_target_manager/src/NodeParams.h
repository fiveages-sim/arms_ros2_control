// 节点入口专用参数装载（不对外安装）。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command
{
    struct ManagerParams
    {
        bool dual_arm_mode{false};
        std::string control_base_frame{"world"};
        std::string marker_fixed_frame{"base_link"};
        std::string body_controller_name{"body_joint_controller"};
        double linear_scale{0.1};
        double angular_scale{0.25};
        double control_input_rate{50.0};
        double publish_rate{20.0};
        double marker_update_interval{0.05};
        std::vector<std::string> hand_controllers;
    };

    struct VrParams
    {
        bool enable_vr{true};
        double thumbstick_linear_scale{0.005};
        double thumbstick_angular_scale{0.05};
        double pose_scale{1.0};
        std::string reference_link{"head_link2"};
        std::string vr_follow_frame{"base_footprint"};
        vr::AbsoluteTeleopOptions absolute_options;
    };

    struct NodeParams
    {
        ManagerParams manager;
        VrParams vr;
        bool enable_movej_cartesian_markers{false};
        std::vector<int32_t> disable_auto_update_states{3, 5};
    };

    /** 编译时是否启用了 lina_planning（用于 MOVEJ 笛卡尔 marker）。 */
    constexpr bool kHasLinaPlanning =
#ifdef HAS_LINA_PLANNING
        true;
#else
        false;
#endif

    NodeParams loadNodeParams(const rclcpp::Node::SharedPtr& node);

    void logNodeParams(const rclcpp::Node::SharedPtr& node, const NodeParams& params);
} // namespace arms_ros2_control::command
