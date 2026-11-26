//
// NodeParams - 节点入口专用参数装载。
//
// 作用：
//   把 arms_target_manager_node 的参数声明、默认值、单位换算与合法性检查
//   集中到一处；入口只负责调用装载函数并打印结果。
//
// 输入：已创建的 ROS 节点。
// 输出：管理器参数、VR 参数与节点级开关。
//
// 注意：
//   本文件只给可执行入口使用，不对外安装；业务模块仍只接收装配好的值。
//
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command
{
    /** 目标管理器、控制输入与 FSM/WBC 入口相关参数。 */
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
        std::string fsm_state_topic{"fsm_state"};
        std::string fsm_command_topic{"fsm_command"};
        std::string wbc_controller_name{"ocs2_wbc_controller"};
        std::string mode_command_topic{"mode_command"};
        std::vector<std::string> hand_controllers;
    };

    /** VR 与全身遥操作相关参数。 */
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

    /** 入口一次性装载的全部参数。 */
    struct NodeParams
    {
        ManagerParams manager;
        VrParams vr;
        bool enable_movej_cartesian_markers{false};
        std::vector<int32_t> disable_auto_update_states{3};
    };

    /** 本编译配置是否包含 lina_planning（MOVEJ 笛卡尔 marker 依赖它）。 */
    constexpr bool kHasLinaPlanning =
#ifdef HAS_LINA_PLANNING
        true;
#else
        false;
#endif

    /**
     * @brief 声明并读取入口全部参数，集中做单位换算与非法值回退
     * @param node 已创建的节点
     * @return 装配好的参数集合
     */
    NodeParams loadNodeParams(const rclcpp::Node::SharedPtr& node);

    /**
     * @brief 打印参数摘要与一致性校验结果
     * @param node 已创建的节点（用于日志）
     * @param params 装载结果
     */
    void logNodeParams(const rclcpp::Node::SharedPtr& node, const NodeParams& params);
} // namespace arms_ros2_control::command
