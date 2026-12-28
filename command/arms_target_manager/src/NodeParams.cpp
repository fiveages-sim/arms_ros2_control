#include "NodeParams.h"

#include <cmath>
#include <utility>

namespace arms_ros2_control::command
{
    namespace
    {
        void warnBadRpy(const rclcpp::Node::SharedPtr& node,
                        const char* name,
                        const std::vector<double>& rpy)
        {
            if (rpy.size() != 3)
            {
                RCLCPP_WARN(node->get_logger(),
                            "%s 需要 3 个元素 [roll,pitch,yaw]（度），当前 %zu 个 → 按单位旋转处理",
                            name, rpy.size());
            }
        }

        std::vector<double> loadHumanOffset(const rclcpp::Node::SharedPtr& node)
        {
            auto offset = node->declare_parameter(
                "human_to_robot_offset_xyz", std::vector<double>{0.0, 0.0, 0.0});
            if (offset.size() != 3)
            {
                RCLCPP_WARN(node->get_logger(),
                            "human_to_robot_offset_xyz 需要 3 个元素 [x,y,z]（米），当前 %zu 个"
                            " → 按零偏置处理",
                            offset.size());
                offset.assign(3, 0.0);
                return offset;
            }
            for (const double value : offset)
            {
                if (!std::isfinite(value) || std::abs(value) > 1.0)
                {
                    RCLCPP_WARN(node->get_logger(),
                                "human_to_robot_offset_xyz 含可疑值 %.3f"
                                "（非有限数，或绝对值超过 1 m）；请确认单位是米",
                                value);
                }
            }
            return offset;
        }
    } // namespace

    NodeParams loadNodeParams(const rclcpp::Node::SharedPtr& node)
    {
        NodeParams params;

        // ---- 目标管理器与控制输入 ----
        params.manager.dual_arm_mode = node->declare_parameter("dual_arm_mode", false);
        params.manager.control_base_frame =
            node->declare_parameter("control_base_frame", std::string("world"));
        params.manager.marker_fixed_frame =
            node->declare_parameter("marker_fixed_frame", std::string("base_link"));
        params.manager.body_controller_name =
            node->declare_parameter("body_controller_name", std::string("body_joint_controller"));
        params.manager.linear_scale = node->declare_parameter("linear_scale", 0.1);
        params.manager.angular_scale = node->declare_parameter("angular_scale", 0.25);
        params.manager.control_input_rate =
            node->declare_parameter("control_input_rate", 50.0);
        params.manager.publish_rate = node->declare_parameter("publish_rate", 20.0);
        params.manager.marker_update_interval =
            node->declare_parameter("marker_update_interval", 0.05);
        // 声明供下游通过 stringParam() 读取的话题与控制器参数，确保命令行和 YAML 覆盖生效。
        node->declare_parameter("fsm_state_topic", std::string("fsm_state"));
        node->declare_parameter("fsm_command_topic", std::string("fsm_command"));
        node->declare_parameter("wbc_controller_name", std::string("ocs2_wbc_controller"));
        node->declare_parameter("mode_command_topic", std::string("mode_command"));
        params.manager.hand_controllers = node->declare_parameter(
            "hand_controllers", std::vector<std::string>());

        // ---- VR 基础参数 ----
        params.vr.enable_vr = node->declare_parameter("enable_vr", true);
        params.vr.thumbstick_linear_scale =
            node->declare_parameter("vr_thumbstick_linear_scale", 0.005);
        params.vr.thumbstick_angular_scale =
            node->declare_parameter("vr_thumbstick_angular_scale", 0.05);
        params.vr.pose_scale = node->declare_parameter("vr_pose_scale", 1.0);
        params.vr.reference_link =
            node->declare_parameter("reference_link", std::string("head_link2"));
        params.vr.vr_follow_frame =
            node->declare_parameter("vr_follow_frame", std::string("base_footprint"));
        if (params.vr.vr_follow_frame.empty())
        {
            RCLCPP_WARN(node->get_logger(),
                        "vr_follow_frame is empty; falling back to base_footprint");
            params.vr.vr_follow_frame = "base_footprint";
        }

        // ---- 全身骨架绝对位姿映射 / 底盘跟踪 ----
        auto& options = params.vr.absolute_options;
        options.ee_source = node->declare_parameter("body_ee_source", std::string("hand"));
        if (options.ee_source != "hand" && options.ee_source != "wrist")
        {
            RCLCPP_WARN(node->get_logger(),
                        "body_ee_source='%s' 非法（可选 hand/wrist），回退到 hand",
                        options.ee_source.c_str());
            options.ee_source = "hand";
        }
        options.body_length_scale = node->declare_parameter("body_length_scale", 1.0);
        options.shoulder_width_scale =
            node->declare_parameter("shoulder_width_scale", 1.0);
        options.arm_length_scale = node->declare_parameter("arm_length_scale", 1.0);
        options.hand_to_ee_rpy_deg_left = node->declare_parameter(
            "hand_to_ee_rpy_deg_left", std::vector<double>{-90.0, 0.0, 0.0});
        options.hand_to_ee_rpy_deg_right = node->declare_parameter(
            "hand_to_ee_rpy_deg_right", std::vector<double>{90.0, 0.0, 0.0});
        options.body_src_to_ee_rpy_deg = node->declare_parameter(
            "body_src_to_ee_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
        options.head_src_to_ee_rpy_deg = node->declare_parameter(
            "head_src_to_ee_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
        warnBadRpy(node, "hand_to_ee_rpy_deg_left", options.hand_to_ee_rpy_deg_left);
        warnBadRpy(node, "hand_to_ee_rpy_deg_right", options.hand_to_ee_rpy_deg_right);
        warnBadRpy(node, "body_src_to_ee_rpy_deg", options.body_src_to_ee_rpy_deg);
        warnBadRpy(node, "head_src_to_ee_rpy_deg", options.head_src_to_ee_rpy_deg);

        // H 系（x 前 / y 左 / z 上，单位 m）下的固定平移偏置。
        options.human_to_robot_offset_xyz = loadHumanOffset(node);

        options.filter_alpha = node->declare_parameter("absolute_filter_alpha", 0.3);
        options.capture_settle_sec =
            node->declare_parameter("capture_settle_ms", 200.0) / 1000.0;
        options.skeleton_timeout_sec =
            node->declare_parameter("skeleton_timeout", 0.2);
        options.body_anchor_lambda =
            node->declare_parameter("body_anchor_lambda", 1.0);
        options.geometry_tolerance =
            node->declare_parameter("skeleton_geometry_tolerance", 0.2);
        options.pose_ramp_enable =
            node->declare_parameter("absolute_ramp_enable", true);
        options.pose_ramp_max_linear_velocity =
            node->declare_parameter("absolute_ramp_max_linear_velocity", 0.15);
        options.pose_ramp_max_angular_velocity =
            node->declare_parameter("absolute_ramp_max_angular_velocity", 0.4);
        options.pose_ramp_min_duration_sec =
            node->declare_parameter("absolute_ramp_min_duration", 0.2);
        options.pose_ramp_max_duration_sec =
            node->declare_parameter("absolute_ramp_max_duration", 3.0);
        options.pose_ramp_resume_gap_sec =
            node->declare_parameter("absolute_ramp_resume_gap", 0.3);

        // ---- 节点级开关 ----
        params.enable_movej_cartesian_markers = node->declare_parameter(
            "enable_movej_cartesian_markers", kHasLinaPlanning);
        if (params.enable_movej_cartesian_markers && !kHasLinaPlanning)
        {
            RCLCPP_WARN(
                node->get_logger(),
                "enable_movej_cartesian_markers is true but lina_planning is not compiled in; MOVEJ markers stay hidden");
        }
        // 这些状态下 marker 作为"目标"使用（可拖、不跟随实测位姿）。
        // 必须含 COMPLIANCE(5)：StateCompliance 直接订阅 left_target/right_target
        // （kTargetTopic），marker 拖拽本就是柔顺态的指令入口；漏掉 5 会让
        // MarkerBuilder 把 marker 造成 enable_interaction=false。
        params.disable_auto_update_states = {3, 5};
        if (params.enable_movej_cartesian_markers && kHasLinaPlanning)
        {
            params.disable_auto_update_states.push_back(4);
        }

        return params;
    }

    void logNodeParams(const rclcpp::Node::SharedPtr& node, const NodeParams& params)
    {
        const bool auto_detected_dual_arm = params.manager.hand_controllers.size() > 1;
        if (!params.manager.hand_controllers.empty() &&
            params.manager.dual_arm_mode != auto_detected_dual_arm)
        {
            std::string controllers_list;
            for (size_t i = 0; i < params.manager.hand_controllers.size(); ++i)
            {
                if (i > 0)
                {
                    controllers_list += ", ";
                }
                controllers_list += params.manager.hand_controllers[i];
            }
            RCLCPP_WARN(node->get_logger(),
                        "dual_arm_mode=%s does not match %zu hand controllers: %s",
                        params.manager.dual_arm_mode ? "true" : "false",
                        params.manager.hand_controllers.size(),
                        controllers_list.c_str());
        }
    }
} // namespace arms_ros2_control::command
