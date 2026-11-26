//
// NodeParams 实现：集中声明、换算与校验节点入口参数。
//
// 关键点：
//   * 单位换算只在这里做（例如 capture_settle_ms → 秒）；
//   * 非法值一律回退到安全默认并 WARN，不抛异常；
//   * 条件编译只在这里出现一次（kHasLinaPlanning）。
//
// 注意：
//   modules 仍只接收值；新增参数请同时更新 NodeParams.h 与 doc。
//
#include "NodeParams.h"

#include <cmath>
#include <utility>

namespace arms_ros2_control::command
{
    namespace
    {
        /**
         * @brief 校验 RPY 偏置是否为 3 个元素
         * @param node 节点（日志）
         * @param name 参数名
         * @param rpy 读到的向量
         */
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

        /**
         * @brief 读取人体到机器人平移偏置并做长度/量纲检查
         * @return 合法向量；长度错误时返回零偏置
         */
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
        params.manager.fsm_state_topic =
            node->declare_parameter("fsm_state_topic", std::string("fsm_state"));
        params.manager.fsm_command_topic =
            node->declare_parameter("fsm_command_topic", std::string("fsm_command"));
        params.manager.wbc_controller_name =
            node->declare_parameter("wbc_controller_name", std::string("ocs2_wbc_controller"));
        params.manager.mode_command_topic =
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

        // 人体系 → 机体系的固定平移偏置（米，H 系：x 前 / y 左 / z 上），
        // 用于补偿人体 footprint 与机器人 footprint 原点定义不同带来的整体位移。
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
        // 接管渐入：只在「开启全部跟踪」与「数据恢复」的过渡段限速，收敛后直通。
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
        params.disable_auto_update_states = {3};
        if (params.enable_movej_cartesian_markers && kHasLinaPlanning)
        {
            params.disable_auto_update_states.push_back(4);
        }

        return params;
    }

    void logNodeParams(const rclcpp::Node::SharedPtr& node, const NodeParams& params)
    {
        RCLCPP_INFO(node->get_logger(),
                    "Starting ArmsTargetManager with dual_arm_mode: %s, control_base_frame: %s, marker_fixed_frame: %s, body_controller: %s",
                    params.manager.dual_arm_mode ? "true" : "false",
                    params.manager.control_base_frame.c_str(),
                    params.manager.marker_fixed_frame.c_str(),
                    params.manager.body_controller_name.c_str());
        RCLCPP_INFO(node->get_logger(),
                    "Joystick/keyboard scales: linear=%.3f, angular=%.3f (deadzone handled at input source)",
                    params.manager.linear_scale, params.manager.angular_scale);

        const bool auto_detected_dual_arm = params.manager.hand_controllers.size() > 1;
        if (!params.manager.hand_controllers.empty())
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

            if (params.manager.dual_arm_mode != auto_detected_dual_arm)
            {
                RCLCPP_WARN(node->get_logger(),
                            "⚠️  Dual arm mode mismatch: parameter=%s, auto-detected=%s (from %zu hand controllers)",
                            params.manager.dual_arm_mode ? "true" : "false",
                            auto_detected_dual_arm ? "true" : "false",
                            params.manager.hand_controllers.size());
                RCLCPP_WARN(node->get_logger(),
                            "⚠️  Detected hand controllers: %s",
                            controllers_list.c_str());
            }
            else
            {
                RCLCPP_INFO(node->get_logger(),
                            "✅ Hand controllers detected: %zu controller(s) - %s mode",
                            params.manager.hand_controllers.size(),
                            auto_detected_dual_arm ? "DUAL-ARM" : "SINGLE-ARM");
                RCLCPP_INFO(node->get_logger(), "   Controllers: %s", controllers_list.c_str());
            }
        }

        RCLCPP_INFO(node->get_logger(),
                    "VR control: enabled=%s",
                    params.vr.enable_vr ? "true" : "false");
        if (params.vr.enable_vr)
        {
            RCLCPP_INFO(node->get_logger(),
                        "VR thumbstick scales: linear=%.3f, angular=%.3f (from target_manager.yaml)",
                        params.vr.thumbstick_linear_scale,
                        params.vr.thumbstick_angular_scale);
            RCLCPP_INFO(node->get_logger(),
                        "VR pose scale: %.3f",
                        params.vr.pose_scale);
            RCLCPP_INFO(node->get_logger(),
                        "VR reference_link: %s (from target_manager.yaml, default=head_link2)",
                        params.vr.reference_link.c_str());
            RCLCPP_INFO(node->get_logger(),
                        "VR follow frame: %s (used by VR target mapping)",
                        params.vr.vr_follow_frame.c_str());
        }

        RCLCPP_INFO(node->get_logger(),
                    "Interactive arm markers: OCS2%s",
                    params.enable_movej_cartesian_markers && kHasLinaPlanning
                        ? "+MOVEJ (IK MoveL)"
                        : " only");
    }
} // namespace arms_ros2_control::command
