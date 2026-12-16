#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <arms_ros2_control_msgs/msg/inputs.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "NodeParams.h"
#include "arms_target_manager/ArmsTargetManager.h"
#include "arms_target_manager/ControlInputHandler.h"
#include "arms_target_manager/VrTeleopHandler.h"

using namespace arms_ros2_control::command;

namespace
{
    constexpr int kTargetQueueSize = 1;
    constexpr int kControlInputQueueSize = 10;

    struct TargetPublishers
    {
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_target;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_target_stamped;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_target;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_target_stamped;
    };

    TargetPublishers createTargetPublishers(const rclcpp::Node::SharedPtr& node,
                                            const bool dual_arm)
    {
        TargetPublishers publishers;
        publishers.left_target =
            node->create_publisher<geometry_msgs::msg::Pose>("left_target", kTargetQueueSize);
        publishers.left_target_stamped = node->create_publisher<geometry_msgs::msg::PoseStamped>(
            "left_target/stamped", kTargetQueueSize);
        if (dual_arm)
        {
            publishers.right_target =
                node->create_publisher<geometry_msgs::msg::Pose>("right_target", kTargetQueueSize);
            publishers.right_target_stamped =
                node->create_publisher<geometry_msgs::msg::PoseStamped>(
                    "right_target/stamped", kTargetQueueSize);
        }
        return publishers;
    }

    struct Assembly
    {
        std::shared_ptr<ArmsTargetManager> target_manager;
        std::shared_ptr<ControlInputHandler> control_handler;
        std::shared_ptr<VrTeleopHandler> vr_handler;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::Inputs>::SharedPtr
            control_subscription;
    };

    // 按“发布器 -> 目标管理器 -> 控制输入/VR 处理器”顺序装配模块。
    Assembly buildAssembly(const rclcpp::Node::SharedPtr& node,
                           const NodeParams& params,
                           const TargetPublishers& publishers)
    {
        Assembly assembly;

        assembly.target_manager = std::make_shared<ArmsTargetManager>(
            node,
            params.manager.dual_arm_mode,
            params.manager.control_base_frame,
            params.manager.marker_fixed_frame,
            params.manager.publish_rate,
            params.disable_auto_update_states,
            params.manager.marker_update_interval);
        assembly.target_manager->initialize(
            publishers.left_target, publishers.left_target_stamped,
            publishers.right_target, publishers.right_target_stamped);

        assembly.control_handler = std::make_shared<ControlInputHandler>(
            node, assembly.target_manager.get(),
            params.manager.linear_scale, params.manager.angular_scale,
            params.manager.control_input_rate, params.manager.hand_controllers);

        std::weak_ptr<ControlInputHandler> control_weak = assembly.control_handler;
        assembly.control_subscription =
            node->create_subscription<arms_ros2_control_msgs::msg::Inputs>(
                "control_input", kControlInputQueueSize,
                [control_weak](const arms_ros2_control_msgs::msg::Inputs::ConstSharedPtr msg)
                {
                    if (auto handler = control_weak.lock())
                    {
                        handler->processControlInput(msg);
                    }
                });

        if (!params.vr.enable_vr)
        {
            return assembly;
        }

        assembly.vr_handler = std::make_shared<VrTeleopHandler>(
            node, assembly.target_manager.get(), params.manager.hand_controllers,
            params.vr.thumbstick_linear_scale, params.vr.thumbstick_angular_scale,
            params.vr.pose_scale, params.vr.vr_follow_frame,
            params.vr.absolute_options);
        // 注册实测位姿转发回调（注册时会立即回放最近一帧）。
        std::weak_ptr<VrTeleopHandler> vr_weak = assembly.vr_handler;
        assembly.target_manager->setCurrentPoseCallback(
            "left",
            [vr_weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
            {
                if (auto vr = vr_weak.lock())
                {
                    vr->onMeasuredArm(vr::Side::Left, *msg);
                }
            });
        if (params.manager.dual_arm_mode)
        {
            assembly.target_manager->setCurrentPoseCallback(
                "right",
                [vr_weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
                {
                    if (auto vr = vr_weak.lock())
                    {
                        vr->onMeasuredArm(vr::Side::Right, *msg);
                    }
                });
        }
        // 胸部实测位姿用于全身跟踪接管渐入的初始锚点。
        assembly.target_manager->setCurrentPoseCallback(
            "body",
            [vr_weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
            {
                if (auto vr = vr_weak.lock())
                {
                    vr->onMeasuredBody(*msg);
                }
            });

        return assembly;
    }
} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arms_target_manager_node");

    try
    {
        const NodeParams params = loadNodeParams(node);
        logNodeParams(node, params);

        const TargetPublishers publishers =
            createTargetPublishers(node, params.manager.dual_arm_mode);

        Assembly assembly = buildAssembly(node, params, publishers);

        std::string hands;
        for (size_t i = 0; i < params.manager.hand_controllers.size(); ++i)
        {
            if (i > 0)
            {
                hands += ", ";
            }
            hands += params.manager.hand_controllers[i];
        }
        RCLCPP_INFO(
            node->get_logger(),
            params.vr.enable_vr
                ? "Ready: %s base=%s marker=%s body=%s hands=%s linear=%.3f angular=%.3f markers=%s vr=true ref=%s follow=%s"
                : "Ready: %s base=%s marker=%s body=%s hands=%s linear=%.3f angular=%.3f markers=%s vr=false",
            params.manager.dual_arm_mode ? "dual_arm" : "single_arm",
            params.manager.control_base_frame.c_str(),
            params.manager.marker_fixed_frame.c_str(),
            params.manager.body_controller_name.c_str(),
            hands.empty() ? "none" : hands.c_str(),
            params.manager.linear_scale,
            params.manager.angular_scale,
            params.enable_movej_cartesian_markers ? "OCS2+MOVEJ" : "OCS2",
            params.vr.enable_vr ? params.vr.reference_link.c_str() : "",
            params.vr.enable_vr ? params.vr.vr_follow_frame.c_str() : "");

        rclcpp::spin(node);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(node->get_logger(), "Exception in ArmsTargetManager: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
