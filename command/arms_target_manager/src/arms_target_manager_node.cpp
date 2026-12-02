//
// arms_target_manager 节点入口。
//
// 只做装配：装载参数 → 创建目标发布器 → 按固定顺序构造各模块并注入
// FSM / WBC / current_pose 回调 → spin。任何业务判断都不应写在这里。
//
// 参数声明、单位换算与合法性检查在 src/NodeParams.{h,cpp}；
// 头部 marker 参数是例外，仍由 MarkerScene 在构造期声明。
//
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <arms_ros2_control_msgs/msg/inputs.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "NodeParams.h"
#include "arms_target_manager/ArmsTargetManager.h"
#include "arms_target_manager/ControlInputHandler.h"
#include "arms_target_manager/VrTeleopHandler.h"
#include "arms_target_manager/core/FsmClient.h"
#include "arms_target_manager/core/HumanoidModeClient.h"

using namespace arms_ros2_control::command;

namespace
{
    /** 目标类话题的发送队列长度：只关心最新目标。 */
    constexpr int kTargetQueueSize = 1;
    /** 手柄/键盘输入队列长度。 */
    constexpr int kControlInputQueueSize = 10;

    /** 预创建的目标发布器集合，交给 ArmsTargetManager 注入 TargetRouter。 */
    struct TargetPublishers
    {
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_target;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_target_stamped;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_target;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_target_stamped;
    };

    /**
     * @brief 创建目标发布器；单臂模式下不广告右臂话题
     * @param node 节点
     * @param dual_arm 是否双臂
     * @return 发布器集合
     */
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

    /**
     * 装配结构：统一持有全部模块与订阅的所有权。
     * 回调只持有 weak_ptr，模块析构后不会留下悬空引用。
     */
    struct Assembly
    {
        std::shared_ptr<ArmsTargetManager> target_manager;
        std::shared_ptr<ControlInputHandler> control_handler;
        std::shared_ptr<VrTeleopHandler> vr_handler;
        std::shared_ptr<FsmClient> fsm_client;
        std::shared_ptr<HumanoidModeClient> mode_client;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::Inputs>::SharedPtr
            control_subscription;
    };

    /**
     * @brief 按固定顺序装配全部模块
     *
     * 顺序不能随意调整：目标发布器先建、目标管理器先初始化，
     * 之后才注入 FSM / WBC 客户端与实测位姿回调（实测位姿注册时会立即回放一帧）。
     *
     * @param node 节点
     * @param params 入口参数
     * @param publishers 目标发布器
     * @return 装配结果
     */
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

        // FSM 统一入口：一个 fsm_state 订阅 + 一个 fsm_command 发布器。
        assembly.fsm_client = std::make_shared<FsmClient>(
            node, params.manager.fsm_state_topic, params.manager.fsm_command_topic);
        assembly.target_manager->attachFsmClient(assembly.fsm_client.get());

        // WBC 模式统一入口：一个 current_state / capabilities 订阅 + 一个命令发布器。
        assembly.mode_client = std::make_shared<HumanoidModeClient>(
            node, params.manager.wbc_controller_name, params.manager.mode_command_topic);
        assembly.target_manager->attachHumanoidModeClient(assembly.mode_client.get());

        if (!params.vr.enable_vr)
        {
            return assembly;
        }

        assembly.vr_handler = std::make_shared<VrTeleopHandler>(
            node, assembly.target_manager.get(), params.manager.hand_controllers,
            params.vr.thumbstick_linear_scale, params.vr.thumbstick_angular_scale,
            params.vr.pose_scale, params.vr.vr_follow_frame,
            params.vr.absolute_options);
        assembly.vr_handler->attachFsmClient(assembly.fsm_client.get());
        assembly.vr_handler->attachHumanoidModeClient(assembly.mode_client.get());

        // 实测位姿经目标管理器已有的订阅转发给 VR；注册即回放最近一帧。
        // WBC 模式状态由会话直接订阅 HumanoidModeClient，不再经过门面缓存。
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
        // 胸部实测位姿：全身接管渐入以实测位姿为锚点，避免带底盘时从旧目标飞过来。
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

/**
 * @brief 节点入口：装载参数、装配模块并进入 spin
 * @return 0 正常退出；1 启动过程抛异常
 */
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
