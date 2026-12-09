//
// VrInput.h - VR 设备输入层：订阅采集、动作路由、夹爪控制。
//
// 角色：
//   DeviceInput  把 teleop/* 全部设备话题收进来，写 InputHub（唯一输入真值），
//                再按需转发给上层；上层只看到值，不看到消息类型。
//   ActionRouter 把「动作」变成一次状态变更。编号→动作的翻译在 vr/Action.h，
//                模式允许性在 VrSession::allows，这里只负责执行。
//   Gripper      夹爪/灵巧手命令出口（比例与开关两种模式 + 接管点逻辑）。
//
// 输入：teleop/{left,right}_ee_pose、head_pose、controller_state、thumbstick_axes、
//       trigger_values、body_*、human_footprint_pose、head_current_pose。
// 输出：InputHub、HandCommandBus（由 Gripper 持有）。
// 注意：这里不做任何模式判断。新增按键 = Action + 模式允许集合 + 本文件一个分支。
//
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

#include "arms_target_manager/core/HandCommandBus.h"
#include "arms_target_manager/core/StateTopics.h"
#include "arms_target_manager/vr/Action.h"
#include "arms_target_manager/vr/InputHub.h"
#include "arms_target_manager/vr/VrMapping.h"
#include "arms_target_manager/vr/VrSession.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command::vr
{
    // =========================================================================
    // DeviceInput
    // =========================================================================

    /**
     * @brief 全部设备话题的唯一订阅点。
     *
     * 订阅先写 InputHub（新鲜度、缺失、能力位的唯一来源），再转发给回调。
     * 上层因此不需要知道“哪个回调先到”，也不需要各自维护超时。
     */
    class DeviceInput
    {
    public:
        struct Callbacks
        {
            std::function<void(Side, const Pose&)> on_hand;
            std::function<void(const Pose&)> on_head;
            std::function<void(int32_t code)> on_button;
            std::function<void(const geometry_msgs::msg::Twist&)> on_sticks;
            std::function<void(double left_pull, double right_pull)> on_triggers;
            std::function<void(const geometry_msgs::msg::PoseStamped&)> on_robot_head;
            std::function<void()> on_spine3;
            std::function<void()> on_body_head;
            std::function<void(Side)> on_body_hand;
            std::function<void()> on_footprint;
        };

        DeviceInput(rclcpp::Node::SharedPtr node,
                    std::string ee_source,
                    Callbacks callbacks);

        /** 建立全部订阅（只调用一次）。 */
        void start();

        [[nodiscard]] InputHub& hub() { return hub_; }
        [[nodiscard]] const InputHub& hub() const { return hub_; }

    private:
        void handleHand(Side side, const geometry_msgs::msg::Pose::SharedPtr& msg);
        void handleHead(const geometry_msgs::msg::Pose::SharedPtr& msg);
        void handleJoint(Joint joint,
                         const geometry_msgs::msg::Pose::SharedPtr& msg);
        void handleSticks(const geometry_msgs::msg::Twist::SharedPtr& msg);
        void handleTriggers(const geometry_msgs::msg::Twist::SharedPtr& msg);
        void handleFootprint(const geometry_msgs::msg::Pose::SharedPtr& msg);

        rclcpp::Node::SharedPtr node_;
        std::string ee_source_;
        Callbacks callbacks_;
        InputHub hub_;

        std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    };

    // =========================================================================
    // Gripper
    // =========================================================================

    /** @brief 夹爪/灵巧手命令出口。 */
    class Gripper
    {
    public:
        Gripper(rclcpp::Node::SharedPtr node,
                const std::vector<std::string>& hand_controllers,
                std::function<bool()> mirror,
                std::function<void(bool left, bool right)> consume_combo = {});

        /** 订阅左右夹爪的目标回传，用于同步开合标志。 */
        void start();

        /** @brief 处理夹爪相关动作（9/10 开关、13/14 模式切换）。 */
        void onAction(Action action, int32_t code);

        /** @brief 处理扳机模拟量（0~1 拉动比例）。 */
        void onTriggerValues(double left_pull, double right_pull);

        /** @brief 填报 HUD 快照里的夹爪模式字段。 */
        void contribute(ModeSnapshot& snapshot) const;

        [[nodiscard]] bool percentMode(Side target) const;

    private:
        void resolveTarget(bool left_trigger, std::string& controller, Side& target) const;
        void publishSwitch(const std::string& controller, bool open);
        void publishPercent(const std::string& controller, double percent);
        void prepareForPercent(Side target);
        void prepareForSwitch(Side target);
        void publishIfPercent(bool left_trigger, double hand_percent);
        void syncState(Side side, int32_t value);

        rclcpp::Node::SharedPtr node_;
        std::function<bool()> mirror_;
        std::function<void(bool, bool)> consume_combo_;
        std::unique_ptr<HandCommandBus> bus_;

        std::string left_controller_;
        std::string right_controller_;

        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr left_state_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr right_state_sub_;

        bool open_[2]{false, false};
        bool percent_mode_[2]{true, true};

        // 比例接管点：armed=false 时先等松手，再等扳机扣回 hold 位置。
        bool armed_[2]{false, false};
        bool saw_release_[2]{false, false};
        double hold_[2]{1.0, 1.0};

        std::array<std::chrono::steady_clock::time_point, 2> last_toggle_{};

        /** 最近一次下发的夹爪位置（0=闭合，1=张开），两种模式共用。 */
        std::map<std::string, double> last_percent_;

        static constexpr auto kModeToggleDebounce = std::chrono::milliseconds(500);
        static constexpr double kPercentDeadband = 0.005;
    };

    // =========================================================================
    // ActionRouter
    // =========================================================================

    /** @brief 动作 → 一次状态变更的分派表。 */
    class ActionRouter
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            VrSession* session{nullptr};
            ChassisTeleop* chassis{nullptr};
            Gripper* gripper{nullptr};
            GripCombo* grips{nullptr};

            /** 当前 FSM 状态（装配根从 fsm_state 转发）。 */
            std::function<FsmState()> fsm_state;
            /** 发一条 fsm_command（装配根持有唯一出口）。 */
            std::function<void(int32_t)> send_fsm_command;
        };

        explicit ActionRouter(Deps deps);

        /**
         * @brief 接入 FSM 的状态读取与命令出口
         *
         * 装配根先建动作路由、后建状态订阅，因此需要这个后置注入点。
         * 未注入时 11/12 会打 WARN 并忽略。
         */
        void bindFsm(std::function<FsmState()> fsm_state,
                     std::function<void(int32_t)> send_fsm_command);

        /**
         * @brief 执行一个已通过允许性检查的动作
         * @param action 动作
         * @param code 原始事件编号（仅日志）
         */
        void dispatch(Action action, int32_t code);

    private:
        void onUpdate();
        void onArm(Side side, int32_t code);
        void onBodyMode(Action action, int32_t code);
        void onFsm(bool forward);
        void onChassis();
        void markCombo(bool left, bool right);

        Deps deps_;
    };

} // namespace arms_ros2_control::command::vr
