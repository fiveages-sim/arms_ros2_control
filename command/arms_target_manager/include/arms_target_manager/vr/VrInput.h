// VR 设备输入订阅、夹爪控制与动作路由。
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

    class Gripper
    {
    public:
        Gripper(rclcpp::Node::SharedPtr node,
                const std::vector<std::string>& hand_controllers,
                std::function<bool()> mirror,
                std::function<void(bool left, bool right)> consume_combo = {});

        void start();

        void onAction(Action action, int32_t code);

        /** 处理扳机模拟量（[0, 1]）。 */
        void onTriggerValues(double left_pull, double right_pull);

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

        // 比例接管点状态：armed=false 时等待松手并扣回 hold 位置后接管。
        bool armed_[2]{false, false};
        bool saw_release_[2]{false, false};
        double hold_[2]{1.0, 1.0};

        std::array<std::chrono::steady_clock::time_point, 2> last_toggle_{};

        /** 最近一次下发的夹爪开度（0=闭合，1=张开）。 */
        std::map<std::string, double> last_percent_;

        static constexpr auto kModeToggleDebounce = std::chrono::milliseconds(500);
        static constexpr double kPercentDeadband = 0.005;
    };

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

            std::function<FsmState()> fsm_state;
            std::function<void(int32_t)> send_fsm_command;
        };

        explicit ActionRouter(Deps deps);

        /** 绑定 FSM 状态查询与命令发送回调。 */
        void bindFsm(std::function<FsmState()> fsm_state,
                     std::function<void(int32_t)> send_fsm_command);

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
