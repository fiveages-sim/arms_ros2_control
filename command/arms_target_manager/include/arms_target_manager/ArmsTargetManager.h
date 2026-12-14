// 交互 marker 显示策略、反馈调度与状态汇总门面。
#pragma once

#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <array>
#include <chrono>
#include <functional>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <std_msgs/msg/int32.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>
#include <nav_msgs/msg/path.hpp>
#include "arms_target_manager/marker/MarkerScene.h"
#include "arms_target_manager/core/StateTopics.h"
#include "arms_target_manager/core/TargetRouter.h"

namespace arms_ros2_control::command
{
    class ArmsTargetManager
    {
    public:
        ArmsTargetManager(
            rclcpp::Node::SharedPtr node,
            bool dualArmMode = false,
            std::string frameId = "world",
            std::string markerFixedFrame = "base_footprint",
            double publishRate = 20.0,
            const std::vector<int32_t>& disableAutoUpdateStates =
#ifdef HAS_LINA_PLANNING
                {3, 4},
#else
                {3},
#endif
            double markerUpdateInterval = 0.05);

        ~ArmsTargetManager() = default;

        void initialize(
            rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub_left_target,
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_left_target_stamped,
            rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub_right_target = nullptr,
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_right_target_stamped = nullptr);

        bool updateBodyMarkerPoseIncremental(
            const std::array<double, 3>& positionDelta,
            const std::array<double, 3>& rpyDelta);

        /** 设置身体 marker 绝对目标位姿（全身遥操骨架驱动用）。 */
        bool setBodyMarkerPose(const geometry_msgs::msg::Pose& pose);

        /** 设置底盘 marker 绝对目标位姿（marker 固定系，需处于 BASE_TRACKING）。 */
        bool setBaseMarkerPose(const geometry_msgs::msg::Pose& pose);

        /** 把所有可测通道的期望位姿与显示对齐到实测位姿。 */
        int resetTargetsToMeasured();

        void togglePublishMode();

        MarkerState getCurrentMode() const;
        const std::string& getMarkerFixedFrame() const { return marker_fixed_frame_; }
        const std::string& getControlBaseFrame() const { return control_base_frame_; }

        [[nodiscard]] TargetRouter* router() const { return router_.get(); }

        [[nodiscard]] bool canAcceptSpeedCommand(bool is_left) const;

        void sendTargetPose(MarkerId id);

        void sendDualArmTargetPose();

        void sendBodyTargetPose();

        bool isStateDisabled(int32_t state) const;

        bool shouldShowLeftArmMarker() const;
        bool shouldShowRightArmMarker() const;
        bool shouldShowBodyMarker() const;

        bool isBaseTracking() const;
        bool shouldShowBaseMarker() const;
        bool shouldShowWbcHeadMarker() const;
        bool shouldShowHeadMarker() const;
        void setHeadVrActive(bool active);

        /** 标记 VR 绝对映射是否正在驱动该臂（用于阻塞同侧摇杆/键盘速度流）。 */
        void setArmVrActive(bool is_left, bool active);

        [[nodiscard]] FsmState fsmState() const { return fsm_state_; }

        void updateControllerState();

        /** 注册实测位姿转发回调（armType: "left" / "right" / "body"）。 */
        void setCurrentPoseCallback(
            const std::string& armType,
            std::function<void(const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)> callback);


    private:
        void handleMarkerFeedback(
            const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);

        void createPublishersAndSubscribers();

        void onFsmState(int32_t code);

        void applyFsmState(FsmState state);

        [[nodiscard]] bool isBimanualCoupled() const;

        [[nodiscard]] bool shouldStreamPoseCommands() const;

        [[nodiscard]] MarkerScene::Snapshot markerSnapshot() const;

        void refreshArmMarkersFromLatestCurrentTargets();

        rclcpp::Node::SharedPtr node_;

        std::unique_ptr<MarkerScene> scene_;

        /** 实测位姿槽位，用于统一订阅、缓存与外部转发。 */
        enum class MeasuredSlot : std::size_t
        {
            ArmLeft = 0,
            ArmRight,
            Body,
            Head,
            Count,
        };
        static constexpr std::size_t kMeasuredSlotCount =
            static_cast<std::size_t>(MeasuredSlot::Count);

        void subscribeMeasured(MeasuredSlot slot, const std::string& topic);

        std::array<std::optional<geometry_msgs::msg::PoseStamped>, kMeasuredSlotCount>
            measured_{};

        std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr,
                   kMeasuredSlotCount>
            measured_subscriptions_{};

        std::array<std::function<void(
                       const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)>,
                   kMeasuredSlotCount>
            measured_forward_{};

        std::unique_ptr<TargetRouter> router_;

        std::shared_ptr<interactive_markers::MenuHandler> left_menu_handler_;
        std::shared_ptr<interactive_markers::MenuHandler> right_menu_handler_;
        std::shared_ptr<interactive_markers::MenuHandler> head_menu_handler_;
        std::shared_ptr<interactive_markers::MenuHandler> body_menu_handler_;
        std::shared_ptr<interactive_markers::MenuHandler> base_menu_handler_;

        interactive_markers::MenuHandler::EntryHandle left_send_handle_{};
        interactive_markers::MenuHandler::EntryHandle left_toggle_handle_{};
        interactive_markers::MenuHandler::EntryHandle left_both_handle_{};
        interactive_markers::MenuHandler::EntryHandle right_send_handle_{};
        interactive_markers::MenuHandler::EntryHandle right_toggle_handle_{};
        interactive_markers::MenuHandler::EntryHandle right_both_handle_{};
        interactive_markers::MenuHandler::EntryHandle head_send_handle_{};
        interactive_markers::MenuHandler::EntryHandle head_toggle_handle_{};
        interactive_markers::MenuHandler::EntryHandle body_send_handle_{};
        interactive_markers::MenuHandler::EntryHandle body_toggle_handle_{};
        interactive_markers::MenuHandler::EntryHandle base_send_handle_{};
        interactive_markers::MenuHandler::EntryHandle base_toggle_handle_{};

        bool dual_arm_mode_;
        std::string control_base_frame_;
        std::string marker_fixed_frame_;
        std::string body_controller_name_{"body_joint_controller"};
        double publish_rate_;

        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        // Relative tf/tf_static subs (not TransformListener): Isaac dual robots
        // publish /<ns>/tf; absolute /tf is empty under multi-robot namespaces.
        rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
        rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;

        std::vector<int32_t> disable_auto_update_states_;

        // 仅订阅控制器发布的 fsm_state。
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_state_sub_;
        FsmState fsm_state_{FsmState::Hold};
        bool has_fsm_state_{false};

        // 优先使用全身控制器 current_state，无发布者时回退到分体控制器。
        using ControllerState = arms_ros2_control_msgs::msg::WbcCurrentState;
        rclcpp::Subscription<ControllerState>::SharedPtr wbc_state_sub_;
        rclcpp::Subscription<ControllerState>::SharedPtr split_state_sub_;
        ControllerState::ConstSharedPtr wbc_state_;
        ControllerState::ConstSharedPtr split_state_;
        ControllerState::ConstSharedPtr applied_controller_state_;

        int left_arm_state_{1};
        int right_arm_state_{1};
        int bimanual_state_{0};
        int body_state_{0};
        int head_state_{0};
        int base_state_{
            arms_ros2_control_msgs::msg::WbcCurrentState::BASE_LOCKED};
        bool head_vr_active_{false};
        bool left_arm_vr_active_{false};
        bool right_arm_vr_active_{false};

        double marker_update_interval_;
    };
} // namespace arms_ros2_control::command
