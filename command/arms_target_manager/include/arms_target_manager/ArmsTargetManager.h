//
// ArmsTargetManager - 节点门面。
//
// 负责三件事，别的都不做：
//   ① 维护 RViz 交互 marker 的显示策略（实际服务器/菜单/节流在 marker/MarkerScene）；
//   ② 把 marker 的拖动、菜单操作翻译成“目标提交”交给 TargetRouter；
//   ③ 汇总 WBC / FSM 状态，回答“这个 marker 现在该不该显示、该不该跟随”。
//
// 目标发布不在这里发生：所有话题都由 core/TargetRouter 统一发，
// marker 只负责显示。改这里时请保持这个边界，否则控制权会再次分裂。
//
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
#include "arms_target_manager/core/FsmClient.h"
#include "arms_target_manager/core/HumanoidModeClient.h"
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

        /**
         * 直接设置身体 marker 的绝对目标位姿（全身遥操骨架驱动用）。
         * 前置条件与 updateBodyMarkerPoseIncremental 相同（身体 marker 存在且可见），
         * 设置后按当前 marker 发布模式（连续/单次）更新可视化与身体目标。
         * @return true 表示已应用；false 表示身体 marker 不可用
         */
        bool setBodyMarkerPose(const geometry_msgs::msg::Pose& pose);

        /**
         * 直接设置底盘 marker 的绝对目标位姿（全身遥操人体 footprint 驱动用）。
         *
         * 前置条件是底盘正在追踪（FSM=OCS2 且 base_state=BASE_TRACKING）且
         * marker 固定系与控制系一致：锁定/随动没有显式位姿目标，锚定也必须建在世界系上。
         * 位姿表达在 marker 固定系，发布 /base_target 时由 TargetRouter 统一换算到
         * control_base_frame。
         * @return true 表示已应用；false 表示底盘当前不接受位姿目标
         */
        bool setBaseMarkerPose(const geometry_msgs::msg::Pose& pose);

        /**
         * @brief 把所有可测通道的期望位姿对齐到机器人当前实测位姿
         *
         * 模式边界（进入 OCS2）调用一次。左右臂 / 胸 / 头的命令缓存、回显抑制与
         * 未完成的交接过渡都会回到实测位姿，因此「发送目标」与「切换到连续发布」
         * 都不会再复活上一轮遗留的拖动预览——RViz 手工操作与 VR 看到的是同一个
         * 期望位姿。
         *
         * 放在门面而不是 `vr/` 或显示层：RViz 拖动与 VR 是两条输入路径，但共享
         * 同一个目标汇聚器，复位只有写在共享层才能两边一致。
         *
         * @return 对齐成功的通道数（0 表示还没有任何实测位姿）
         */
        int resetTargetsToMeasured();

        void togglePublishMode();

        MarkerState getCurrentMode() const;
        /** RViz 交互 marker 的固定坐标系（通常是 world）。 */
        const std::string& getMarkerFixedFrame() const { return marker_fixed_frame_; }
        /** 目标发布的坐标系：下游 WBC 的 base_frame_（移动底盘=world，固定底盘=baseFrame）。 */
        const std::string& getControlBaseFrame() const { return control_base_frame_; }

        /** 目标汇聚器；VR / control_input / 兼容接口都通过它下发目标。 */
        [[nodiscard]] TargetRouter* router() const { return router_.get(); }

        /** 摇杆/键盘的速度流现在能不能写这条手臂（被 VR 或手动拖动占用时返回 false）。 */
        [[nodiscard]] bool canAcceptSpeedCommand(bool is_left) const;

        void sendTargetPose(MarkerId id);

        void sendDualArmTargetPose();

        void sendBodyTargetPose();

        bool isStateDisabled(int32_t state) const;

        bool shouldShowLeftArmMarker() const;
        bool shouldShowRightArmMarker() const;
        bool shouldShowBodyMarker() const;

        /** 底盘是否正在追踪显式位姿目标（FSM=OCS2 且 base_state=BASE_TRACKING）。 */
        bool isBaseTracking() const;
        bool shouldShowBaseMarker() const;
        bool shouldShowWbcHeadMarker() const;
        bool shouldShowHeadMarker() const;
        void setHeadVrActive(bool active);

        /**
         * 「VR 独占臂目标」标志：全身遥操作的绝对映射正在下发某臂目标时置位。
         * 当前唯一消费者是 `ControlInputHandler` 的**手柄/键盘 `control_input`**：
         * 置位期间它不再改写该臂目标（避免 twist 速度流与 VR 绝对映射抢同一目标）。
         * 注意：**RViz 交互 marker 的拖拽/菜单不再门控**——它们是调试通道，
         * 允许随时手工干预（跟踪中拖拽会被 VR 下一帧覆盖）。
         */
        void setArmVrActive(bool is_left, bool active);

        /**
         * 接入 FSM 统一入口。
         *
         * 接入后本类不再自己订阅 fsm_command 也不再推断状态：
         * `current_fsm_state_` / `current_controller_state_` 变成为兼容旧代码保留的
         * 缓存，由 FsmClient 的状态变化回调刷新。
         */
        void attachFsmClient(FsmClient* client);

        /** 当前 FSM 统一入口（未接入时返回 nullptr）。 */
        [[nodiscard]] FsmClient* fsmClient() const { return fsm_; }

        /**
         * 接入 WBC 模式统一入口。
         *
         * 接入后本类不再自己订阅 `<controller>/current_state`，
         * 而是由 HumanoidModeClient 推送；`wbcStateCallback` 的逻辑保持不变。
         */
        void attachHumanoidModeClient(HumanoidModeClient* client);

        void wbcStateCallback(const arms_ros2_control_msgs::msg::WbcCurrentState::SharedPtr msg);

        /**
         * 转发某条通道的实测位姿消息（复用 marker 已有的订阅，不重复建订阅）。
         *
         * @param armType "left" / "right" / "body"
         * @param callback 收到 `*_current_pose` 时被调用
         */
        void setCurrentPoseCallback(
            const std::string& armType,
            std::function<void(const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)> callback);


    private:
        void handleMarkerFeedback(
            const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);

        void createPublishersAndSubscribers();

        /** 把 FSM 状态应用到 marker 形态、菜单和可见性（旧 fsmCommandCallback 的动作）。 */
        void applyFsmState(FsmState state);

        [[nodiscard]] bool isBimanualCoupled() const;

        [[nodiscard]] bool shouldStreamPoseCommands() const;

        /** 把当前策略汇总成一次显示决策。 */
        [[nodiscard]] MarkerScene::Snapshot markerSnapshot() const;

        /** 用控制器回传的目标刷新左右臂 marker。 */
        void refreshArmMarkersFromLatestCurrentTargets();

        rclcpp::Node::SharedPtr node_;

        /** RViz 交互 marker 的显示场景（服务器、marker、菜单与节流）。 */
        std::unique_ptr<MarkerScene> scene_;

        /**
         * 实测位姿槽位。`*_current_pose` 每条话题只在这里订阅一次，
         * 同一帧既刷新显示、又缓存给模式边界，也转发给 VR（见 setCurrentPoseCallback）。
         *
         * 早先这是独立的 MeasuredPoseBridge 类，但它只有本类一个使用者，
         * 而本类又要另存一份缓存用于 resetTargetsToMeasured()，等于同一份数据
         * 存两遍。合进本类后订阅点、缓存与转发都只有一处。
         */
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

        /**
         * @brief 为某个槽位建立订阅
         * @param slot 槽位
         * @param topic 实测位姿话题
         */
        void subscribeMeasured(MeasuredSlot slot, const std::string& topic);

        /** 最近一帧实测位姿，按 MeasuredSlot 索引；未收到时为 nullopt。 */
        std::array<std::optional<geometry_msgs::msg::PoseStamped>, kMeasuredSlotCount>
            measured_{};

        /** 实测位姿的订阅。必须持住，否则 create_subscription 的返回值析构即退订。 */
        std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr,
                   kMeasuredSlotCount>
            measured_subscriptions_{};

        /** 实测位姿的外部转发（VR 用），由 setCurrentPoseCallback 注册。 */
        std::array<std::function<void(
                       const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)>,
                   kMeasuredSlotCount>
            measured_forward_{};

        // 目标汇聚：所有输入源都提交到 router_，由它决定谁在写、写什么、何时显示。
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

        mutable std::mutex state_update_mutex_;
        int32_t current_controller_state_ = 2;
        std::string current_fsm_state_ = "HOLD";
        std::vector<int32_t> disable_auto_update_states_;
        // FSM 统一入口。状态变化由它推送，本类不再自行订阅与推断。
        FsmClient* fsm_{nullptr};
        uint64_t fsm_observer_token_{0};
        // WBC 模式统一入口。状态变化由它推送，本类不再自行订阅。
        HumanoidModeClient* mode_client_{nullptr};
        uint64_t mode_state_observer_token_{0};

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

        /** marker 刷新间隔（仅用于构造显示场景）。 */
        double marker_update_interval_;
    };
} // namespace arms_ros2_control::command
