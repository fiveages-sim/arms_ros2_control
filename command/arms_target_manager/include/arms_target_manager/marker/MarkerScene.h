//
// MarkerScene.h - RViz 交互 marker 的显示与交互场景。
//
// 角色：
//   托管交互服务器、五个 marker 的可见性与位姿、菜单、刷新节流、实测位姿显示
//   与双臂耦合跟随。五个 marker 的差异全部来自 marker/MarkerSpec.h，本类不按
//   marker 写分支——新增目标只加一行 spec。
//
// 输入：Snapshot（模式、是否可交互、五个 marker 各自是否显示）+ 实测位姿。
// 输出：只改显示；目标提交与控制权仲裁仍由 ArmsTargetManager 与 TargetRouter 负责。
//
// 注意：
//   * 本类不认识 FSM/WBC 语义，也不 include TargetRouter。
//     需要新显示策略时扩 Snapshot 的字段，不要在这里读外部状态。
//   * 空 controls 的 marker 绝不能插入服务器（会让 RViz 崩溃），见 MarkerBuilder。
//
#pragma once

#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/buffer.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>

#include "arms_target_manager/marker/MarkerBuilder.h"
#include "arms_target_manager/marker/MarkerSpec.h"

namespace arms_ros2_control::command
{
    class MarkerScene
    {
    public:
        using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
        using FeedbackPtr = Feedback::ConstSharedPtr;

        /** 一次显示决策。全部字段由调用方算好，本类不推导。 */
        struct Snapshot
        {
            MarkerState mode{MarkerState::SingleShot};
            bool movej{false};      ///< MOVEJ 下隐藏「切换发布模式」菜单项
            bool enable_interaction{false};
            std::array<bool, kMarkerCount> show{}; ///< 按 MarkerId 索引
        };

        /** 组装根注入的回调。 */
        struct Ports
        {
            std::function<Snapshot()> snapshot;             ///< 取当前显示决策
            std::function<void(const FeedbackPtr&)> on_feedback; ///< 拖动/按钮反馈
            std::function<void(MarkerId)> on_send;          ///< 菜单「发送目标」
            std::function<void()> on_toggle_mode;           ///< 菜单切换发布模式
            std::function<void()> on_send_dual;             ///< 菜单「发送双臂」
        };

        /**
         * @brief 构造场景
         * @param node ROS 节点
         * @param tf_buffer TF 缓存（头部/底盘的首次定位）
         * @param fixed_frame marker 固定坐标系（通常是 world）
         * @param dual_arm 双臂模式：false 时右臂 marker 完全不创建
         * @param update_interval 提交节流间隔 [s]
         * @param ports 注入的回调
         */
        MarkerScene(rclcpp::Node::SharedPtr node,
                    std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                    std::string fixed_frame,
                    bool dual_arm,
                    double update_interval,
                    Ports ports);

        MarkerScene(const MarkerScene&) = delete;
        MarkerScene& operator=(const MarkerScene&) = delete;

        /** 读参数、建服务器与定时器、按当前快照插入 marker。只调用一次。 */
        void start();

        /** 按当前快照重建形态、菜单与可见性。 */
        void rebuild();

        [[nodiscard]] MarkerState mode() const { return mode_; }
        void setMode(MarkerState mode) { mode_ = mode; }

        // ---- 位姿 ----

        /** 写入显示位姿；已显示时同步推给服务器。 */
        void setPose(MarkerId id, const geometry_msgs::msg::Pose& pose);
        [[nodiscard]] geometry_msgs::msg::Pose pose(MarkerId id) const;

        // ---- 拖动反馈 ----

        /**
         * @brief 把 RViz 拖动位姿换算到 marker 固定系
         *
         * TF 不可用时返回未换算的原值（并打限频 WARN），不抛异常。
         */
        [[nodiscard]] geometry_msgs::msg::Pose handleFeedback(
            MarkerId id,
            const FeedbackPtr& feedback,
            const std::string& source_frame);

        /** 把任意坐标系下的位姿换算到 marker 固定系。 */
        [[nodiscard]] geometry_msgs::msg::Pose transformToFrame(
            const geometry_msgs::msg::Pose& pose,
            const std::string& source_frame) const;

        // ---- 实测位姿 ----

        void updateArmFromMeasured(
            bool is_left,
            const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
        void updateBodyFromMeasured(
            const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);

        /** 用最近一帧实测位姿刷新双臂显示（不等新帧）。 */
        void refreshArmsFromMeasured();

        // ---- 耦合跟随 ----

        /**
         * @brief 拖动 moved 时让 follower 保持相对位姿
         * @param moved 被拖动的一侧
         * @param old_moved 拖动前的被拖动侧位姿
         * @param old_follower 拖动前的跟随侧位姿
         * @param new_moved 拖动后的被拖动侧位姿
         */
        void followCoupled(MarkerId moved,
                           const geometry_msgs::msg::Pose& old_moved,
                           const geometry_msgs::msg::Pose& old_follower,
                           const geometry_msgs::msg::Pose& new_moved);

        // ---- 查询 ----

        /** 该 marker 是否可能显示（右臂看双臂模式，头部看开关参数）。 */
        [[nodiscard]] bool exists(MarkerId id) const;

        /** 该 marker 当前是否已插入服务器（诊断与测试用）。 */
        [[nodiscard]] bool visible(MarkerId id) const { return entry(id).visible; }

        /** 头部 marker 的开关参数；关闭时整个头部目标不显示。 */
        [[nodiscard]] bool headEnabled() const { return entries_[markerIndex(MarkerId::Head)].enabled; }

        // ---- 附加订阅 ----

        /**
         * @brief 订阅胸部关节目标，变化时刷新双臂显示
         *
         * 胸部控制器在 MOVEJ 类状态下直接驱动关节，双臂 marker 需要跟着走，
         * 否则用户看到的是上一次的末端目标。是否处理由 enabled 谓词决定。
         */
        void watchBodyJointTarget(const std::string& body_controller,
                                  std::function<bool()> enabled);

    private:
        /** 单个 marker 的运行时状态。 */
        struct Entry
        {
            geometry_msgs::msg::Pose pose;
            geometry_msgs::msg::PoseStamped measured; ///< 最近一帧实测（仅手臂使用）
            bool has_measured{false};
            bool visible{false};
            bool enabled{true};  ///< enable_param 的结果；无该参数时为 true
            std::string tf_link; ///< tf_link_param 的结果；空表示不按 TF 定位
            std::chrono::steady_clock::time_point last_measured{}; ///< 实测刷新节流

            std::shared_ptr<interactive_markers::MenuHandler> menu;
            interactive_markers::MenuHandler::EntryHandle send{};
            interactive_markers::MenuHandler::EntryHandle to_continuous{};
            interactive_markers::MenuHandler::EntryHandle to_single{};
            interactive_markers::MenuHandler::EntryHandle dual{};
        };

        // ---- 快照 ----
        [[nodiscard]] Snapshot currentSnapshot() const;
        [[nodiscard]] bool shouldShow(MarkerId id, const Snapshot& snapshot) const;
        [[nodiscard]] bool interactive(MarkerId id, const Snapshot& snapshot) const;

        // ---- 可见性 ----
        void applyVisibility(const Snapshot& snapshot);
        void showEntry(MarkerId id, const Snapshot& snapshot);
        void hideEntry(MarkerId id);

        // ---- 菜单 ----
        void buildMenus();
        void applyMenus(const Snapshot& snapshot);

        // ---- 刷新 ----
        void pushPose(MarkerId id, const geometry_msgs::msg::Pose& pose);
        void commit();
        void tick();
        bool syncFromTf(MarkerId id);
        bool refreshFromMeasured(MarkerId id);

        void onMeasured(MarkerId id,
                        const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);

        [[nodiscard]] Entry& entry(MarkerId id) { return entries_[markerIndex(id)]; }
        [[nodiscard]] const Entry& entry(MarkerId id) const
        {
            return entries_[markerIndex(id)];
        }

        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::string fixed_frame_;
        double update_interval_;
        Ports ports_;

        MarkerBuilder builder_;
        std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
        // 不加 {}：Entry 含 ROS 消息成员，值初始化会走 explicit 构造函数并产生警告；
        // 标量字段都有默认成员初始化器，位姿在构造函数里赋值。
        std::array<Entry, kMarkerCount> entries_;

        MarkerState mode_{MarkerState::SingleShot};
        bool dual_arm_{false};

        rclcpp::Time last_commit_time_;
        rclcpp::TimerBase::SharedPtr timer_;
        bool pending_{false};

        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr body_joint_sub_;
        std::vector<double> last_body_joint_targets_;
    };

} // namespace arms_ros2_control::command
