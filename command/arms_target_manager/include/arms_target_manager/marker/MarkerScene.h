// RViz 交互 marker 的显示与交互场景管理。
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
            bool base_lateral{true};               ///< 底盘 marker 是否允许横向（y 轴）拖动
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
            std::function<void(MarkerId, const geometry_msgs::msg::Pose&)>
                on_pose_synced;                             ///< 首次显示按 TF/实测同步后回写路由
        };

        MarkerScene(rclcpp::Node::SharedPtr node,
                    std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                    std::string fixed_frame,
                    bool dual_arm,
                    double update_interval,
                    Ports ports);

        MarkerScene(const MarkerScene&) = delete;
        MarkerScene& operator=(const MarkerScene&) = delete;

        void start();

        void rebuild();

        [[nodiscard]] MarkerState mode() const { return mode_; }
        void setMode(MarkerState mode) { mode_ = mode; }

        // ---- 位姿 ----

        /** 写入显示位姿；已显示时同步推给服务器。 */
        void setPose(MarkerId id, const geometry_msgs::msg::Pose& pose);
        [[nodiscard]] geometry_msgs::msg::Pose pose(MarkerId id) const;

        // ---- 拖动反馈 ----

        [[nodiscard]] geometry_msgs::msg::Pose handleFeedback(
            MarkerId id,
            const FeedbackPtr& feedback,
            const std::string& source_frame);

        [[nodiscard]] geometry_msgs::msg::Pose transformToFrame(
            const geometry_msgs::msg::Pose& pose,
            const std::string& source_frame) const;

        void updateArmFromMeasured(
            bool is_left,
            const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
        void updateBodyFromMeasured(
            const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);

        void refreshArmsFromMeasured();

        /** 计算耦合拖动时 follower 保持相对位姿的目标位姿。 */
        [[nodiscard]] static geometry_msgs::msg::Pose computeCoupledPose(
            const geometry_msgs::msg::Pose& old_moved,
            const geometry_msgs::msg::Pose& old_follower,
            const geometry_msgs::msg::Pose& new_moved);

        /** 拖动 moved 时保持 follower 相对位姿同步跟随。 */
        void followCoupled(MarkerId moved,
                           const geometry_msgs::msg::Pose& old_moved,
                           const geometry_msgs::msg::Pose& old_follower,
                           const geometry_msgs::msg::Pose& new_moved);

        [[nodiscard]] bool exists(MarkerId id) const;

        [[nodiscard]] bool visible(MarkerId id) const { return entry(id).visible; }

        [[nodiscard]] bool headEnabled() const { return entries_[markerIndex(MarkerId::Head)].enabled; }

        /** 订阅胸部关节目标，在 enabled 为真且目标变化时刷新双臂。 */
        void watchBodyJointTarget(const std::string& body_controller,
                                  std::function<bool()> enabled,
                                  std::function<void()> on_changed = {});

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
        // 省略 {} 以避免 Entry 内含 ROS 消息成员的 explicit 值初始化告警。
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
