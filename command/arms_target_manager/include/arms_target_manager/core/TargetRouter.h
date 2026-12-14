//
// TargetRouter - 目标汇聚与调度。
//
// 所有输入源（VR、RViz 拖拽、摇杆/键盘、程序调用）都只提交 Intent，
// 由这里决定“谁可以写”“写到哪里”“什么时候显示”。
//
// 内部由两块拼成，各自只有一件事：
//   ChannelArbiter    谁在写、还能写多久（本文件内的一个结构体）
//   PoseTargetSink    怎么发、怎么显示、怎么平滑
//   本类              把两者串起来，并处理双臂合成与状态报告
//
#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "arms_target_manager/core/PoseTargetSink.h"
#include "arms_target_manager/core/TeleopTypes.h"

namespace arms_ros2_control::command
{
    class TargetRouter
    {
    public:
        /** 路由配置：目标坐标系、marker 坐标系、是否双臂、发布频率。 */
        struct Config
        {
            std::string control_frame{"world"};
            std::string marker_frame{"base_link"};
            bool dual_arm{false};
            double publish_rate{20.0};
        };

        TargetRouter(rclcpp::Node::SharedPtr node,
                     std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                     Config config);

        /** 初始化发布器、回显订阅与控制权到期定时器。 */
        void start(rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_target,
                   rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_stamped,
                   rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_target,
                   rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_stamped);

        /** 提交目标意图（换算 -> 校验 -> 仲裁 -> 发布/预览）。 */
        Verdict submit(const Intent& intent);

        /** 主动交还通道控制权（非当前持有者时忽略）。 */
        void release(Channel channel, SourceId source);

        /** 屏蔽或解除屏蔽来源对通道的写入。 */
        void setBlocked(Channel channel, SourceId source, bool blocked);
        [[nodiscard]] bool canWrite(Channel channel, SourceId source) const;

        /** 立即发送最近缓存的目标（stamped=true 发送带时间戳话题）。 */
        bool publishNow(Channel channel, bool stamped);

        /** 用实测位姿重置通道的命令与发布缓存。 */
        bool resetChannelToMeasured(Channel channel,
                                    const geometry_msgs::msg::PoseStamped& measured);

        /** 用指定坐标系下的位姿重置通道的命令与发布缓存。 */
        bool resetChannelToPose(Channel channel,
                                const geometry_msgs::msg::Pose& pose,
                                const std::string& frame);

        /** 用最近收到的控制器回传目标同步通道命令缓存与视图。 */
        bool syncFromReported(Channel channel);

        /** 获取通道当前待发位姿并换算到目标坐标系。 */
        [[nodiscard]] std::optional<geometry_msgs::msg::Pose> stagedPoseInFrame(
            Channel channel, const std::string& target_frame) const;

        /** 控制回传的 *_current_target 是否实时刷新视图。 */
        void setEchoToView(bool enabled) { echo_to_view_ = enabled; }
        [[nodiscard]] bool echoToView() const { return echo_to_view_; }

        /** 合成双臂（可选含胸部）Path 并发布。 */
        bool publishDual(bool include_body);

        void setView(Channel channel, PoseTargetSink::ViewFn view);

        bool refreshViewFromLastCommand(Channel channel);
        void clearEchoHold(Channel channel);

        /** 清空所有通道缓存。 */
        void invalidate();

        [[nodiscard]] bool hasPublisher(Channel channel) const;

        [[nodiscard]] const std::string& controlFrame() const { return config_.control_frame; }
        [[nodiscard]] const std::string& markerFrame() const { return config_.marker_frame; }

    private:
        static constexpr std::chrono::milliseconds kLease{500};
        static constexpr std::chrono::milliseconds kEchoHoldAfterManual{1000};
        static constexpr std::chrono::milliseconds kHandoverRamp{400};

        struct ChannelState
        {
            PoseTargetSink sink;
            std::uint64_t accepted{0};
            std::uint64_t rejected{0};
            const char* last_reason{"ok"};

            ChannelState(const Config& config, Channel channel)
                : sink(config.control_frame, config.marker_frame)
            {
                (void)channel;
            }
        };

        ChannelState& state(Channel channel) { return channels_[static_cast<size_t>(channel)]; }
        const ChannelState& state(Channel channel) const
        {
            return channels_[static_cast<size_t>(channel)];
        }

        struct Arbiter
        {
            SourceId owner{SourceId::None};
            Priority priority{Priority::Normal};
            std::chrono::steady_clock::time_point until{};
            /** 按 SourceId 值移位的屏蔽位掩码。 */
            std::uint8_t blocked_mask{0};
        };

        Arbiter& arbiter(Channel channel)
        {
            return arbiters_[static_cast<size_t>(channel)];
        }
        const Arbiter& arbiter(Channel channel) const
        {
            return arbiters_[static_cast<size_t>(channel)];
        }

        Verdict claim(Channel channel, SourceId source, Priority priority,
                      std::chrono::milliseconds lease,
                      std::chrono::steady_clock::time_point now);

        [[nodiscard]] bool blocked(Channel channel, SourceId source) const;

        /** 返回当前持有者（租约到期后在 expireArbiters 清理前仍保留旧值，用于判断是否发生交接）。 */
        [[nodiscard]] SourceId currentOwner(Channel channel) const;

        bool expireArbiters(std::chrono::steady_clock::time_point now);

        bool transformBetween(const geometry_msgs::msg::Pose& pose,
                              const std::string& from,
                              const std::string& to,
                              geometry_msgs::msg::Pose& out) const;
        void onReportedTarget(Channel channel, const geometry_msgs::msg::PoseStamped& msg);

        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        Config config_;

        std::array<ChannelState, static_cast<size_t>(Channel::Count)> channels_;
        std::array<Arbiter, static_cast<size_t>(Channel::Count)> arbiters_;

        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr dual_publisher_;
        std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr,
                   static_cast<size_t>(Channel::Count)>
            reported_subs_{};
        bool echo_to_view_{true};
        rclcpp::TimerBase::SharedPtr expiry_timer_;
    };

} // namespace arms_ros2_control::command
