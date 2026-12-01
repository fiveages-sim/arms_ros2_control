//
// MeasuredPoseBridge.h - 每个实测位姿话题只订阅一次，向多个消费者分发。
//
// 为什么需要它：
//   marker 显示、VR 控制基准、接管渐入都需要 current_pose。各自订阅会让同一话题
//   出现多个订阅者与多份缓存，且谁先到谁后到互不一致。本类把订阅收拢到一处：
//   建一次订阅、缓存最近一帧、按注册顺序把同一帧分发给所有消费者。
//
// 注意：
//   本类只做缓存与分发，不节流、不改位姿、不判断模式；
//   节流由各消费者自己决定（marker 显示约 30 Hz，VR 需要每一帧）。
//   这里的 MeasuredSource 是"位姿从哪来"，与目标通道 Channel（"往哪发"）是
//   两回事，不要互相复用。
//
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace arms_ros2_control::command
{
    /** 实测位姿来源。 */
    enum class MeasuredSource : std::uint8_t
    {
        ArmLeft = 0,
        ArmRight,
        Body,
        Head,
        Count
    };

    inline constexpr std::size_t kMeasuredSourceCount =
        static_cast<std::size_t>(MeasuredSource::Count);

    inline constexpr std::size_t measuredIndex(MeasuredSource source)
    {
        return static_cast<std::size_t>(source);
    }

    class MeasuredPoseBridge
    {
    public:
        using Callback = std::function<void(
            const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)>;

        explicit MeasuredPoseBridge(rclcpp::Node::SharedPtr node);

        /** 为某来源建立订阅；重复调用同一来源不会重复订阅。 */
        void subscribe(MeasuredSource source, const std::string& topic);

        /** 注册消费者；若已有缓存，会立即回调一次。 */
        void addCallback(MeasuredSource source, Callback callback);

    private:
        void onMessage(MeasuredSource source,
                       const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);

        rclcpp::Node::SharedPtr node_;
        std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr,
                   kMeasuredSourceCount>
            subscriptions_{};
        std::array<std::optional<geometry_msgs::msg::PoseStamped>,
                   kMeasuredSourceCount>
            latest_{};
        std::array<std::vector<Callback>, kMeasuredSourceCount> callbacks_{};
    };

} // namespace arms_ros2_control::command
