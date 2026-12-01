//
// MeasuredPoseBridge 实现。
//
// 关键点：
//   * 晚注册的消费者会立刻拿到最近一帧缓存（否则要等到下一帧才有显示）；
//   * 分发时不做任何过滤：缓存里是什么就发什么，节流与门控由消费者负责。
//
#include "arms_target_manager/core/MeasuredPoseBridge.h"

#include <utility>

namespace arms_ros2_control::command
{
    MeasuredPoseBridge::MeasuredPoseBridge(rclcpp::Node::SharedPtr node)
        : node_(std::move(node))
    {
    }

    void MeasuredPoseBridge::subscribe(
        MeasuredSource source, const std::string& topic)
    {
        const std::size_t index = measuredIndex(source);
        if (index >= kMeasuredSourceCount || subscriptions_[index] || topic.empty())
        {
            return;
        }

        subscriptions_[index] =
            node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                topic, 10,
                [this, source](
                    const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
                {
                    onMessage(source, msg);
                });

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 实测位姿订阅：%s（来源 #%zu）",
                    topic.c_str(), index);
    }

    void MeasuredPoseBridge::addCallback(
        MeasuredSource source, Callback callback)
    {
        const std::size_t index = measuredIndex(source);
        if (index >= kMeasuredSourceCount || !callback)
        {
            return;
        }

        callbacks_[index].push_back(std::move(callback));
        if (latest_[index])
        {
            // 晚注册：立刻补一帧，避免消费者等到下一次更新才有数据。
            callbacks_[index].back()(
                std::make_shared<geometry_msgs::msg::PoseStamped>(*latest_[index]));
        }
    }

    void MeasuredPoseBridge::onMessage(
        MeasuredSource source,
        const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
    {
        if (!msg)
        {
            return;
        }
        const std::size_t index = measuredIndex(source);
        if (index >= kMeasuredSourceCount)
        {
            return;
        }

        latest_[index] = *msg;
        for (const auto& callback : callbacks_[index])
        {
            if (callback)
            {
                callback(msg);
            }
        }
    }

} // namespace arms_ros2_control::command
