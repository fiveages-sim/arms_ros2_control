//
// TargetRouter 实现：换算 → 仲裁 → 发送 → 显示。
//
// 关键点：
//   * submit() 的顺序不可颠倒：先换算到控制系数值，再查合法性，
//     再申请控制权，最后才发布或只写预览；
//   * 100 ms 定时器只负责回收过期控制权，不打印状态日志；
//     需要状态时调用 status() 取快照；
//   * dual 聚合只在这里做，别处不要再拼 Path。
//
// 注意：
//   这里只应出现“通用规则”，任何与 VR / 全身模式相关的判断都不该写进来。
//
#include "arms_target_manager/core/TargetRouter.h"

#include <algorithm>
#include <utility>

#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace arms_ros2_control::command
{
    namespace
    {
        constexpr std::array<const char*, static_cast<size_t>(Channel::Count)> kTopics{
            "left_current_target", "right_current_target",
            "head_current_target", "body_current_target", "base_current_target"};
    } // namespace

    /**
     * @brief 构造路由：只存配置，不建任何 ROS 资源（由 start() 负责）。
     */
    TargetRouter::TargetRouter(
        rclcpp::Node::SharedPtr node,
        std::shared_ptr<tf2_ros::Buffer> tf_buffer,
        Config config)
        : node_(std::move(node))
          , tf_buffer_(std::move(tf_buffer))
          , config_(std::move(config))
          , channels_{
                ChannelState{config_, Channel::ArmLeft},
                ChannelState{config_, Channel::ArmRight},
                ChannelState{config_, Channel::Head},
                ChannelState{config_, Channel::Body},
                ChannelState{config_, Channel::Base}}
    {
    }

    void TargetRouter::start(
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_target,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_stamped,
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_target,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_stamped)
    {
        auto transform = [this](const geometry_msgs::msg::Pose& pose,
                                const std::string& from,
                                const std::string& to,
                                geometry_msgs::msg::Pose& out)
        {
            return transformBetween(pose, from, to, out);
        };

        state(Channel::ArmLeft).sink.bind(
            std::move(left_target), std::move(left_stamped), transform, node_.get());
        state(Channel::ArmRight).sink.bind(
            std::move(right_target), std::move(right_stamped), transform, node_.get());

        auto& head = state(Channel::Head);
        head.sink.bind(
            node_->create_publisher<geometry_msgs::msg::Pose>("head_target", 10),
            node_->create_publisher<geometry_msgs::msg::PoseStamped>("head_target/stamped", 10),
            transform, node_.get());

        auto& body = state(Channel::Body);
        body.sink.bind(
            node_->create_publisher<geometry_msgs::msg::Pose>("body_target", 10),
            node_->create_publisher<geometry_msgs::msg::PoseStamped>("body_target/stamped", 10),
            transform, node_.get());

        auto& base = state(Channel::Base);
        base.sink.bind(
            node_->create_publisher<geometry_msgs::msg::Pose>("base_target", 10),
            node_->create_publisher<geometry_msgs::msg::PoseStamped>("base_target/stamped", 10),
            transform, node_.get());

        if (config_.dual_arm)
        {
            dual_publisher_ =
                node_->create_publisher<nav_msgs::msg::Path>("dual_target/stamped", 1);
        }

        for (size_t i = 0; i < kTopics.size(); ++i)
        {
            const auto channel = static_cast<Channel>(i);
            node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                kTopics[i], 10,
                [this, channel](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
                {
                    if (msg)
                    {
                        onReportedTarget(channel, *msg);
                    }
                });
        }

        // 只负责清理过期控制权，不再打印状态日志。
        expiry_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]()
            {
                expireArbiters(std::chrono::steady_clock::now());
            });

        RCLCPP_INFO(
            node_->get_logger(),
            "🎯 TargetRouter 已启动：control=%s, marker=%s, dual_arm=%s",
            config_.control_frame.c_str(), config_.marker_frame.c_str(),
            config_.dual_arm ? "true" : "false");
    }

    /**
     * @brief 提交一个目标意图
     *
     * 顺序不可颠倒：先换算到控制系数值，再查合法性，再申请控制权，
     * 最后才发布/预览。控制权申请失败时只累加拒绝计数并返回原因。
     */
    Verdict TargetRouter::submit(const Intent& intent)
    {
        auto& st = state(intent.channel);
        if (!st.sink.hasPublisher())
        {
            st.rejected++;
            st.last_reason = "no_publisher";
            return {false, VerdictCode::NoPublisher, st.last_reason};
        }

        geometry_msgs::msg::Pose requested;
        requested.position.x = intent.position.x();
        requested.position.y = intent.position.y();
        requested.position.z = intent.position.z();
        requested.orientation.x = intent.orientation.x();
        requested.orientation.y = intent.orientation.y();
        requested.orientation.z = intent.orientation.z();
        requested.orientation.w = intent.orientation.w();

        geometry_msgs::msg::Pose pose;
        if (!transformBetween(requested, intent.frame, config_.control_frame, pose))
        {
            st.rejected++;
            st.last_reason = "no_tf";
            return {false, VerdictCode::NoTransform, st.last_reason};
        }
        if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
            !std::isfinite(pose.position.z) || !std::isfinite(pose.orientation.w))
        {
            st.rejected++;
            st.last_reason = "invalid_pose";
            return {false, VerdictCode::InvalidPose, st.last_reason};
        }

        const auto now = std::chrono::steady_clock::now();
        const auto lease = intent.lease.count() > 0 ? intent.lease : kLease;
        const SourceId previous_owner = currentOwner(intent.channel);

        const Verdict claimed =
            claim(intent.channel, intent.source, intent.priority, lease, now);
        if (!claimed.accepted)
        {
            st.rejected++;
            st.last_reason = claimed.reason;
            return claimed;
        }

        if (previous_owner != intent.source && intent.source != SourceId::Rviz)
        {
            // 自动控制重新接管：从最后一次实际发出的位置平滑过渡。
            st.sink.startHandover(kHandoverRamp);
        }

        st.sink.recordCommand(pose);

        if (intent.source == SourceId::Rviz)
        {
            st.sink.holdEcho(kEchoHoldAfterManual);
        }

        if (!intent.publish)
        {
            st.accepted++;
            st.last_reason = "preview";
            return {true, VerdictCode::Preview, st.last_reason};
        }

        PoseTargetSink::Options options;
        // 单次（stamped）发送只经由 publishNow()，submit() 恒走连续目标。
        options.stamped = false;
        options.manual = intent.source == SourceId::Rviz;
        options.handover = kHandoverRamp;
        options.echo_hold = kEchoHoldAfterManual;

        if (!st.sink.publish(pose, options))
        {
            st.rejected++;
            st.last_reason = "publish_failed";
            return {false, VerdictCode::PublishFailed, st.last_reason};
        }

        st.accepted++;
        st.last_reason = "ok";
        return {true, VerdictCode::Ok, st.last_reason};
    }

    void TargetRouter::release(Channel channel, SourceId source)
    {
        const bool was_owner = currentOwner(channel) == source;
        if (was_owner)
        {
            arbiter(channel).owner = SourceId::None;
            arbiter(channel).until = std::chrono::steady_clock::time_point{};
        }
        if (was_owner)
        {
            // 显式交还后不再保留这条来源的旧目标，避免菜单发到过期值。
            state(channel).sink.invalidate();
        }
    }


    void TargetRouter::setBlocked(Channel channel, SourceId source, bool blocked)
    {
        auto& a = arbiter(channel);
        const std::uint8_t mask = static_cast<std::uint8_t>(1u << static_cast<std::uint8_t>(source));
        if (blocked)
        {
            a.blocked_mask |= mask;
            // 屏蔽掉当前持有者时同时收回控制权，否则它还能继续写。
            if (a.owner == source)
            {
                a.owner = SourceId::None;
                a.until = std::chrono::steady_clock::time_point{};
            }
        }
        else
        {
            a.blocked_mask &= static_cast<std::uint8_t>(~mask);
        }
    }


    bool TargetRouter::canWrite(Channel channel, SourceId source) const
    {
const auto now = std::chrono::steady_clock::now();
        if (blocked(channel, source))
        {
            return false;
        }
        const auto& a = arbiter(channel);
        if (a.owner == SourceId::None || now >= a.until)
        {
            return true;
        }
        return a.owner == source;
    }

    /**
     * @brief 申请（或续期）某通道的控制权
     *
     * 同级已被别人占着时返回 Busy；对方优先级更高时返回 LowerPriority
     * （对方是手动拖动时额外区分为 ManualOverride，便于上层提示）。
     */
    Verdict TargetRouter::claim(Channel channel, SourceId source, Priority priority,
                                std::chrono::milliseconds lease,
                                std::chrono::steady_clock::time_point now)
    {
        if (source == SourceId::None)
        {
            return {false, VerdictCode::NoSource, "no_source"};
        }
        if (blocked(channel, source))
        {
            return {false, VerdictCode::Blocked, "blocked"};
        }

        auto& a = arbiter(channel);
        if (a.owner != SourceId::None && now >= a.until)
        {
            // 只清持有信息，不动屏蔽掩码。
            a.owner = SourceId::None;
            a.until = std::chrono::steady_clock::time_point{};
        }

        if (a.owner != SourceId::None && a.owner != source)
        {
            const auto incoming = static_cast<std::uint8_t>(priority);
            const auto current = static_cast<std::uint8_t>(a.priority);
            if (incoming < current)
            {
                const bool manual = current == static_cast<std::uint8_t>(Priority::High);
                return {false,
                        manual ? VerdictCode::ManualOverride : VerdictCode::LowerPriority,
                        manual ? "manual_override" : "lower_priority"};
            }
            if (incoming == current)
            {
                return {false, VerdictCode::Busy, "busy"};
            }
        }

        a.owner = source;
        a.priority = priority;
        a.until = now + lease;
        return {true, VerdictCode::Ok, "ok"};
    }

    bool TargetRouter::blocked(Channel channel, SourceId source) const
    {
        const std::uint8_t mask =
            static_cast<std::uint8_t>(1u << static_cast<std::uint8_t>(source));
        return (arbiter(channel).blocked_mask & mask) != 0;
    }

    SourceId TargetRouter::currentOwner(Channel channel) const
    {
        return arbiter(channel).owner;
    }

    bool TargetRouter::expireArbiters(std::chrono::steady_clock::time_point now)
    {
        bool changed = false;
        for (auto& a : arbiters_)
        {
            if (a.owner != SourceId::None && now >= a.until)
            {
                a.owner = SourceId::None;
                a.until = std::chrono::steady_clock::time_point{};
                changed = true;
            }
        }
        return changed;
    }

    /**
     * @brief 把最近缓存的目标立即发一次（菜单“发送目标”走这里）
     */
    bool TargetRouter::publishNow(Channel channel, bool stamped)
    {
        auto& st = state(channel);
        PoseTargetSink::Options options;
        options.stamped = stamped;
        options.echo_hold = kEchoHoldAfterManual;
        if (!st.sink.republish(options))
        {
            return false;
        }
        if (currentOwner(channel) == SourceId::Rviz)
        {
            st.sink.holdEcho(kEchoHoldAfterManual);
        }
        return true;
    }

    /**
     * @brief 用实测位姿重置某通道的命令与发布缓存
     *
     * 先把实测位姿换算到控制系（与 submit 使用同一套换算），再交给 sink 重置。
     * 失败时保持原状：宁可继续用旧目标，也不要把不可信位姿写进缓存。
     */
    bool TargetRouter::resetChannelToMeasured(
        Channel channel, const geometry_msgs::msg::PoseStamped& measured)
    {
        auto& st = state(channel);
        if (!st.sink.hasPublisher() || measured.header.frame_id.empty())
        {
            return false;
        }
        geometry_msgs::msg::Pose pose;
        if (!transformBetween(measured.pose, measured.header.frame_id,
                              config_.control_frame, pose))
        {
            return false;
        }
        st.sink.resetToPose(pose);
        return true;
    }

    /**
     * @brief 双臂合成一条 Path 下发
     *
     * 左右臂任一目标缺失时直接失败；include_body 为真时把胸部目标一并写进去。
     */
    bool TargetRouter::publishDual(bool include_body)
    {
        if (!dual_publisher_)
        {
            return false;
        }
        const auto& left = state(Channel::ArmLeft).sink.lastPublished();
        const auto& right = state(Channel::ArmRight).sink.lastPublished();
        if (!left || !right)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "双臂目标尚未生成，忽略 dual_target 发送");
            return false;
        }

        nav_msgs::msg::Path path;
        path.header.stamp = node_->now();
        path.header.frame_id = config_.control_frame;

        geometry_msgs::msg::PoseStamped item;
        item.header = path.header;
        item.pose = *left;
        path.poses.push_back(item);
        item.pose = *right;
        path.poses.push_back(item);

        if (include_body)
        {
            const auto& body = state(Channel::Body).sink.lastPublished();
            if (body)
            {
                item.pose = *body;
                path.poses.push_back(item);
            }
        }

        dual_publisher_->publish(path);
        return true;
    }

    void TargetRouter::setView(Channel channel, PoseTargetSink::ViewFn view)
    {
        state(channel).sink.setView(std::move(view));
    }


    bool TargetRouter::refreshViewFromLastCommand(Channel channel)
    {
        return state(channel).sink.refreshViewFromLastCommand();
    }

    void TargetRouter::clearEchoHold(Channel channel)
    {
        state(channel).sink.clearEchoHold();
    }

    void TargetRouter::invalidate()
    {
        for (auto& st : channels_)
        {
            st.sink.invalidate();
        }
    }




    bool TargetRouter::hasPublisher(Channel channel) const
    {
        return state(channel).sink.hasPublisher();
    }

    /**
     * @brief 两个坐标系之间的位姿换算
     * @return TF 不可用时返回 false 并打一条限频 WARN，输出保持原值
     */
    bool TargetRouter::transformBetween(
        const geometry_msgs::msg::Pose& pose,
        const std::string& from,
        const std::string& to,
        geometry_msgs::msg::Pose& out) const
    {
        if (from.empty() || to.empty() || from == to)
        {
            out = pose;
            return !from.empty() || !to.empty();
        }
        try
        {
            geometry_msgs::msg::PoseStamped input;
            input.header.frame_id = from;
            input.header.stamp = rclcpp::Time(0);
            input.pose = pose;
            const auto transform =
                tf_buffer_->lookupTransform(to, from, tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped transformed;
            tf2::doTransform(input, transformed, transform);
            out = transformed.pose;
            return true;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "目标坐标变换失败 %s -> %s：%s", from.c_str(), to.c_str(), ex.what());
            return false;
        }
    }

    /**
     * @brief 收到控制器回传的实际目标（控制坐标系）
     */
    void TargetRouter::onReportedTarget(
        Channel channel, const geometry_msgs::msg::PoseStamped& msg)
    {
        state(channel).sink.onReported(msg);
    }

} // namespace arms_ros2_control::command
