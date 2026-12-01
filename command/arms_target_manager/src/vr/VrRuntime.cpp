//
// VrRuntime.cpp - 台账、基准重建与光学握手的实现。
//
// 注意：本文件里的三段代码互不调用，任何一段都不应该为了另一段而改变语义。
//       Session 是它们唯一的编排者。
//
#include "arms_target_manager/vr/VrRuntime.h"

#include <cmath>
#include <utility>

#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace arms_ros2_control::command::vr
{
    // =========================================================================
    // 纯计算
    // =========================================================================

    namespace math
    {
        Pose applyStickOffset(const Pose& pose,
                              const Eigen::Quaterniond& origin_orientation,
                              const StickOffset& offset)
        {
            Pose out;
            // 偏移是在「进入更新时的手柄朝向」局部系里累积的，先旋到世界系。
            out.position = pose.position + origin_orientation * offset.translation;
            out.orientation = pose.orientation;
            if (std::abs(offset.yaw) > 0.001)
            {
                const Eigen::AngleAxisd yaw(offset.yaw, Eigen::Vector3d::UnitZ());
                out.orientation =
                    (Eigen::Quaterniond(yaw) * pose.orientation).normalized();
            }
            return out;
        }

        void accumulateStick(const Eigen::Vector2d& axes,
                             bool z_yaw,
                             double linear_scale,
                             double angular_scale,
                             StickOffset& offset)
        {
            if (z_yaw)
            {
                offset.translation.z() -= axes.y() * linear_scale;
                offset.yaw -= axes.x() * angular_scale;
                return;
            }
            offset.translation.x() -= axes.y() * linear_scale;
            offset.translation.y() -= axes.x() * linear_scale;
        }

        Pose relativeTarget(const Pose& current,
                            const Pose& vr_origin,
                            const Pose& robot_origin,
                            bool mirror,
                            MirrorProfile profile)
        {
            const Eigen::Vector3d world_delta = current.position - vr_origin.position;
            Eigen::Vector3d local_delta =
                vr_origin.orientation.inverse() * world_delta;
            Eigen::Quaterniond rotation_delta =
                vr_origin.orientation.inverse() * current.orientation;

            if (mirror)
            {
                if (profile == MirrorProfile::A)
                {
                    // 方案 A：前后翻转，姿态翻转 x/z。
                    local_delta.y() = -local_delta.y();
                    rotation_delta.x() = -rotation_delta.x();
                    rotation_delta.z() = -rotation_delta.z();
                }
                else
                {
                    // 方案 B：前后左右翻转，姿态翻转 x/y。
                    local_delta.x() = -local_delta.x();
                    local_delta.y() = -local_delta.y();
                    rotation_delta.x() = -rotation_delta.x();
                    rotation_delta.y() = -rotation_delta.y();
                }
                rotation_delta.normalize();
            }

            Pose out;
            out.position = robot_origin.position + local_delta;
            out.orientation =
                (rotation_delta * robot_origin.orientation).normalized();
            return out;
        }

        double yawOf(const Eigen::Quaterniond& q)
        {
            const Eigen::Matrix3d m = q.normalized().toRotationMatrix();
            return std::atan2(m(1, 0), m(0, 0));
        }
    } // namespace math

    // =========================================================================
    // TargetLedger
    // =========================================================================

    TargetLedger::TargetLedger(int stale_frozen_frames)
        : entries_{Entry(stale_frozen_frames), Entry(stale_frozen_frames)}
    {
    }

    void TargetLedger::record(Side side, const Pose& pose)
    {
        Entry& e = entry(side);
        e.valid = true;
        e.pose = pose.normalized();
        e.stamp = std::chrono::steady_clock::now();
    }

    void TargetLedger::forget(Side side)
    {
        Entry& e = entry(side);
        e.valid = false;
        e.stamp = std::chrono::steady_clock::time_point{};
    }

    void TargetLedger::reset(Side side)
    {
        Entry& e = entry(side);
        e.valid = false;
        e.pose = Pose{};
        e.stamp = std::chrono::steady_clock::time_point{};
        e.catch_up.reset();
    }

    void TargetLedger::resetAll()
    {
        reset(Side::Left);
        reset(Side::Right);
    }

    TargetLedger::Snapshot TargetLedger::last(Side side) const
    {
        const Entry& e = entry(side);
        Snapshot snapshot;
        snapshot.valid = e.valid;
        snapshot.pose = e.pose;
        snapshot.stamp = e.stamp;
        return snapshot;
    }

    Pose TargetLedger::smooth(Side side, const Pose& target)
    {
        Pose out = target;
        entry(side).catch_up.apply(out.position, out.orientation);
        return out;
    }

    void TargetLedger::resetSmoothing(Side side)
    {
        entry(side).catch_up.reset();
    }

    void TargetLedger::resetSmoothing()
    {
        resetSmoothing(Side::Left);
        resetSmoothing(Side::Right);
    }

    void TargetLedger::rearm(Side side, const Pose& anchor)
    {
        // StaleCatchUpFilter 没有“从任意锚点重排”的接口，reset 后下一帧会以
        // 首个输入重新起基准；这里只需保证不会把历史残差摊到新目标上。
        (void)anchor;
        entry(side).catch_up.reset();
    }

    // =========================================================================
    // Rebaser
    // =========================================================================

    Rebaser::Rebaser(Context context)
        : context_(std::move(context))
    {
    }

    bool Rebaser::transform(const char* tag,
                            const Pose& input,
                            const std::string& from,
                            const std::string& to,
                            Pose& output) const
    {
        if (from.empty() || to.empty())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 2000,
                "🕹️ %s 位姿换算跳过：source='%s' target='%s'",
                tag, from.c_str(), to.c_str());
            return false;
        }
        if (!input.finite())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 2000,
                "🕹️ %s 位姿换算跳过：'%s' 里的位姿非法", tag, from.c_str());
            return false;
        }
        if (from == to)
        {
            output = input.normalized();
            return true;
        }

        try
        {
            geometry_msgs::msg::PoseStamped in;
            in.header.frame_id = from;
            in.header.stamp = node()->now();
            in.pose.position.x = input.position.x();
            in.pose.position.y = input.position.y();
            in.pose.position.z = input.position.z();
            in.pose.orientation.x = input.orientation.x();
            in.pose.orientation.y = input.orientation.y();
            in.pose.orientation.z = input.orientation.z();
            in.pose.orientation.w = input.orientation.w();

            const auto tf = context_.tf->lookupTransform(to, from, tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped out;
            tf2::doTransform(in, out, tf);

            Pose result;
            result.position = Eigen::Vector3d(
                out.pose.position.x, out.pose.position.y, out.pose.position.z);
            result.orientation = Eigen::Quaterniond(
                out.pose.orientation.w, out.pose.orientation.x,
                out.pose.orientation.y, out.pose.orientation.z);
            if (!result.finite())
            {
                RCLCPP_WARN_THROTTLE(
                    node()->get_logger(), *node()->get_clock(), 2000,
                    "🕹️ %s 位姿换算结果非法：%s → %s",
                    tag, from.c_str(), to.c_str());
                return false;
            }
            output = result.normalized();
            return true;
        }
        catch (const tf2::TransformException& error)
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 2000,
                "🕹️ %s 位姿换算不可用：%s → %s：%s",
                tag, from.c_str(), to.c_str(), error.what());
            return false;
        }
    }

    bool Rebaser::anchor(Side arm, AnchorSource source)
    {
        ArmState& state = (*context_.arms)[index(arm)];
        state.origin_valid = false;

        if (context_.ee_frame->empty() || !*context_.ee_ready)
        {
            return false;
        }

        const TargetLedger::Snapshot last = context_.ledger->last(arm);
        const bool use_last = (source == AnchorSource::LastCommand) && last.valid;
        if (!use_last && !state.has_measured)
        {
            return false;
        }

        // 锚点来源都在控制器系（台账与实测位姿同系）。
        const Pose& anchor_pose = use_last ? last.pose : state.measured;
        if (!anchor_pose.finite())
        {
            return false;
        }

        // 换算到跟随系后锁存：底盘移动时锚点跟着走，目标不会留在世界系旧位置。
        Pose anchor_follow;
        if (!transform("anchor", anchor_pose, *context_.ee_frame,
                       *context_.follow_frame, anchor_follow))
        {
            return false;
        }

        state.origin = anchor_follow.normalized();
        state.origin_valid = true;
        context_.ledger->resetSmoothing(arm);
        return true;
    }

    bool Rebaser::anchorTarget(Side arm, Pose& output) const
    {
        const ArmState& state = (*context_.arms)[index(arm)];
        if (!state.origin_valid || context_.ee_frame->empty() ||
            context_.follow_frame->empty())
        {
            return false;
        }
        return transform("anchor", state.origin, *context_.follow_frame,
                         *context_.ee_frame, output);
    }

    bool Rebaser::toControlFrame(const char* tag,
                                 const Pose& target_follow,
                                 Pose& output) const
    {
        if (context_.ee_frame->empty() || context_.follow_frame->empty())
        {
            return false;
        }
        return transform(tag, target_follow, *context_.follow_frame,
                         *context_.ee_frame, output);
    }

    // =========================================================================
    // OpticalHandshake
    // =========================================================================

    OpticalHandshake::OpticalHandshake(rclcpp::Node* node, Client client)
        : node_(node)
        , client_(std::move(client))
    {
    }

    void OpticalHandshake::start()
    {
        request_pub_ = node_->create_publisher<std_msgs::msg::Int32>(
            "/teleop/optical_r0_request", 10);
        caps_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/teleop/optical_r0_caps", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Int32::SharedPtr msg) { onCaps(msg); });
        ready_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/teleop/optical_r0_ready", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) { onReady(msg); });
        timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(100), [this]() { tick(); });

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 光学 R0 握手（可选）：/teleop/optical_r0_caps|_request ↔ "
                    "/teleop/optical_r0_ready；对端不支持时全程使用主话题 R0");
    }

    bool OpticalHandshake::supported() const
    {
        return peer_supports_;
    }

    bool OpticalHandshake::alive() const
    {
        if (ready_stamp_ns_ <= 0)
        {
            return false;
        }
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const int64_t window_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(kAliveWindow).count();
        return (now_ns - ready_stamp_ns_) <= window_ns;
    }

    bool OpticalHandshake::busy() const
    {
        return update_pending_ || arm_pending_[0] || arm_pending_[1];
    }

    void OpticalHandshake::beginUpdateEnter()
    {
        update_since_ = std::chrono::steady_clock::now();
        update_pending_ = true;
        warned_ = false;
        refresh();
    }

    void OpticalHandshake::cancelUpdateEnter()
    {
        update_pending_ = false;
    }

    void OpticalHandshake::beginArmResume(Side arm, bool use_left_vr)
    {
        const size_t i = index(arm);
        arm_use_left_vr_[i] = use_left_vr;
        arm_since_[i] = std::chrono::steady_clock::now();
        arm_pending_[i] = true;
        refresh();
        tryCompleteArms();
    }

    void OpticalHandshake::cancel(const char* reason)
    {
        const bool had_pending = busy();
        update_pending_ = false;
        arm_pending_[0] = false;
        arm_pending_[1] = false;
        if (!had_pending)
        {
            return;
        }
        // ACK 给对端：request=0 让它恢复世界系增量流式发布，而不是一直停在 I。
        publishRequest(0);
        if (!warned_)
        {
            warned_ = true;
            RCLCPP_WARN(node_->get_logger(), "🕹️ 光学 R0 握手取消（%s）", reason);
        }
    }

    void OpticalHandshake::clearReady(bool use_left_vr)
    {
        ready_bits_ &= ~(use_left_vr ? 1 : 2);
    }

    void OpticalHandshake::refresh()
    {
        publishRequest(desiredBits());
    }

    void OpticalHandshake::tick()
    {
        if (!busy())
        {
            warned_ = false;
            return;
        }
        // 存活窗只用于判断“现在能不能消费合同帧”，不能用于判死：
        // 头显静止时 ready 本来就不流动。
        if (supported() && alive())
        {
            refresh();
        }
        tryCompleteUpdate();
        tryCompleteArms();
    }

    void OpticalHandshake::onCaps(const std_msgs::msg::Int32::SharedPtr& msg)
    {
        const int32_t caps = msg ? msg->data : 0;
        caps_seen_ = true;
        const bool supports = (caps & kCapsVersion) != 0;
        const bool was = peer_supports_;
        peer_supports_ = supports;

        // 换发布者或重启时，旧的合同位与存活时间都不再可信。
        ready_bits_ = 0;
        ready_stamp_ns_ = 0;

        if (supports == was)
        {
            return;
        }
        if (supports)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 对端声明支持光学 R0 握手（caps=%d）", caps);
        }
        else
        {
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 对端取消光学 R0 握手（caps=%d），后续使用主话题 R0", caps);
        }
    }

    void OpticalHandshake::onReady(const std_msgs::msg::Int32::SharedPtr& msg)
    {
        ready_bits_ = msg ? msg->data : 0;
        ready_stamp_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (caps_seen_)
        {
            return;
        }
        // 旧版发布者不发 caps，只能从 ready 流量反推能力。
        if (!peer_supports_)
        {
            peer_supports_ = true;
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 检测到光学 R0 对端（只有 ready 流量，无 caps）；"
                        "在 caps 到达或超时放弃前按握手处理");
        }
    }

    int32_t OpticalHandshake::desiredBits() const
    {
        if (update_pending_)
        {
            return 3;
        }
        int32_t bits = 0;
        for (size_t i = 0; i < 2; ++i)
        {
            if (arm_pending_[i])
            {
                bits |= arm_use_left_vr_[i] ? 1 : 2;
            }
        }
        return bits;
    }

    void OpticalHandshake::publishRequest(int32_t bits)
    {
        request_bits_ = bits;
        if (!request_pub_)
        {
            return;
        }
        std_msgs::msg::Int32 msg;
        msg.data = bits;
        request_pub_->publish(msg);
    }

    bool OpticalHandshake::consumeReady(bool use_left_vr)
    {
        const int32_t need = use_left_vr ? 1 : 2;
        const bool available = (ready_bits_ & need) != 0;
        ready_bits_ &= ~need;
        return available;
    }

    void OpticalHandshake::tryCompleteUpdate()
    {
        if (!update_pending_)
        {
            return;
        }
        if (client_.ocs2_active && !client_.ocs2_active())
        {
            // 离开 OCS2 不是协议故障：静默放弃，下次进入时重新握手。
            cancel("离开 OCS2，放弃进入更新");
            return;
        }

        const bool timed_out =
            std::chrono::steady_clock::now() - update_since_ >= kContractTimeout;
        if (!alive())
        {
            if (timed_out)
            {
                cancel("进入更新前没有收到任何就绪帧");
                ready_bits_ = 0;
            }
            return;
        }

        refresh();
        if ((ready_bits_ & 3) != 3)
        {
            if (timed_out)
            {
                cancel("对端存活但没有发布 R=I 合同帧");
                unlearn("存活但进入更新时没有合同帧");
            }
            return;
        }

        ready_bits_ &= ~int32_t{3};
        update_pending_ = false;
        refresh(); // ACK：request=0
        if (client_.on_update_contract)
        {
            client_.on_update_contract(ContractResult::Snapped);
        }
    }

    void OpticalHandshake::tryCompleteArms()
    {
        if (!arm_pending_[0] && !arm_pending_[1])
        {
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        const bool peer_alive = alive();
        bool any_due = false;
        for (size_t i = 0; i < 2; ++i)
        {
            if (arm_pending_[i] && now - arm_since_[i] >= kContractTimeout)
            {
                any_due = true;
            }
        }
        if (!peer_alive && !any_due)
        {
            // 头显静止与掉线无法区分，只能等合同超时。
            return;
        }
        if (peer_alive)
        {
            refresh();
        }
        else
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🕹️ 光学 R0 恢复握手超时，退回主话题 R0（腕部姿态可能有偏置）");
        }

        bool broken_peer = false;
        for (size_t i = 0; i < 2; ++i)
        {
            if (!arm_pending_[i])
            {
                continue;
            }
            const bool use_left_vr = arm_use_left_vr_[i];
            const bool due = now - arm_since_[i] >= kContractTimeout;
            const bool snapped = peer_alive && consumeReady(use_left_vr);
            if (!snapped && !due)
            {
                continue; // 仍在合同窗口内
            }
            if (!snapped)
            {
                // 丢掉迟到的合同位，避免下一次请求误用旧 R=I。
                ready_bits_ &= ~(use_left_vr ? 1 : 2);
            }
            arm_pending_[i] = false;
            refresh();
            if (client_.on_arm_contract)
            {
                client_.on_arm_contract(
                    sideAt(i), use_left_vr,
                    snapped ? ContractResult::Snapped : ContractResult::TopicFallback);
            }
            if (!snapped && peer_alive)
            {
                broken_peer = true;
            }
        }
        if (broken_peer)
        {
            unlearn("存活但恢复时没有合同帧");
        }
    }

    void OpticalHandshake::unlearn(const char* reason)
    {
        if (!peer_supports_)
        {
            return;
        }
        peer_supports_ = false;
        RCLCPP_WARN(node_->get_logger(),
                    "🕹️ 光学 R0 握手已弃用（%s）；在 caps=%d 重新出现前使用主话题 R0",
                    reason, kCapsVersion);
    }

} // namespace arms_ros2_control::command::vr
