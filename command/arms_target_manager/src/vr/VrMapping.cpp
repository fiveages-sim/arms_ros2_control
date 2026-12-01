//
// VrMapping.cpp - 目标层实现：提交出口、三类映射、底盘遥控与摇杆分流。
//
// 注意：这里的数学（相对增量、骨架变形、锚定）是从行为基线原样保留下来的，
//       重写只改变组织方式，不改变公式。要改公式请先改测试的期望值。
//
#include "arms_target_manager/vr/VrMapping.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "arms_target_manager/ArmsTargetManager.h"
#include "arms_target_manager/detail/PoseFilters.h"

namespace arms_ros2_control::command::vr
{
    namespace
    {
        constexpr double kStickCenterThreshold = 0.3;
        constexpr double kBodyStickScale = 0.1;
        constexpr double kAnchorMaxAgeSec = 1.0;

        const char* sideName(Side side)
        {
            return side == Side::Left ? "左" : "右";
        }

        std::string joinNames(const std::vector<std::string>& names)
        {
            std::string joined;
            for (const auto& name : names)
            {
                if (!joined.empty())
                {
                    joined += "、";
                }
                joined += name;
            }
            return joined;
        }

        Eigen::Matrix3d rotationFromRpyDeg(const std::vector<double>& rpy)
        {
            if (rpy.size() != 3)
            {
                return Eigen::Matrix3d::Identity();
            }
            const double value[3] = {rpy[0], rpy[1], rpy[2]};
            return detail::rpyDegToMatrix(value);
        }

        Pose poseFromMsg(const geometry_msgs::msg::Pose& msg)
        {
            Pose pose;
            pose.position = Eigen::Vector3d(
                msg.position.x, msg.position.y, msg.position.z);
            pose.orientation = Eigen::Quaterniond(
                msg.orientation.w, msg.orientation.x,
                msg.orientation.y, msg.orientation.z).normalized();
            return pose;
        }

        geometry_msgs::msg::Pose msgFromPose(const Pose& pose)
        {
            geometry_msgs::msg::Pose msg;
            msg.position.x = pose.position.x();
            msg.position.y = pose.position.y();
            msg.position.z = pose.position.z();
            msg.orientation.x = pose.orientation.x();
            msg.orientation.y = pose.orientation.y();
            msg.orientation.z = pose.orientation.z();
            msg.orientation.w = pose.orientation.w();
            return msg;
        }

        /** 一阶低通（位置线性、姿态 slerp），首帧直接置位。 */
        void lowPass(Pose& state, bool& primed, const Pose& sample, double alpha)
        {
            const double a = std::clamp(alpha, 0.0, 1.0);
            if (!primed)
            {
                state = sample;
                primed = true;
                return;
            }
            state.position += a * (sample.position - state.position);
            state.orientation = state.orientation.slerp(a, sample.orientation).normalized();
        }
    } // namespace

    // =========================================================================
    // ArmSubmitter
    // =========================================================================

    ArmSubmitter::ArmSubmitter(Deps deps)
        : deps_(std::move(deps))
    {
    }

    void ArmSubmitter::rebaseRight()
    {
        const Side handle_side = (deps_.mirror && deps_.mirror()) ? Side::Left
                                                                 : Side::Right;
        HandleState& handle_state = (*deps_.handles)[index(handle_side)];
        ArmState& right = (*deps_.arms)[index(Side::Right)];

        handle_state.origin = right.paused ? handle_state.paused_pose
                                           : handle_state.pose;
        right.clearStick();
        deps_.ledger->forget(Side::Right);
        deps_.ledger->resetSmoothing(Side::Right);
        right.origin_valid = false;
        // 台账刚失效，锚点只能用实测位姿（与解耦后的真实位置对齐）。
        const bool ready = deps_.rebaser->anchor(Side::Right, AnchorSource::MeasuredPose);
        RCLCPP_INFO(deps_.node->get_logger(),
                    "🕹️ 双臂已解耦：右臂基准重建%s", ready ? "完成" : "等待实测位姿");
    }

    Verdict ArmSubmitter::submit(Side arm_side, const Pose& target)
    {
        const bool coupled = deps_.bimanual_coupled && deps_.bimanual_coupled();
        if (coupled)
        {
            right_held_ = true;
        }

        if (arm_side == Side::Right && right_held_ && !coupled)
        {
            // 解耦后的第一帧只重建基准，不下发目标，避免从耦合期锚点跳变。
            rebaseRight();
            right_held_ = false;
            return Verdict{false, VerdictCode::Busy, "right_rebased"};
        }

        if (!deps_.router)
        {
            return Verdict{false, VerdictCode::NoRouter, "no_router"};
        }
        const Channel channel =
            arm_side == Side::Left ? Channel::ArmLeft : Channel::ArmRight;
        if (!deps_.router->hasPublisher(channel))
        {
            return Verdict{false, VerdictCode::NoPublisher, "no_publisher"};
        }
        if (!deps_.ee_ready || !*deps_.ee_ready || !deps_.ee_frame ||
            deps_.ee_frame->empty())
        {
            return Verdict{false, VerdictCode::NoTransform, "ee_not_ready"};
        }

        const Pose smoothed = deps_.ledger->smooth(arm_side, target);

        Intent intent;
        intent.channel = channel;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = smoothed.position;
        intent.orientation = smoothed.orientation.normalized();
        intent.frame = *deps_.ee_frame;
        intent.lease = std::chrono::milliseconds(300);
        intent.publish = true;

        const Verdict verdict = deps_.router->submit(intent);
        if (verdict.accepted)
        {
            deps_.ledger->record(arm_side, smoothed);
        }
        return verdict;
    }

    void ArmSubmitter::release(Side arm_side)
    {
        const Channel channel =
            arm_side == Side::Left ? Channel::ArmLeft : Channel::ArmRight;
        if (deps_.router)
        {
            // 交还控制权会同时清掉 sink 的目标缓存，下一次提交不再做交接渐入。
            deps_.router->release(channel, SourceId::Vr);
        }
        if (deps_.ledger)
        {
            deps_.ledger->forget(arm_side);
            deps_.ledger->resetSmoothing(arm_side);
        }
    }

    // =========================================================================
    // ArmRelativeMapper
    // =========================================================================

    ArmRelativeMapper::ArmRelativeMapper(Deps deps)
        : deps_(std::move(deps))
    {
    }

    void ArmRelativeMapper::onHand(Side handle_side, const Pose& pose)
    {
        if (handle_side == Side::Left && !deps_.session->enabled())
        {
            RCLCPP_INFO_THROTTLE(deps_.node->get_logger(), *deps_.node->get_clock(), 5000,
                                 "🕹️ 收到左手柄位姿，自动使能 VR 控制");
            if (deps_.enable)
            {
                deps_.enable();
            }
        }

        HandleState& handle_state = handle(handle_side);
        handle_state.pose.position = pose.position * deps_.pose_scale;
        handle_state.pose.orientation = pose.orientation.normalized();
        handle_state.seen = true;

        // 全身模式的目标由骨架驱动，手柄只更新缓存。
        if (deps_.session->wholeBody())
        {
            return;
        }

        const Side arm_side = deps_.session->handleOf(handle_side);
        if (deps_.session->enabled() && deps_.session->fullBody() &&
            !deps_.session->prepareArmInput(arm_side))
        {
            // 控制器把该臂禁用了：VR 不再驱动它，但目标要贴着实测末端走，
            // 否则底盘一移动，marker 和恢复点都会留在世界系旧位置。
            holdAtMeasured(arm_side);
            return;
        }
        suppressed_[index(arm_side)] = false;

        if (!deps_.session->enabled() || !deps_.session->updateMode())
        {
            return; // 存储态只缓存手柄位姿，不产生目标
        }

        const ArmState& arm_state = arm(arm_side);
        const Pose input = handle_state.inputPose(arm_state.paused);
        const Pose adjusted = math::applyStickOffset(
            input, handle_state.origin.orientation, arm_state.stick);
        submit(arm_side, adjusted, handle_state.origin);
    }

    void ArmRelativeMapper::submit(Side arm_side,
                                   const Pose& vr_current,
                                   const Pose& vr_origin)
    {
        ArmState& arm_state = arm(arm_side);
        if (!arm_state.origin_valid)
        {
            if (deps_.rebaser->anchor(arm_side, AnchorSource::LastCommand))
            {
                // TF 恢复后从这一刻重新起算 VR 增量，而不是用等待期间的旧样本。
                HandleState& handle_state = handle(deps_.session->handleOf(arm_side));
                handle_state.origin = arm_state.paused ? handle_state.paused_pose
                                                       : handle_state.pose;
                arm_state.clearStick();
            }
            return;
        }

        // 增量与锚点都在跟随系中相加，最后一次性换算到控制器系：
        // 底盘移动时目标跟着一起走，而不是冻结在世界系的旧位置。
        const Pose local = math::relativeTarget(
            vr_current, vr_origin, Pose{}, deps_.session->mirror(),
            deps_.session->mirrorProfile());

        Pose target_follow;
        target_follow.position = arm_state.origin.position + local.position;
        target_follow.orientation =
            (local.orientation * arm_state.origin.orientation).normalized();

        Pose target;
        if (!deps_.rebaser->toControlFrame("arm", target_follow, target))
        {
            return;
        }

        if (deps_.submitter)
        {
            deps_.submitter->submit(arm_side, target);
        }
    }

    void ArmRelativeMapper::holdAtMeasured(Side arm_side)
    {
        ArmState& arm_state = arm(arm_side);
        if (!arm_state.has_measured || !arm_state.measured.finite())
        {
            return;
        }
        if (!suppressed_[index(arm_side)])
        {
            suppressed_[index(arm_side)] = true;
            if (deps_.submitter)
            {
                // 交还控制权并清掉交接缓存：下一帧直接出现在实测位置，不再从
                // 旧目标平滑“飞”过来。
                deps_.submitter->release(arm_side);
            }
            arm_state.origin_valid = false;
            RCLCPP_INFO(deps_.node->get_logger(),
                        "🕹️ %s臂被控制器禁用：目标已贴合实测末端，"
                        "恢复时按实测位姿重建基准",
                        sideName(arm_side));
        }
        if (deps_.submitter)
        {
            deps_.submitter->submit(arm_side, arm_state.measured);
        }
    }

    void ArmRelativeMapper::holdAnchorTarget(Side arm_side,
                                             bool allow_measured_fallback)
    {
        ArmState& arm_state = arm(arm_side);
        Pose target;
        if (arm_state.origin_valid && deps_.rebaser &&
            deps_.rebaser->anchorTarget(arm_side, target))
        {
            if (deps_.submitter)
            {
                deps_.submitter->submit(arm_side, target);
            }
            return;
        }
        if (allow_measured_fallback && arm_state.has_measured &&
            arm_state.measured.finite() && deps_.submitter)
        {
            deps_.submitter->submit(arm_side, arm_state.measured);
        }
    }

    void ArmRelativeMapper::holdAllAnchorTargets()
    {
        if (!deps_.session->enabled() || deps_.session->wholeBody())
        {
            return;
        }
        for (Side side : {Side::Left, Side::Right})
        {
            if (deps_.session->armSuppressed(side))
            {
                holdAtMeasured(side);
                continue;
            }
            holdAnchorTarget(side, /*allow_measured_fallback=*/true);
        }
    }

    void ArmRelativeMapper::onStick(Side handle_side)
    {
        if (!deps_.session->enabled() || !deps_.session->updateMode())
        {
            return;
        }
        const Side arm_side = deps_.session->handleOf(handle_side);
        if (deps_.session->armSuppressed(arm_side))
        {
            return;
        }

        ArmState& arm_state = arm(arm_side);
        math::accumulateStick(handle(handle_side).stick, arm_state.stick_z_yaw,
                              deps_.stick_linear_scale, deps_.stick_angular_scale,
                              arm_state.stick);
    }

    // =========================================================================
    // HeadRelativeMapper
    // =========================================================================

    HeadRelativeMapper::HeadRelativeMapper(Deps deps)
        : deps_(std::move(deps))
    {
    }

    bool HeadRelativeMapper::ready() const
    {
        return deps_.target_manager != nullptr &&
               deps_.session->fullBody() && deps_.session->enabled() &&
               deps_.session->updateMode() && deps_.session->ocs2() &&
               deps_.session->wbc().headTracking() && has_vr_head_ &&
               deps_.has_robot_head_pose && *deps_.has_robot_head_pose;
    }

    void HeadRelativeMapper::onVrHead(const Pose& pose)
    {
        if (deps_.session->wholeBody())
        {
            return; // 全身模式的头部由骨架驱动
        }
        if (!pose.finite())
        {
            has_vr_head_ = false;
            stop();
            return;
        }
        vr_head_ = pose.normalized();
        has_vr_head_ = true;
        publish();
    }

    void HeadRelativeMapper::onRobotHead(const geometry_msgs::msg::PoseStamped& msg)
    {
        const Pose pose = poseFromMsg(msg.pose);
        if (msg.header.frame_id.empty() || !pose.finite())
        {
            *deps_.has_robot_head_pose = false;
            if (!deps_.session->wholeBody())
            {
                stop();
            }
            return;
        }
        *deps_.robot_head_pose = msg;
        deps_.robot_head_pose->pose = msgFromPose(pose);
        *deps_.has_robot_head_pose = true;
    }

    void HeadRelativeMapper::stop()
    {
        tracking_ = false;
        if (deps_.target_manager)
        {
            deps_.target_manager->setHeadVrActive(false);
        }
    }

    void HeadRelativeMapper::publish()
    {
        if (!ready())
        {
            stop();
            return;
        }

        if (!tracking_)
        {
            // 基准：优先用本节点最后下发值（保持连续），否则用实测头部位姿。
            const geometry_msgs::msg::PoseStamped& base =
                last_target_ ? *last_target_ : *deps_.robot_head_pose;
            const Pose base_pose = poseFromMsg(base.pose);
            if (!deps_.rebaser->transform("head", base_pose, base.header.frame_id,
                                          deps_.follow_frame, robot_origin_))
            {
                return;
            }
            vr_origin_ = vr_head_;
        }

        Pose target;
        target.position = robot_origin_.position + (vr_head_.position - vr_origin_.position);
        target.orientation =
            (vr_head_.orientation * vr_origin_.orientation.inverse() *
             robot_origin_.orientation).normalized();

        const std::string& frame = deps_.robot_head_pose->header.frame_id;
        Pose published;
        if (!deps_.rebaser->transform("head", target, deps_.follow_frame, frame, published))
        {
            stop();
            return;
        }

        TargetRouter* router = deps_.target_manager->router();
        if (!router)
        {
            stop();
            return;
        }

        Intent intent;
        intent.channel = Channel::Head;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = published.position;
        intent.orientation = published.orientation;
        intent.frame = frame;
        intent.lease = std::chrono::milliseconds(300);

        const Verdict verdict = router->submit(intent);
        if (!verdict.accepted)
        {
            if (isContentionVerdict(verdict.code))
            {
                // 通道被别人占用（例如手动拖动）：安静跳过，下一帧用实测重建基准。
                tracking_ = false;
                return;
            }
            stop();
            return;
        }

        deps_.target_manager->setHeadVrActive(true);
        geometry_msgs::msg::PoseStamped stamped;
        stamped.header.frame_id = frame;
        stamped.header.stamp = deps_.node ? deps_.node->now() : rclcpp::Time{};
        stamped.pose = msgFromPose(published);
        last_target_ = stamped;
        last_target_stamp_ = std::chrono::steady_clock::now();
        tracking_ = true;
    }

    // =========================================================================
    // ChassisTeleop
    // =========================================================================

    ChassisTeleop::ChassisTeleop(Deps deps)
        : deps_(std::move(deps))
    {
        cmd_vel_ = deps_.node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }

    bool ChassisTeleop::toggle()
    {
        active_ = !active_;
        waist_axis_ = WaistAxis::None;
        stop();
        if (deps_.on_toggle)
        {
            deps_.on_toggle(active_);
        }
        return active_;
    }

    void ChassisTeleop::deactivate()
    {
        active_ = false;
        stop();
    }

    void ChassisTeleop::setSplitBodyTopology(bool split_body)
    {
        if (split_body)
        {
            if (!waist_lift_)
            {
                waist_lift_ = deps_.node->create_publisher<std_msgs::msg::Float64>(
                    "body_joint_controller/waist_lifting_command", 10);
            }
            if (!waist_turn_)
            {
                waist_turn_ = deps_.node->create_publisher<std_msgs::msg::Float64>(
                    "body_joint_controller/waist_turning_command", 10);
            }
            return;
        }
        if (waist_lift_ || waist_turn_)
        {
            stop();
        }
        waist_lift_.reset();
        waist_turn_.reset();
        waist_axis_ = WaistAxis::None;
    }

    void ChassisTeleop::publishVelocity(const geometry_msgs::msg::Twist& velocity)
    {
        // WBC 接管底盘时完全让路，包括清零帧，避免与控制器抢同一话题。
        if (deps_.wbc_owns_velocity && deps_.wbc_owns_velocity())
        {
            return;
        }
        cmd_vel_->publish(velocity);
    }

    void ChassisTeleop::stop()
    {
        waist_axis_ = WaistAxis::None;
        geometry_msgs::msg::Twist zero;
        publishVelocity(zero);
        std_msgs::msg::Float64 zero_waist;
        zero_waist.data = 0.0;
        if (waist_lift_)
        {
            waist_lift_->publish(zero_waist);
        }
        if (waist_turn_)
        {
            waist_turn_->publish(zero_waist);
        }
    }

    void ChassisTeleop::process(const Eigen::Vector2d& left,
                                const Eigen::Vector2d& right,
                                bool right_grip)
    {
        if (!active_)
        {
            return;
        }

        // VR 轴值约定：Y 轴前推为负，与“正数 = 向前/向右”相反，统一取负。
        const double left_x = -left.x();
        const double left_y = -left.y();
        const double right_x = -right.x();
        const double right_y = -right.y();

        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = left_y * kLinearScale;
        cmd.linear.y = left_x * kLinearScale;

        std_msgs::msg::Float64 lift;
        std_msgs::msg::Float64 turn;

        if (right_grip)
        {
            // 按住右握把：右摇杆控制腰部，底盘不转向。
            // 升降/回转主轴互斥，切换需要超过滞回余量，避免斜推互相抢占。
            cmd.angular.z = 0.0;
            const double lift_magnitude = std::abs(right_y);
            const double turn_magnitude = std::abs(right_x);

            WaistAxis axis = waist_axis_;
            if (lift_magnitude == 0.0 && turn_magnitude == 0.0)
            {
                axis = WaistAxis::None;
            }
            else if (axis == WaistAxis::Lifting && lift_magnitude == 0.0)
            {
                axis = WaistAxis::None;
            }
            else if (axis == WaistAxis::Turning && turn_magnitude == 0.0)
            {
                axis = WaistAxis::None;
            }
            else if (axis == WaistAxis::None)
            {
                axis = lift_magnitude >= turn_magnitude ? WaistAxis::Lifting
                                                       : WaistAxis::Turning;
            }
            else if (axis == WaistAxis::Lifting &&
                     turn_magnitude > lift_magnitude + kAxisSwitchMargin)
            {
                axis = WaistAxis::Turning;
            }
            else if (axis == WaistAxis::Turning &&
                     lift_magnitude > turn_magnitude + kAxisSwitchMargin)
            {
                axis = WaistAxis::Lifting;
            }
            waist_axis_ = axis;

            if (axis == WaistAxis::Lifting)
            {
                lift.data = right_y * kWaistScale;
            }
            else if (axis == WaistAxis::Turning)
            {
                turn.data = right_x * kWaistScale;
            }
        }
        else
        {
            waist_axis_ = WaistAxis::None;
            cmd.angular.z = right_x * kAngularScale;
        }

        publishVelocity(cmd);
        if (waist_lift_)
        {
            waist_lift_->publish(lift);
        }
        if (waist_turn_)
        {
            waist_turn_->publish(turn);
        }
    }

    // =========================================================================
    // WholeBodyMapper
    // =========================================================================

    WholeBodyMapper::WholeBodyMapper(Deps deps)
        : deps_(std::move(deps))
    {
    }

    void WholeBodyMapper::initialize()
    {
        // 四条目标链路（左/右臂、胸、头）共用一套速度约束。
        arms_controller_common::PoseRampConfig config;
        config.enable = deps_.options.pose_ramp_enable;
        config.max_linear_velocity = deps_.options.pose_ramp_max_linear_velocity;
        config.max_angular_velocity = deps_.options.pose_ramp_max_angular_velocity;
        config.min_duration = deps_.options.pose_ramp_min_duration_sec;
        config.max_duration = deps_.options.pose_ramp_max_duration_sec;
        config.resume_gap = deps_.options.pose_ramp_resume_gap_sec;
        left_ramp_.configure(config);
        right_ramp_.configure(config);
        body_ramp_.configure(config);
        head_ramp_.configure(config);

        hand_to_ee_left_ = rotationFromRpyDeg(deps_.options.hand_to_ee_rpy_deg_left);
        hand_to_ee_right_ = rotationFromRpyDeg(deps_.options.hand_to_ee_rpy_deg_right);
        body_src_to_ee_ = rotationFromRpyDeg(deps_.options.body_src_to_ee_rpy_deg);
        head_src_to_ee_ = rotationFromRpyDeg(deps_.options.head_src_to_ee_rpy_deg);

        RCLCPP_INFO(node()->get_logger(),
                    "🕹️🦴 全身映射已就绪：/teleop/body_* + /teleop/human_footprint_pose；"
                    "末端源=body_%s，尺度[身长/肩宽/臂长]=%.2f/%.2f/%.2f",
                    deps_.options.ee_source.c_str(),
                    deps_.options.body_length_scale,
                    deps_.options.shoulder_width_scale,
                    deps_.options.arm_length_scale);
    }

    bool WholeBodyMapper::humanFrame(Eigen::Isometry3d& T_H_world)
    {
        const PoseSample& footprint = deps_.hub->footprint();
        if (!footprint.usable())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 等待 /teleop/human_footprint_pose"
                "（确认全身追踪已开启、骨盆/双踝/双足数据齐备）");
            return false;
        }
        if (!deps_.hub->fresh(InputCap::Footprint))
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 人体基坐标系数据超时，冻结全身绝对目标");
            return false;
        }

        // H 恒为竖直系：上游已做地面投影，这里再强制一次 yaw-only。
        T_H_world.setIdentity();
        T_H_world.linear() =
            Eigen::AngleAxisd(math::yawOf(footprint.orientation),
                              Eigen::Vector3d::UnitZ()).toRotationMatrix();
        T_H_world.translation() = footprint.position;
        return true;
    }

    Eigen::Vector3d WholeBodyMapper::offsetInH() const
    {
        const std::vector<double>& offset = deps_.options.human_to_robot_offset_xyz;
        if (offset.size() != 3)
        {
            return Eigen::Vector3d::Zero();
        }
        const Eigen::Vector3d value(offset[0], offset[1], offset[2]);
        return value.allFinite() ? value : Eigen::Vector3d::Zero();
    }

    void WholeBodyMapper::deform(const Eigen::Isometry3d& T_H_world, Skeleton& out)
    {
        const Eigen::Matrix3d R_world_to_H = T_H_world.linear().transpose();
        const Eigen::Vector3d root = T_H_world.translation();
        const auto inH = [&](const Eigen::Vector3d& p)
        { return R_world_to_H * (p - root); };

        const Eigen::Vector3d pelvis = inH(deps_.hub->joint(Joint::Pelvis).position);
        const Eigen::Vector3d spine3_raw = inH(deps_.hub->joint(Joint::Spine3).position);
        const Eigen::Vector3d head_raw = inH(deps_.hub->joint(Joint::Head).position);
        const Eigen::Vector3d hand_left_raw = inH(deps_.hub->joint(Joint::HandLeft).position);
        const Eigen::Vector3d hand_right_raw = inH(deps_.hub->joint(Joint::HandRight).position);
        const Eigen::Vector3d shoulder_left_raw =
            inH(deps_.hub->joint(Joint::ShoulderLeft).position);
        const Eigen::Vector3d shoulder_right_raw =
            inH(deps_.hub->joint(Joint::ShoulderRight).position);

        const double s_body = std::clamp(deps_.options.body_length_scale, 0.1, 5.0);
        const double s_shoulder = std::clamp(deps_.options.shoulder_width_scale, 0.1, 5.0);
        const double s_arm = std::clamp(deps_.options.arm_length_scale, 0.1, 5.0);

        // ① 身长：pelvis → spine3，同尺度推 spine3 → head。只缩放段向量。
        const bool body_ok = pelvis.allFinite() && spine3_raw.allFinite();
        if (!body_ok)
        {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 5000,
                                 "🕹️🦴 骨盆/脊柱数据不可用，身长尺度暂按 1.0");
        }
        out.pelvis = pelvis;
        out.spine3 = body_ok ? (pelvis + s_body * (spine3_raw - pelvis)) : spine3_raw;
        out.head = (body_ok && head_raw.allFinite())
            ? (out.spine3 + s_body * (head_raw - spine3_raw))
            : head_raw;

        // ② 肩宽：spine3 → shoulder，绕变形后的 spine3 缩放。
        const auto scaleShoulder = [&](const Eigen::Vector3d& shoulder,
                                       const char* side) -> Eigen::Vector3d
        {
            if (!body_ok || !shoulder.allFinite())
            {
                RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 5000,
                                     "🕹️🦴 %s肩数据不可用，肩宽尺度暂按 1.0", side);
                return shoulder;
            }
            return out.spine3 + s_shoulder * (shoulder - spine3_raw);
        };
        out.shoulder_left = scaleShoulder(shoulder_left_raw, "左");
        out.shoulder_right = scaleShoulder(shoulder_right_raw, "右");

        // ③ 臂长：缩放「原始肩→原始手」的段向量后挂到变形后的肩上。
        //    不能用变形后的肩作差，否则肩的变形量会污染手臂向量。
        const auto scaleArm = [&](const Eigen::Vector3d& shoulder_deformed,
                                  const Eigen::Vector3d& shoulder_raw,
                                  const Eigen::Vector3d& hand,
                                  const char* side) -> Eigen::Vector3d
        {
            if (!shoulder_raw.allFinite() || !hand.allFinite())
            {
                RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 5000,
                                     "🕹️🦴 %s侧肩/末端数据不可用，臂长尺度暂按 1.0", side);
                return hand;
            }
            return shoulder_deformed + s_arm * (hand - shoulder_raw);
        };
        out.hand_left = scaleArm(out.shoulder_left, shoulder_left_raw, hand_left_raw, "左");
        out.hand_right = scaleArm(out.shoulder_right, shoulder_right_raw, hand_right_raw, "右");

        // ④ 人体系 → 机体系的固定平移偏置：放在三段尺度之后整体相加，
        //    既不参与段向量缩放，也不改变任何姿态。
        const Eigen::Vector3d offset = offsetInH();
        if (!offset.isZero())
        {
            out.pelvis += offset;
            out.spine3 += offset;
            out.head += offset;
            out.shoulder_left += offset;
            out.shoulder_right += offset;
            out.hand_left += offset;
            out.hand_right += offset;
        }
    }

    bool WholeBodyMapper::geometryOk(Side side, const Eigen::Vector3d& hand) const
    {
        const double tolerance = deps_.options.geometry_tolerance;
        if (tolerance <= 0.0 || !deps_.hub->joint(Joint::Spine3).usable() || !settling_)
        {
            return true;
        }
        const double ref = side == Side::Left ? arm_ref_len_left_ : arm_ref_len_right_;
        if (ref <= 1e-6)
        {
            return true;
        }
        const double current = (hand - deps_.hub->joint(Joint::Spine3).position).norm();
        return std::abs(current - ref) <= tolerance * ref;
    }

    bool WholeBodyMapper::captureCalibration()
    {
        if (!deps_.ee_ready || !deps_.ee_ready())
        {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 2000,
                                 "🕹️🦴 等待末端参考坐标系（*_current_pose）初始化");
            return false;
        }
        const std::vector<std::string> missing =
            deps_.missing_skeleton ? deps_.missing_skeleton() : std::vector<std::string>{};
        if (!missing.empty())
        {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 2000,
                                 "🕹️🦴 等待骨架数据：%s", joinNames(missing).c_str());
            return false;
        }

        arm_ref_len_left_ = (deps_.hub->joint(Joint::HandLeft).position -
                             deps_.hub->joint(Joint::Spine3).position).norm();
        arm_ref_len_right_ = (deps_.hub->joint(Joint::HandRight).position -
                              deps_.hub->joint(Joint::Spine3).position).norm();
        settling_ = false;
        calibrated_ = true;

        // 标定结束、真正开始下发的那一刻再取锚点：等待窗口内机器人可能已经移动。
        armRamps(/*anchor_at_measured=*/true);

        RCLCPP_INFO(node()->get_logger(),
                    "🕹️🦴 全身绝对跟踪已生效：目标系=%s，marker 固定系=%s，"
                    "胸部锚点 λ=%.2f，人体参考臂长 L/R=%.3f/%.3f m",
                    controlFrame().c_str(), markerFrame().c_str(),
                    deps_.options.body_anchor_lambda,
                    arm_ref_len_left_, arm_ref_len_right_);
        return true;
    }

    std::string WholeBodyMapper::controlFrame() const
    {
        if (deps_.target_manager)
        {
            const std::string& frame = deps_.target_manager->getControlBaseFrame();
            if (!frame.empty())
            {
                return frame;
            }
        }
        return deps_.ee_frame ? *deps_.ee_frame : std::string{};
    }

    std::string WholeBodyMapper::markerFrame() const
    {
        if (deps_.target_manager)
        {
            const std::string& frame = deps_.target_manager->getMarkerFixedFrame();
            if (!frame.empty())
            {
                return frame;
            }
        }
        return controlFrame();
    }

    bool WholeBodyMapper::basePoseInFrame(const std::string& frame,
                                          Eigen::Isometry3d& T_frame_base)
    {
        T_frame_base.setIdentity();
        if (frame.empty() || frame == deps_.follow_frame)
        {
            return true;
        }
        if (!deps_.ee_ready || !deps_.ee_ready())
        {
            return false;
        }
        Pose out;
        if (!deps_.rebaser->transform("chassis", Pose{}, deps_.follow_frame, frame, out))
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 缺少 %s → %s TF，冻结全身目标",
                deps_.follow_frame.c_str(), frame.c_str());
            return false;
        }
        T_frame_base.linear() = out.orientation.toRotationMatrix();
        T_frame_base.translation() = out.position;
        return true;
    }

    bool WholeBodyMapper::resolveAnchors(const Eigen::Isometry3d& T_H_world,
                                         Eigen::Isometry3d& T_target_H,
                                         Eigen::Isometry3d& T_marker_H)
    {
        const std::string marker = markerFrame();
        const std::string target = controlFrame();
        if (marker.empty() || target.empty())
        {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 3000,
                                 "🕹️🦴 等待目标/marker 坐标系（control='%s', marker='%s'）",
                                 target.c_str(), marker.c_str());
            return false;
        }

        Eigen::Isometry3d T_M_base;
        if (!basePoseInFrame(marker, T_M_base))
        {
            return false;
        }

        const bool unlocked = deps_.session->wbc().baseUnlocked();
        const bool fresh = !anchor_valid_;
        if (!unlocked || fresh)
        {
            // 底盘锁定（或首次锚定）：锚点随底座实时刷新，目标围绕机器人。
            anchor_M_ = T_M_base * T_H_world.inverse();
            anchor_valid_ = true;
        }
        // 解锁期间 anchor_M_ 冻结：marker 锚定世界系，人体走动时远离机器人。

        const bool changed = !fresh && (anchor_unlocked_ != unlocked);
        anchor_unlocked_ = unlocked;
        if (changed)
        {
            applyAnchorTransition();
        }

        T_marker_H = anchor_M_ * T_H_world;
        if (target == marker)
        {
            T_target_H = T_marker_H;
            return true;
        }

        Eigen::Isometry3d T_C_base;
        if (!basePoseInFrame(target, T_C_base))
        {
            return false;
        }
        T_target_H = T_C_base * T_M_base.inverse() * T_marker_H;
        return true;
    }

    void WholeBodyMapper::applyAnchorTransition()
    {
        if (!deps_.session->absoluteTracking())
        {
            return;
        }
        // 锁定 ↔ 解锁切换时目标语义变化：从最后下发目标重新按速度约束过渡。
        // 刻意不用实测位姿——切换瞬间目标本身连续，用实测会把跟踪误差回抽成倒退。
        armRamps(/*anchor_at_measured=*/false);
    }

    void WholeBodyMapper::armRamps(bool anchor_at_measured)
    {
        if (!deps_.options.pose_ramp_enable)
        {
            resetRamps();
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        const auto freshEnough = [&now](const std::chrono::steady_clock::time_point& stamp)
        {
            return stamp != std::chrono::steady_clock::time_point{} &&
                   std::chrono::duration<double>(now - stamp).count() <= kAnchorMaxAgeSec;
        };

        const std::string target_frame = controlFrame();
        const auto rampFrom = [&](arms_controller_common::PoseRamp& ramp,
                                  const Pose& pose,
                                  const std::string& frame_id,
                                  const char* task) -> bool
        {
            if (frame_id.empty() || frame_id == target_frame)
            {
                ramp.armFrom(pose.position, pose.orientation);
                return true;
            }
            Pose transformed;
            if (!deps_.rebaser->transform(task, pose, frame_id, target_frame, transformed))
            {
                return false;
            }
            ramp.armFrom(transformed.position, transformed.orientation);
            return true;
        };

        const auto armAnchor = [&](Side side) -> std::optional<Pose>
        {
            const TargetLedger::Snapshot last = deps_.ledger->last(side);
            const bool last_usable = last.valid && freshEnough(last.stamp);
            if (!anchor_at_measured && last_usable)
            {
                return last.pose;
            }
            Pose measured;
            if (deps_.robot_current_pose && deps_.robot_current_pose(side, measured) &&
                measured.finite())
            {
                return measured;
            }
            if (last_usable)
            {
                return last.pose;
            }
            return std::nullopt;
        };

        if (const auto anchor = armAnchor(Side::Left))
        {
            if (!rampFrom(left_ramp_, *anchor, *deps_.ee_frame, "left"))
            {
                left_ramp_.reset();
            }
        }
        else
        {
            left_ramp_.reset();
        }

        if (const auto anchor = armAnchor(Side::Right))
        {
            if (!rampFrom(right_ramp_, *anchor, *deps_.ee_frame, "right"))
            {
                right_ramp_.reset();
            }
        }
        else
        {
            right_ramp_.reset();
        }

        const auto lastBodyRamp = [&]() -> bool
        {
            if (!has_last_body_ || !freshEnough(last_body_stamp_))
            {
                return false;
            }
            return rampFrom(body_ramp_, last_body_, target_frame, "body");
        };
        bool body_armed = !anchor_at_measured && lastBodyRamp();
        Pose body_measured;
        std::string body_frame;
        if (!body_armed && deps_.robot_body_pose &&
            deps_.robot_body_pose(body_measured, body_frame))
        {
            body_armed = rampFrom(body_ramp_, body_measured, body_frame, "body");
        }
        if (!body_armed)
        {
            body_armed = lastBodyRamp();
        }
        if (!body_armed)
        {
            body_ramp_.reset();
        }

        const auto lastHeadRamp = [&]() -> bool
        {
            if (!last_head_target_ || !freshEnough(last_head_stamp_))
            {
                return false;
            }
            return rampFrom(head_ramp_, poseFromMsg(last_head_target_->pose),
                            last_head_target_->header.frame_id, "head");
        };
        bool head_armed = !anchor_at_measured && lastHeadRamp();
        geometry_msgs::msg::PoseStamped robot_head;
        if (!head_armed && deps_.robot_head_pose && deps_.robot_head_pose(robot_head))
        {
            head_armed = rampFrom(head_ramp_, poseFromMsg(robot_head.pose),
                                  robot_head.header.frame_id, "head");
        }
        if (!head_armed)
        {
            head_armed = lastHeadRamp();
        }
        if (!head_armed)
        {
            head_ramp_.reset();
        }

        RCLCPP_INFO(node()->get_logger(),
                    "🕹️🦴 接管渐入已布置（锚点=%s）：lin=%.2f m/s ang=%.2f rad/s，"
                    "臂(L/R)=%s/%s 胸=%s 头=%s",
                    anchor_at_measured ? "实测位姿（缺失时退回最后下发目标）"
                                       : "最后下发目标（底盘状态切换，保持连续）",
                    deps_.options.pose_ramp_max_linear_velocity,
                    deps_.options.pose_ramp_max_angular_velocity,
                    left_ramp_.ramping() ? "on" : "off",
                    right_ramp_.ramping() ? "on" : "off",
                    body_ramp_.ramping() ? "on" : "off",
                    head_ramp_.ramping() ? "on" : "off");
    }

    void WholeBodyMapper::resetRamps()
    {
        left_ramp_.reset();
        right_ramp_.reset();
        body_ramp_.reset();
        head_ramp_.reset();
    }

    void WholeBodyMapper::armRampFromMeasured(Side side)
    {
        arms_controller_common::PoseRamp& ramp =
            side == Side::Left ? left_ramp_ : right_ramp_;
        if (!deps_.options.pose_ramp_enable)
        {
            ramp.reset();
            return;
        }

        Pose measured;
        if (!deps_.robot_current_pose || !deps_.robot_current_pose(side, measured) ||
            !measured.finite())
        {
            // 没有实测位姿时不要凭空选一个起点：退化为直通，由 sink 决定如何过渡。
            ramp.reset();
            return;
        }

        const std::string target_frame = controlFrame();
        const std::string frame = deps_.ee_frame ? *deps_.ee_frame : std::string{};
        if (frame.empty() || frame == target_frame)
        {
            ramp.armFrom(measured.position, measured.orientation);
            return;
        }

        Pose transformed;
        if (deps_.rebaser->transform("arm", measured, frame, target_frame, transformed))
        {
            ramp.armFrom(transformed.position, transformed.orientation);
            return;
        }
        ramp.reset();
    }

    bool WholeBodyMapper::bodyReady() const
    {
        return deps_.target_manager && deps_.session->fullBody() &&
               deps_.session->enabled() && deps_.session->absoluteTracking() &&
               deps_.session->ocs2() && deps_.session->wbc().bodyTracking() &&
               deps_.hub->joint(Joint::Pelvis).usable() &&
               deps_.hub->joint(Joint::Spine3).usable();
    }

    bool WholeBodyMapper::headReady() const
    {
        return deps_.target_manager && deps_.session->fullBody() &&
               deps_.session->enabled() && deps_.session->absoluteTracking() &&
               deps_.session->ocs2() && deps_.session->wbc().headTracking() &&
               deps_.hub->joint(Joint::Head).usable() &&
               deps_.hub->jointFresh(Joint::Head);
    }

    Verdict WholeBodyMapper::submitHead(const geometry_msgs::msg::Pose& pose,
                                        const std::string& frame)
    {
        if (!deps_.target_manager)
        {
            return Verdict{false, VerdictCode::NoManager, "no_manager"};
        }
        TargetRouter* router = deps_.target_manager->router();
        if (!router)
        {
            return Verdict{false, VerdictCode::NoRouter, "no_router"};
        }
        Intent intent;
        intent.channel = Channel::Head;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
        intent.orientation = Eigen::Quaterniond(
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z);
        intent.frame = frame;
        intent.lease = std::chrono::milliseconds(300);
        return router->submit(intent);
    }

    void WholeBodyMapper::publishHead()
    {
        if (!deps_.session->wholeBody())
        {
            return;
        }
        if (!headReady())
        {
            stopHeadTracking();
            return;
        }
        if (!calibrated_)
        {
            if (settling_ &&
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - settle_start_).count() <
                    std::max(0.0, deps_.options.capture_settle_sec))
            {
                return;
            }
            if (!captureCalibration())
            {
                return;
            }
        }

        Eigen::Isometry3d T_H_world;
        if (!humanFrame(T_H_world))
        {
            return;
        }
        Skeleton skeleton;
        deform(T_H_world, skeleton);

        const Eigen::Matrix3d R_world_to_H = T_H_world.linear().transpose();
        const Eigen::Matrix3d head_rot_in_H =
            R_world_to_H * deps_.hub->joint(Joint::Head).orientation.toRotationMatrix();
        const Eigen::Quaterniond orientation_H = detail::dropRoll(
            Eigen::Quaterniond(head_rot_in_H * head_src_to_ee_).normalized());

        Eigen::Isometry3d T_target_H;
        Eigen::Isometry3d T_marker_H;
        if (!resolveAnchors(T_H_world, T_target_H, T_marker_H))
        {
            return;
        }
        Pose desired;
        desired.position = T_target_H * skeleton.head;
        desired.orientation =
            Eigen::Quaterniond(T_target_H.linear() * orientation_H.toRotationMatrix())
                .normalized();

        lowPass(head_lp_, head_filter_primed_, desired, deps_.options.filter_alpha);

        Pose ramped = head_lp_;
        const bool ramping = head_ramp_.update(
            head_lp_.position, head_lp_.orientation, std::chrono::steady_clock::now(),
            ramped.position, ramped.orientation);
        if (ramping && head_ramp_.lastPlanWasCapped())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 头部接管渐入超出最长时长 %.1f s，峰值速度会高于设定上限",
                deps_.options.pose_ramp_max_duration_sec);
        }

        const Verdict verdict = submitHead(msgFromPose(ramped), controlFrame());
        if (!verdict.accepted)
        {
            if (isContentionVerdict(verdict.code))
            {
                // 通道被别人占用：本帧不抢，把渐入锚点重置到最后一次实际下发。
                rearmHeadRamp();
                return;
            }
            stopHeadTracking();
            return;
        }

        deps_.target_manager->setHeadVrActive(true);
        geometry_msgs::msg::PoseStamped stamped;
        stamped.header.frame_id = controlFrame();
        stamped.header.stamp = node()->now();
        stamped.pose = msgFromPose(ramped);
        last_head_target_ = stamped;
        last_head_stamp_ = std::chrono::steady_clock::now();
    }

    void WholeBodyMapper::publishBody()
    {
        if (!deps_.session->wholeBody() || !bodyReady())
        {
            return;
        }
        if (!calibrated_)
        {
            if (settling_ &&
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - settle_start_).count() <
                    std::max(0.0, deps_.options.capture_settle_sec))
            {
                return;
            }
            if (!captureCalibration())
            {
                return;
            }
        }
        // 数据失效时冻结该任务，保持控制器当前目标。
        if (!deps_.hub->jointFresh(Joint::Spine3) || !deps_.hub->jointFresh(Joint::Pelvis))
        {
            return;
        }

        Eigen::Isometry3d T_H_world;
        if (!humanFrame(T_H_world))
        {
            return;
        }
        Skeleton skeleton;
        deform(T_H_world, skeleton);

        const Eigen::Matrix3d R_world_to_H = T_H_world.linear().transpose();
        const Eigen::Matrix3d spine_rot_in_H =
            R_world_to_H * deps_.hub->joint(Joint::Spine3).orientation.toRotationMatrix();

        // 位置沿躯干轴向下退到解剖对应点；姿态仍完全由 spine3 决定。
        const double lambda = std::clamp(deps_.options.body_anchor_lambda, 0.0, 1.0);
        const Eigen::Vector3d anchor =
            skeleton.spine3 + lambda * (skeleton.pelvis - skeleton.spine3);
        const Eigen::Quaterniond orientation_H = detail::dropRoll(
            Eigen::Quaterniond(spine_rot_in_H * body_src_to_ee_).normalized());

        Eigen::Isometry3d T_target_H;
        Eigen::Isometry3d T_marker_H;
        if (!resolveAnchors(T_H_world, T_target_H, T_marker_H))
        {
            return;
        }
        Pose desired;
        desired.position = T_target_H * anchor;
        desired.orientation =
            Eigen::Quaterniond(T_target_H.linear() * orientation_H.toRotationMatrix())
                .normalized();

        lowPass(body_lp_, body_filter_primed_, desired, deps_.options.filter_alpha);

        Pose ramped = body_lp_;
        const bool ramping = body_ramp_.update(
            body_lp_.position, body_lp_.orientation, std::chrono::steady_clock::now(),
            ramped.position, ramped.orientation);
        if (ramping && body_ramp_.lastPlanWasCapped())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 胸部接管渐入超出最长时长 %.1f s，峰值速度会高于设定上限",
                deps_.options.pose_ramp_max_duration_sec);
        }

        // marker 显示「实际下发的渐入值」：先回到人体根系再换到 marker 固定系。
        const Eigen::Isometry3d T_H_target = T_target_H.inverse();
        const Eigen::Vector3d marker_position =
            T_marker_H * (T_H_target * ramped.position);
        const Eigen::Quaterniond marker_orientation(
            T_marker_H.linear() * T_H_target.linear() *
            ramped.orientation.toRotationMatrix());
        geometry_msgs::msg::Pose marker_pose;
        marker_pose.position.x = marker_position.x();
        marker_pose.position.y = marker_position.y();
        marker_pose.position.z = marker_position.z();
        marker_pose.orientation.x = marker_orientation.x();
        marker_pose.orientation.y = marker_orientation.y();
        marker_pose.orientation.z = marker_orientation.z();
        marker_pose.orientation.w = marker_orientation.w();

        if (!deps_.target_manager->setBodyMarkerPose(marker_pose))
        {
            // 被 RViz 手动拖动占用：本帧不更新锚点缓存。
            return;
        }

        last_body_ = ramped;
        has_last_body_ = true;
        last_body_stamp_ = std::chrono::steady_clock::now();
    }

    void WholeBodyMapper::publishBase()
    {
        if (!deps_.session->wholeBody() || !deps_.target_manager)
        {
            return;
        }
        // 与胸/头/双臂一致：没有开启「全部跟踪」时不下发任何骨架目标。
        // 全身模式进入时底盘会被切到 BASE_TRACKING，如果这里不看跟踪锁存，
        // 底盘会仅仅因为 footprint 在发布就一直追着人走。
        if (!deps_.session->absoluteTracking())
        {
            base_tracking_latched_ = false;
            return;
        }
        // 只有追踪（BASE_TRACKING）才写 base_target；锁定/随动没有显式位姿目标。
        if (!deps_.target_manager->isBaseTracking())
        {
            base_tracking_latched_ = false;
            return;
        }
        // 锚点建在世界系：marker 固定系必须与控制系一致，否则锚点随底盘漂移会自激。
        if (!deps_.target_manager->shouldShowBaseMarker())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 5000,
                "🕹️🦴 底盘追踪需要 marker_fixed_frame == control_base_frame"
                "（当前 '%s' / '%s'），已跳过 base_target",
                deps_.target_manager->getMarkerFixedFrame().c_str(),
                deps_.target_manager->getControlBaseFrame().c_str());
            return;
        }

        // 进入追踪的那一帧强制重取锚点，避免沿用锁定期间的陈旧锚点。
        if (!base_tracking_latched_)
        {
            base_tracking_latched_ = true;
            anchor_valid_ = false;
        }

        Eigen::Isometry3d T_H_world;
        if (!humanFrame(T_H_world))
        {
            return;
        }
        Eigen::Isometry3d T_target_H;
        Eigen::Isometry3d T_marker_H;
        if (!resolveAnchors(T_H_world, T_target_H, T_marker_H))
        {
            return;
        }

        // 底盘只有平面三自由度：只取 x / y / yaw。
        const Eigen::Vector3d position = T_marker_H.translation();
        const double yaw = std::atan2(T_marker_H.linear()(1, 0), T_marker_H.linear()(0, 0));

        geometry_msgs::msg::Pose marker_pose;
        marker_pose.position.x = position.x();
        marker_pose.position.y = position.y();
        marker_pose.position.z = 0.0;
        marker_pose.orientation.z = std::sin(yaw * 0.5);
        marker_pose.orientation.w = std::cos(yaw * 0.5);
        (void)deps_.target_manager->setBaseMarkerPose(marker_pose);
    }

    void WholeBodyMapper::publishArm(Side side)
    {
        if (!deps_.session->absoluteTracking() || !deps_.session->wholeBody())
        {
            return;
        }
        if (!deps_.session->enabled() || !deps_.session->fullBody() ||
            !deps_.session->ocs2())
        {
            return;
        }

        const Joint joint = side == Side::Left ? Joint::HandLeft : Joint::HandRight;
        if (!deps_.hub->joint(joint).usable() || !deps_.hub->jointFresh(joint))
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 骨架%s手数据%s，冻结该臂目标",
                sideName(side),
                deps_.hub->joint(joint).usable() ? "超时" : "缺失");
            return;
        }

        if (!calibrated_)
        {
            if (settling_ &&
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - settle_start_).count() <
                    std::max(0.0, deps_.options.capture_settle_sec))
            {
                return;
            }
            if (!captureCalibration())
            {
                return;
            }
        }

        // WBC 单臂禁用/恢复：全身模式不依赖手柄位姿，直接用实测末端重建。
        const bool suppressed = deps_.session->armSuppressed(side);
        const bool was_suppressed = suppressed_[index(side)];
        suppressed_[index(side)] = suppressed;
        if (suppressed && !was_suppressed && deps_.submitter)
        {
            // 刚进入禁用：交还通道控制权并清掉交接缓存，
            // 免得禁用期间 marker 还被上一轮的目标顶住。
            deps_.submitter->release(side);
        }
        if (suppressed)
        {
            if (!deps_.session->prepareWholeBodyArm(side))
            {
                return; // 仍在禁用：本帧不下发
            }
            // prepare 成功 = 本帧刚恢复。骨架绝对映射没有相对增量，
            // 不重布渐入就会从「禁用时的旧目标」一步跳到当前骨架手位姿；
            // 这里以实测末端为起点，按限速移动到当前手柄/骨架位姿。
            suppressed_[index(side)] = false;
            armRampFromMeasured(side);
            RCLCPP_INFO(node()->get_logger(),
                        "🕹️🦴 %s臂已恢复：以实测末端为起点做接管渐入", sideName(side));
        }
        else if (was_suppressed)
        {
            // 抑制被别的路径解除（没有走 prepare）：同样要以实测为起点渐入。
            armRampFromMeasured(side);
        }

        const Eigen::Vector3d hand_position = deps_.hub->joint(joint).position;
        const Eigen::Quaterniond hand_orientation = deps_.hub->joint(joint).orientation;
        if (!geometryOk(side, hand_position))
        {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 2000,
                                 "🕹️🦴 骨架%s手几何一致性超差，冻结该臂目标", sideName(side));
            return;
        }

        Eigen::Isometry3d T_H_world;
        if (!humanFrame(T_H_world))
        {
            return;
        }
        Skeleton skeleton;
        deform(T_H_world, skeleton);

        const Eigen::Vector3d hand_in_H =
            side == Side::Left ? skeleton.hand_left : skeleton.hand_right;
        const Eigen::Matrix3d R_world_to_H = T_H_world.linear().transpose();
        const Eigen::Matrix3d hand_rot_in_H =
            R_world_to_H * hand_orientation.toRotationMatrix();
        const Eigen::Matrix3d& hand_to_ee =
            side == Side::Left ? hand_to_ee_left_ : hand_to_ee_right_;

        Eigen::Isometry3d T_target_H;
        Eigen::Isometry3d T_marker_H;
        if (!resolveAnchors(T_H_world, T_target_H, T_marker_H))
        {
            return;
        }
        Pose desired;
        desired.position = T_target_H * hand_in_H;
        desired.orientation =
            Eigen::Quaterniond(T_target_H.linear() *
                               Eigen::Quaterniond(hand_rot_in_H * hand_to_ee)
                                   .normalized()
                                   .toRotationMatrix())
                .normalized();

        Pose& lp = side == Side::Left ? left_lp_ : right_lp_;
        bool& primed = side == Side::Left ? left_filter_primed_ : right_filter_primed_;
        lowPass(lp, primed, desired, deps_.options.filter_alpha);

        Pose ramped = lp;
        arms_controller_common::PoseRamp& ramp =
            side == Side::Left ? left_ramp_ : right_ramp_;
        const bool ramping = ramp.update(lp.position, lp.orientation,
                                        std::chrono::steady_clock::now(),
                                        ramped.position, ramped.orientation);
        if (ramping && ramp.lastPlanWasCapped())
        {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(), *node()->get_clock(), 3000,
                "🕹️🦴 %s臂接管渐入超出最长时长 %.1f s，峰值速度会高于设定上限",
                sideName(side), deps_.options.pose_ramp_max_duration_sec);
        }

        const Verdict verdict = deps_.submitter->submit(side, ramped);
        if (verdict.accepted)
        {
            deps_.target_manager->setArmVrActive(side == Side::Left, true);
        }
        else if (isContentionVerdict(verdict.code))
        {
            rearmArmRamp(side);
        }
    }

    void WholeBodyMapper::onSpine3()
    {
        publishBody();
    }

    void WholeBodyMapper::onHead()
    {
        publishHead();
    }

    void WholeBodyMapper::onHand(Side side)
    {
        // 只重算本次更新的一侧，避免另一侧被无谓重发（会干扰冻结追赶判定）。
        publishArm(side);
    }

    void WholeBodyMapper::onFootprint()
    {
        publishBase();
    }

    void WholeBodyMapper::beginTracking()
    {
        calibrated_ = false;
        settling_ = true;
        settle_start_ = std::chrono::steady_clock::now();
        left_filter_primed_ = false;
        right_filter_primed_ = false;
        body_filter_primed_ = false;
        head_filter_primed_ = false;

        deps_.ledger->resetSmoothing();

        // 目标汇聚层仍缓存着上一轮实际发出的位姿，会在控制权换手时从它过渡。
        // 那个位姿已不代表机器人当前状态，必须清掉，起点统一交给渐入锚点。
        if (deps_.target_manager && deps_.target_manager->router())
        {
            deps_.target_manager->router()->invalidate();
        }

        armRamps(/*anchor_at_measured=*/true);
    }

    void WholeBodyMapper::reset()
    {
        calibrated_ = false;
        settling_ = false;
        anchor_valid_ = false;
        base_tracking_latched_ = false;
        left_filter_primed_ = false;
        right_filter_primed_ = false;
        body_filter_primed_ = false;
        head_filter_primed_ = false;
        arm_ref_len_left_ = 0.0;
        arm_ref_len_right_ = 0.0;
        has_last_body_ = false;
        last_head_target_.reset();
        suppressed_ = {false, false};
        deps_.ledger->resetSmoothing();
        resetRamps();

        // 交还臂目标独占标志（消费者是手柄/键盘的 control_input 速度流）。
        if (deps_.target_manager)
        {
            deps_.target_manager->setArmVrActive(true, false);
            deps_.target_manager->setArmVrActive(false, false);
        }
    }

    void WholeBodyMapper::clearTargetCache()
    {
        resetRamps();
        deps_.ledger->resetSmoothing();
    }

    void WholeBodyMapper::rearmArmRamp(Side side)
    {
        if (!deps_.options.pose_ramp_enable)
        {
            return;
        }
        const TargetLedger::Snapshot last = deps_.ledger->last(side);
        arms_controller_common::PoseRamp& ramp =
            side == Side::Left ? left_ramp_ : right_ramp_;
        if (last.valid)
        {
            ramp.armFrom(last.pose.position, last.pose.orientation);
        }
        else
        {
            ramp.reset();
        }
    }

    void WholeBodyMapper::rearmHeadRamp()
    {
        if (!deps_.options.pose_ramp_enable)
        {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        const bool fresh = last_head_target_ &&
            std::chrono::duration<double>(now - last_head_stamp_).count() <= kAnchorMaxAgeSec;
        if (!fresh)
        {
            head_ramp_.reset();
            return;
        }

        const std::string target_frame = controlFrame();
        const std::string& frame = last_head_target_->header.frame_id;
        const Pose pose = poseFromMsg(last_head_target_->pose);
        if (frame.empty() || frame == target_frame)
        {
            head_ramp_.armFrom(pose.position, pose.orientation);
            return;
        }
        Pose transformed;
        if (deps_.rebaser->transform("head", pose, frame, target_frame, transformed))
        {
            head_ramp_.armFrom(transformed.position, transformed.orientation);
        }
        else
        {
            head_ramp_.reset();
        }
    }

    void WholeBodyMapper::stopHeadTracking()
    {
        if (deps_.target_manager)
        {
            deps_.target_manager->setHeadVrActive(false);
        }
    }

    // =========================================================================
    // VrMapping
    // =========================================================================

    VrMapping::VrMapping(Deps deps)
        : deps_(std::move(deps))
    {
    }

    void VrMapping::onHand(Side side, const Pose& pose)
    {
        deps_.arms_mapper->onHand(side, pose);
    }

    void VrMapping::onHead(const Pose& pose)
    {
        deps_.head_mapper->onVrHead(pose);
    }

    void VrMapping::onSpine3()
    {
        deps_.whole_body->onSpine3();
    }

    void VrMapping::onSkeletonHead()
    {
        deps_.whole_body->onHead();
    }

    void VrMapping::onSkeletonHand(Side side)
    {
        deps_.whole_body->onHand(side);
    }

    void VrMapping::onFootprint()
    {
        deps_.whole_body->onFootprint();
    }

    void VrMapping::onSticks(const geometry_msgs::msg::Twist& msg)
    {
        (*deps_.handles)[index(Side::Left)].stick =
            Eigen::Vector2d(msg.linear.x, msg.linear.y);
        (*deps_.handles)[index(Side::Right)].stick =
            Eigen::Vector2d(msg.angular.x, msg.angular.y);

        // 握把边沿、短按窗口与组合键消费都在跟踪器内。
        deps_.grips->update(msg.linear.z > 0.5, msg.angular.z > 0.5);

        // ---- 全身模式：只保留底盘遥控与 WBC 请求推进 ----
        if (deps_.session->wholeBody())
        {
            if (deps_.whole_body_fsm_check)
            {
                deps_.whole_body_fsm_check();
            }
            if (deps_.session->advanceWbcToggle())
            {
                (*deps_.handles)[index(Side::Right)].stick.setZero();
            }
            if (deps_.session->wholeBody() && deps_.chassis->active())
            {
                // 右握把属于 WBC/全身组合键的修饰符，按住时屏蔽右摇杆。
                const bool right_grip = deps_.grips->active(Side::Right);
                if (right_grip)
                {
                    (*deps_.handles)[index(Side::Right)].stick.setZero();
                }
                chassisStick();
            }
            return;
        }

        // ---- 方向抑制：FULL_BODY 下组合键的方向锁存 ----
        if (!deps_.session->fullBody())
        {
            deps_.grips->clearDirectionSuppression();
            deps_.session->clearToggleRequest();
        }
        else
        {
            for (Side side : {Side::Left, Side::Right})
            {
                if (deps_.grips->active(side))
                {
                    deps_.grips->suppressDirection(side);
                }
                const Eigen::Vector2d stick = (*deps_.handles)[index(side)].stick;
                const bool centered = std::abs(stick.x()) <= kStickCenterThreshold &&
                                      std::abs(stick.y()) <= kStickCenterThreshold;
                deps_.grips->releaseDirectionIfCentered(side, centered);
                if (deps_.grips->directionSuppressed(side))
                {
                    // 防止组合输入以及“先松握把、后松摇杆”误驱动末端或底盘。
                    (*deps_.handles)[index(side)].stick.setZero();
                }
            }
        }

        deps_.session->advance();
        if (deps_.session->advanceWbcToggle())
        {
            (*deps_.handles)[index(Side::Right)].stick.setZero();
        }

        // ---- 身体模式请求 pending：必须与摇杆分流无关地推进 ----
        // 解除条件是「控制器确认 + 左摇杆回中」。底盘遥控期间左摇杆被底盘占用，
        // 如果把它放在底盘分支之后，请求永远等不到回中而卡死，后续身体模式
        // 请求会被“上一条仍在等待确认”拒绝。
        const bool body_busy = deps_.session->advanceBodyRequest();

        // ---- 底盘遥控：进入该模式后摇杆不再驱动末端 ----
        if (deps_.chassis->active())
        {
            chassisStick();
            if (!deps_.session->updateMode())
            {
                // 存储态本来不发目标；底盘一动，最后目标就留在世界系旧位置。
                // 这里按跟随系重发一次，让目标与 marker 跟着底盘走。
                deps_.arms_mapper->holdAllAnchorTargets();
            }
            return;
        }

        // ---- 身体模式请求 pending：左摇杆既不给腰部也不给左臂 ----
        if (body_busy)
        {
            deps_.arms_mapper->onStick(Side::Right);
            return;
        }

        // ---- 腰部跟随已确认：左摇杆改控腰部，右摇杆保持右臂 ----
        if (deps_.session->bodyTrackingActive())
        {
            bodyStick();
            deps_.arms_mapper->onStick(Side::Right);
            return;
        }

        // 离开跟随后腰部平面回到默认 XY。
        deps_.session->setBodyPlaneZYaw(false);

        deps_.arms_mapper->onStick(Side::Left);
        deps_.arms_mapper->onStick(Side::Right);
    }

    void VrMapping::bodyStick()
    {
        // 腰部增量直接改 BodyMarker 绝对目标，不依赖双臂的更新/存储状态。
        if (!deps_.session->enabled() || !deps_.target_manager ||
            !deps_.session->bodyTrackingActive())
        {
            // 已经要求了「跟随」却仍被挡下时，说明是 HEAD_FORWARD 把腰部抢走了：
            // 那种模式下腰部由旧式头部耦合约束决定，显式位姿目标会被控制器忽略。
            if (deps_.session->enabled() && deps_.session->ocs2() &&
                deps_.session->wbc().bodyTracking() &&
                deps_.session->wbc().head ==
                    arms_ros2_control_msgs::msg::WbcCurrentState::HEAD_FORWARD)
            {
                RCLCPP_WARN_THROTTLE(
                    deps_.node->get_logger(), *deps_.node->get_clock(), 5000,
                    "🕹️ 头部处于 HEAD_FORWARD：腰部摇杆已停用"
                    "（腰部姿态由头部耦合约束决定，改回 HEAD_TRACKING/DISABLED 才能摇杆控腰）");
            }
            return;
        }

        const Eigen::Vector2d& left = (*deps_.handles)[index(Side::Left)].stick;
        std::array<double, 3> position_delta{0.0, 0.0, 0.0};
        std::array<double, 3> rpy_delta{0.0, 0.0, 0.0};

        if (deps_.session->bodyPlaneZYaw())
        {
            position_delta[2] = -left.y() * deps_.stick_linear_scale * kBodyStickScale;
            rpy_delta[2] = -left.x() * deps_.stick_angular_scale * kBodyStickScale;
        }
        else
        {
            position_delta[0] = -left.y() * deps_.stick_linear_scale * kBodyStickScale;
            position_delta[1] = -left.x() * deps_.stick_linear_scale * kBodyStickScale;
        }

        // 回中时跳过：避免高频空发布刷新 marker 命令时间，永久压制回显。
        if (std::abs(position_delta[0]) < 1e-9 && std::abs(position_delta[1]) < 1e-9 &&
            std::abs(position_delta[2]) < 1e-9 && std::abs(rpy_delta[0]) < 1e-9 &&
            std::abs(rpy_delta[1]) < 1e-9 && std::abs(rpy_delta[2]) < 1e-9)
        {
            return;
        }

        deps_.target_manager->updateBodyMarkerPoseIncremental(position_delta, rpy_delta);
    }

    void VrMapping::chassisStick()
    {
        deps_.chassis->process((*deps_.handles)[index(Side::Left)].stick,
                               (*deps_.handles)[index(Side::Right)].stick,
                               deps_.grips->active(Side::Right));
    }

} // namespace arms_ros2_control::command::vr
