//
// ArmsTargetManager 实现。
//
// 作用：维护 RViz 交互 marker，把拖动/菜单翻译成目标提交，并按状态决定显示。
//
// 记忆点：
//   * marker 只显示，目标一律走 router_；
//   * 拖动 → Intent（SourceId::Rviz, 高优先级），松手后由租约自动交还；
//   * 单次发送模式下拖动只更新预览，菜单“发送目标”才真正下发；
//   * FSM 与 WBC 状态都由统一入口推送，本文件不再自己订阅 fsm_command。
//
#include "arms_target_manager/ArmsTargetManager.h"
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.hpp>
#include <std_msgs/msg/header.hpp>
#include <cmath>
#include <algorithm>
#include <utility>
#include <chrono>

namespace arms_ros2_control::command
{
    ArmsTargetManager::ArmsTargetManager(
        rclcpp::Node::SharedPtr node,
        const bool dualArmMode,
        std::string frameId,
        std::string markerFixedFrame,
        const double publishRate,
        const std::vector<int32_t>& disableAutoUpdateStates,
        const double markerUpdateInterval)
        : node_(std::move(node))
          , dual_arm_mode_(dualArmMode)
          , control_base_frame_(std::move(frameId))
          , marker_fixed_frame_(std::move(markerFixedFrame))
          , publish_rate_(publishRate)
          , disable_auto_update_states_(disableAutoUpdateStates)
          , marker_update_interval_(markerUpdateInterval)
    {
    }

    bool ArmsTargetManager::shouldShowLeftArmMarker() const
    {
        return left_arm_state_ != 0;
    }

    bool ArmsTargetManager::shouldShowRightArmMarker() const
    {
        return right_arm_state_ != 0;
    }

    bool ArmsTargetManager::isBimanualCoupled() const
    {
        return dual_arm_mode_ &&
            scene_ &&
            scene_->exists(MarkerId::ArmLeft) &&
            scene_->exists(MarkerId::ArmRight) &&
            shouldShowLeftArmMarker() &&
            shouldShowRightArmMarker() &&
            (bimanual_state_ == arms_ros2_control_msgs::msg::WbcCurrentState::BIMANUAL_COUPLED);
    }

    bool ArmsTargetManager::shouldStreamPoseCommands() const
    {
        return scene_ &&
            scene_->mode() == MarkerState::Continuous &&
            fsm_state_ != FsmState::MoveJ;
    }

            bool ArmsTargetManager::shouldShowBodyMarker() const
    {
        return fsm_state_ == FsmState::Ocs2 &&
            (body_state_ == arms_ros2_control_msgs::msg::WbcCurrentState::BODY_TRACKING) &&
            head_state_ != arms_ros2_control_msgs::msg::WbcCurrentState::HEAD_FORWARD;
    }

    bool ArmsTargetManager::isBaseTracking() const
    {
        return fsm_state_ == FsmState::Ocs2 &&
            (base_state_ == arms_ros2_control_msgs::msg::WbcCurrentState::BASE_TRACKING);
    }

    bool ArmsTargetManager::shouldShowBaseMarker() const
    {
        // 底盘目标必须画在与控制坐标系一致的世界系里；若 marker 被配置到
        // 机器人本体坐标系，marker 会随底盘一起漂移，无法表达世界目标。
        return isBaseTracking() &&
            (marker_fixed_frame_ == control_base_frame_);
    }

    bool ArmsTargetManager::shouldShowWbcHeadMarker() const
    {
        return scene_ && scene_->headEnabled() &&
            fsm_state_ == FsmState::Ocs2 &&
            head_state_ == arms_ros2_control_msgs::msg::WbcCurrentState::HEAD_TRACKING;
    }

    bool ArmsTargetManager::shouldShowHeadMarker() const
    {
        return shouldShowWbcHeadMarker();
    }

    MarkerScene::Snapshot ArmsTargetManager::markerSnapshot() const
    {
        MarkerScene::Snapshot snapshot;
        snapshot.mode = scene_ ? scene_->mode() : MarkerState::SingleShot;
        snapshot.movej = fsm_state_ == FsmState::MoveJ;
        snapshot.enable_interaction =
            isStateDisabled(static_cast<int32_t>(fsm_state_));
        snapshot.show[markerIndex(MarkerId::ArmLeft)] = shouldShowLeftArmMarker();
        snapshot.show[markerIndex(MarkerId::ArmRight)] = shouldShowRightArmMarker();
        snapshot.show[markerIndex(MarkerId::Head)] = shouldShowWbcHeadMarker();
        snapshot.show[markerIndex(MarkerId::Body)] = shouldShowBodyMarker();
        snapshot.show[markerIndex(MarkerId::Base)] = shouldShowBaseMarker();
        return snapshot;
    }

    /**
     * @brief 记录头部是否正被 VR 驱动
     *
     * 只用于回显抑制与显示刷新：VR 接管**不会**禁用 RViz 拖拽，
     * 手动拖动始终能以高优先级抢占 VR（见 handleMarkerFeedback）。
     */
    void ArmsTargetManager::setHeadVrActive(bool active)
    {
        if (head_vr_active_ == active)
        {
            return;
        }
        head_vr_active_ = active;
        if (router_)
        {
            // VR 接管后不再受上一次手动拖动留下的回显抑制影响。
            router_->clearEchoHold(Channel::Head);
        }
        if (scene_)
        {
            scene_->rebuild();
        }
    }

    void ArmsTargetManager::setArmVrActive(bool is_left, bool active)
    {
        bool& flag = is_left ? left_arm_vr_active_ : right_arm_vr_active_;
        if (flag == active)
        {
            return;
        }
        flag = active;
        if (router_)
        {
            // 只挡摇杆/键盘的速度流；RViz 拖动仍然可用（它是人工覆盖）。
            router_->setBlocked(
                is_left ? Channel::ArmLeft : Channel::ArmRight,
                SourceId::ControlInput, active);
        }
    }
    /**
     * @brief 收到或切换控制器模式状态
     *
     * 根据实际存在的发布者自动选择全身或分体状态，并在状态变化时刷新 marker 显示：
     * 耦合状态变化要用实测位姿重锚，其余变化只需重建形态。
     */
    void ArmsTargetManager::updateControllerState()
    {
        if (!rclcpp::ok(node_->get_node_base_interface()->get_context()))
        {
            return;
        }
        const bool wbc_available =
            wbc_state_sub_ && node_->count_publishers(wbc_state_sub_->get_topic_name()) > 0;
        if (!wbc_available)
        {
            wbc_state_.reset();
        }
        if (!split_state_sub_ || node_->count_publishers(split_state_sub_->get_topic_name()) == 0)
        {
            split_state_.reset();
        }

        const auto& state = wbc_available ? wbc_state_ : split_state_;
        if (state == applied_controller_state_)
        {
            return;
        }
        applied_controller_state_ = state;

        const int prev_left_arm_state = left_arm_state_;
        const int prev_right_arm_state = right_arm_state_;
        const int prev_bimanual_state = bimanual_state_;
        const int prev_body_state = body_state_;
        const int prev_head_state = head_state_;
        const int prev_base_state = base_state_;

        const bool use_wbc_fields = wbc_available && state;
        left_arm_state_ = use_wbc_fields ? state->left_arm_state : ControllerState::ARM_ENABLED;
        right_arm_state_ = use_wbc_fields ? state->right_arm_state : ControllerState::ARM_ENABLED;
        body_state_ = use_wbc_fields ? state->body_state : ControllerState::BODY_FREE;
        head_state_ = use_wbc_fields ? state->head_state : ControllerState::HEAD_DISABLED;
        base_state_ = use_wbc_fields ? state->base_state : ControllerState::BASE_LOCKED;
        bimanual_state_ = state ? state->bimanual_state : ControllerState::BIMANUAL_INDEPENDENT;

        const bool bimanual_state_changed = (prev_bimanual_state != bimanual_state_);

        if (bimanual_state_changed)
        {
            // Prefer measured EE: during coupling the right arm tracks the constraint,
            // not a possibly stale right_current_target / marker pose.
            if (scene_)
            {
                scene_->refreshArmsFromMeasured();
            }
        }

        if (prev_left_arm_state != left_arm_state_ ||
            prev_right_arm_state != right_arm_state_ ||
            prev_body_state != body_state_ || prev_head_state != head_state_ ||
            prev_base_state != base_state_)
        {
            if (scene_)
            {
                scene_->rebuild();
            }
        }
    }

    /**
     * @brief 构造并初始化所有 marker、菜单、TF 订阅与目标路由
     * @param pub_left_target 左臂连续目标发布器
     * @param pub_left_target_stamped 左臂单次目标发布器
     * @param pub_right_target 右臂连续目标发布器（单臂模式可为空）
     * @param pub_right_target_stamped 右臂单次目标发布器（单臂模式可为空）
     */
    void ArmsTargetManager::initialize(
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub_left_target,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_left_target_stamped,
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub_right_target,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_right_target_stamped)
    {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        // Feed Buffer from relative topics so __ns alone reaches /<ns>/tf (Isaac dual).
        // TransformListener hard-binds absolute /tf and misses namespaced trees.
        std::string tf_topic = "tf";
        std::string tf_static_topic = "tf_static";
        if (!node_->has_parameter("tf_topic")) {
            node_->declare_parameter("tf_topic", tf_topic);
        }
        if (!node_->has_parameter("tf_static_topic")) {
            node_->declare_parameter("tf_static_topic", tf_static_topic);
        }
        tf_topic = node_->get_parameter("tf_topic").as_string();
        tf_static_topic = node_->get_parameter("tf_static_topic").as_string();
        tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_topic,
            rclcpp::QoS(rclcpp::KeepLast(100)).best_effort().durability_volatile(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
                for (const auto& t : msg->transforms) {
                    tf_buffer_->setTransform(t, "isaac_tf_authority", false);
                }
            });
        tf_static_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_static_topic,
            rclcpp::QoS(rclcpp::KeepLast(100)).transient_local().reliable(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
                for (const auto& t : msg->transforms) {
                    tf_buffer_->setTransform(t, "isaac_tf_authority", true);
                }
            });
        RCLCPP_DEBUG(node_->get_logger(),
                     "TF buffer topics %s %s ns=%s",
                     tf_topic.c_str(), tf_static_topic.c_str(),
                     node_->get_namespace());

        // 目标汇聚器：只有它会发布 left_target / right_target / head_target / body_target。
        TargetRouter::Config router_config;
        router_config.control_frame = control_base_frame_;
        router_config.marker_frame = marker_fixed_frame_;
        router_config.dual_arm = dual_arm_mode_;
        router_config.publish_rate = publish_rate_;
        router_ = std::make_unique<TargetRouter>(node_, tf_buffer_, router_config);
        router_->start(pub_left_target, pub_left_target_stamped,
                       pub_right_target, pub_right_target_stamped);

        // 显示场景：只做 marker/菜单/节流；显示策略由本类的快照提供。
        MarkerScene::Ports scene_ports;
        scene_ports.snapshot = [this]() { return markerSnapshot(); };
        scene_ports.on_feedback =
            [this](const MarkerScene::FeedbackPtr& feedback)
            {
                handleMarkerFeedback(feedback);
            };
        scene_ports.on_send =
            [this](MarkerId id) { sendTargetPose(id); };
        scene_ports.on_toggle_mode = [this]() { togglePublishMode(); };
        scene_ports.on_send_dual = [this]() { sendDualArmTargetPose(); };
        scene_ = std::make_unique<MarkerScene>(
            node_, tf_buffer_, marker_fixed_frame_, dual_arm_mode_,
            marker_update_interval_, std::move(scene_ports));

        // 实测位姿每条话题只订阅一次：显示刷新、模式边界缓存与 VR 转发共用同一帧。
        subscribeMeasured(MeasuredSlot::ArmLeft, "left_current_pose");
        if (dual_arm_mode_)
        {
            subscribeMeasured(MeasuredSlot::ArmRight, "right_current_pose");
        }
        subscribeMeasured(MeasuredSlot::Body, "body_current_pose");
        // 头部实测位姿只用于模式边界的期望位姿对齐（进入 OCS2 时把“期望”拉回实测）。
        // VR 侧另有一条订阅喂 InputHub（vr::DeviceInput），两条互不影响。
        subscribeMeasured(MeasuredSlot::Head, "head_current_pose");

        // 显示层只负责“把目标画出来”，发布与回显规则都在 router_ 里。
        router_->setView(Channel::ArmLeft,
                         [this](const geometry_msgs::msg::Pose& pose)
                         {
                             if (scene_)
                             {
                                 scene_->setPose(MarkerId::ArmLeft, pose);
                             }
                         });
        router_->setView(Channel::ArmRight,
                         [this](const geometry_msgs::msg::Pose& pose)
                         {
                             if (scene_)
                             {
                                 scene_->setPose(MarkerId::ArmRight, pose);
                             }
                         });
        router_->setView(Channel::Head,
                         [this](const geometry_msgs::msg::Pose& pose)
                         {
                             if (scene_)
                             {
                                 scene_->setPose(MarkerId::Head, pose);
                             }
                         });
        router_->setView(Channel::Body,
                         [this](const geometry_msgs::msg::Pose& pose)
                         {
                             if (scene_)
                             {
                                 scene_->setPose(MarkerId::Body, pose);
                             }
                         });
        router_->setView(Channel::Base,
                         [this](const geometry_msgs::msg::Pose& pose)
                         {
                             if (scene_)
                             {
                                 scene_->setPose(MarkerId::Base, pose);
                             }
                         });

        if (scene_)
        {
            scene_->start();
        }

        createPublishersAndSubscribers();
    }

    /**
     * @brief 把 RViz 的交互事件翻成一次目标提交
     *
     * 拖动全部走 SourceId::Rviz（高优先级，租约 500 ms）：连续模式下直接下发，
     * 单次模式只写预览，等菜单“发送目标”。
     */
    void ArmsTargetManager::handleMarkerFeedback(
        const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback)
    {
        if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::KEEP_ALIVE ||
            feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MENU_SELECT ||
            feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::BUTTON_CLICK)
        {
            return;
        }

        const std::string source_frame_id = feedback->header.frame_id;
        const std::string marker_name = feedback->marker_name;

        // 拖动一次提交一次目标；控制权在 500ms 内保持，松手后自动交还给原来的控制来源。
        auto submit_drag = [this](Channel channel, const geometry_msgs::msg::Pose& pose,
                                  bool publish)
        {
            Intent intent;
            intent.channel = channel;
            intent.source = SourceId::Rviz;
            intent.priority = Priority::High;
            intent.position = Eigen::Vector3d(
                pose.position.x, pose.position.y, pose.position.z);
            intent.orientation = Eigen::Quaterniond(
                pose.orientation.w, pose.orientation.x,
                pose.orientation.y, pose.orientation.z);
            intent.frame = marker_fixed_frame_;
            intent.lease = std::chrono::milliseconds(500);
            intent.publish = publish;
            return router_->submit(intent);
        };

        if (marker_name == "left_arm_target" && scene_ && scene_->exists(MarkerId::ArmLeft))
        {
            if (!shouldShowLeftArmMarker())
            {
                return;
            }

            const geometry_msgs::msg::Pose new_pose =
                scene_->handleFeedback(MarkerId::ArmLeft, feedback, source_frame_id);

            if (!shouldStreamPoseCommands())
            {
                // 非连续模式：只更新预览目标，菜单“发送目标”时再真正下发。
                submit_drag(Channel::ArmLeft, new_pose, false);
                return;
            }

            const geometry_msgs::msg::Pose old_left_pose = scene_->pose(MarkerId::ArmLeft);
            geometry_msgs::msg::Pose old_right_pose;
            const bool can_follow_right = isBimanualCoupled();
            if (can_follow_right)
            {
                old_right_pose = scene_->pose(MarkerId::ArmRight);
            }

            const Verdict verdict = submit_drag(Channel::ArmLeft, new_pose, true);
            if (!verdict.accepted)
            {
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "左臂拖动未生效：%s", verdict.reason);
                return;
            }

            if (can_follow_right)
            {
                scene_->followCoupled(
                    MarkerId::ArmLeft, old_left_pose, old_right_pose, new_pose);
            }
        }
        else if (marker_name == "right_arm_target" && scene_ && scene_->exists(MarkerId::ArmRight))
        {
            if (!shouldShowRightArmMarker())
            {
                return;
            }

            const geometry_msgs::msg::Pose new_pose =
                scene_->handleFeedback(MarkerId::ArmRight, feedback, source_frame_id);

            if (!shouldStreamPoseCommands())
            {
                submit_drag(Channel::ArmRight, new_pose, false);
                return;
            }

            const geometry_msgs::msg::Pose old_right_pose = scene_->pose(MarkerId::ArmRight);
            geometry_msgs::msg::Pose old_left_pose;
            const bool can_follow_left = isBimanualCoupled();
            if (can_follow_left)
            {
                old_left_pose = scene_->pose(MarkerId::ArmLeft);
            }

            const Verdict verdict = submit_drag(Channel::ArmRight, new_pose, true);
            if (!verdict.accepted)
            {
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "右臂拖动未生效：%s", verdict.reason);
                return;
            }

            if (can_follow_left)
            {
                scene_->followCoupled(
                    MarkerId::ArmRight, old_right_pose, old_left_pose, new_pose);
            }
        }
        else if (marker_name == "head_target")
        {
            if (!shouldShowWbcHeadMarker())
            {
                return;
            }

            // 头部与手臂一致：六自由度，位置与姿态都可以拖动。
            const geometry_msgs::msg::Pose new_pose =
                scene_ ? scene_->transformToFrame(feedback->pose, source_frame_id)
                       : feedback->pose;
            if (!shouldStreamPoseCommands())
            {
                submit_drag(Channel::Head, new_pose, false);
                return;
            }

            const Verdict verdict = submit_drag(Channel::Head, new_pose, true);
            if (!verdict.accepted)
            {
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "头部拖动未生效：%s", verdict.reason);
            }
        }
        else if (marker_name == "body_target" && scene_ && scene_->exists(MarkerId::Body))
        {
            if (!shouldShowBodyMarker())
            {
                return;
            }

            const geometry_msgs::msg::Pose new_pose =
                scene_->handleFeedback(MarkerId::Body, feedback, source_frame_id);

            if (!shouldStreamPoseCommands())
            {
                submit_drag(Channel::Body, new_pose, false);
                return;
            }

            const Verdict verdict = submit_drag(Channel::Body, new_pose, true);
            if (!verdict.accepted)
            {
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "胸部拖动未生效：%s", verdict.reason);
            }
        }
        else if (marker_name == "base_target" && scene_ && scene_->exists(MarkerId::Base))
        {
            if (!shouldShowBaseMarker())
            {
                return;
            }

            const geometry_msgs::msg::Pose new_pose =
                scene_->handleFeedback(MarkerId::Base, feedback, source_frame_id);

            if (!shouldStreamPoseCommands())
            {
                submit_drag(Channel::Base, new_pose, false);
                return;
            }

            const Verdict verdict = submit_drag(Channel::Base, new_pose, true);
            if (!verdict.accepted)
            {
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "底盘拖动未生效：%s", verdict.reason);
            }
        }
        else
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Unknown marker name in feedback: '%s'",
                        marker_name.c_str());
        }
    }

    void ArmsTargetManager::togglePublishMode()
    {
        if (fsm_state_ == FsmState::MoveJ)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Continuous publish is not available in MOVEJ; use 发送目标 for a one-shot IK MoveL");
            return;
        }
        if (!scene_)
        {
            return;
        }

        const MarkerState previous_mode = scene_->mode();
        scene_->setMode(previous_mode == MarkerState::SingleShot
                            ? MarkerState::Continuous
                            : MarkerState::SingleShot);
        scene_->rebuild();

        if (previous_mode == MarkerState::SingleShot &&
            scene_->mode() == MarkerState::Continuous)
        {
            refreshArmMarkersFromLatestCurrentTargets();
        }
    }

    MarkerState ArmsTargetManager::getCurrentMode() const
    {
        return scene_ ? scene_->mode() : MarkerState::SingleShot;
    }

    void ArmsTargetManager::sendTargetPose(MarkerId id)
    {
        const bool is_arm = (id == MarkerId::ArmLeft || id == MarkerId::ArmRight);
        // 双臂耦合下，任一侧“发送目标”都统一发送双臂，避免只更新单臂
        // 导致后续模式切换时另一侧 marker 回跳。
        const bool coupled =
            dual_arm_mode_ && is_arm &&
            (bimanual_state_ == arms_ros2_control_msgs::msg::WbcCurrentState::BIMANUAL_COUPLED) &&
            shouldShowLeftArmMarker() &&
            shouldShowRightArmMarker();
        if (coupled)
        {
            sendDualArmTargetPose();
            return;
        }

        switch (id)
        {
            case MarkerId::ArmLeft:
                if (shouldShowLeftArmMarker())
                {
                    router_->publishNow(Channel::ArmLeft, true);
                }
                return;
            case MarkerId::ArmRight:
                if (shouldShowRightArmMarker())
                {
                    router_->publishNow(Channel::ArmRight, true);
                }
                return;
            case MarkerId::Head:
                if (shouldShowWbcHeadMarker())
                {
                    router_->publishNow(Channel::Head, true);
                }
                return;
            case MarkerId::Body:
                sendBodyTargetPose();
                return;
            case MarkerId::Base:
                if (!shouldShowBaseMarker())
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Cannot send base target pose: base marker not available");
                    return;
                }
                router_->publishNow(Channel::Base, true);
                return;
            default:
                return;
        }
    }

    void ArmsTargetManager::sendDualArmTargetPose()
    {
        if (!dual_arm_mode_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Cannot send dual arm target pose: dual arm mode not enabled");
            return;
        }

        if (!shouldShowLeftArmMarker() || !shouldShowRightArmMarker())
        {
            RCLCPP_WARN(node_->get_logger(), "Cannot send dual arm target pose: one or both arm markers are hidden");
            return;
        }

        // 左/右臂目标已由 router_ 缓存并换算到控制坐标系，这里只负责合成一条 Path。
        const bool include_body =
            (scene_ && scene_->exists(MarkerId::Body) && shouldShowBodyMarker());
        if (!router_->publishDual(include_body))
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Cannot send dual arm target pose: target not ready");
        }
    }

    void ArmsTargetManager::sendBodyTargetPose()
    {
        if (!scene_ || !scene_->exists(MarkerId::Body) || !shouldShowBodyMarker())
        {
            RCLCPP_WARN(node_->get_logger(), "Cannot send body target pose: body marker not available");
            return;
        }

        router_->publishNow(Channel::Body, true);
    }

    void ArmsTargetManager::refreshArmMarkersFromLatestCurrentTargets()
    {
        if (!router_)
        {
            return;
        }
        if (shouldShowLeftArmMarker())
        {
            router_->refreshViewFromLastCommand(Channel::ArmLeft);
        }
        if (dual_arm_mode_ && shouldShowRightArmMarker())
        {
            router_->refreshViewFromLastCommand(Channel::ArmRight);
        }
    }

    void ArmsTargetManager::createPublishersAndSubscribers()
    {
        // FSM 与控制器模式各自订阅，本类直接持有状态。
        // 早先这两条由 FsmClient / HumanoidModeClient 两个包装类持有，但它们都只有
        // 少数几个消费者，却要引入 attach + observer token 的整套生命周期仪式。
        fsm_state_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            stringParam(node_.get(), "fsm_state_topic", "fsm_state"),
            stateTopicQos(),
            [this](const std_msgs::msg::Int32::SharedPtr msg)
            {
                if (msg)
                {
                    onFsmState(msg->data);
                }
            });

        const std::string wbc_controller =
            stringParam(node_.get(), "wbc_controller_name", "ocs2_wbc_controller");
        wbc_state_sub_ = node_->create_subscription<ControllerState>(
            wbcStateTopic(wbc_controller), stateTopicQos(),
            [this](ControllerState::ConstSharedPtr msg)
            {
                wbc_state_ = std::move(msg);
                updateControllerState();
            });
        split_state_sub_ = node_->create_subscription<ControllerState>(
            "ocs2_arm_controller/current_state", stateTopicQos(),
            [this](ControllerState::ConstSharedPtr msg)
            {
                split_state_ = std::move(msg);
                updateControllerState();
            });

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 状态订阅：%s（默认 %s）、%s、ocs2_arm_controller/current_state",
                    stringParam(node_.get(), "fsm_state_topic", "fsm_state").c_str(),
                    fsmStateName(fsm_state_), wbcStateTopic(wbc_controller).c_str());

        // 胸部关节目标只在“禁止自动更新”的状态下才需要驱动双臂显示：
        // 那些状态下控制器直接驱动关节，末端 marker 必须跟着走。
        if (scene_)
        {
            scene_->watchBodyJointTarget(
                body_controller_name_,
                [this]() { return isStateDisabled(static_cast<int32_t>(fsm_state_)); });
        }
    }

    /**
     * @brief 摇杆/键盘能不能给这条手臂发速度
     * @param is_left true=左臂
     * @return false 表示被 VR 或手动拖动占着
     */
    bool ArmsTargetManager::canAcceptSpeedCommand(bool is_left) const
    {
        if (!router_)
        {
            return true;
        }
        return router_->canWrite(
            is_left ? Channel::ArmLeft : Channel::ArmRight,
            SourceId::ControlInput);
    }

    /**
     * @brief 收到控制器报的 FSM 状态
     *
     * 非法值直接丢弃；与当前值相同时不做任何事，避免重复重建 marker。
     * 状态只认 fsm_state：控制器的 checkChange() 才是唯一真相，它还可能因为
     * 碰撞检测主动把机器拉回 HOLD。
     */
    void ArmsTargetManager::onFsmState(int32_t code)
    {
        if (code < 0 || code > static_cast<int32_t>(FsmState::MoveJ))
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 5000,
                "🕹️ 忽略非法的 fsm_state 值 %d", code);
            return;
        }

        const bool first = !has_fsm_state_;
        has_fsm_state_ = true;

        const auto next = static_cast<FsmState>(code);
        if (next == fsm_state_ && !first)
        {
            return;
        }

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ FSM：%s → %s",
                    fsmStateName(fsm_state_), fsmStateName(next));
        applyFsmState(next);
    }

    /**
     * @brief 把 FSM 状态应用到 marker 形态、菜单与可见性
     */
    void ArmsTargetManager::applyFsmState(FsmState state)
    {
        const FsmState previous = fsm_state_;
        fsm_state_ = state;

        // 进入 OCS2 是「期望位姿重新成为真值」的时刻：上一轮遗留的拖动预览、
        // 最后一次发布值都作废，统一对齐到机器人当前实测位姿。
        // 这样单次发送与切换到连续发布都不会再把 marker 甩回旧位置，RViz 手工
        // 操作与 VR 看到的是同一个期望位姿。
        if (state == FsmState::Ocs2 && previous != state)
        {
            const int synced = resetTargetsToMeasured();
            RCLCPP_INFO(node_->get_logger(),
                        "🎯 进入 OCS2：%d 条通道的期望位姿已对齐到实测位姿", synced);
        }

        // MOVEJ 下强制回到单次发布：连续发布会让关节目标被末端目标覆盖。
        if (scene_ && state == FsmState::MoveJ &&
            scene_->mode() == MarkerState::Continuous)
        {
            scene_->setMode(MarkerState::SingleShot);
        }

        if (scene_)
        {
            scene_->rebuild();
        }
    }

    int ArmsTargetManager::resetTargetsToMeasured()
    {
        if (!router_)
        {
            return 0;
        }

        int synced = 0;
        const auto apply = [this, &synced](Channel channel, MeasuredSlot slot)
        {
            const auto& measured = measured_[static_cast<std::size_t>(slot)];
            if (!measured)
            {
                return;
            }
            if (router_->resetChannelToMeasured(channel, *measured))
            {
                ++synced;
            }
        };
        apply(Channel::ArmLeft, MeasuredSlot::ArmLeft);
        if (dual_arm_mode_)
        {
            apply(Channel::ArmRight, MeasuredSlot::ArmRight);
        }
        apply(Channel::Body, MeasuredSlot::Body);
        apply(Channel::Head, MeasuredSlot::Head);

        if (synced == 0 && scene_)
        {
            // 没有可用实测位姿（例如话题还没起来）：退回显示层的实测缓存，
            // 至少保证 marker 不会停在上一轮的拖定位姿上。
            scene_->refreshArmsFromMeasured();
        }
        return synced;
    }

    void ArmsTargetManager::setCurrentPoseCallback(
        const std::string& armType,
        std::function<void(const geometry_msgs::msg::PoseStamped::ConstSharedPtr&)> callback)
    {
        std::optional<MeasuredSlot> slot;
        if (armType == "left")
        {
            slot = MeasuredSlot::ArmLeft;
        }
        else if (armType == "right" && dual_arm_mode_)
        {
            slot = MeasuredSlot::ArmRight;
        }
        else if (armType == "body")
        {
            slot = MeasuredSlot::Body;
        }
        if (!slot || !callback)
        {
            return;
        }

        const std::size_t index = static_cast<std::size_t>(*slot);
        measured_forward_[index] = std::move(callback);

        // 晚注册：已经有缓存帧时立刻回放一次，否则消费者要等下一帧才有数据。
        if (measured_[index])
        {
            measured_forward_[index](
                std::make_shared<geometry_msgs::msg::PoseStamped>(*measured_[index]));
        }
    }

    /**
     * @brief 为某个槽位建立实测位姿订阅
     *
     * 一帧到达时做三件事，顺序固定：先缓存（模式边界要用），再刷新显示
     * （显示有自己的 30 Hz 节流），最后转发给外部（VR 需要每一帧）。
     */
    void ArmsTargetManager::subscribeMeasured(MeasuredSlot slot,
                                              const std::string& topic)
    {
        const std::size_t index = static_cast<std::size_t>(slot);
        if (topic.empty() || measured_subscriptions_[index])
        {
            return;
        }

        measured_subscriptions_[index] =
            node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                topic, 10,
                [this, slot](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
                {
                    if (!msg)
                    {
                        return;
                    }
                    const std::size_t i = static_cast<std::size_t>(slot);
                    measured_[i] = *msg;

                    if (scene_)
                    {
                        switch (slot)
                        {
                            case MeasuredSlot::ArmLeft:
                                scene_->updateArmFromMeasured(true, msg);
                                break;
                            case MeasuredSlot::ArmRight:
                                scene_->updateArmFromMeasured(false, msg);
                                break;
                            case MeasuredSlot::Body:
                                scene_->updateBodyFromMeasured(msg);
                                break;
                            case MeasuredSlot::Head:
                            case MeasuredSlot::Count:
                                // 头部只缓存：marker 位姿由 sink 的回显/预览决定。
                                break;
                        }
                    }

                    if (measured_forward_[i])
                    {
                        measured_forward_[i](msg);
                    }
                });

        RCLCPP_INFO(node_->get_logger(), "🕹️ 实测位姿订阅：%s", topic.c_str());
    }

    bool ArmsTargetManager::isStateDisabled(int32_t state) const
    {
        return std::find(disable_auto_update_states_.begin(), disable_auto_update_states_.end(), state) !=
            disable_auto_update_states_.end();
    }

    /**
     * @brief 按增量移动胸部 marker
     * @return false 表示肢体 marker 不可用或当前状态不允许
     */
    bool ArmsTargetManager::updateBodyMarkerPoseIncremental(
        const std::array<double, 3>& positionDelta,
        const std::array<double, 3>& rpyDelta)
    {
        if (!scene_ || !scene_->exists(MarkerId::Body) || !shouldShowBodyMarker())
        {
            // 摇杆命令被静默丢弃最难排查，这里把缺失的那个前提打出来。
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 5000,
                "🕹️ 腰部摇杆被忽略：FSM=%s、身体状态=%d（需要 %d=跟随）、头部状态=%d"
                "（%d=HEAD_FORWARD 时腰部由旧式头部耦合约束接管）",
                fsmStateName(fsm_state_), body_state_,
                arms_ros2_control_msgs::msg::WbcCurrentState::BODY_TRACKING,
                head_state_,
                arms_ros2_control_msgs::msg::WbcCurrentState::HEAD_FORWARD);
            return false;
        }

        geometry_msgs::msg::Pose current_pose = scene_->pose(MarkerId::Body);

        current_pose.position.x += positionDelta[0];
        current_pose.position.y += positionDelta[1];
        current_pose.position.z += positionDelta[2];

        if (std::abs(rpyDelta[0]) > 0.001 || std::abs(rpyDelta[1]) > 0.001 || std::abs(rpyDelta[2]) > 0.001)
        {
            Eigen::Quaterniond current_quat(
                current_pose.orientation.w,
                current_pose.orientation.x,
                current_pose.orientation.y,
                current_pose.orientation.z
            );

            Eigen::AngleAxisd rollAngle(rpyDelta[0], Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd pitchAngle(rpyDelta[1], Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd yawAngle(rpyDelta[2], Eigen::Vector3d::UnitZ());

            Eigen::Quaterniond rotationIncrement = yawAngle * pitchAngle * rollAngle;

            current_quat = rotationIncrement * current_quat;
            current_quat.normalize();

            current_pose.orientation.w = current_quat.w();
            current_pose.orientation.x = current_quat.x();
            current_pose.orientation.y = current_quat.y();
            current_pose.orientation.z = current_quat.z();
        }

        Intent intent;
        intent.channel = Channel::Body;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = Eigen::Vector3d(
            current_pose.position.x, current_pose.position.y, current_pose.position.z);
        intent.orientation = Eigen::Quaterniond(
            current_pose.orientation.w, current_pose.orientation.x,
            current_pose.orientation.y, current_pose.orientation.z);
        intent.frame = marker_fixed_frame_;
        intent.lease = std::chrono::milliseconds(500);
        intent.publish = shouldStreamPoseCommands();
        return router_->submit(intent).accepted;
    }

    bool ArmsTargetManager::setBodyMarkerPose(const geometry_msgs::msg::Pose& pose)
    {
        if (!scene_ || !scene_->exists(MarkerId::Body) || !shouldShowBodyMarker())
        {
            return false;
        }

        // pose 由调用方给出，表达在 marker 固定系（marker_fixed_frame_，通常是 world）。
        // 发布 /body_target 时由 router_ 统一换算到 control_base_frame_
        // （下游 OCS2 模型的 base_frame_），两者不能混用。
        Intent intent;
        intent.channel = Channel::Body;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = Eigen::Vector3d(
            pose.position.x, pose.position.y, pose.position.z);
        intent.orientation = Eigen::Quaterniond(
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z);
        intent.frame = marker_fixed_frame_;
        intent.lease = std::chrono::milliseconds(500);
        intent.publish = shouldStreamPoseCommands();
        return router_->submit(intent).accepted;
    }

    bool ArmsTargetManager::setBaseMarkerPose(const geometry_msgs::msg::Pose& pose)
    {
        // 底盘只有平面三自由度：这里只消费 x / y / yaw，z 与 roll/pitch 由调用方置零。
        // 锁定与随动没有显式位姿目标；锚定必须建在世界系上，因此复用 marker 的可见性条件
        // （FSM=OCS2、BASE_TRACKING、marker 系与控制系一致）。
        if (!shouldShowBaseMarker())
        {
            return false;
        }

        // pose 表达在 marker 固定系（marker_fixed_frame_，通常是 world）；
        // 发布 /base_target 时由 router_ 统一换算到 control_base_frame_。
        Intent intent;
        intent.channel = Channel::Base;
        intent.source = SourceId::Vr;
        intent.priority = Priority::Normal;
        intent.position = Eigen::Vector3d(
            pose.position.x, pose.position.y, pose.position.z);
        intent.orientation = Eigen::Quaterniond(
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z);
        intent.frame = marker_fixed_frame_;
        intent.lease = std::chrono::milliseconds(500);
        intent.publish = shouldStreamPoseCommands();
        return router_->submit(intent).accepted;
    }

} // namespace arms_ros2_control::command
