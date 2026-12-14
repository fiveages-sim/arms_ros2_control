#include "arms_target_manager/ArmsTargetManager.h"
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/utils.h>
#include <std_msgs/msg/header.hpp>
#include <cmath>
#include <algorithm>
#include <utility>
#include <chrono>

namespace arms_ros2_control::command
{
    namespace
    {
        Channel markerToChannel(MarkerId id)
        {
            switch (id)
            {
                case MarkerId::ArmLeft:
                    return Channel::ArmLeft;
                case MarkerId::ArmRight:
                    return Channel::ArmRight;
                case MarkerId::Head:
                    return Channel::Head;
                case MarkerId::Body:
                    return Channel::Body;
                case MarkerId::Base:
                    return Channel::Base;
                case MarkerId::Count:
                    return Channel::ArmLeft;
            }
            return Channel::ArmLeft;
        }
    } // namespace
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
        // 底盘目标须画在与控制系一致的世界系中，否则 marker 会随本体漂移。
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
        snapshot.base_lateral = has_holonomic_base_;
        snapshot.show[markerIndex(MarkerId::ArmLeft)] = shouldShowLeftArmMarker();
        snapshot.show[markerIndex(MarkerId::ArmRight)] = shouldShowRightArmMarker();
        snapshot.show[markerIndex(MarkerId::Head)] = shouldShowWbcHeadMarker();
        snapshot.show[markerIndex(MarkerId::Body)] = shouldShowBodyMarker();
        snapshot.show[markerIndex(MarkerId::Base)] = shouldShowBaseMarker();
        return snapshot;
    }

    void ArmsTargetManager::setHeadVrActive(bool active)
    {
        if (head_vr_active_ == active)
        {
            return;
        }
        head_vr_active_ = active;
        if (router_)
        {
            // VR 接管时立即清除手动拖动留下的回显抑制。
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
            // 仅阻塞摇杆/键盘速度流，保留 RViz 调试拖动的高优先级抢占。
            router_->setBlocked(
                is_left ? Channel::ArmLeft : Channel::ArmRight,
                SourceId::ControlInput, active);
        }
    }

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
            resetArmsToMeasured();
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

        TargetRouter::Config router_config;
        router_config.control_frame = control_base_frame_;
        router_config.marker_frame = marker_fixed_frame_;
        router_config.dual_arm = dual_arm_mode_;
        router_config.publish_rate = publish_rate_;
        router_ = std::make_unique<TargetRouter>(node_, tf_buffer_, router_config);
        router_->start(pub_left_target, pub_left_target_stamped,
                       pub_right_target, pub_right_target_stamped);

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
        scene_ports.on_pose_synced =
            [this](MarkerId id, const geometry_msgs::msg::Pose& pose)
            {
                if (router_)
                {
                    router_->resetChannelToPose(
                        markerToChannel(id), pose, marker_fixed_frame_);
                }
            };
        scene_ = std::make_unique<MarkerScene>(
            node_, tf_buffer_, marker_fixed_frame_, dual_arm_mode_,
            marker_update_interval_, std::move(scene_ports));

        subscribeMeasured(MeasuredSlot::ArmLeft, "left_current_pose");
        if (dual_arm_mode_)
        {
            subscribeMeasured(MeasuredSlot::ArmRight, "right_current_pose");
        }
        subscribeMeasured(MeasuredSlot::Body, "body_current_pose");
        subscribeMeasured(MeasuredSlot::Head, "head_current_pose");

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

        syncEchoPolicy();
        createPublishersAndSubscribers();
    }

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

        // 拖动提交高优先级 Intent，租约 500ms，松手后自动释放控制权。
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

        auto handle_arm_drag =
            [this, &submit_drag, &feedback, &source_frame_id](
                MarkerId moved_id, MarkerId follower_id,
                Channel moved_ch, Channel follower_ch, const char* label)
        {
            const geometry_msgs::msg::Pose new_pose =
                scene_->handleFeedback(moved_id, feedback, source_frame_id);

            const geometry_msgs::msg::Pose old_moved =
                router_->stagedPoseInFrame(moved_ch, marker_fixed_frame_)
                    .value_or(scene_->pose(moved_id));
            geometry_msgs::msg::Pose old_follower;
            const bool coupled = isBimanualCoupled();
            if (coupled)
            {
                old_follower =
                    router_->stagedPoseInFrame(follower_ch, marker_fixed_frame_)
                        .value_or(scene_->pose(follower_id));
            }

            const bool publish = shouldStreamPoseCommands();
            const Verdict verdict = submit_drag(moved_ch, new_pose, publish);
            if (!verdict.accepted)
            {
                if (publish)
                {
                    RCLCPP_WARN_THROTTLE(
                        node_->get_logger(), *node_->get_clock(), 2000,
                        "%s拖动未生效：%s", label, verdict.reason);
                }
                return;
            }

            if (coupled)
            {
                const geometry_msgs::msg::Pose new_follower =
                    MarkerScene::computeCoupledPose(old_moved, old_follower, new_pose);
                submit_drag(follower_ch, new_follower, /*publish=*/false);
            }
        };

        if (marker_name == "left_arm_target" && scene_ && scene_->exists(MarkerId::ArmLeft))
        {
            if (!shouldShowLeftArmMarker())
            {
                return;
            }
            handle_arm_drag(MarkerId::ArmLeft, MarkerId::ArmRight,
                            Channel::ArmLeft, Channel::ArmRight, "左臂");
        }
        else if (marker_name == "right_arm_target" && scene_ && scene_->exists(MarkerId::ArmRight))
        {
            if (!shouldShowRightArmMarker())
            {
                return;
            }
            handle_arm_drag(MarkerId::ArmRight, MarkerId::ArmLeft,
                            Channel::ArmRight, Channel::ArmLeft, "右臂");
        }
        else if (marker_name == "head_target")
        {
            if (!shouldShowWbcHeadMarker())
            {
                return;
            }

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
        syncEchoPolicy();

        if (previous_mode == MarkerState::SingleShot &&
            scene_->mode() == MarkerState::Continuous)
        {
            alignTargetsToReportedOrMeasured();
        }
    }

    MarkerState ArmsTargetManager::getCurrentMode() const
    {
        return scene_ ? scene_->mode() : MarkerState::SingleShot;
    }

    void ArmsTargetManager::sendTargetPose(MarkerId id)
    {
        const bool is_arm = (id == MarkerId::ArmLeft || id == MarkerId::ArmRight);
        // 双臂耦合时同步发送双臂，保持两侧目标一致。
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
                if (shouldShowLeftArmMarker() && !router_->publishNow(Channel::ArmLeft, true))
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Cannot send left arm target pose: target not ready");
                }
                return;
            case MarkerId::ArmRight:
                if (shouldShowRightArmMarker() && !router_->publishNow(Channel::ArmRight, true))
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Cannot send right arm target pose: target not ready");
                }
                return;
            case MarkerId::Head:
                if (shouldShowWbcHeadMarker() && !router_->publishNow(Channel::Head, true))
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Cannot send head target pose: target not ready");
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
                if (!router_->publishNow(Channel::Base, true))
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Cannot send base target pose: target not ready");
                }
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

        if (!router_->publishNow(Channel::Body, true))
        {
            RCLCPP_WARN(node_->get_logger(), "Cannot send body target pose: target not ready");
        }
    }

    void ArmsTargetManager::syncEchoPolicy()
    {
        if (router_)
        {
            router_->setEchoToView(shouldStreamPoseCommands());
        }
    }

    void ArmsTargetManager::resetArmsToMeasured()
    {
        if (!router_)
        {
            if (scene_)
            {
                scene_->refreshArmsFromMeasured();
            }
            return;
        }

        int synced = 0;
        const auto reset_arm = [this, &synced](Channel channel, MeasuredSlot slot)
        {
            const auto& measured = measured_[static_cast<std::size_t>(slot)];
            if (measured && router_->resetChannelToMeasured(channel, *measured))
            {
                ++synced;
            }
        };
        reset_arm(Channel::ArmLeft, MeasuredSlot::ArmLeft);
        if (dual_arm_mode_)
        {
            reset_arm(Channel::ArmRight, MeasuredSlot::ArmRight);
        }
        if (synced == 0 && scene_)
        {
            scene_->refreshArmsFromMeasured();
        }
    }

    void ArmsTargetManager::alignTargetsToReportedOrMeasured()
    {
        if (!router_)
        {
            return;
        }

        const auto align = [this](Channel channel, std::optional<MeasuredSlot> slot)
        {
            if (router_->syncFromReported(channel) || !slot)
            {
                return;
            }
            const auto& measured = measured_[static_cast<std::size_t>(*slot)];
            if (measured)
            {
                (void)router_->resetChannelToMeasured(channel, *measured);
            }
        };

        align(Channel::ArmLeft, MeasuredSlot::ArmLeft);
        if (dual_arm_mode_)
        {
            align(Channel::ArmRight, MeasuredSlot::ArmRight);
        }
        align(Channel::Body, MeasuredSlot::Body);
        align(Channel::Head, MeasuredSlot::Head);
        align(Channel::Base, std::nullopt);
    }

    void ArmsTargetManager::createPublishersAndSubscribers()
    {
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
        wbc_capability_sub_ = node_->create_subscription<ControllerCapability>(
            wbcCapabilityTopic(wbc_controller), stateTopicQos(),
            [this](ControllerCapability::ConstSharedPtr msg)
            {
                if (!msg || has_holonomic_base_ == msg->has_holonomic_base)
                {
                    return;
                }
                has_holonomic_base_ = msg->has_holonomic_base;
                if (scene_)
                {
                    scene_->rebuild();
                }
            });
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
                    "🕹️ 状态订阅：%s（默认 %s）、%s、%s、ocs2_arm_controller/current_state",
                    stringParam(node_.get(), "fsm_state_topic", "fsm_state").c_str(),
                    fsmStateName(fsm_state_), wbcStateTopic(wbc_controller).c_str(),
                    wbcCapabilityTopic(wbc_controller).c_str());

        // MOVEJ 等由关节直接驱动的状态下，订阅胸部关节目标以刷新双臂。
        if (scene_)
        {
            scene_->watchBodyJointTarget(
                body_controller_name_,
                [this]() { return isStateDisabled(static_cast<int32_t>(fsm_state_)); },
                [this]() { resetArmsToMeasured(); });
        }
    }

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

    void ArmsTargetManager::onFsmState(int32_t code)
    {
        if (code < 0 || code > static_cast<int32_t>(FsmState::Compliance))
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

    void ArmsTargetManager::applyFsmState(FsmState state)
    {
        const FsmState previous = fsm_state_;
        fsm_state_ = state;

        // 进入 OCS2 / COMPLIANCE（或开放交互的 MOVEJ）时将各通道期望位姿对齐到当前实测位姿。
        const bool should_reset =
            previous != state &&
            (state == FsmState::Ocs2 || state == FsmState::Compliance ||
             (state == FsmState::MoveJ && isStateDisabled(static_cast<int32_t>(state))));
        if (should_reset)
        {
            const int synced = resetTargetsToMeasured();
            RCLCPP_INFO(node_->get_logger(),
                        "🎯 进入 %s：%d 条通道的期望位姿已对齐到实测位姿",
                        fsmStateName(state), synced);
        }

        // MOVEJ 保持单次发布模式，避免末端连续目标覆盖关节运动。
        if (scene_ && state == FsmState::MoveJ &&
            scene_->mode() == MarkerState::Continuous)
        {
            scene_->setMode(MarkerState::SingleShot);
        }

        syncEchoPolicy();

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

        if (marker_fixed_frame_ == control_base_frame_ && tf_buffer_)
        {
            std::string base_link = "base_footprint";
            if (node_->has_parameter("base_link_name"))
            {
                base_link = node_->get_parameter("base_link_name").as_string();
            }
            if (!base_link.empty() &&
                tf_buffer_->canTransform(
                    marker_fixed_frame_, base_link, tf2::TimePointZero))
            {
                try
                {
                    const auto tf = tf_buffer_->lookupTransform(
                        marker_fixed_frame_, base_link, tf2::TimePointZero);
                    geometry_msgs::msg::Pose base_pose;
                    base_pose.position.x = tf.transform.translation.x;
                    base_pose.position.y = tf.transform.translation.y;
                    base_pose.position.z = tf.transform.translation.z;
                    const double yaw = tf2::getYaw(tf.transform.rotation);
                    base_pose.orientation.z = std::sin(yaw * 0.5);
                    base_pose.orientation.w = std::cos(yaw * 0.5);
                    if (router_->resetChannelToPose(
                            Channel::Base, base_pose, marker_fixed_frame_))
                    {
                        ++synced;
                    }
                }
                catch (const tf2::TransformException&)
                {
                }
            }
        }

        if (synced == 0 && scene_)
        {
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

        // 若已有缓存帧，注册后立即回放一帧给外部订阅者。
        if (measured_[index])
        {
            measured_forward_[index](
                std::make_shared<geometry_msgs::msg::PoseStamped>(*measured_[index]));
        }
    }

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

    bool ArmsTargetManager::updateBodyMarkerPoseIncremental(
        const std::array<double, 3>& positionDelta,
        const std::array<double, 3>& rpyDelta)
    {
        if (!scene_ || !scene_->exists(MarkerId::Body) || !shouldShowBodyMarker())
        {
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

        geometry_msgs::msg::Pose current_pose =
            router_
                ? router_->stagedPoseInFrame(Channel::Body, marker_fixed_frame_)
                      .value_or(scene_->pose(MarkerId::Body))
                : scene_->pose(MarkerId::Body);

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
        intent.publish = true;
        return router_->submit(intent).accepted;
    }

    bool ArmsTargetManager::setBodyMarkerPose(const geometry_msgs::msg::Pose& pose)
    {
        if (!scene_ || !scene_->exists(MarkerId::Body) || !shouldShowBodyMarker())
        {
            return false;
        }

        // pose 表达在 marker_fixed_frame_ 下，发布由 router_ 统一换算到 control_base_frame_。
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
        intent.publish = true;
        return router_->submit(intent).accepted;
    }

    bool ArmsTargetManager::setBaseMarkerPose(const geometry_msgs::msg::Pose& pose)
    {
        if (!shouldShowBaseMarker())
        {
            return false;
        }

        // pose 表达在 marker_fixed_frame_ 下，发布由 router_ 统一换算到 control_base_frame_。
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
        intent.publish = true;
        return router_->submit(intent).accepted;
    }

} // namespace arms_ros2_control::command
