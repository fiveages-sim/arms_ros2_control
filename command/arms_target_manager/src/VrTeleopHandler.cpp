//
// VrTeleopHandler.cpp - 装配与转发。
//
// 构造顺序不能随意调整：
//   台账 → TF/换算 → 光学协议 → 握把 → 会话 → 拓扑/HUD → 提交出口 →
//   底盘 → 三个映射 → 目标门面 → 设备输入 → 夹爪 → 动作路由 → 最后 bind。
// 任何在构造期就要用到其它模块的依赖都通过回调注入，回调只会在 bind 之后被调用。
//
#include "arms_target_manager/VrTeleopHandler.h"

#include <algorithm>
#include <utility>

#include "arms_target_manager/ArmsTargetManager.h"

namespace arms_ros2_control::command
{
    using vr::Side;

    namespace
    {
        constexpr int kTfQueueDepth = 100;
        constexpr int32_t kHandshakeOcs2Only = 0;

        vr::Pose poseFromMsg(const geometry_msgs::msg::Pose& msg)
        {
            vr::Pose pose;
            pose.position = Eigen::Vector3d(
                msg.position.x, msg.position.y, msg.position.z);
            pose.orientation = Eigen::Quaterniond(
                msg.orientation.w, msg.orientation.x,
                msg.orientation.y, msg.orientation.z);
            return pose;
        }
    } // namespace

    VrTeleopHandler::VrTeleopHandler(
        rclcpp::Node::SharedPtr node,
        ArmsTargetManager* target_manager,
        const std::vector<std::string>& hand_controllers,
        double stick_linear_scale,
        double stick_angular_scale,
        double pose_scale,
        const std::string& vr_follow_frame,
        const vr::AbsoluteTeleopOptions& options)
        : node_(std::move(node))
        , target_manager_(target_manager)
        , stick_linear_scale_(stick_linear_scale)
        , stick_angular_scale_(stick_angular_scale)
        , pose_scale_(pose_scale)
        , follow_frame_(vr_follow_frame)
        , options_(options)
    {
        (void)kHandshakeOcs2Only;

        // ---- TF：相对 tf/tf_static，多机器人命名空间下不能用绝对 /tf ----
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        std::string tf_topic = "tf";
        std::string tf_static_topic = "tf_static";
        if (!node_->has_parameter("tf_topic"))
        {
            node_->declare_parameter("tf_topic", tf_topic);
        }
        if (!node_->has_parameter("tf_static_topic"))
        {
            node_->declare_parameter("tf_static_topic", tf_static_topic);
        }
        tf_topic = node_->get_parameter("tf_topic").as_string();
        tf_static_topic = node_->get_parameter("tf_static_topic").as_string();
        tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_topic,
            rclcpp::QoS(rclcpp::KeepLast(kTfQueueDepth)).best_effort().durability_volatile(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg)
            {
                for (const auto& transform : msg->transforms)
                {
                    tf_buffer_->setTransform(transform, "vr_tf_authority", false);
                }
            });
        tf_static_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_static_topic,
            rclcpp::QoS(rclcpp::KeepLast(kTfQueueDepth)).transient_local().reliable(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg)
            {
                for (const auto& transform : msg->transforms)
                {
                    tf_buffer_->setTransform(transform, "vr_tf_authority", true);
                }
            });

        // ---- 台账与基准重建 ----
        ledger_ = std::make_unique<vr::TargetLedger>(2);
        vr::Rebaser::Context rebase_context;
        rebase_context.node = node_.get();
        rebase_context.tf = tf_buffer_.get();
        rebase_context.ee_frame = &ee_frame_;
        rebase_context.ee_ready = &ee_ready_;
        rebase_context.follow_frame = &follow_frame_;
        rebase_context.arms = &arms_;
        rebase_context.ledger = ledger_.get();
        rebaser_ = std::make_unique<vr::Rebaser>(std::move(rebase_context));

        // ---- 光学协议：只报告事件，状态迁移交给会话 ----
        vr::OpticalHandshake::Client optical_client;
        optical_client.on_update_contract = [this](vr::ContractResult result)
        {
            if (session_)
            {
                session_->onUpdateContract(result);
            }
        };
        optical_client.on_arm_contract = [this](Side side, bool use_left_vr,
                                                vr::ContractResult result)
        {
            if (session_)
            {
                session_->onArmContract(side, use_left_vr, result);
            }
        };
        optical_client.ocs2_active = [this]() { return session_ && session_->ocs2(); };
        optical_ = std::make_unique<vr::OpticalHandshake>(node_.get(),
                                                          std::move(optical_client));

        // ---- 握把短按 / 组合键 ----
        grips_ = std::make_unique<vr::GripCombo>(node_.get());

        // ---- 会话 ----
        session_ = std::make_unique<vr::VrSession>(node_.get());

        // ---- 拓扑与 HUD ----
        topology_ = std::make_unique<vr::TopologyWatcher>(
            node_.get(), [this](vr::Topology next) { onTopologyChanged(next); });
        reporter_ = std::make_unique<vr::ModeReporter>(node_);

        // ---- 手臂提交出口 ----
        vr::ArmSubmitter::Deps submit_deps;
        submit_deps.node = node_.get();
        submit_deps.router = target_manager_ ? target_manager_->router() : nullptr;
        submit_deps.ledger = ledger_.get();
        submit_deps.rebaser = rebaser_.get();
        submit_deps.arms = &arms_;
        submit_deps.handles = &handles_;
        submit_deps.ee_frame = &ee_frame_;
        submit_deps.ee_ready = &ee_ready_;
        submit_deps.mirror = [this]() { return session_->mirror(); };
        submit_deps.bimanual_coupled = [this]()
        {
            return session_->wbc().bimanual ==
                   arms_ros2_control_msgs::msg::WbcCurrentState::BIMANUAL_COUPLED;
        };
        submitter_ = std::make_unique<vr::ArmSubmitter>(std::move(submit_deps));

        // ---- 底盘 ----
        vr::ChassisTeleop::Deps chassis_deps;
        chassis_deps.node = node_;
        chassis_deps.wbc_owns_velocity = [this]() { return wbcOwnsChassisVelocity(); };
        chassis_deps.on_toggle = [this](bool active)
        {
            // 进入/退出底盘遥控时清空摇杆累积，避免残量被后续功能吃掉。
            for (auto& arm_state : arms_)
            {
                arm_state.clearStick();
            }
            RCLCPP_INFO(node_->get_logger(), "🔘 [case 20] %s CHASSIS 模式",
                        active ? "切换到" : "退出");
        };
        chassis_ = std::make_unique<vr::ChassisTeleop>(std::move(chassis_deps));

        // ---- 普通模式映射 ----
        vr::ArmRelativeMapper::Deps arm_deps;
        arm_deps.node = node_.get();
        arm_deps.handles = &handles_;
        arm_deps.arms = &arms_;
        arm_deps.session = session_.get();
        arm_deps.rebaser = rebaser_.get();
        arm_deps.submitter = submitter_.get();
        arm_deps.pose_scale = pose_scale_;
        arm_deps.stick_linear_scale = stick_linear_scale_;
        arm_deps.stick_angular_scale = stick_angular_scale_;
        arm_deps.enable = [this]() { enable(); };
        arms_mapper_ = std::make_unique<vr::ArmRelativeMapper>(std::move(arm_deps));

        vr::HeadRelativeMapper::Deps head_deps;
        head_deps.node = node_.get();
        head_deps.target_manager = target_manager_;
        head_deps.rebaser = rebaser_.get();
        head_deps.session = session_.get();
        head_deps.follow_frame = follow_frame_;
        head_deps.robot_head_pose = &robot_head_pose_;
        head_deps.has_robot_head_pose = &has_robot_head_pose_;
        head_mapper_ = std::make_unique<vr::HeadRelativeMapper>(std::move(head_deps));

        // ---- 全身映射 ----
        vr::WholeBodyMapper::Deps body_deps;
        body_deps.node = node_.get();
        body_deps.target_manager = target_manager_;
        body_deps.session = session_.get();
        body_deps.ledger = ledger_.get();
        body_deps.rebaser = rebaser_.get();
        body_deps.submitter = submitter_.get();
        body_deps.follow_frame = follow_frame_;
        body_deps.ee_frame = &ee_frame_;
        body_deps.options = options_;
        body_deps.ee_ready = [this]() { return ee_ready_; };
        body_deps.missing_skeleton = [this]() { return missingSkeleton(); };
        body_deps.robot_current_pose = [this](Side side, vr::Pose& out)
        {
            const vr::ArmState& arm_state = arms_[vr::index(side)];
            if (!arm_state.has_measured)
            {
                return false;
            }
            out = arm_state.measured;
            return true;
        };
        body_deps.robot_head_pose = [this](geometry_msgs::msg::PoseStamped& out)
        {
            if (!has_robot_head_pose_)
            {
                return false;
            }
            out = robot_head_pose_;
            return true;
        };
        body_deps.robot_body_pose = [this](vr::Pose& out, std::string& frame)
        {
            if (!has_robot_body_pose_)
            {
                return false;
            }
            out = poseFromMsg(robot_body_pose_.pose);
            frame = robot_body_pose_.header.frame_id;
            return true;
        };

        // ---- 设备输入（先建，映射需要 InputHub） ----
        vr::DeviceInput::Callbacks callbacks;
        callbacks.on_hand = [this](Side side, const vr::Pose& pose) { onHand(side, pose); };
        callbacks.on_head = [this](const vr::Pose& pose) { onHead(pose); };
        callbacks.on_button = [this](int32_t code) { onButton(code); };
        callbacks.on_sticks = [this](const geometry_msgs::msg::Twist& msg) { onSticks(msg); };
        callbacks.on_triggers = [this](double left, double right)
        { onTriggers(left, right); };
        callbacks.on_robot_head = [this](const geometry_msgs::msg::PoseStamped& msg)
        { onRobotHead(msg); };
        callbacks.on_spine3 = [this]() { onSpine3(); };
        callbacks.on_body_head = [this]() { onBodyHead(); };
        callbacks.on_body_hand = [this](Side side) { onBodyHand(side); };
        callbacks.on_footprint = [this]() { onFootprint(); };
        input_ = std::make_unique<vr::DeviceInput>(node_, options_.ee_source,
                                                   std::move(callbacks));

        body_deps.hub = &input_->hub();
        whole_body_ = std::make_unique<vr::WholeBodyMapper>(std::move(body_deps));
        whole_body_->initialize();

        // ---- 目标门面 ----
        vr::VrMapping::Deps mapping_deps;
        mapping_deps.node = node_.get();
        mapping_deps.target_manager = target_manager_;
        mapping_deps.session = session_.get();
        mapping_deps.handles = &handles_;
        mapping_deps.arms = &arms_;
        mapping_deps.chassis = chassis_.get();
        mapping_deps.grips = grips_.get();
        mapping_deps.arms_mapper = arms_mapper_.get();
        mapping_deps.head_mapper = head_mapper_.get();
        mapping_deps.whole_body = whole_body_.get();
        mapping_deps.stick_linear_scale = stick_linear_scale_;
        mapping_deps.stick_angular_scale = stick_angular_scale_;
        mapping_deps.whole_body_fsm_check = [this]() { session_->onFsmChanged(); };
        mapping_ = std::make_unique<vr::VrMapping>(std::move(mapping_deps));

        // ---- 夹爪与动作路由 ----
        gripper_ = std::make_unique<vr::Gripper>(
            node_, hand_controllers,
            [this]() { return session_->mirror(); },
            [this](bool left, bool right) { grips_->markConsumed(left, right); });

        vr::ActionRouter::Deps router_deps;
        router_deps.node = node_.get();
        router_deps.session = session_.get();
        router_deps.chassis = chassis_.get();
        router_deps.gripper = gripper_.get();
        router_deps.grips = grips_.get();
        action_router_ = std::make_unique<vr::ActionRouter>(std::move(router_deps));

        // ---- 会话依赖：所有模块都已就绪，这里一次性绑定 ----
        vr::VrSession::Deps session_deps;
        session_deps.handles = &handles_;
        session_deps.arms = &arms_;
        session_deps.rebaser = rebaser_.get();
        session_deps.ledger = ledger_.get();
        session_deps.optical = optical_.get();
        session_deps.grips = grips_.get();
        session_deps.topology = [this]() { return topology_->topology(); };
        session_deps.ensure_continuous = [this]()
        {
            if (target_manager_ &&
                target_manager_->getCurrentMode() != MarkerState::Continuous)
            {
                target_manager_->togglePublishMode();
            }
        };
        session_deps.stop_head_tracking = [this]() { head_mapper_->stop(); };
        session_deps.reset_mapping = [this]() { whole_body_->reset(); };
        session_deps.begin_tracking = [this]() { whole_body_->beginTracking(); };
        session_deps.suspend_normal = [this]() { suspendNormalState(); };
        session_deps.resume_normal = [this]() { resumeNormalState(); };
        session_deps.missing_skeleton = [this]() { return missingSkeleton(); };
        session_->bind(std::move(session_deps));

        // ---- FSM / WBC 状态 ----
        //
        // 两条订阅都由本类持有，状态推给会话与动作路由：
        //   fsm_state       —— 会话判定 OCS2，动作路由据此把"前进/后退"翻成命令号；
        //   current_state   —— 会话判定 WBC 模式（身体/头部/底盘/耦合）。
        // fsm_command 的出口也在本类，VR 是这条话题的唯一写者。
        const std::string fsm_state_topic =
            stringParam(node_.get(), "fsm_state_topic", "fsm_state");
        const std::string fsm_command_topic =
            stringParam(node_.get(), "fsm_command_topic", "fsm_command");
        const std::string wbc_controller =
            stringParam(node_.get(), "wbc_controller_name", "ocs2_wbc_controller");

        auto fsm_command_publisher =
            node_->create_publisher<std_msgs::msg::Int32>(fsm_command_topic, 10);
        fsm_command_pub_ = std::make_unique<arms_controller_common::FSMCommandPublisher>(
            node_, fsm_command_publisher);

        fsm_state_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            fsm_state_topic, stateTopicQos(),
            [this](const std_msgs::msg::Int32::SharedPtr msg)
            {
                if (msg)
                {
                    onFsmState(msg->data);
                }
            });
        wbc_state_sub_ =
            node_->create_subscription<arms_ros2_control_msgs::msg::WbcCurrentState>(
                wbcStateTopic(wbc_controller), stateTopicQos(),
                [this](const arms_ros2_control_msgs::msg::WbcCurrentState::SharedPtr msg)
                {
                    onWbcState(msg);
                });
        wbc_capability_sub_ =
            node_->create_subscription<arms_ros2_control_msgs::msg::WbcCapability>(
                wbcCapabilityTopic(wbc_controller), stateTopicQos(),
                [this](const arms_ros2_control_msgs::msg::WbcCapability::SharedPtr msg)
                {
                    onWbcCapability(msg);
                });

        // 动作路由构造时 fsm_state 还没有订阅，这里把状态读取与命令出口回填进去。
        if (action_router_)
        {
            action_router_->bindFsm(
                [this]() { return fsm_state_; },
                [this](int32_t command)
                {
                    if (fsm_command_pub_)
                    {
                        fsm_command_pub_->publishCommand(command);
                    }
                });
        }

        // ---- 启动 ----
        optical_->start();
        topology_->start();
        gripper_->start();
        input_->start();
        input_->hub().setTimeout(std::max(0.0, options_.skeleton_timeout_sec));

        report_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(100), [this]() { tick(); });

        session_->publishMirrorLatch();
        publishModeState(/*force=*/true);

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ VR 遥操作已装配：增量参考系=%s，摇杆比例=%.3f/%.3f，位姿缩放=%.3f",
                    follow_frame_.c_str(), stick_linear_scale_, stick_angular_scale_,
                    pose_scale_);
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 默认未使能；收到左手柄位姿后自动使能。右摇杆短按切换更新/存储。");
    }

    VrTeleopHandler::~VrTeleopHandler() = default;

    // =========================================================================
    // 装配
    // =========================================================================

    /**
     * @brief 收到控制器报的 FSM 状态
     *
     * 非法值丢弃；只有真的变化才通知会话，避免每帧重复触发状态迁移。
     */
    void VrTeleopHandler::onFsmState(int32_t code)
    {
        if (code < 0 || code > static_cast<int32_t>(FsmState::MoveJ))
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 5000,
                "🕹️ 忽略非法的 fsm_state 值 %d", code);
            return;
        }

        const auto next = static_cast<FsmState>(code);
        const FsmState previous = fsm_state_;
        fsm_state_ = next;
        if (session_)
        {
            session_->setFsmState(next);
        }
        if (previous == next)
        {
            return;
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ FSM：%s → %s", fsmStateName(previous), fsmStateName(next));
        onFsmTransition(previous, next);
    }

    void VrTeleopHandler::onWbcState(
        const arms_ros2_control_msgs::msg::WbcCurrentState::SharedPtr& msg)
    {
        if (session_ && msg)
        {
            session_->onWbcState(*msg);
        }
    }

    void VrTeleopHandler::onWbcCapability(
        const arms_ros2_control_msgs::msg::WbcCapability::SharedPtr& msg)
    {
        if (session_ && msg)
        {
            session_->onCapability(*msg);
        }
    }

    // =========================================================================
    // 实测位姿
    // =========================================================================

    void VrTeleopHandler::onMeasuredArm(Side side,
                                          const geometry_msgs::msg::PoseStamped& msg)
    {
        if (!msg.header.frame_id.empty() &&
            (!ee_ready_ || ee_frame_ != msg.header.frame_id))
        {
            // 坐标系变化：旧锚点全部作废，避免用上一套表达系的目标当基准。
            ledger_->resetAll();
            for (auto& arm_state : arms_)
            {
                arm_state.origin_valid = false;
                arm_state.has_measured = false;
            }
            ee_frame_ = msg.header.frame_id;
            ee_ready_ = true;
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 目标表达坐标系已确定为 %s", ee_frame_.c_str());
        }

        const vr::Pose pose = poseFromMsg(msg.pose);
        if (!pose.finite())
        {
            arms_[vr::index(side)].has_measured = false;
            return;
        }
        arms_[vr::index(side)].measured = pose.normalized();
        arms_[vr::index(side)].has_measured = true;
    }

    void VrTeleopHandler::onMeasuredBody(const geometry_msgs::msg::PoseStamped& msg)
    {
        // 只作为全身接管渐入的锚点，不参与映射计算。
        const vr::Pose pose = poseFromMsg(msg.pose);
        if (msg.header.frame_id.empty() || !pose.finite())
        {
            has_robot_body_pose_ = false;
            return;
        }
        robot_body_pose_ = msg;
        has_robot_body_pose_ = true;
    }

    // =========================================================================
    // 设备回调
    // =========================================================================

    void VrTeleopHandler::onHand(Side side, const vr::Pose& pose)
    {
        // 光学合同帧只在手柄帧上推进，这里先跑一次，保证同帧内完成对齐。
        if (optical_)
        {
            optical_->tick();
        }
        mapping_->onHand(side, pose);
    }

    void VrTeleopHandler::onHead(const vr::Pose& pose)
    {
        mapping_->onHead(pose);
    }

    void VrTeleopHandler::onSticks(const geometry_msgs::msg::Twist& msg)
    {
        mapping_->onSticks(msg);
    }

    void VrTeleopHandler::onTriggers(double left_pull, double right_pull)
    {
        // 与主分支 #145 对齐：只有使能且处于更新态（TELEOP ON）才允许 VR 扳机写夹爪。
        // 存储态让出 hand_command，摇杆/键盘/RViz 面板可以自由接管夹爪。
        if (!session_->enabled() || !session_->updateMode())
        {
            return;
        }
        if (gripper_)
        {
            gripper_->onTriggerValues(left_pull, right_pull);
        }
    }

    void VrTeleopHandler::onRobotHead(const geometry_msgs::msg::PoseStamped& msg)
    {
        head_mapper_->onRobotHead(msg);
    }

    void VrTeleopHandler::onSpine3()
    {
        mapping_->onSpine3();
    }

    void VrTeleopHandler::onBodyHead()
    {
        mapping_->onSkeletonHead();
    }

    void VrTeleopHandler::onBodyHand(Side side)
    {
        mapping_->onSkeletonHand(side);
    }

    void VrTeleopHandler::onFootprint()
    {
        mapping_->onFootprint();
    }

    void VrTeleopHandler::onButton(int32_t code)
    {
        // teleop/controller_state 每帧都发 0（无事件）。
        if (code == 0)
        {
            return;
        }

        // 兜底：FSM 可能由外部来源切走，低频入口再确认一次。
        session_->onFsmChanged();

        // 头显侧独占的编号，本节点不消费。
        // 27 是「右握把 + 右摇杆向左」的预留组合：功能未实现，但必须标记已消费，
        // 否则松手会被当成握把短按。
        if (code == 27)
        {
            grips_->markConsumed(false, true);
            return;
        }
        if (code == 1 || code == 2 || code == 5)
        {
            return;
        }

        Action action = decodeAction(code);
        if (action == Action::None)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "🔘 未知按键事件 %d", code);
            return;
        }

        // 同一个键在全身模式下的含义。
        if (action == Action::UpdateToggle && session_->wholeBody())
        {
            action = Action::AbsoluteTrackingToggle;
        }

        if (!session_->allows(action))
        {
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                                 "🔘 %s（事件 %d）在当前模式「%s」不可用",
                                 actionName(action), code, modeName(session_->mode()));
            return;
        }

        // 夹爪“开关”事件与模拟扳机一样只在更新态生效（主分支 #145 语义）：
        // 存储态不覆盖摇杆/键盘/面板下发的 hand_command；模式切换（13/14）不门控。
        if ((action == Action::HandSwitchLeft || action == Action::HandSwitchRight) &&
            !session_->updateMode())
        {
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                                 "🔘 %s（事件 %d）在存储态忽略：夹爪只接受更新态指令",
                                 actionName(action), code);
            return;
        }

        action_router_->dispatch(action, code);
    }

    // =========================================================================
    // 内部
    // =========================================================================

    void VrTeleopHandler::enable()
    {
        session_->setEnabled(true);
        if (target_manager_ &&
            target_manager_->getCurrentMode() != MarkerState::Continuous)
        {
            target_manager_->togglePublishMode();
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 已切换到连续发布模式以提升跟随性");
        }
        RCLCPP_INFO(node_->get_logger(), "🕹️ VR 控制已使能");
    }

    void VrTeleopHandler::tick()
    {
        session_->advance();
        if (optical_)
        {
            optical_->tick();
        }
        publishModeState(/*force=*/false);
    }

    void VrTeleopHandler::publishModeState(bool force)
    {
        if (!reporter_)
        {
            return;
        }
        vr::ModeSnapshot snapshot;
        session_->fillSnapshot(snapshot);
        if (chassis_)
        {
            snapshot.chassis_mode = chassis_->active();
        }
        if (gripper_)
        {
            gripper_->contribute(snapshot);
        }
        reporter_->publish(snapshot, force);
    }

    void VrTeleopHandler::onFsmTransition(FsmState from, FsmState to)
    {
        if (from == FsmState::Hold && to == FsmState::Ocs2)
        {
            // 清掉上一轮缓存的目标，下一次进入更新从当前位姿重新锚定。
            ledger_->resetAll();
            for (auto& arm_state : arms_)
            {
                arm_state.origin_valid = false;
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ HOLD → OCS2：已清空目标缓存，下次进入更新将重新锚定");
        }

        if (to != FsmState::Ocs2)
        {
            if (head_mapper_)
            {
                head_mapper_->stop();
            }
            if (session_->updateMode())
            {
                session_->dropUpdateLatch();
                RCLCPP_INFO(node_->get_logger(),
                            "🕹️ FSM 已离开 OCS2（%s）：自动回到存储态",
                            fsmStateName(fsm_state_));
            }
        }

        session_->onFsmChanged();
    }

    void VrTeleopHandler::onTopologyChanged(vr::Topology next)
    {
        if (chassis_)
        {
            chassis_->setSplitBodyTopology(next == vr::Topology::SplitBody);
        }
        ledger_->resetAll();
        for (auto& arm_state : arms_)
        {
            arm_state.origin_valid = false;
        }
        if (next != vr::Topology::FullBody)
        {
            session_->clearToggleRequest();
        }
        session_->onTopologyChanged(next);

        const char* name = next == vr::Topology::FullBody ? "FULL_BODY"
            : next == vr::Topology::SplitBody ? "SPLIT_BODY"
                                              : "UNKNOWN";
        RCLCPP_INFO(node_->get_logger(), "🕹️ 控制拓扑变更为 %s，目标缓存已失效", name);
    }

    void VrTeleopHandler::suspendNormalState()
    {
        session_->suspendNormal();
        if (chassis_)
        {
            chassis_->deactivate();
        }
        if (grips_)
        {
            grips_->reset();
        }
        ledger_->resetAll();
        if (whole_body_)
        {
            whole_body_->reset();
        }
        if (head_mapper_)
        {
            head_mapper_->stop();
        }
    }

    void VrTeleopHandler::resumeNormalState()
    {
        session_->resetNormalRunState();
        if (grips_)
        {
            grips_->reset();
        }
        ledger_->resetAll();
    }

    std::vector<std::string> VrTeleopHandler::missingSkeleton() const
    {
        // 与全身映射实际读取的关节一一对应：躯干、双臂（含肩，它是尺度链起点）、
        // 人体基坐标系。缺哪个就报哪个，便于现场区分“头显没开”与“头显卡了”。
        std::vector<std::string> missing;
        const InputHub& hub = input_->hub();
        const auto require = [&hub, &missing](Joint joint, const char* name)
        {
            if (!hub.jointFresh(joint))
            {
                missing.emplace_back(name);
            }
        };
        require(Joint::Pelvis, "骨盆");
        require(Joint::Spine3, "脊柱");
        require(Joint::HandLeft, "左手");
        require(Joint::HandRight, "右手");
        require(Joint::ShoulderLeft, "左肩");
        require(Joint::ShoulderRight, "右肩");
        if (!hub.footprintFresh())
        {
            missing.emplace_back("人体基坐标系");
        }
        return missing;
    }

    bool VrTeleopHandler::wbcOwnsChassisVelocity() const
    {
        // 只有全身 + OCS2 + 底盘可动时才让路；锁定/随动仍由本节点直发 /cmd_vel。
        return session_->wholeBody() && session_->ocs2() &&
               session_->wbc().baseUnlocked();
    }

    // =========================================================================
    // 查询
    // =========================================================================

    bool VrTeleopHandler::enabled() const
    {
        return session_->enabled();
    }

    bool VrTeleopHandler::mirror() const
    {
        return session_->mirror();
    }

    bool VrTeleopHandler::wholeBodyActive() const
    {
        return session_->wholeBody();
    }

    bool VrTeleopHandler::absoluteTrackingActive() const
    {
        return session_->absoluteTracking();
    }

    vr::Topology VrTeleopHandler::topology() const
    {
        return session_->topology();
    }

} // namespace arms_ros2_control::command
