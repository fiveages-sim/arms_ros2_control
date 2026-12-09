//
// VrInput.cpp - 设备订阅、夹爪控制与动作分派。
//
// 注意：本文件只做“翻译与转发”。任何“这个模式该不该响应”的判断都在 VrSession。
//
#include "arms_target_manager/vr/VrInput.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <utility>

#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

namespace arms_ros2_control::command::vr
{
    namespace
    {
        const char* sideName(Side side)
        {
            return side == Side::Left ? "左" : "右";
        }

        bool validPose(const geometry_msgs::msg::Pose& pose)
        {
            const Eigen::Vector3d p(pose.position.x, pose.position.y, pose.position.z);
            const Eigen::Quaterniond q(
                pose.orientation.w, pose.orientation.x,
                pose.orientation.y, pose.orientation.z);
            return p.allFinite() && q.coeffs().allFinite() && q.norm() > 1e-9;
        }

        Pose toPose(const geometry_msgs::msg::Pose& msg)
        {
            Pose pose;
            pose.position = Eigen::Vector3d(
                msg.position.x, msg.position.y, msg.position.z);
            pose.orientation = Eigen::Quaterniond(
                msg.orientation.w, msg.orientation.x,
                msg.orientation.y, msg.orientation.z).normalized();
            return pose;
        }

        PoseSample toSample(const geometry_msgs::msg::Pose& msg)
        {
            PoseSample sample;
            sample.position = Eigen::Vector3d(
                msg.position.x, msg.position.y, msg.position.z);
            sample.orientation = Eigen::Quaterniond(
                msg.orientation.w, msg.orientation.x,
                msg.orientation.y, msg.orientation.z).normalized();
            sample.valid = true;
            return sample;
        }
    } // namespace

    // =========================================================================
    // DeviceInput
    // =========================================================================

    DeviceInput::DeviceInput(rclcpp::Node::SharedPtr node,
                             std::string ee_source,
                             Callbacks callbacks)
        : node_(std::move(node))
        , ee_source_(std::move(ee_source))
        , callbacks_(std::move(callbacks))
    {
    }

    void DeviceInput::start()
    {
        using PoseMsg = geometry_msgs::msg::Pose;
        using PoseStampedMsg = geometry_msgs::msg::PoseStamped;
        using TwistMsg = geometry_msgs::msg::Twist;
        using Int32Msg = std_msgs::msg::Int32;

        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/left_ee_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleHand(Side::Left, msg); }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/right_ee_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleHand(Side::Right, msg); }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/head_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleHead(msg); }));
        subscriptions_.push_back(node_->create_subscription<Int32Msg>(
            "teleop/controller_state", 10,
            [this](const Int32Msg::SharedPtr msg)
            {
                if (callbacks_.on_button && msg)
                {
                    callbacks_.on_button(msg->data);
                }
            }));
        subscriptions_.push_back(node_->create_subscription<TwistMsg>(
            "teleop/thumbstick_axes", 10,
            [this](const TwistMsg::SharedPtr msg) { handleSticks(msg); }));
        subscriptions_.push_back(node_->create_subscription<TwistMsg>(
            "teleop/trigger_values", 10,
            [this](const TwistMsg::SharedPtr msg) { handleTriggers(msg); }));
        subscriptions_.push_back(node_->create_subscription<PoseStampedMsg>(
            "head_current_pose", 10,
            [this](const PoseStampedMsg::ConstSharedPtr msg)
            {
                if (callbacks_.on_robot_head && msg)
                {
                    callbacks_.on_robot_head(*msg);
                }
            }));

        // 骨架：骨盆/双肩只落库，不转发（映射只按需读 InputHub）。
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_pelvis_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleJoint(Joint::Pelvis, msg); }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_spine3_pose", 10,
            [this](const PoseMsg::SharedPtr msg)
            {
                handleJoint(Joint::Spine3, msg);
                if (callbacks_.on_spine3 && msg && validPose(*msg))
                {
                    callbacks_.on_spine3();
                }
            }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_head_pose", 10,
            [this](const PoseMsg::SharedPtr msg)
            {
                handleJoint(Joint::Head, msg);
                if (callbacks_.on_body_head && msg && validPose(*msg))
                {
                    callbacks_.on_body_head();
                }
            }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_left_shoulder_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleJoint(Joint::ShoulderLeft, msg); }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_right_shoulder_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleJoint(Joint::ShoulderRight, msg); }));

        const std::string suffix = ee_source_ == "wrist" ? "wrist" : "hand";
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_left_" + suffix + "_pose", 10,
            [this](const PoseMsg::SharedPtr msg)
            {
                handleJoint(Joint::HandLeft, msg);
                if (callbacks_.on_body_hand && msg && validPose(*msg))
                {
                    callbacks_.on_body_hand(Side::Left);
                }
            }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/body_right_" + suffix + "_pose", 10,
            [this](const PoseMsg::SharedPtr msg)
            {
                handleJoint(Joint::HandRight, msg);
                if (callbacks_.on_body_hand && msg && validPose(*msg))
                {
                    callbacks_.on_body_hand(Side::Right);
                }
            }));
        subscriptions_.push_back(node_->create_subscription<PoseMsg>(
            "teleop/human_footprint_pose", 10,
            [this](const PoseMsg::SharedPtr msg) { handleFootprint(msg); }));

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 设备输入已启动：手柄/头显/按键/摇杆/扳机/骨架/body_%s 末端",
                    suffix.c_str());
    }

    void DeviceInput::handleHand(Side side, const geometry_msgs::msg::Pose::SharedPtr& msg)
    {
        if (!msg || !validPose(*msg))
        {
            return;
        }
        // 手柄位姿是"来一帧用一帧"，不落库：回调直接分发。
        if (callbacks_.on_hand)
        {
            callbacks_.on_hand(side, toPose(*msg));
        }
    }

    void DeviceInput::handleHead(const geometry_msgs::msg::Pose::SharedPtr& msg)
    {
        if (!msg || !validPose(*msg))
        {
            return;
        }
        // 头显位姿同上，不留缓存。
        if (callbacks_.on_head)
        {
            callbacks_.on_head(toPose(*msg));
        }
    }

    void DeviceInput::handleJoint(Joint joint,
                                  const geometry_msgs::msg::Pose::SharedPtr& msg)
    {
        if (!msg || !validPose(*msg))
        {
            return;
        }
        hub_.setJoint(joint, toSample(*msg));
    }

    void DeviceInput::handleSticks(const geometry_msgs::msg::Twist::SharedPtr& msg)
    {
        if (!msg)
        {
            return;
        }
        // 摇杆/握把每帧直接交给 ActionRouter 与映射层，不留缓存。
        if (callbacks_.on_sticks)
        {
            callbacks_.on_sticks(*msg);
        }
    }

    void DeviceInput::handleTriggers(const geometry_msgs::msg::Twist::SharedPtr& msg)
    {
        if (!msg)
        {
            return;
        }
        if (callbacks_.on_triggers)
        {
            callbacks_.on_triggers(msg->linear.x, msg->angular.x);
        }
    }

    void DeviceInput::handleFootprint(const geometry_msgs::msg::Pose::SharedPtr& msg)
    {
        if (!msg || !validPose(*msg))
        {
            return;
        }
        hub_.setFootprint(toSample(*msg));
        if (callbacks_.on_footprint)
        {
            callbacks_.on_footprint();
        }
    }

    // =========================================================================
    // Gripper
    // =========================================================================

    Gripper::Gripper(rclcpp::Node::SharedPtr node,
                     const std::vector<std::string>& hand_controllers,
                     std::function<bool()> mirror,
                     std::function<void(bool, bool)> consume_combo)
        : node_(std::move(node))
        , mirror_(std::move(mirror))
        , consume_combo_(std::move(consume_combo))
        , bus_(std::make_unique<HandCommandBus>(node_, hand_controllers))
    {
        for (const auto& name : hand_controllers)
        {
            std::string lower = name;
            std::transform(lower.begin(), lower.end(), lower.begin(),
                           [](unsigned char c)
                           { return static_cast<char>(std::tolower(c)); });
            if (lower.find("left") != std::string::npos)
            {
                left_controller_ = name;
            }
            else if (lower.find("right") != std::string::npos)
            {
                right_controller_ = name;
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(),
                            "🕹️ 手控制器 '%s' 名称里没有 left/right，已跳过夹爪映射",
                            name.c_str());
            }
        }

        if (!left_controller_.empty())
        {
            RCLCPP_INFO(node_->get_logger(), "🕹️ 左夹爪控制器：%s",
                        left_controller_.c_str());
        }
        if (!right_controller_.empty())
        {
            RCLCPP_INFO(node_->get_logger(), "🕹️ 右夹爪控制器：%s",
                        right_controller_.c_str());
        }
        if (left_controller_.empty() && right_controller_.empty())
        {
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ 未检测到手控制器，夹爪控制已禁用");
        }
    }

    void Gripper::start()
    {
        const auto subscribe = [this](const std::string& controller, Side side)
        {
            if (controller.empty())
            {
                return;
            }
            const std::string topic = controller + "/target_command";
            auto sub = node_->create_subscription<std_msgs::msg::Int32>(
                topic, 10,
                [this, side](const std_msgs::msg::Int32::SharedPtr msg)
                {
                    if (msg)
                    {
                        syncState(side, msg->data);
                    }
                });
            if (side == Side::Left)
            {
                left_state_sub_ = sub;
            }
            else
            {
                right_state_sub_ = sub;
            }
            RCLCPP_INFO(node_->get_logger(), "🕹️ 已订阅%s夹爪状态：%s",
                        sideName(side), topic.c_str());
        };
        subscribe(left_controller_, Side::Left);
        subscribe(right_controller_, Side::Right);
    }

    bool Gripper::percentMode(Side target) const
    {
        return percent_mode_[index(target)];
    }

    void Gripper::contribute(ModeSnapshot& snapshot) const
    {
        snapshot.left_gripper_percent = percent_mode_[index(Side::Left)];
        snapshot.right_gripper_percent = percent_mode_[index(Side::Right)];
    }

    void Gripper::resolveTarget(bool left_trigger,
                                std::string& controller,
                                Side& target) const
    {
        const bool mirrored = mirror_ && mirror_();
        target = mirrored
            ? (left_trigger ? Side::Right : Side::Left)
            : (left_trigger ? Side::Left : Side::Right);
        controller = target == Side::Left ? left_controller_ : right_controller_;
    }

    void Gripper::publishSwitch(const std::string& controller, bool open)
    {
        if (controller.empty())
        {
            return;
        }
        bus_->publishSwitch(controller, open);
        // 开合命令也要写进位置缓存：它是“最后一次下发的夹爪位置”的唯一真相。
        last_percent_[controller] = open ? 1.0 : 0.0;
    }

    void Gripper::publishPercent(const std::string& controller, double percent)
    {
        if (controller.empty())
        {
            return;
        }
        percent = std::clamp(percent, 0.0, 1.0);
        const auto it = last_percent_.find(controller);
        if (it != last_percent_.end() && std::abs(it->second - percent) < kPercentDeadband)
        {
            return;
        }
        last_percent_[controller] = percent;
        bus_->publishPercent(controller, percent);
    }

    void Gripper::prepareForPercent(Side target)
    {
        const std::string& controller =
            target == Side::Left ? left_controller_ : right_controller_;
        if (controller.empty())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🕹️ 未检测到%s夹爪控制器，模式已切换但不会生效",
                        sideName(target));
            return;
        }
        const auto it = last_percent_.find(controller);
        const double hold = it != last_percent_.end()
            ? std::clamp(it->second, 0.0, 1.0)
            : 1.0;

        hold_[index(target)] = hold;
        saw_release_[index(target)] = false;
        armed_[index(target)] = false;

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ %s夹爪保持在 %.2f，松开扳机不会动它；扣到该位置（<=%.2f）才接管",
                    sideName(target), hold, hold);
    }

    void Gripper::prepareForSwitch(Side target)
    {
        const std::string& controller =
            target == Side::Left ? left_controller_ : right_controller_;
        const auto it = last_percent_.find(controller);
        if (it == last_percent_.end())
        {
            return;
        }
        // >0 视为仍张开：半闭（如 0.3）下次应按一下闭合；完全闭合才视为关闭。
        open_[index(target)] = it->second > 0.0;
    }

    void Gripper::publishIfPercent(bool left_trigger, double hand_percent)
    {
        std::string controller;
        Side target = Side::Left;
        resolveTarget(left_trigger, controller, target);
        if (!percentMode(target))
        {
            return;
        }

        const size_t i = index(target);
        if (!armed_[i])
        {
            // ① 组合键的收尾释放期：13/14 必须扣着扳机才能触发，松开只是收尾。
            if (!saw_release_[i])
            {
                if (hand_percent >= 0.9)
                {
                    saw_release_[i] = true;
                }
                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                     "🕹️ [%s夹爪] 已切到比例控制，等扳机松开（当前保持原位）",
                                     sideName(target));
                return;
            }
            // ② 已松开过，但还没扣回到夹爪所在位置：保持原位。
            if (hand_percent > hold_[i])
            {
                RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                     "🕹️ [%s夹爪] 保持在 %.2f，扣到该位置（当前 %.2f）才接管",
                                     sideName(target), hold_[i], hand_percent);
                return;
            }
            // ③ 扳机走到夹爪当前位置：从这里 1:1 接管，无跳变。
            armed_[i] = true;
            RCLCPP_INFO(node_->get_logger(), "🕹️ [%s夹爪] 比例控制已接管（接管点 %.2f）",
                        sideName(target), hand_percent);
        }

        publishPercent(controller, hand_percent);
    }

    void Gripper::onTriggerValues(double left_pull, double right_pull)
    {
        const double left_percent = 1.0 - std::clamp(left_pull, 0.0, 1.0);
        const double right_percent = 1.0 - std::clamp(right_pull, 0.0, 1.0);
        publishIfPercent(true, left_percent);
        publishIfPercent(false, right_percent);
    }

    void Gripper::onAction(Action action, int32_t)
    {
        if (action == Action::HandSwitchLeft || action == Action::HandSwitchRight)
        {
            const bool left_trigger = action == Action::HandSwitchLeft;
            std::string controller;
            Side target = Side::Left;
            resolveTarget(left_trigger, controller, target);

            if (percentMode(target))
            {
                RCLCPP_DEBUG(node_->get_logger(),
                             "🔘 [%s扳机] %s夹爪为比例控制，忽略开关事件",
                             sideName(left_trigger ? Side::Left : Side::Right),
                             sideName(target));
                return;
            }
            if (controller.empty())
            {
                RCLCPP_WARN(node_->get_logger(), "🔘 [%s扳机] 未检测到%s夹爪控制器",
                            sideName(left_trigger ? Side::Left : Side::Right),
                            sideName(target));
                return;
            }

            const bool next = !open_[index(target)];
            publishSwitch(controller, next);
            RCLCPP_INFO(node_->get_logger(), "🔘 [%s扳机] 开关控制：%s夹爪已%s%s",
                        sideName(left_trigger ? Side::Left : Side::Right),
                        sideName(target), next ? "打开" : "关闭",
                        (mirror_ && mirror_()) ? " [镜像]" : "");
            return;
        }

        if (action == Action::HandModeToggleLeft || action == Action::HandModeToggleRight)
        {
            const bool left_trigger = action == Action::HandModeToggleLeft;
            if (consume_combo_)
            {
                consume_combo_(left_trigger, !left_trigger);
            }

            std::string controller;
            Side target = Side::Left;
            resolveTarget(left_trigger, controller, target);

            const size_t i = index(target);
            const auto now = std::chrono::steady_clock::now();
            if (now - last_toggle_[i] < kModeToggleDebounce)
            {
                RCLCPP_DEBUG(node_->get_logger(),
                             "🔘 [%s握把+扳机] 模式切换过近，已忽略防抖",
                             sideName(left_trigger ? Side::Left : Side::Right));
                return;
            }
            last_toggle_[i] = now;

            bool& mode = percent_mode_[i];
            mode = !mode;
            if (mode)
            {
                prepareForPercent(target);
            }
            else
            {
                prepareForSwitch(target);
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 [%s握把+扳机] %s夹爪切换为 %s｜当前 左=%s 右=%s",
                        sideName(left_trigger ? Side::Left : Side::Right),
                        sideName(target),
                        mode ? "比例控制(0~1)" : "开关控制(0/1)",
                        percentMode(Side::Left) ? "比例" : "开关",
                        percentMode(Side::Right) ? "比例" : "开关");
        }
    }

    void Gripper::syncState(Side side, int32_t value)
    {
        const bool open = value == 1;
        open_[index(side)] = open;

        // 同步位置缓存，覆盖外部节点（RViz 面板 / teleop）下发的开关命令。
        const std::string& controller =
            side == Side::Left ? left_controller_ : right_controller_;
        if (!controller.empty())
        {
            last_percent_[controller] = open ? 1.0 : 0.0;
        }
    }

    // =========================================================================
    // ActionRouter
    // =========================================================================

    ActionRouter::ActionRouter(Deps deps)
        : deps_(std::move(deps))
    {
    }

    void ActionRouter::markCombo(bool left, bool right)
    {
        if (deps_.grips)
        {
            deps_.grips->markConsumed(left, right);
        }
    }

    void ActionRouter::dispatch(Action action, int32_t code)
    {
        switch (action)
        {
            case Action::FsmNext:
                onFsm(true);
                break;
            case Action::FsmBack:
                onFsm(false);
                break;

            case Action::UpdateToggle:
                onUpdate();
                break;
            case Action::ArmToggleLeft:
                onArm(Side::Left, code);
                break;
            case Action::ArmToggleRight:
                onArm(Side::Right, code);
                break;
            case Action::MirrorToggle:
                deps_.session->toggleMirror();
                break;
            case Action::MirrorProfileToggle:
                deps_.session->toggleMirrorProfile();
                break;
            case Action::YbSemanticsToggle:
                markCombo(true, true);
                deps_.session->toggleYbSemantics();
                break;

            case Action::BodyVertical:
            case Action::BodyLocked:
            case Action::BodyTracking:
            case Action::BodyCustom:
                onBodyMode(action, code);
                break;

            case Action::BimanualToggle:
                markCombo(false, true);
                deps_.session->requestWbcToggle(WbcTarget::Bimanual, "右握把+右摇杆向上");
                break;
            case Action::BaseToggle:
                markCombo(false, true);
                deps_.session->requestWbcToggle(WbcTarget::Base, "右握把+右摇杆向下");
                break;
            case Action::HomeJointToggle:
                markCombo(false, true);
                deps_.session->requestWbcToggle(WbcTarget::HomeJoint, "右握把+右摇杆向右");
                break;

            case Action::WholeBodyToggle:
                markCombo(true, true);
                deps_.session->toggleWholeBody();
                break;
            case Action::AbsoluteTrackingToggle:
                deps_.session->toggleAbsoluteTracking();
                break;

            case Action::ChassisToggle:
                onChassis();
                break;

            case Action::HandSwitchLeft:
            case Action::HandSwitchRight:
            case Action::HandModeToggleLeft:
            case Action::HandModeToggleRight:
                if (deps_.gripper)
                {
                    deps_.gripper->onAction(action, code);
                }
                break;

            default:
                break;
        }
    }

    void ActionRouter::onUpdate()
    {
        deps_.session->toggleUpdate();
    }

    void ActionRouter::onArm(Side side, int32_t code)
    {
        (void)code;
        deps_.session->toggleArm(side, side == Side::Left ? "左Y按钮" : "右B按钮");
    }

    void ActionRouter::onBodyMode(Action action, int32_t code)
    {
        markCombo(true, false);
        using Msg = arms_ros2_control_msgs::msg::WbcCurrentState;
        switch (action)
        {
            case Action::BodyVertical:
                deps_.session->requestBodyMode(Msg::BODY_VERTICAL, "左握把+左摇杆向上");
                break;
            case Action::BodyLocked:
                deps_.session->requestBodyMode(Msg::BODY_LOCKED, "左握把+左摇杆向下");
                break;
            case Action::BodyTracking:
                deps_.session->requestBodyMode(Msg::BODY_TRACKING, "左握把+左摇杆向左");
                break;
            default:
                deps_.session->requestBodyMode(Msg::BODY_CUSTOM_LOCKED,
                                               "左握把+左摇杆向右");
                break;
        }
        (void)code;
    }

    void ActionRouter::bindFsm(std::function<FsmState()> fsm_state,
                               std::function<void(int32_t)> send_fsm_command)
    {
        deps_.fsm_state = std::move(fsm_state);
        deps_.send_fsm_command = std::move(send_fsm_command);
    }

    void ActionRouter::onFsm(bool forward)
    {
        if (!deps_.fsm_state || !deps_.send_fsm_command)
        {
            RCLCPP_WARN(deps_.node->get_logger(),
                        "🕹️ FSM 请求被忽略：装配根没有注入状态/出口");
            return;
        }
        const FsmState current = deps_.fsm_state();
        const FsmIntent intent = forward ? FsmIntent::Next : FsmIntent::Back;
        const auto command = planFsmCommand(current, intent);
        if (!command)
        {
            RCLCPP_WARN(deps_.node->get_logger(),
                        "🕹️ FSM 请求被忽略：当前状态 %s 无法%s",
                        fsmStateName(current), forward ? "前进" : "后退");
            return;
        }
        deps_.send_fsm_command(*command);
        RCLCPP_INFO(deps_.node->get_logger(),
                    "🕹️ FSM 请求：%s %s → command=%d（等待控制器确认）",
                    fsmStateName(current), forward ? "前进" : "后退", *command);
    }

    void ActionRouter::onChassis()
    {
        if (deps_.chassis)
        {
            deps_.chassis->toggle();
        }
    }

} // namespace arms_ros2_control::command::vr
