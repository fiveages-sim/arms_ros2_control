//
// VrSession.cpp - 会话层实现：模式锁存、WBC 请求、单臂相位、全身会话。
//
// 组织方式：
//   1. WbcView / WbcRequester   控制器回读 + 请求确认
//   2. GripCombo                握把短按与方向抑制
//   3. TopologyWatcher          主控制器拓扑
//   4. ModeReporter             HUD 上报
//   5. VrSession                模式真值与全部状态迁移
//
// 注意：VrSession 是唯一写锁存的地方。任何“顺便改一下锁存”的代码都应该改成
//       调用这里的公开方法，否则光学握手/暂停语义/摇杆清理会漏掉。
//
#include "arms_target_manager/vr/VrSession.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace arms_ros2_control::command::vr
{
    namespace
    {
        constexpr int32_t kBodyTracking = WbcStateMsg::BODY_TRACKING;
        constexpr int32_t kHeadTracking = WbcStateMsg::HEAD_TRACKING;
        constexpr int32_t kHeadForward = WbcStateMsg::HEAD_FORWARD;

        /** 把名字列表拼成“a、b、c”，用于日志。 */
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

        const char* sideName(Side side)
        {
            return side == Side::Left ? "左" : "右";
        }
    } // namespace

    // =========================================================================
    // WbcView
    // =========================================================================

    void WbcView::apply(const WbcStateMsg& msg)
    {
        base = msg.base_state;
        body = msg.body_state;
        head = msg.head_state;
        bimanual = msg.bimanual_state;
        arm[0] = msg.left_arm_state;
        arm[1] = msg.right_arm_state;
        home_joint = msg.home_joint_reference_enabled;
        received = true;
    }

    // =========================================================================
    // WbcRequester
    // =========================================================================

    WbcRequester::WbcRequester(rclcpp::Node* node, Ports ports)
        : node_(node)
        , ports_(std::move(ports))
    {
    }

    std::optional<uint8_t> WbcRequester::nextBaseState(const WbcView& view) const
    {
        const bool whole_body = ports_.whole_body_active && ports_.whole_body_active();
        if (whole_body)
        {
            // 全身模式只允许「锁定 / 追踪」：普通模式遗留的随动一律切到追踪。
            return view.base == WbcStateMsg::BASE_TRACKING
                ? static_cast<uint8_t>(WbcStateMsg::BASE_LOCKED)
                : static_cast<uint8_t>(WbcStateMsg::BASE_TRACKING);
        }
        // 普通模式只允许「锁定 / 随动」：追踪不在循环里，先收回锁定。
        return view.base == WbcStateMsg::BASE_LOCKED
            ? static_cast<uint8_t>(WbcStateMsg::BASE_UNLOCKED)
            : static_cast<uint8_t>(WbcStateMsg::BASE_LOCKED);
    }

    bool WbcRequester::readToggle(WbcTarget target,
                                  const WbcView& view,
                                  bool& enabled) const
    {
        switch (target)
        {
            case WbcTarget::Base:
                // 底盘是三态，由 nextBaseState 单独处理。
                return false;
            case WbcTarget::Bimanual:
                enabled = view.bimanual == WbcStateMsg::BIMANUAL_COUPLED;
                return true;
            case WbcTarget::LeftArm:
                enabled = view.armEnabled(Side::Left);
                return true;
            case WbcTarget::RightArm:
                enabled = view.armEnabled(Side::Right);
                return true;
            case WbcTarget::HomeJoint:
                enabled = view.home_joint;
                return true;
            case WbcTarget::None:
                return false;
        }
        return false;
    }

    bool WbcRequester::requestToggle(WbcTarget target,
                                     const WbcView& view,
                                     const char* tag)
    {
        if (toggle_pending_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [%s] 忽略：上一条 WBC 开关请求仍在等待确认", tag);
            return false;
        }

        const bool coupled = view.bimanual == WbcStateMsg::BIMANUAL_COUPLED;
        if ((target == WbcTarget::LeftArm || target == WbcTarget::RightArm) && coupled)
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 双臂耦合开启时禁止切换单臂使能");
            return false;
        }
        if (target == WbcTarget::Bimanual && !coupled &&
            (!view.armEnabled(Side::Left) || !view.armEnabled(Side::Right)))
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 任一臂禁用时禁止开启双臂耦合");
            return false;
        }

        bool current_enabled = false;
        std::optional<uint8_t> expected_base;
        if (target == WbcTarget::Base)
        {
            expected_base = nextBaseState(view);
            if (!expected_base.has_value())
            {
                RCLCPP_WARN(node_->get_logger(), "🔘 无法读取 WBC 底盘状态");
                return false;
            }
        }
        else if (!readToggle(target, view, current_enabled))
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 无法读取 WBC 开关状态");
            return false;
        }

        const bool expected_enabled = !current_enabled;
        const char* command = nullptr;
        switch (target)
        {
            case WbcTarget::Base:
                command = *expected_base == WbcStateMsg::BASE_TRACKING
                    ? "BASE_TRACK"
                    : (*expected_base == WbcStateMsg::BASE_UNLOCKED ? "BASE_UNLOCK"
                                                                    : "BASE_LOCK");
                break;
            case WbcTarget::Bimanual:
                command = expected_enabled ? "ARMS_COUPLED" : "ARMS_INDEPENDENT";
                break;
            case WbcTarget::LeftArm:
                command = expected_enabled ? "LEFT_ARM_ENABLE" : "LEFT_ARM_DISABLE";
                break;
            case WbcTarget::RightArm:
                command = expected_enabled ? "RIGHT_ARM_ENABLE" : "RIGHT_ARM_DISABLE";
                break;
            case WbcTarget::HomeJoint:
                command = expected_enabled ? "HOME_JOINT_ON" : "HOME_JOINT_OFF";
                break;
            case WbcTarget::None:
                return false;
        }

        toggle_target_ = target;
        toggle_expected_enabled_ = expected_enabled;
        toggle_expected_base_ =
            expected_base.has_value() ? static_cast<int>(*expected_base) : -1;
        toggle_since_ = std::chrono::steady_clock::now();
        toggle_pending_ = true;
        if (ports_.send_command)
        {
            ports_.send_command(command);
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [%s] 已发布 %s，等待控制器确认与右摇杆回中", tag, command);
        return true;
    }

    bool WbcRequester::requestBody(uint8_t body_state, const char* tag)
    {
        if (body_pending_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [%s] 忽略：上一条身体模式请求仍在等待确认", tag);
            return false;
        }

        const char* command = "BODY_CUSTOM_LOCK";
        switch (body_state)
        {
            case WbcStateMsg::BODY_VERTICAL:
                command = "BODY_RELATIVE";
                break;
            case WbcStateMsg::BODY_LOCKED:
                command = "BODY_LOCK";
                break;
            case WbcStateMsg::BODY_TRACKING:
                command = "BODY_TRACKING";
                break;
            default:
                break;
        }

        body_expected_ = body_state;
        body_since_ = std::chrono::steady_clock::now();
        body_pending_ = true;
        if (ports_.send_command)
        {
            ports_.send_command(command);
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [%s] 已请求身体模式 %s，等待控制器确认与左摇杆回中",
                    tag, command);
        return true;
    }

    bool WbcRequester::advanceToggle(const WbcView& view)
    {
        if (!toggle_pending_)
        {
            return false;
        }

        // 离开 OCS2 后控制器不会再消费这条命令，确认永远等不到。
        // 必须立即丢弃：否则（摇杆一直没回中时）后续所有 WBC 组合键与
        // Y/B 语义切换都会被“上一条请求仍在等待确认”挡住。
        if (!ports_.ocs2_active || !ports_.ocs2_active())
        {
            toggle_pending_ = false;
            toggle_expected_base_ = -1;
            toggle_target_ = WbcTarget::None;
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 已离开 OCS2：丢弃未确认的 WBC 开关请求");
            return false;
        }

        const Eigen::Vector2d stick = ports_.stick_raw
            ? ports_.stick_raw(Side::Right)
            : Eigen::Vector2d::Zero();
        const bool centered = std::abs(stick.x()) <= kStickCenterThreshold &&
                              std::abs(stick.y()) <= kStickCenterThreshold;

        bool matches = false;
        if (toggle_target_ == WbcTarget::Base)
        {
            // 底盘三态：必须与期望状态完全一致，不能用“非锁定”二态判据。
            matches = toggle_expected_base_ >= 0 &&
                      static_cast<int>(view.base) == toggle_expected_base_;
        }
        else
        {
            bool enabled = false;
            matches = readToggle(toggle_target_, view, enabled) &&
                      enabled == toggle_expected_enabled_;
        }
        const bool confirmed = matches;

        if (confirmed && centered)
        {
            clearToggle();
            RCLCPP_INFO(node_->get_logger(), "🔘 WBC 开关已确认，右摇杆已回中");
            return false;
        }
        if (std::chrono::steady_clock::now() - toggle_since_ >= kTimeout && centered)
        {
            clearToggle();
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 WBC 开关请求 2 秒内未确认，右摇杆已回中，按实际状态恢复路由");
            return false;
        }
        return true;
    }

    bool WbcRequester::advanceBody(const WbcView& view)
    {
        if (!body_pending_)
        {
            return false;
        }

        // 与开关请求同理：非 OCS2 时身体模式命令不会被确认，必须丢弃。
        if (!ports_.ocs2_active || !ports_.ocs2_active())
        {
            body_pending_ = false;
            body_expected_ = -1;
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 已离开 OCS2：丢弃未确认的身体模式请求");
            return false;
        }

        const Eigen::Vector2d stick = ports_.stick_raw
            ? ports_.stick_raw(Side::Left)
            : Eigen::Vector2d::Zero();
        const bool centered = std::abs(stick.x()) <= kStickCenterThreshold &&
                              std::abs(stick.y()) <= kStickCenterThreshold;
        const bool confirmed = static_cast<int>(view.body) == body_expected_;

        if (confirmed && centered)
        {
            body_pending_ = false;
            body_expected_ = -1;
            RCLCPP_INFO(node_->get_logger(), "🔘 身体模式已确认，左摇杆已回中");
            return false;
        }
        if (std::chrono::steady_clock::now() - body_since_ >= kTimeout && centered)
        {
            body_pending_ = false;
            body_expected_ = -1;
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 身体模式请求 2 秒内未确认，左摇杆已回中");
            return false;
        }
        return true;
    }

    void WbcRequester::clearToggle()
    {
        toggle_pending_ = false;
        toggle_target_ = WbcTarget::None;
        toggle_expected_base_ = -1;
    }

    void WbcRequester::clearAll()
    {
        clearToggle();
        body_pending_ = false;
        body_expected_ = -1;
    }

    // =========================================================================
    // GripCombo
    // =========================================================================

    GripCombo::GripCombo(rclcpp::Node* node, std::chrono::milliseconds short_press_max)
        : node_(node)
        , short_press_max_(short_press_max)
    {
    }

    void GripCombo::setShortPressHandler(std::function<void(Side)> handler)
    {
        on_short_press_ = std::move(handler);
    }

    void GripCombo::update(bool left_pressed, bool right_pressed)
    {
        if (left_pressed != state(Side::Left).active)
        {
            State& s = state(Side::Left);
            s.active = left_pressed;
            if (left_pressed)
            {
                s.press_start = std::chrono::steady_clock::now();
                s.consumed = false;
                s.armed = true;
                return;
            }
            if (!s.armed)
            {
                return;
            }
            s.armed = false;
            if (s.consumed)
            {
                return;
            }
            if (std::chrono::steady_clock::now() - s.press_start > short_press_max_)
            {
                return;
            }
            if (on_short_press_)
            {
                on_short_press_(Side::Left);
            }
        }

        if (right_pressed != state(Side::Right).active)
        {
            State& s = state(Side::Right);
            s.active = right_pressed;
            if (right_pressed)
            {
                s.press_start = std::chrono::steady_clock::now();
                s.consumed = false;
                s.armed = true;
                return;
            }
            if (!s.armed)
            {
                return;
            }
            s.armed = false;
            if (s.consumed)
            {
                return;
            }
            if (std::chrono::steady_clock::now() - s.press_start > short_press_max_)
            {
                return;
            }
            if (on_short_press_)
            {
                on_short_press_(Side::Right);
            }
        }
    }

    void GripCombo::markConsumed(bool left, bool right)
    {
        if (left)
        {
            state(Side::Left).consumed = true;
        }
        if (right)
        {
            state(Side::Right).consumed = true;
        }
    }

    void GripCombo::suppressDirection(Side side)
    {
        state(side).direction_suppressed = true;
    }

    void GripCombo::releaseDirectionIfCentered(Side side, bool centered)
    {
        State& s = state(side);
        if (s.direction_suppressed && !s.active && centered)
        {
            s.direction_suppressed = false;
        }
    }

    bool GripCombo::directionSuppressed(Side side) const
    {
        return state(side).direction_suppressed;
    }

    void GripCombo::clearDirectionSuppression()
    {
        state(Side::Left).direction_suppressed = false;
        state(Side::Right).direction_suppressed = false;
    }

    void GripCombo::reset()
    {
        states_[0] = State{};
        states_[1] = State{};
    }

    bool GripCombo::active(Side side) const
    {
        return state(side).active;
    }

    // =========================================================================
    // TopologyWatcher
    // =========================================================================

    namespace
    {
        constexpr auto kTopologyResponseTimeout = std::chrono::seconds(3);
        constexpr const char* kSplitController = "ocs2_arm_controller";
        constexpr const char* kFullController = "ocs2_wbc_controller";
    } // namespace

    TopologyWatcher::TopologyWatcher(rclcpp::Node* node, ChangeHandler on_changed)
        : node_(node)
        , on_changed_(std::move(on_changed))
    {
        client_ = node_->create_client<ListControllers>(
            "controller_manager/list_controllers");
    }

    void TopologyWatcher::start(std::chrono::milliseconds period)
    {
        if (timer_)
        {
            return;
        }
        period_ = period;
        next_request_at_ = std::chrono::steady_clock::now();
        // 立即探一次：否则启动后 1 s 内拓扑恒为 Unknown，期间所有依赖拓扑的
        // 组合键（单臂开关、身体模式、全身进入）都会被静默忽略。
        poll();
        // 检查频率取周期的 1/5（下限 100 ms）：结果到达后最多 200 ms 就能生效。
        const auto check = std::max(std::chrono::milliseconds(100), period / 5);
        timer_ = node_->create_wall_timer(check, [this]() { poll(); });
    }

    void TopologyWatcher::poll()
    {
        const auto now = std::chrono::steady_clock::now();

        if (pending_)
        {
            if (pending_->wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            {
                try
                {
                    const auto response = pending_->get();
                    bool split = false;
                    bool full = false;
                    for (const auto& controller : response->controller)
                    {
                        if (controller.state != "active")
                        {
                            continue;
                        }
                        split |= controller.name == kSplitController;
                        full |= controller.name == kFullController;
                    }

                    Topology next = Topology::Unknown;
                    if (full && !split)
                    {
                        next = Topology::FullBody;
                    }
                    else if (split && !full)
                    {
                        next = Topology::SplitBody;
                    }
                    else if (split && full)
                    {
                        RCLCPP_ERROR_THROTTLE(
                            node_->get_logger(), *node_->get_clock(), 5000,
                            "无法判定 VR 控制拓扑：两个主控制器同时处于 active");
                    }
                    apply(next);
                }
                catch (const std::exception& error)
                {
                    apply(Topology::Unknown);
                    RCLCPP_WARN_THROTTLE(
                        node_->get_logger(), *node_->get_clock(), 5000,
                        "读取控制器拓扑失败：%s", error.what());
                }
                pending_.reset();
            }
            else if (now >= deadline_)
            {
                client_->remove_pending_request(*pending_);
                pending_.reset();
                apply(Topology::Unknown);
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                     "控制器拓扑查询超时，稍后重试");
            }
            return;
        }

        if (!client_->service_is_ready())
        {
            apply(Topology::Unknown);
            return;
        }

        // 只在距上次提问满一个周期时才重新提问：
        // 定时器本身跑得比周期快，好让“结果已到”能尽快被应用，
        // 但不要因此把 controller_manager 变成高频轮询源。
        if (now < next_request_at_)
        {
            return;
        }
        next_request_at_ = now + period_;

        try
        {
            auto request = std::make_shared<ListControllers::Request>();
            pending_.emplace(client_->async_send_request(request));
            deadline_ = now + kTopologyResponseTimeout;
        }
        catch (const std::exception& error)
        {
            pending_.reset();
            apply(Topology::Unknown);
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "发送控制器拓扑查询失败：%s", error.what());
        }
    }

    void TopologyWatcher::apply(Topology next)
    {
        if (topology_ == next)
        {
            return;
        }
        topology_ = next;
        if (on_changed_)
        {
            on_changed_(next);
        }
    }

    // =========================================================================
    // ModeReporter
    // =========================================================================

    ModeReporter::ModeReporter(rclcpp::Node::SharedPtr node, const std::string& topic)
        : node_(std::move(node))
    {
        // TransientLocal：晚加入的 HUD / 灵巧手能立即拿到当前模式。
        publisher_ = node_->create_publisher<arms_ros2_control_msgs::msg::TeleopModeState>(
            topic, rclcpp::QoS(1).reliable().transient_local());
    }

    bool ModeReporter::same(const ModeSnapshot& a, const ModeSnapshot& b)
    {
        return a.enabled == b.enabled &&
               a.update_mode == b.update_mode &&
               a.chassis_mode == b.chassis_mode &&
               a.yb_pause_semantics == b.yb_pause_semantics &&
               a.left_arm_paused == b.left_arm_paused &&
               a.right_arm_paused == b.right_arm_paused &&
               a.left_stick_plane == b.left_stick_plane &&
               a.right_stick_plane == b.right_stick_plane &&
               a.body_stick_plane == b.body_stick_plane &&
               a.body_right_stick_plane == b.body_right_stick_plane &&
               a.left_gripper_percent == b.left_gripper_percent &&
               a.right_gripper_percent == b.right_gripper_percent &&
               a.mirror == b.mirror &&
               a.mirror_profile == b.mirror_profile &&
               a.topology == b.topology;
    }

    void ModeReporter::publish(const ModeSnapshot& snapshot, bool force)
    {
        if (!publisher_)
        {
            return;
        }
        if (!force && has_last_ && same(last_, snapshot))
        {
            return;
        }

        using Msg = arms_ros2_control_msgs::msg::TeleopModeState;
        Msg msg;
        msg.stamp = node_->get_clock()->now();
        msg.enabled = snapshot.enabled;
        msg.update_mode = snapshot.update_mode;
        msg.chassis_mode = snapshot.chassis_mode;
        msg.yb_pause_semantics = snapshot.yb_pause_semantics;
        msg.left_arm_paused = snapshot.left_arm_paused;
        msg.right_arm_paused = snapshot.right_arm_paused;
        msg.left_stick_plane = static_cast<uint8_t>(snapshot.left_stick_plane);
        msg.right_stick_plane = static_cast<uint8_t>(snapshot.right_stick_plane);
        msg.body_stick_plane = static_cast<uint8_t>(snapshot.body_stick_plane);
        msg.body_right_stick_plane = static_cast<uint8_t>(snapshot.body_right_stick_plane);
        msg.left_gripper_percent_mode = snapshot.left_gripper_percent;
        msg.right_gripper_percent_mode = snapshot.right_gripper_percent;
        msg.mirror_movement = snapshot.mirror;
        msg.mirror_profile = snapshot.mirror_profile;
        switch (snapshot.topology)
        {
            case Topology::FullBody:
                msg.topology = Msg::TOPOLOGY_FULL_BODY;
                break;
            case Topology::SplitBody:
                msg.topology = Msg::TOPOLOGY_SPLIT_BODY;
                break;
            default:
                msg.topology = Msg::TOPOLOGY_UNKNOWN;
                break;
        }

        publisher_->publish(msg);
        last_ = snapshot;
        has_last_ = true;
    }

    // =========================================================================
    // VrSession
    // =========================================================================

    VrSession::VrSession(rclcpp::Node* node)
        : node_(node)
        , requester_(node, WbcRequester::Ports{
              [this](Side side) { return rawStick(side); },
              [this]() { return ocs2(); },
              [this]() { return whole_body_; },
              [this](const std::string& command) { return publishCommand(command); },
              [this]() {
                  if (deps_.optical)
                  {
                      deps_.optical->refresh();
                  }
              }})
    {
        mirror_latch_ = node_->create_publisher<std_msgs::msg::Bool>(
            "teleop/mirror_mode", rclcpp::QoS(1).transient_local());

        // mode_command：VR 是这条话题的唯一写者。话题名可由参数覆盖，
        // 便于多机器人命名空间或测试时换名。
        const std::string mode_topic =
            stringParam(node_, "mode_command_topic", "mode_command");
        mode_command_pub_ = node_->create_publisher<std_msgs::msg::String>(mode_topic, 10);
    }

    void VrSession::bind(Deps deps)
    {
        deps_ = std::move(deps);
        if (deps_.grips)
        {
            deps_.grips->setShortPressHandler(
                [this](Side side) { onGripShortPress(side); });
        }
    }

    void VrSession::setFsmState(FsmState state)
    {
        fsm_state_ = state;
    }

    void VrSession::expectMode(std::string what,
                               std::function<bool(const WbcStateMsg&)> satisfied,
                               std::chrono::milliseconds timeout)
    {
        if (!satisfied)
        {
            return;
        }
        expectation_ = PendingExpectation{
            std::move(what), std::move(satisfied),
            std::chrono::steady_clock::now() + timeout};
    }

    // ---- 只读查询 ----

    Topology VrSession::topology() const
    {
        return deps_.topology ? deps_.topology() : Topology::Unknown;
    }

    bool VrSession::ocs2() const
    {
        return fsm_state_ == FsmState::Ocs2;
    }

    bool VrSession::armPaused(Side side) const
    {
        return deps_.arms ? arm(side).paused : false;
    }

    bool VrSession::armStickZYaw(Side side) const
    {
        return deps_.arms ? arm(side).stick_z_yaw : false;
    }

    Eigen::Vector2d VrSession::rawStick(Side side) const
    {
        if (!deps_.handles)
        {
            return Eigen::Vector2d::Zero();
        }
        return (*deps_.handles)[index(side)].stick;
    }

    bool VrSession::bodyTrackingActive() const
    {
        // 与腰部 marker 的显示条件保持一致：OCS2 + 腰部跟随 + 头部未处于前向模式。
        return ocs2() && wbc_.bodyTracking() &&
               wbc_.head != kHeadForward;
    }

    bool VrSession::armSuppressed(Side side) const
    {
        if (!fullBody())
        {
            return false;
        }
        return phase(side).suppressed;
    }

    bool VrSession::armRebasePending(Side side) const
    {
        return phase(side).rebase_pending;
    }

    bool VrSession::armRebaseUseLeftVr(Side side) const
    {
        return phase(side).use_left_vr;
    }

    bool VrSession::ybConversionPending() const
    {
        for (const auto& p : phases_)
        {
            if (p.pause_after_enable || p.clear_pause_after_disable)
            {
                return true;
            }
        }
        return false;
    }

    ModeId VrSession::mode() const
    {
        if (!enabled_)
        {
            return ModeId::Idle;
        }
        if (whole_body_)
        {
            return absolute_tracking_ ? ModeId::WholeBodyTrack : ModeId::WholeBodyIdle;
        }
        return update_ ? ModeId::NormalUpdate : ModeId::NormalStorage;
    }

    bool VrSession::allows(Action action) const
    {
        if (action == Action::None)
        {
            return false;
        }
        return modeRule(mode()).allowed.has(action);
    }

    Side VrSession::handleOf(Side arm_side) const
    {
        return mirror_ ? opposite(arm_side) : arm_side;
    }

    // ---- 使能与镜像 ----

    void VrSession::setEnabled(bool value)
    {
        enabled_ = value;
        if (!value)
        {
            whole_body_ = false;
            absolute_tracking_ = false;
        }
    }

    void VrSession::publishMirrorLatch()
    {
        if (!mirror_latch_)
        {
            return;
        }
        std_msgs::msg::Bool msg;
        msg.data = mirror_;
        mirror_latch_->publish(msg);
    }

    void VrSession::toggleMirror()
    {
        mirror_ = !mirror_;
        publishMirrorLatch();
        if (!mirror_)
        {
            mirror_profile_ = MirrorProfile::A;
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [左摇杆按钮] %s镜像模式（默认方案 A）",
                    mirror_ ? "启用" : "禁用");
        // 相对映射基准随镜像语义变化而失效，强制回存储态让用户重新进入。
        leaveUpdate(ResetScope::ArmState);
    }

    void VrSession::toggleMirrorProfile()
    {
        if (!mirror_)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 [左握把+左摇杆组合] 忽略：镜像模式未启用");
            return;
        }
        mirror_profile_ = mirror_profile_ == MirrorProfile::A ? MirrorProfile::B
                                                             : MirrorProfile::A;
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [左握把+左摇杆组合] 镜像方案切换为 %s",
                    mirror_profile_ == MirrorProfile::A ? "A" : "B");
        leaveUpdate(ResetScope::ArmState);
    }

    // ---- 更新 / 存储 ----

    void VrSession::toggleUpdate()
    {
        if (!ocs2())
        {
            RCLCPP_DEBUG(node_->get_logger(),
                         "🔘 [右摇杆按钮] 忽略：当前 FSM 不是 OCS2");
            return;
        }
        if (deps_.ensure_continuous)
        {
            deps_.ensure_continuous();
        }

        if (update_)
        {
            leaveUpdate(ResetScope::LatchOnly);
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 [右摇杆按钮] 切到存储态（准备重新建立基准）");
            return;
        }

        // 按“对端能力”而不是“当前是否存活”判断：头显静止时不产生新帧，
        // ready 看起来像掉线，会静默退回带偏置的话题 R0。
        if (deps_.optical && deps_.optical->supported())
        {
            deps_.optical->beginUpdateEnter();
            RCLCPP_INFO(node_->get_logger(), "🕹️ 进入更新：等待光学 R0 合同帧");
            deps_.optical->tick();
            return;
        }
        if (deps_.optical)
        {
            deps_.optical->cancelUpdateEnter();
        }
        enterUpdate(UpdateTrigger::UserToggle);
    }

    void VrSession::enterUpdate(UpdateTrigger trigger)
    {
        if (update_)
        {
            return;
        }
        const bool snap = trigger == UpdateTrigger::OpticalHandshake;

        for (auto& handle_state : *deps_.handles)
        {
            handle_state.origin.position = handle_state.pose.position;
            handle_state.origin.orientation = snap
                ? Eigen::Quaterniond::Identity()
                : handle_state.pose.orientation;
        }

        const bool left_ready = deps_.rebaser->anchor(Side::Left, AnchorSource::LastCommand);
        const bool right_ready = deps_.rebaser->anchor(Side::Right, AnchorSource::LastCommand);
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ 进入更新：锚点 L=%s R=%s（来源=%s）",
                    left_ready ? "ready" : "pending_tf",
                    right_ready ? "ready" : "pending_tf",
                    snap ? "光学合同帧" : "当前手柄位姿");

        for (auto& arm_state : *deps_.arms)
        {
            arm_state.clearStick();
        }

        if (!yb_pause_semantics_)
        {
            // 非暂停语义：进入更新即恢复两条手臂。
            for (Side side : {Side::Left, Side::Right})
            {
                if (arm(side).paused)
                {
                    arm(side).paused = false;
                    handle(handleOf(side)).paused_pose = Pose{};
                }
            }
        }
        else
        {
            // 暂停语义：保留暂停，但把冻结位姿对齐到当前手柄，避免差分非零跳变。
            for (Side side : {Side::Left, Side::Right})
            {
                if (arm(side).paused)
                {
                    pauseArm(side);
                }
            }
        }

        update_ = true;
        if (deps_.ledger)
        {
            deps_.ledger->resetSmoothing();
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [右摇杆按钮] 切到更新态（基准已建立，摇杆累积已清零）");
    }

    void VrSession::leaveUpdate(ResetScope scope)
    {
        if (deps_.optical)
        {
            deps_.optical->cancelUpdateEnter();
            deps_.optical->refresh();
        }
        if (!update_)
        {
            return;
        }
        update_ = false;

        if (scope == ResetScope::ArmState)
        {
            for (Side side : {Side::Left, Side::Right})
            {
                arm(side).clearStick();
                handle(handleOf(side)).paused_pose = Pose{};
            }
        }
        if (deps_.stop_head_tracking)
        {
            deps_.stop_head_tracking();
        }
    }

    void VrSession::dropUpdateLatch()
    {
        if (!update_)
        {
            return;
        }
        update_ = false;
        for (auto& arm_state : *deps_.arms)
        {
            arm_state.clearStick();
        }
    }

    // ---- 单臂开关 ----

    void VrSession::toggleArm(Side button, const char* tag)
    {
        const Topology topo = topology();
        if (topo == Topology::Unknown)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [%s] 忽略：控制拓扑尚未确认", tag);
            return;
        }
        if (ybConversionPending())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [%s] 忽略：Y/B 语义转换仍在等待控制器确认", tag);
            return;
        }

        const Side target_arm = mirror_ ? opposite(button) : button;

        if (topo == Topology::FullBody && !yb_pause_semantics_)
        {
            // 全身模式或禁用语义：直接切控制器的单臂使能。
            requestWbcToggle(target_arm == Side::Left ? WbcTarget::LeftArm
                                                      : WbcTarget::RightArm,
                             tag);
            return;
        }

        if (!update_)
        {
            RCLCPP_DEBUG(node_->get_logger(),
                         "🔘 [%s] 忽略：当前不在更新模式", tag);
            return;
        }

        if (arm(target_arm).paused)
        {
            resumeArm(target_arm, ArmEvent::PauseToggle, AnchorSource::LastCommand);
            return;
        }

        pauseArm(target_arm);
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [%s] 暂停%s臂（已记录暂停时刻手柄位姿，摇杆仍可微调）%s",
                    tag, sideName(target_arm), mirror_ ? " [镜像]" : "");
    }

    void VrSession::pauseArm(Side arm_side)
    {
        HandleState& handle_state = handle(handleOf(arm_side));
        handle_state.paused_pose = handle_state.pose;
        arm(arm_side).paused = true;
        if (deps_.ledger)
        {
            deps_.ledger->resetSmoothing(arm_side);
        }
    }

    void VrSession::resumeArm(Side arm_side, ArmEvent event, AnchorSource anchor)
    {
        ArmPhase& p = phase(arm_side);
        const Side handle_side = handleOf(arm_side);
        const bool use_left_vr = handle_side == Side::Left;

        if (event == ArmEvent::WholeBodyReEnable)
        {
            // 全身模式不依赖手柄位姿：直接用实测末端建立锚点。
            if (!deps_.rebaser->anchor(arm_side, AnchorSource::MeasuredPose))
            {
                return; // 下一帧重试
            }
            if (deps_.ledger)
            {
                deps_.ledger->reset(arm_side);
            }
            arm(arm_side).paused = false;
            p.rebase_pending = false;
            p.resume_in_flight = false;
            p.suppressed = false;
            if (deps_.optical)
            {
                deps_.optical->refresh(); // ACK：把该侧请求位清掉
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ %s臂已在全身模式下按实测位姿重建基准",
                        sideName(arm_side));
            return;
        }

        p.resume_anchor = anchor;

        if (deps_.optical && deps_.optical->supported())
        {
            if (!p.resume_in_flight)
            {
                p.resume_in_flight = true;
                p.use_left_vr = use_left_vr;
                deps_.optical->beginArmResume(arm_side, use_left_vr);
                RCLCPP_INFO(node_->get_logger(),
                            "🔘 %s臂恢复：等待光学 R0 合同帧（%s侧手柄）",
                            sideName(arm_side), use_left_vr ? "左" : "右");
            }
            return;
        }

        completeArmResume(arm_side, use_left_vr, ContractResult::TopicFallback, anchor);
    }
    bool VrSession::completeArmResume(Side arm_side,
                                      bool use_left_vr,
                                      ContractResult result,
                                      AnchorSource anchor)
    {
        // 先建锚点：失败就保持抑制（origin_valid 为假时继续下发只会下发错误目标）。
        if (!deps_.rebaser->anchor(arm_side, anchor))
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "🕹️ %s臂恢复等待锚点（TF 或实测位姿未就绪），继续抑制该臂",
                sideName(arm_side));
            return false;
        }

        HandleState& handle_state = (*deps_.handles)[index(use_left_vr ? Side::Left
                                                                     : Side::Right)];
        if (result == ContractResult::Snapped)
        {
            // 合同帧保证对端已把 R 归零，基准姿态取单位旋转才不跳。
            handle_state.origin.position = handle_state.pose.position;
            handle_state.origin.orientation = Eigen::Quaterniond::Identity();
        }
        else
        {
            // 主话题 R0：只能沿用手柄当前姿态，腕部可能有偏置。
            handle_state.origin = handle_state.pose;
        }

        ArmState& arm_state = arm(arm_side);
        arm_state.clearStick();
        arm_state.paused = false;
        handle_state.paused_pose = Pose{};

        ArmPhase& p = phase(arm_side);
        if (p.pause_after_enable)
        {
            // case 16：控制器刚使能，但语义要求该臂保持暂停。
            pauseArm(arm_side);
            p.pause_after_enable = false;
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ %s臂按 Y/B 暂停语义保持暂停", sideName(arm_side));
        }

        p.rebase_pending = false;
        p.suppressed = false;
        p.resume_in_flight = false;
        if (deps_.optical)
        {
            deps_.optical->refresh();
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️ %s臂 VR 基准已重建（R0=%s，锚点=%s）",
                    sideName(arm_side),
                    result == ContractResult::Snapped ? "合同帧" : "主话题",
                    anchor == AnchorSource::LastCommand ? "最后下发目标" : "实测位姿");
        return true;
    }

    bool VrSession::prepareArmInput(Side arm_side)
    {
        if (!armSuppressed(arm_side))
        {
            return true;
        }
        if (!phase(arm_side).rebase_pending)
        {
            return false;
        }
        resumeArm(arm_side, ArmEvent::WbcReEnable, AnchorSource::MeasuredPose);
        return !phase(arm_side).suppressed;
    }

    bool VrSession::prepareWholeBodyArm(Side arm_side)
    {
        if (!armSuppressed(arm_side))
        {
            return true;
        }
        if (!phase(arm_side).rebase_pending)
        {
            return false;
        }
        resumeArm(arm_side, ArmEvent::WholeBodyReEnable, AnchorSource::MeasuredPose);
        return !phase(arm_side).suppressed;
    }

    void VrSession::toggleStickPlane(Side side)
    {
        // 腰部跟随期间，左握把短按改切腰部摇杆平面。
        if (side == Side::Left && bodyTrackingActive())
        {
            body_plane_z_yaw_ = !body_plane_z_yaw_;
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 [左握把] 短按：腰部摇杆平面切换为 %s",
                        body_plane_z_yaw_ ? "Z+Yaw" : "XY");
            return;
        }

        const Side arm_side = mirror_ ? opposite(side) : side;
        ArmState& arm_state = arm(arm_side);
        arm_state.stick_z_yaw = !arm_state.stick_z_yaw;
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [%s握把] 短按：%s臂摇杆平面切换为 %s%s",
                    side == Side::Left ? "左" : "右",
                    sideName(arm_side),
                    arm_state.stick_z_yaw ? "Z轴+Yaw" : "XY平移",
                    mirror_ ? " [镜像]" : "");
    }

    void VrSession::setBodyPlaneZYaw(bool zyaw)
    {
        body_plane_z_yaw_ = zyaw;
    }

    void VrSession::onGripShortPress(Side side)
    {
        toggleStickPlane(side);
    }

    // ---- WBC 请求 ----

    bool VrSession::requestBodyMode(uint8_t body_state, const char* tag)
    {
        if (!enabled_)
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：VR 未使能", tag);
            return false;
        }
        if (!fullBody())
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：当前不是 FULL_BODY", tag);
            return false;
        }
        if (!ocs2())
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：当前 FSM 不是 OCS2", tag);
            return false;
        }
        if (body_state == kBodyTracking && deps_.ensure_continuous)
        {
            deps_.ensure_continuous();
        }
        return requester_.requestBody(body_state, tag);
    }

    bool VrSession::requestWbcToggle(WbcTarget target, const char* tag)
    {
        if (!enabled_)
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：VR 未使能", tag);
            return false;
        }
        if (!fullBody())
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：当前不是 FULL_BODY", tag);
            return false;
        }
        if (!ocs2())
        {
            RCLCPP_WARN(node_->get_logger(), "🔘 [%s] 忽略：当前 FSM 不是 OCS2", tag);
            return false;
        }
        if (target == WbcTarget::HomeJoint && !has_home_joint_capability_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [%s] 忽略：当前机器人没有参考关节能力", tag);
            return false;
        }
        return requester_.requestToggle(target, wbc_, tag);
    }

    bool VrSession::advanceWbcToggle()
    {
        return requester_.advanceToggle(wbc_);
    }

    bool VrSession::advanceBodyRequest()
    {
        return requester_.advanceBody(wbc_);
    }

    void VrSession::clearToggleRequest()
    {
        requester_.clearToggle();
    }

    void VrSession::toggleYbSemantics()
    {
        // 语义锁存本身与 OCS2 无关：用户经常在进入 OCS2 之前就先把语义配好。
        // 这里只要求「VR 已使能 + FULL_BODY」，命令下发与现役手臂的语义转换
        // 推迟到 OCS2（控制器只在 OCS2 内消费 mode_command）。
        if (!enabled_ || !fullBody())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 16] 忽略：要求 VR 已使能且控制拓扑为 FULL_BODY");
            return;
        }
        if (requester_.toggleBusy() || ybConversionPending())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 16] 忽略：WBC 开关或语义转换仍在等待确认");
            return;
        }
        const bool turning_to_disable = yb_pause_semantics_;
        if (turning_to_disable && wbc_.bimanual == WbcStateMsg::BIMANUAL_COUPLED)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 16] 忽略：双臂耦合时禁止切回禁用语义");
            return;
        }

        yb_pause_semantics_ = !yb_pause_semantics_;
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 [case 16] Y/B 语义切换为 %s（普通模式 Y/B = %s；"
                    "全身模式 Y/B 始终是 WBC 单臂禁用）",
                    yb_pause_semantics_ ? "VR 暂停" : "WBC 单臂禁用",
                    yb_pause_semantics_ ? "暂停/恢复 VR 映射" : "控制器单臂使能");

        if (!ocs2())
        {
            // 非 OCS2：只清掉与新语义冲突的 VR 暂停相位，不发控制器命令。
            if (!yb_pause_semantics_)
            {
                for (Side side : {Side::Left, Side::Right})
                {
                    if (arm(side).paused)
                    {
                        arm(side).paused = false;
                        handle(handleOf(side)).paused_pose = Pose{};
                    }
                }
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🔘 [case 16] 当前不在 OCS2：锁存已切换，"
                        "进入 OCS2 后按新语义处理现役手臂");
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        for (Side side : {Side::Left, Side::Right})
        {
            ArmPhase& p = phase(side);
            if (yb_pause_semantics_)
            {
                if (!wbc_.armEnabled(side))
                {
                    p.pause_after_enable = true;
                    p.conversion_since = now;
                    publishCommand(side == Side::Left ? "LEFT_ARM_ENABLE"
                                                      : "RIGHT_ARM_ENABLE");
                }
            }
            else if (arm(side).paused)
            {
                p.clear_pause_after_disable = true;
                p.conversion_since = now;
                publishCommand(side == Side::Left ? "LEFT_ARM_DISABLE"
                                                  : "RIGHT_ARM_DISABLE");
            }
        }
    }

    // ---- 全身会话 ----

    void VrSession::toggleWholeBody()
    {
        if (whole_body_)
        {
            exitWholeBody(/*resume_normal=*/true);
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️🦴 [case 30] 全身遥操作已关闭：恢复普通 VR 遥操作"
                        "（从存储态开始，镜像保持关闭）");
            return;
        }

        if (!enabled_ || !fullBody() || !ocs2())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 30] 忽略：要求 VR 已使能、FULL_BODY、OCS2");
            return;
        }

        // 没有骨架数据时整个模式没有任何数据源，直接拒绝进入，避免静默失效。
        const std::vector<std::string> missing =
            deps_.missing_skeleton ? deps_.missing_skeleton()
                                   : std::vector<std::string>{};
        if (!missing.empty())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 30] 拒绝进入全身遥操作：缺少骨架数据（%s）。"
                        "请在头显中开启全身追踪，确认 teleop/body_* 与 "
                        "teleop/human_footprint_pose 稳定发布后重试",
                        joinNames(missing).c_str());
            return;
        }

        enterWholeBody();
    }

    void VrSession::enterWholeBody()
    {
        // 先清掉普通模式的全部运行态，避免它们在全身模式下继续生效。
        if (deps_.suspend_normal)
        {
            deps_.suspend_normal();
        }

        whole_body_ = true;
        absolute_tracking_ = false;
        if (deps_.reset_mapping)
        {
            deps_.reset_mapping();
        }
        if (deps_.stop_head_tracking)
        {
            deps_.stop_head_tracking();
        }
        if (deps_.ensure_continuous)
        {
            deps_.ensure_continuous();
        }

        // 身体跟随 + 头部跟踪；全身模式的摇杆不参与请求确认，直接发命令。
        publishCommand("BODY_TRACKING");
        publishCommand("HEAD_TRACKING");
        syncBaseForWholeBody();

        // 控制器可能静默忽略不支持的 BODY_TRACKING，登记一次期望便于排查。
        expectMode("全身模式进入：BODY_TRACKING",
                   [](const WbcStateMsg& state)
                   {
                       return state.body_state == WbcStateMsg::BODY_TRACKING;
                   });

        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 [case 30] 全身遥操作已开启：身体=跟随、头部=跟踪；"
                    "右摇杆短按(4)开关「全部跟踪」，组合键(26)在锁定/追踪间切换；"
                    "再次按左右握把+右摇杆按下退出");
    }

    void VrSession::exitWholeBody(bool resume_normal)
    {
        const bool was_active = whole_body_;
        absolute_tracking_ = false;
        whole_body_ = false;
        if (deps_.reset_mapping)
        {
            deps_.reset_mapping();
        }
        if (deps_.stop_head_tracking)
        {
            deps_.stop_head_tracking();
        }
        if (was_active)
        {
            // 普通模式的底盘只允许「锁定/随动」：退出时把追踪收回锁定。
            releaseBaseOnExit();
        }
        if (resume_normal && deps_.resume_normal)
        {
            deps_.resume_normal();
        }
    }

    void VrSession::toggleAbsoluteTracking()
    {
        if (!enabled_ || !fullBody() || !ocs2())
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 [case 4] 忽略：要求 VR 已使能、FULL_BODY、OCS2");
            return;
        }

        if (absolute_tracking_)
        {
            absolute_tracking_ = false;
            if (deps_.reset_mapping)
            {
                deps_.reset_mapping();
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️🦴 [case 4] 「全部跟踪」已关闭：停止下发胸/头/双臂目标");
            return;
        }

        absolute_tracking_ = true;
        if (deps_.ensure_continuous)
        {
            deps_.ensure_continuous();
        }
        if (deps_.begin_tracking)
        {
            deps_.begin_tracking();
        }
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 [case 4] 「全部跟踪」已开启：胸/头/双臂改为骨架绝对位姿映射"
                    "（等待骨架稳定后标定）");
    }

    void VrSession::syncBaseForWholeBody()
    {
        if (wbc_.baseLocked() || wbc_.baseTracking())
        {
            return;
        }
        last_base_sync_ = std::chrono::steady_clock::now();
        publishCommand("BASE_TRACK");
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 全身模式只允许底盘「锁定/追踪」：进入前为随动，已请求 BASE_TRACK");
    }

    void VrSession::releaseBaseOnExit()
    {
        if (!wbc_.baseTracking())
        {
            return;
        }
        last_base_sync_ = std::chrono::steady_clock::now();
        publishCommand("BASE_LOCK");
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 退出全身遥操作：底盘追踪已收回锁定");
    }

    void VrSession::onBaseChanged(int base_state)
    {
        if (!whole_body_ || base_state != WbcStateMsg::BASE_UNLOCKED)
        {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - last_base_sync_ < std::chrono::seconds(2))
        {
            return;
        }
        last_base_sync_ = now;
        publishCommand("BASE_TRACK");
        RCLCPP_WARN(node_->get_logger(),
                    "🕹️🦴 全身遥操作不允许底盘随动：检测到 BASE_UNLOCKED，已请求 BASE_TRACK");
    }

    // ---- 外部事件 ----

    void VrSession::onWbcState(const WbcStateMsg& msg)
    {
        wbc_.apply(msg);
        onBaseChanged(msg.base_state);
        updateArmPhase(Side::Left, msg.left_arm_state);
        updateArmPhase(Side::Right, msg.right_arm_state);
        checkExpectation(msg);
    }

    /**
     * @brief 检查待确认的模式请求
     *
     * 只在收到控制器状态时检查，不额外开定时器：控制器不发状态时本来也没有
     * 任何可确认的东西，超时的意义仅限于"发了命令却一直等不到"。
     */
    void VrSession::checkExpectation(const WbcStateMsg& msg)
    {
        if (!expectation_)
        {
            return;
        }
        if (expectation_->satisfied(msg))
        {
            expectation_.reset();
            return;
        }
        if (std::chrono::steady_clock::now() < expectation_->deadline)
        {
            return;
        }
        RCLCPP_WARN(node_->get_logger(),
                    "🕹️ WBC 模式请求未生效：%s（控制器可能不支持，或没有外部 TF）",
                    expectation_->what.c_str());
        expectation_.reset();
    }

    void VrSession::onCapability(const arms_ros2_control_msgs::msg::WbcCapability& msg)
    {
        has_home_joint_capability_ = msg.has_home_joint_reference;
    }

    void VrSession::updateArmPhase(Side side, int arm_state)
    {
        ArmPhase& p = phase(side);

        if (arm_state == WbcStateMsg::ARM_DISABLED)
        {
            p.suppressed = true;
            p.rebase_pending = false;
            if (p.clear_pause_after_disable)
            {
                arm(side).clearPause();
                handle(handleOf(side)).paused_pose = Pose{};
                p.clear_pause_after_disable = false;
                RCLCPP_INFO(node_->get_logger(),
                            "🕹️ %s臂的 VR 暂停已在控制器禁用后清除（case 16）",
                            sideName(side));
            }
            p.observed = arm_state;
            return;
        }

        if (arm_state != WbcStateMsg::ARM_ENABLED)
        {
            p.suppressed = true;
            p.rebase_pending = false;
            RCLCPP_WARN(node_->get_logger(),
                        "🕹️ %s臂处于未知状态 %d，VR 目标保持抑制",
                        sideName(side), arm_state);
            p.observed = arm_state;
            return;
        }

        if (p.observed == WbcStateMsg::ARM_DISABLED)
        {
            p.suppressed = true;
            p.use_left_vr = handleOf(side) == Side::Left;
            p.pending_since = std::chrono::steady_clock::now();
            p.rebase_pending = true;
            if (deps_.optical)
            {
                deps_.optical->refresh(); // 请求位带上该侧，等对端发布合同帧
            }
            RCLCPP_INFO(node_->get_logger(),
                        "🕹️ %s臂已被控制器使能，等待按当前位姿重建基准",
                        sideName(side));
            p.observed = arm_state;
            return;
        }

        if (!p.rebase_pending)
        {
            p.suppressed = false;
        }
        p.observed = arm_state;
    }

    void VrSession::onFsmChanged()
    {
        if (!whole_body_ || ocs2())
        {
            return;
        }
        exitWholeBody(/*resume_normal=*/true);
        RCLCPP_INFO(node_->get_logger(),
                    "🕹️🦴 FSM 已离开 OCS2：全身遥操作自动退出");
    }

    void VrSession::onTopologyChanged(Topology next)
    {
        if (next == Topology::FullBody || !whole_body_)
        {
            return;
        }
        exitWholeBody(/*resume_normal=*/true);
        RCLCPP_INFO(node_->get_logger(),
                    "🔘 控制拓扑不再是 FULL_BODY：全身遥操作已自动退出");
    }

    void VrSession::onHeadState(int head_state)
    {
        if (head_state == kHeadTracking || !whole_body_)
        {
            return;
        }
        if (deps_.stop_head_tracking)
        {
            deps_.stop_head_tracking();
        }
    }

    void VrSession::onUpdateContract(ContractResult result)
    {
        if (result != ContractResult::Snapped)
        {
            return;
        }
        enterUpdate(UpdateTrigger::OpticalHandshake);
    }

    void VrSession::onArmContract(Side arm_side, bool use_left_vr, ContractResult result)
    {
        if (!completeArmResume(arm_side, use_left_vr, result, phase(arm_side).resume_anchor))
        {
            // 合同帧已消费但锚点没建成：退出 in-flight，让下一帧重新发起恢复。
            phase(arm_side).resume_in_flight = false;
        }
    }

    void VrSession::advance()
    {
        const auto now = std::chrono::steady_clock::now();
        for (Side side : {Side::Left, Side::Right})
        {
            ArmPhase& p = phase(side);
            if (!p.pause_after_enable && !p.clear_pause_after_disable)
            {
                continue;
            }
            if (now - p.conversion_since < std::chrono::seconds(2))
            {
                continue;
            }
            p.pause_after_enable = false;
            p.clear_pause_after_disable = false;
            RCLCPP_WARN(node_->get_logger(),
                        "🔘 case 16 %s臂的语义转换 2 秒内未被确认，已丢弃标志",
                        sideName(side));
        }
    }

    // ---- 清理与 HUD ----

    void VrSession::resetNormalRunState()
    {
        update_ = false;
        body_plane_z_yaw_ = false;
        for (auto& arm_state : *deps_.arms)
        {
            arm_state.paused = false;
            arm_state.stick_z_yaw = false;
            arm_state.clearStick();
        }
    }

    void VrSession::suspendNormal()
    {
        // 光学握手的 pending 在全身模式里不会再有机会推进，必须显式取消，
        // 否则 100 ms 监管器会在全身模式内把更新锁存拉回 true。
        if (deps_.optical)
        {
            deps_.optical->cancel("进入全身遥操作");
        }

        update_ = false;
        mirror_ = false;
        mirror_profile_ = MirrorProfile::A;
        publishMirrorLatch();
        resetNormalRunState();
        for (auto& handle_state : *deps_.handles)
        {
            handle_state.paused_pose = Pose{};
        }
        if (deps_.stop_head_tracking)
        {
            deps_.stop_head_tracking();
        }
    }

    void VrSession::fillSnapshot(ModeSnapshot& snapshot) const
    {
        snapshot.enabled = enabled_;
        snapshot.update_mode = update_;
        snapshot.mirror = mirror_;
        snapshot.mirror_profile = static_cast<uint8_t>(mirror_profile_);
        snapshot.yb_pause_semantics = yb_pause_semantics_;
        snapshot.left_arm_paused = arm(Side::Left).paused;
        snapshot.right_arm_paused = arm(Side::Right).paused;
        snapshot.left_stick_plane = arm(Side::Left).stick_z_yaw ? StickPlane::ZYaw
                                                               : StickPlane::Xy;
        snapshot.right_stick_plane = arm(Side::Right).stick_z_yaw ? StickPlane::ZYaw
                                                                 : StickPlane::Xy;
        snapshot.body_stick_plane = body_plane_z_yaw_ ? StickPlane::ZYaw : StickPlane::Xy;
        snapshot.body_right_stick_plane = StickPlane::Xy;
        switch (topology())
        {
            case Topology::FullBody:
                snapshot.topology = Topology::FullBody;
                break;
            case Topology::SplitBody:
                snapshot.topology = Topology::SplitBody;
                break;
            default:
                snapshot.topology = Topology::Unknown;
                break;
        }
    }

    bool VrSession::publishCommand(const std::string& command)
    {
        if (!mode_command_pub_)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "🕹️ WBC 模式命令 %s 被忽略：发布器未建立", command.c_str());
            return false;
        }
        std_msgs::msg::String msg;
        msg.data = command;
        mode_command_pub_->publish(msg);
        return true;
    }

} // namespace arms_ros2_control::command::vr
