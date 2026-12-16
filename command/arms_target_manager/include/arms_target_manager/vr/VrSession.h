// VR 会话状态机、WBC 请求协调与模式快照上报。
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <arms_ros2_control_msgs/msg/teleop_mode_state.hpp>
#include <arms_ros2_control_msgs/msg/wbc_capability.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "arms_target_manager/core/StateTopics.h"
#include "arms_target_manager/core/TeleopTypes.h"
#include "arms_target_manager/vr/Action.h"
#include "arms_target_manager/vr/VrRuntime.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command::vr
{
    using WbcStateMsg = arms_ros2_control_msgs::msg::WbcCurrentState;

    /** 控制器回传的 WBC 状态视图。 */
    struct WbcView
    {
        uint8_t base{WbcStateMsg::BASE_LOCKED};
        uint8_t body{WbcStateMsg::BODY_FREE};
        uint8_t head{WbcStateMsg::HEAD_DISABLED};
        uint8_t bimanual{WbcStateMsg::BIMANUAL_INDEPENDENT};
        std::array<uint8_t, 2> arm{
            WbcStateMsg::ARM_ENABLED, WbcStateMsg::ARM_ENABLED};
        bool home_joint{false};
        bool received{false};

        void apply(const WbcStateMsg& msg);

        [[nodiscard]] bool baseLocked() const { return base == WbcStateMsg::BASE_LOCKED; }
        [[nodiscard]] bool baseTracking() const { return base == WbcStateMsg::BASE_TRACKING; }
        [[nodiscard]] bool baseUnlocked() const { return base != WbcStateMsg::BASE_LOCKED; }
        [[nodiscard]] bool bodyTracking() const { return body == WbcStateMsg::BODY_TRACKING; }
        [[nodiscard]] bool headTracking() const { return head == WbcStateMsg::HEAD_TRACKING; }
        [[nodiscard]] bool armEnabled(Side side) const
        {
            return arm[index(side)] == WbcStateMsg::ARM_ENABLED;
        }
    };

    /** WBC 模式切换请求器（等待控制器确认且摇杆回中后解除占用）。 */
    class WbcRequester
    {
    public:
        struct Ports
        {
            std::function<Eigen::Vector2d(Side)> stick_raw;
            std::function<bool()> ocs2_active;
            std::function<bool()> whole_body_active;
            std::function<bool(const std::string&)> send_command;
            std::function<void()> refresh_optical;
        };

        WbcRequester(rclcpp::Node* node, Ports ports);

        bool requestToggle(WbcTarget target, const WbcView& view, const char* tag);

        bool requestBody(uint8_t body_state, const char* tag);

        /** 返回 true 表示右摇杆被占用（需清零）。 */
        bool advanceToggle(const WbcView& view);

        /** 返回 true 表示左摇杆被占用（需清零）。 */
        bool advanceBody(const WbcView& view);

        [[nodiscard]] bool toggleBusy() const { return toggle_pending_; }
        [[nodiscard]] bool bodyBusy() const { return body_pending_; }

        void clearToggle();
        void clearAll();

    private:
        [[nodiscard]] bool readToggle(WbcTarget target, const WbcView& view, bool& enabled) const;
        [[nodiscard]] std::optional<uint8_t> nextBaseState(const WbcView& view) const;

        rclcpp::Node* node_;
        Ports ports_;

        bool toggle_pending_{false};
        WbcTarget toggle_target_{WbcTarget::None};
        bool toggle_expected_enabled_{false};
        int toggle_expected_base_{-1};
        std::chrono::steady_clock::time_point toggle_since_{};

        bool body_pending_{false};
        int body_expected_{-1};
        std::chrono::steady_clock::time_point body_since_{};

        static constexpr double kStickCenterThreshold = 0.3;
        static constexpr auto kTimeout = std::chrono::seconds(2);
    };

    /** 握把短按识别与组合键方向抑制管理。 */
    class GripCombo
    {
    public:
        explicit GripCombo(rclcpp::Node* node,
                           std::chrono::milliseconds short_press_max =
                               std::chrono::milliseconds(400));

        void setShortPressHandler(std::function<void(Side)> handler);

        void update(bool left_pressed, bool right_pressed);

        void markConsumed(bool left, bool right);

        void suppressDirection(Side side);
        void releaseDirectionIfCentered(Side side, bool centered);
        [[nodiscard]] bool directionSuppressed(Side side) const;

        void clearDirectionSuppression();
        void reset();

        [[nodiscard]] bool active(Side side) const;

    private:
        struct State
        {
            bool active{false};
            bool armed{false};
            bool consumed{false};
            bool direction_suppressed{false};
            std::chrono::steady_clock::time_point press_start{};
        };

        [[nodiscard]] State& state(Side side) { return states_[index(side)]; }
        [[nodiscard]] const State& state(Side side) const { return states_[index(side)]; }

        rclcpp::Node* node_;
        std::function<void(Side)> on_short_press_;
        std::chrono::milliseconds short_press_max_;
        std::array<State, 2> states_;
    };

    /** 轮询 controller_manager 获取当前激活控制器拓扑。 */
    class TopologyWatcher
    {
    public:
        using ChangeHandler = std::function<void(Topology)>;

        TopologyWatcher(rclcpp::Node* node, ChangeHandler on_changed);

        void start(std::chrono::milliseconds period = std::chrono::milliseconds(1000));

        [[nodiscard]] Topology topology() const { return topology_; }

    private:
        using ListControllers = controller_manager_msgs::srv::ListControllers;

        void poll();
        void apply(Topology next);

        rclcpp::Node* node_;
        ChangeHandler on_changed_;
        rclcpp::Client<ListControllers>::SharedPtr client_;
        rclcpp::TimerBase::SharedPtr timer_;
        Topology topology_{Topology::Unknown};
        std::optional<rclcpp::Client<ListControllers>::FutureAndRequestId> pending_;
        std::chrono::steady_clock::time_point deadline_{};
        std::chrono::milliseconds period_{1000};
        std::chrono::steady_clock::time_point next_request_at_{};
    };

    /** 按变化发布 teleop/mode_state。 */
    class ModeReporter
    {
    public:
        explicit ModeReporter(rclcpp::Node::SharedPtr node,
                              const std::string& topic = "teleop/mode_state");

        void publish(const ModeSnapshot& snapshot, bool force = false);

    private:
        static bool same(const ModeSnapshot& a, const ModeSnapshot& b);

        rclcpp::Node::SharedPtr node_;
        rclcpp::Publisher<arms_ros2_control_msgs::msg::TeleopModeState>::SharedPtr publisher_;
        ModeSnapshot last_{};
        bool has_last_{false};
    };

    /** VR 模式锁存、单臂相位、WBC 请求与全身会话管理。 */
    class VrSession
    {
    public:
        struct Deps
        {
            std::array<HandleState, 2>* handles{nullptr};
            std::array<ArmState, 2>* arms{nullptr};
            Rebaser* rebaser{nullptr};
            TargetLedger* ledger{nullptr};
            OpticalHandshake* optical{nullptr};
            GripCombo* grips{nullptr};

            std::function<Topology()> topology;
            std::function<void()> ensure_continuous;
            std::function<void()> stop_head_tracking;
            std::function<void()> reset_mapping;
            std::function<void()> begin_tracking;
            std::function<void()> suspend_normal;
            std::function<void()> resume_normal;
            std::function<std::vector<std::string>()> missing_skeleton;
        };

        explicit VrSession(rclcpp::Node* node);

        void bind(Deps deps);

        void setFsmState(FsmState state);

        // ---- 只读查询 ----

        [[nodiscard]] bool enabled() const { return enabled_; }
        [[nodiscard]] bool updateMode() const { return update_; }
        [[nodiscard]] bool mirror() const { return mirror_; }
        [[nodiscard]] MirrorProfile mirrorProfile() const { return mirror_profile_; }
        [[nodiscard]] bool wholeBody() const { return whole_body_; }
        [[nodiscard]] bool absoluteTracking() const { return absolute_tracking_; }
        [[nodiscard]] bool bodyPlaneZYaw() const { return body_plane_z_yaw_; }
        [[nodiscard]] const WbcView& wbc() const { return wbc_; }
        [[nodiscard]] Topology topology() const;
        [[nodiscard]] bool fullBody() const { return topology() == Topology::FullBody; }
        [[nodiscard]] bool ocs2() const;

        [[nodiscard]] bool armPaused(Side side) const;
        [[nodiscard]] bool armStickZYaw(Side side) const;
        [[nodiscard]] Eigen::Vector2d rawStick(Side side) const;

        [[nodiscard]] bool bodyTrackingActive() const;

        [[nodiscard]] bool armSuppressed(Side side) const;
        [[nodiscard]] bool armRebasePending(Side side) const;
        [[nodiscard]] bool armRebaseUseLeftVr(Side side) const;

        [[nodiscard]] bool ybPauseSemantics() const { return yb_pause_semantics_; }
        [[nodiscard]] bool ybConversionPending() const;

        [[nodiscard]] ModeId mode() const;
        [[nodiscard]] bool allows(Action action) const;

        [[nodiscard]] Side handleOf(Side arm) const;

        void setEnabled(bool enabled);
        void toggleMirror();
        void toggleMirrorProfile();
        void toggleUpdate();

        void enterUpdate(UpdateTrigger trigger);

        void leaveUpdate(ResetScope scope);

        /** 仅回落锁存并清空摇杆累积（保留光学握手状态）。 */
        void dropUpdateLatch();

        void toggleArm(Side button, const char* tag);
        void toggleStickPlane(Side side);
        void setBodyPlaneZYaw(bool zyaw);
        void toggleYbSemantics();

        void pauseArm(Side arm);

        void resumeArm(Side arm, ArmEvent event, AnchorSource anchor);

        bool prepareArmInput(Side arm);
        bool prepareWholeBodyArm(Side arm);

        bool requestBodyMode(uint8_t body_state, const char* tag);
        bool requestWbcToggle(WbcTarget target, const char* tag);

        bool advanceWbcToggle();
        bool advanceBodyRequest();
        void clearToggleRequest();

        void toggleWholeBody();
        void toggleAbsoluteTracking();

        void onWbcState(const WbcStateMsg& msg);

        /** 注册模式切换确认期望；超时未满足则记录日志并清除。 */
        void expectMode(std::string what,
                        std::function<bool(const WbcStateMsg&)> satisfied,
                        std::chrono::milliseconds timeout =
                            std::chrono::milliseconds(800));
        void onCapability(const arms_ros2_control_msgs::msg::WbcCapability& msg);
        void onFsmChanged();
        void onTopologyChanged(Topology next);
        void onHeadState(int head_state);

        void onUpdateContract(ContractResult result);
        void onArmContract(Side arm, bool use_left_vr, ContractResult result);

        void advance();

        void fillSnapshot(ModeSnapshot& snapshot) const;
        void publishMirrorLatch();

        void resetNormalRunState();

        void suspendNormal();

    private:
        struct ArmPhase
        {
            int observed{-1};
            bool suppressed{false};
            bool rebase_pending{false};
            bool resume_in_flight{false};
            bool use_left_vr{false};
            AnchorSource resume_anchor{AnchorSource::LastCommand};
            std::chrono::steady_clock::time_point pending_since{};
            bool pause_after_enable{false};
            bool clear_pause_after_disable{false};
            std::chrono::steady_clock::time_point conversion_since{};
        };

        [[nodiscard]] ArmPhase& phase(Side side) { return phases_[index(side)]; }
        [[nodiscard]] const ArmPhase& phase(Side side) const { return phases_[index(side)]; }
        [[nodiscard]] HandleState& handle(Side side) { return (*deps_.handles)[index(side)]; }
        [[nodiscard]] ArmState& arm(Side side) { return (*deps_.arms)[index(side)]; }
        [[nodiscard]] const ArmState& arm(Side side) const
        {
            return (*deps_.arms)[index(side)];
        }

        bool publishCommand(const std::string& command);
        void checkExpectation(const WbcStateMsg& msg);
        void updateArmPhase(Side side, int arm_state);
        /** 完成单臂恢复时的锚点重建；若锚点未就绪则保持抑制并在后续帧重试。 */
        bool completeArmResume(Side arm,
                               bool use_left_vr,
                               ContractResult result,
                               AnchorSource anchor);
        void enterWholeBody();
        void exitWholeBody(bool resume_normal);
        void syncBaseForWholeBody();
        void releaseBaseOnExit();
        void onBaseChanged(int base_state);
        void onGripShortPress(Side side);

        rclcpp::Node* node_;

        bool enabled_{false};
        bool update_{false};
        bool mirror_{false};
        MirrorProfile mirror_profile_{MirrorProfile::A};
        bool body_plane_z_yaw_{false};
        bool whole_body_{false};
        bool absolute_tracking_{false};

        WbcView wbc_;
        std::array<ArmPhase, 2> phases_;

        bool yb_pause_semantics_{false};
        bool has_home_joint_capability_{false};
        std::chrono::steady_clock::time_point last_base_sync_{};

        WbcRequester requester_;
        Deps deps_;
        FsmState fsm_state_{FsmState::Hold};

        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_command_pub_;

        struct PendingExpectation
        {
            std::string what;
            std::function<bool(const WbcStateMsg&)> satisfied;
            std::chrono::steady_clock::time_point deadline;
        };
        std::optional<PendingExpectation> expectation_;

        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mirror_latch_;
    };

} // namespace arms_ros2_control::command::vr
