//
// VrSession.h - VR 会话层：模式真值、WBC 请求、单臂相位与全身会话。
//
// 角色：整个 VR 遥操作只有这里能写模式锁存。其它模块一律只读。
//       进入/退出更新、暂停/恢复手臂、全身模式进出都收敛成单一入口，
//       光学握手、WBC 回读、FSM 变化只负责“何时调用”，不复制状态迁移。
// 输入：装配根转发的 WBC 模式状态与能力声明、FSM 状态、TopologyWatcher（主控制器拓扑）、
//       OpticalHandshake（合同帧事件）。
// 输出：模式锁存、teleop/mirror_mode、teleop/mode_state、mode_command。
// 注意：
//   * 新增按键 = Action 枚举 + kModeRules 的允许集合 + ActionRouter 的一个分支；
//   * 新增模式 = ModeId 一项 + kModeRules 一项 + mode() 判定；
//   * 不要在这里读写目标位姿——那是 Mapping 层的事。
//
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

    // =========================================================================
    // WbcView
    // =========================================================================

    /** 控制器回读的 WBC 模式（唯一一份，不再与 ArmsTargetManager 的缓存并存）。 */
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

    // =========================================================================
    // WbcRequester
    // =========================================================================

    /**
     * @brief WBC 模式请求器：发命令、等确认、等摇杆回中。
     *
     * 解除条件必须是「控制器已确认 + 摇杆回中」，只满足其一不解锁——
     * 否则组合键按住期间摇杆的残余量会被后续功能吃掉。
     * 2 s 超时同样要求摇杆回中后才丢弃，避免松手瞬间误触发。
     */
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

        /**
         * @brief 请求翻转一个开关
         * @return false 表示前置条件不满足（未发命令）
         */
        bool requestToggle(WbcTarget target, const WbcView& view, const char* tag);

        /** @brief 请求一个身体约束模式。 */
        bool requestBody(uint8_t body_state, const char* tag);

        /**
         * @brief 推进开关请求
         * @return true 表示右摇杆仍被占用（调用方应清零）
         */
        bool advanceToggle(const WbcView& view);

        /**
         * @brief 推进身体模式请求
         * @return true 表示左摇杆仍被占用（调用方应清零）
         */
        bool advanceBody(const WbcView& view);

        [[nodiscard]] bool toggleBusy() const { return toggle_pending_; }
        [[nodiscard]] bool bodyBusy() const { return body_pending_; }

        void clearToggle();
        void clearAll();

    private:
        /** 读取某个开关当前是否启用；无法读取时返回 false。 */
        [[nodiscard]] bool readToggle(WbcTarget target, const WbcView& view, bool& enabled) const;
        /** 底盘三态：全身只允许锁定↔追踪，普通只允许锁定↔随动。 */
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

    // =========================================================================
    // GripCombo
    // =========================================================================

    /**
     * @brief 握把短按与组合键消费的唯一状态机。
     *
     * 语义：
     *   * 按下→松开且时长 ≤ 阈值且期间没有组合键消费 → 触发一次短按（切换摇杆平面）；
     *   * 组合键在按下期间调用 markConsumed，松手不再触发短按；
     *   * 按住握把期间对同侧摇杆置方向抑制，松手且摇杆回中才解除。
     */
    class GripCombo
    {
    public:
        explicit GripCombo(rclcpp::Node* node,
                           std::chrono::milliseconds short_press_max =
                               std::chrono::milliseconds(400));

        void setShortPressHandler(std::function<void(Side)> handler);

        /** 每帧更新握把边沿（只在变化时处理）。 */
        void update(bool left_pressed, bool right_pressed);

        /** 组合键已被消费：本次按压松手时不再触发短按。 */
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

    // =========================================================================
    // TopologyWatcher
    // =========================================================================

    /** @brief 1 Hz 轮询 controller_manager，回答“现在归哪个主控制器”。 */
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
        /** 两次“提问”之间的最小间隔（检查频率高于此值）。 */
        std::chrono::milliseconds period_{1000};
        std::chrono::steady_clock::time_point next_request_at_{};
    };

    // =========================================================================
    // ModeReporter
    // =========================================================================

    /** @brief 把模式快照发到 teleop/mode_state；内容不变不重复发。 */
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

    // =========================================================================
    // VrSession
    // =========================================================================

    /**
     * @brief 模式锁存的唯一读写入口。
     *
     * 七个锁存：enabled / update / mirror / mirror_profile / body_plane_zyaw /
     * whole_body / absolute_tracking。
     */
    class VrSession
    {
    public:
        /** 装配根注入的外部对象与回调。所有指针生命周期长于本类。 */
        struct Deps
        {
            std::array<HandleState, 2>* handles{nullptr};
            std::array<ArmState, 2>* arms{nullptr};
            Rebaser* rebaser{nullptr};
            TargetLedger* ledger{nullptr};
            OpticalHandshake* optical{nullptr};
            GripCombo* grips{nullptr};

            std::function<Topology()> topology;         ///< 当前主控制器拓扑
            std::function<void()> ensure_continuous;    ///< 切连续发布模式
            std::function<void()> stop_head_tracking;   ///< 回存储态时停头部跟踪
            std::function<void()> reset_mapping;        ///< 全身映射复位
            std::function<void()> begin_tracking;       ///< 打开标定窗口
            std::function<void()> suspend_normal;       ///< 挂起普通模式运行态
            std::function<void()> resume_normal;        ///< 恢复普通模式运行态
            std::function<std::vector<std::string>()> missing_skeleton;
        };

        explicit VrSession(rclcpp::Node* node);

        /** 注入依赖；必须在所有模块构造完成后调用一次。 */
        void bind(Deps deps);

        /**
         * @brief 控制器报的 FSM 状态（由装配根从 fsm_state 转发）
         *
         * 会话只读它判断"现在是不是 OCS2"，不在本地推断状态。
         */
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

        /** 腰部跟随是否已由控制器确认（OCS2 + BODY_TRACKING）。 */
        [[nodiscard]] bool bodyTrackingActive() const;

        /** 该臂的 VR 输入当前是否被 WBC 禁用抑制。 */
        [[nodiscard]] bool armSuppressed(Side side) const;
        /** 该臂是否在等待 WBC 恢复后的基准重建。 */
        [[nodiscard]] bool armRebasePending(Side side) const;
        /** 该臂恢复时使用哪一侧手柄（镜像语义）。 */
        [[nodiscard]] bool armRebaseUseLeftVr(Side side) const;

        /** 当前 Y/B 是否为「VR 暂停」语义（false = WBC 单臂禁用）。 */
        [[nodiscard]] bool ybPauseSemantics() const { return yb_pause_semantics_; }
        [[nodiscard]] bool ybConversionPending() const;

        [[nodiscard]] ModeId mode() const;
        [[nodiscard]] bool allows(Action action) const;

        /** 该臂对应的手柄侧（镜像语义）。 */
        [[nodiscard]] Side handleOf(Side arm) const;

        // ---- 写：模式切换 ----

        void setEnabled(bool enabled);
        void toggleMirror();
        void toggleMirrorProfile();
        void toggleUpdate();

        /**
         * @brief 进入更新模式（唯一实现）
         *
         * 三个触发源共用：用户按右摇杆、光学合同帧到达、系统恢复。
         * 差异只在“手柄基准姿态取当前值还是单位旋转”。
         */
        void enterUpdate(UpdateTrigger trigger);

        /** @brief 回到存储态。 */
        void leaveUpdate(ResetScope scope);

        /** @brief 只落锁存并清摇杆累积（FSM 离开 OCS2 时用，不取消握手）。 */
        void dropUpdateLatch();

        void toggleArm(Side button, const char* tag);
        void toggleStickPlane(Side side);
        void setBodyPlaneZYaw(bool zyaw);
        void toggleYbSemantics();

        // ---- 写：手臂相位 ----

        /** @brief 暂停一条手臂（冻结当前手柄位姿）。 */
        void pauseArm(Side arm);

        /**
         * @brief 恢复一条手臂（唯一实现）
         *
         * @param arm 机器人手臂
         * @param event 触发来源（决定锚点来源与是否等待光学合同）
         * @param anchor 机器人锚点来源
         */
        void resumeArm(Side arm, ArmEvent event, AnchorSource anchor);

        /** @brief 每帧调用：普通模式下 WBC 恢复检查（返回 true 表示可以下发目标）。 */
        bool prepareArmInput(Side arm);
        /** @brief 全身模式下 WBC 恢复检查。 */
        bool prepareWholeBodyArm(Side arm);

        // ---- 写：WBC 请求 ----

        bool requestBodyMode(uint8_t body_state, const char* tag);
        bool requestWbcToggle(WbcTarget target, const char* tag);

        /** @brief 推进 WBC 开关请求；返回 true 表示右摇杆被占用。 */
        bool advanceWbcToggle();
        /** @brief 推进身体模式请求；返回 true 表示左摇杆被占用。 */
        bool advanceBodyRequest();
        /** @brief 清掉 WBC 开关请求（拓扑离开 FULL_BODY 时用）。 */
        void clearToggleRequest();

        // ---- 写：全身会话 ----

        void toggleWholeBody();
        void toggleAbsoluteTracking();

        // ---- 外部事件 ----

        /** @brief 控制器推送模式状态。 */
        void onWbcState(const WbcStateMsg& msg);

        /**
         * @brief 登记一条"我请求了某个模式，等控制器确认"的期望
         *
         * 控制器可能静默拒绝（不支持的模式、没有外部 TF 时强制锁底盘），
         * 超时未满足会打 WARN 并丢弃，避免"按了没反应却没有任何线索"。
         * 检查发生在每帧 onWbcState，不额外开定时器。
         */
        void expectMode(std::string what,
                        std::function<bool(const WbcStateMsg&)> satisfied,
                        std::chrono::milliseconds timeout =
                            std::chrono::milliseconds(800));
        /** @brief 能力声明（静态）。 */
        void onCapability(const arms_ros2_control_msgs::msg::WbcCapability& msg);
        /** @brief FSM 状态变化后的兜底。 */
        void onFsmChanged();
        /** @brief 拓扑变化。 */
        void onTopologyChanged(Topology next);
        /** @brief 头部模式变化。 */
        void onHeadState(int head_state);

        /** @brief 光学合同帧回调（由装配根转发）。 */
        void onUpdateContract(ContractResult result);
        void onArmContract(Side arm, bool use_left_vr, ContractResult result);

        /** @brief 每帧推进超时（即使没有输入帧也要走）。 */
        void advance();

        // ---- HUD ----

        void fillSnapshot(ModeSnapshot& snapshot) const;
        void publishMirrorLatch();

        /** @brief 普通模式运行态复位（进入/退出全身、拓扑变化时用）。 */
        void resetNormalRunState();

        /** @brief 挂起普通模式：取消光学握手、关更新与镜像、清手臂暂停与摇杆平面。 */
        void suspendNormal();

    private:
        /** 单臂相位：控制器回读 + 本节点的抑制/重建等待。 */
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
        /**
         * @brief 完成一次单臂恢复
         *
         * 锚点建立失败（TF 未就绪 / 没有实测位姿）时返回 false 并保持抑制相位，
         * 由下一帧重试：绝不能在锚点无效的情况下放行该臂。
         * @return true 表示已重建基准并解除抑制
         */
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

        /** 模式命令出口。VR 是 mode_command 的唯一写者。 */
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_command_pub_;

        /** 待确认的模式请求（最多一条：同一时刻只可能有一个模式切换在等确认）。 */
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
