//
// VrRuntime.h - VR 运行时基础设施：目标台账、基准重建、光学 R0 握手。
//
// 角色：
//   TargetLedger     记录每条手臂最后一次真正下发的目标，并提供冻结追赶平滑；
//   Rebaser          唯一的 TF 换算入口与机器人锚点建立入口；
//   OpticalHandshake 可选的光学 R0 协议（请求位 → 合同帧），只回答“什么时候可以对齐”。
//
// 输入：TF、目标台账、手臂状态、/teleop/optical_r0_* 三个话题。
// 输出：锚点、平滑后的目标位姿、合同帧事件回调。
// 注意：
//   * 这三个类都不持有模式锁存——模式迁移只在 Session 里发生；
//   * OpticalHandshake 只报告“合同帧到了/超时了”，对齐动作由 Session 执行；
//   * Rebaser 不发布任何话题，也不做模式判断。
//
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/buffer.hpp>

#include "arms_target_manager/detail/PoseFilters.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command::vr
{
    // =========================================================================
    // TargetLedger
    // =========================================================================

    /**
     * @brief 每臂最后一次成功下发目标的台账。
     *
     * 两个用途：
     *   ① 基准重建时优先用“最后一次真正下发的目标”作为锚点，保证输出连续；
     *   ② 上游冻结后一帧补齐位移时，把缺口摊到随后几帧，避免目标瞬移。
     */
    class TargetLedger
    {
    public:
        /** 台账快照（不含内部平滑状态，便于按值返回）。 */
        struct Snapshot
        {
            bool valid{false};
            Pose pose;
            std::chrono::steady_clock::time_point stamp{};
        };

        /**
         * @param stale_frozen_frames 判定上游冻结所需的最少连续相同帧数
         */
        explicit TargetLedger(int stale_frozen_frames = 2);

        /** 记录一次成功下发的目标；姿态归一化后保存。 */
        void record(Side side, const Pose& pose);

        /** 只让缓存失效（保留数值），用于解耦后重建右臂基准。 */
        void forget(Side side);

        /** 失效并清零数值、重置冻结追赶。 */
        void reset(Side side);
        void resetAll();

        /** 读取最后一次成功下发的目标。 */
        [[nodiscard]] Snapshot last(Side side) const;

        /** 应用冻结追赶平滑，返回平滑后的位姿。 */
        [[nodiscard]] Pose smooth(Side side, const Pose& target);

        /** 清空单侧冻结追赶状态；下一帧重新起基准，不会摊平。 */
        void resetSmoothing(Side side);
        /** 两侧一起清空冻结追赶（目标流中断/重启时使用）。 */
        void resetSmoothing();

        /** 以给定位姿重新布置该侧平滑锚点（让路结束后从真实位置继续）。 */
        void rearm(Side side, const Pose& anchor);

    private:
        struct Entry
        {
            explicit Entry(int min_frozen_frames)
                : catch_up(min_frozen_frames)
            {
            }

            bool valid{false};
            Pose pose;
            std::chrono::steady_clock::time_point stamp{};
            detail::StaleCatchUpFilter catch_up;
        };

        [[nodiscard]] Entry& entry(Side side) { return entries_[index(side)]; }
        [[nodiscard]] const Entry& entry(Side side) const { return entries_[index(side)]; }

        std::array<Entry, 2> entries_;
    };

    // =========================================================================
    // Rebaser
    // =========================================================================

    /**
     * @brief TF 换算与机器人锚点建立的唯一入口。
     *
     * 锚点语义：
     *   LastCommand  —— 用台账里最后一次真正下发的目标（保持输出连续）；
     *   MeasuredPose —— 用机器人实测末端（开启跟踪时用，避免从旧目标飞过来）。
     * 两者都不可用时返回 false，调用方下一帧重试即可（幂等）。
     *
     * 锚点一律锁存在**跟随系**（`vr_follow_frame`）中：手柄增量与锚点在同一
     * 坐标系里相加，发布前才换算回控制器系。这样底盘移动时目标随之移动，
     * 不会冻结在世界系的旧位置。
     */
    class Rebaser
    {
    public:
        /** 外部依赖。所有指针指向装配根持有的对象，生命周期长于本类。 */
        struct Context
        {
            rclcpp::Node* node{nullptr};
            tf2_ros::Buffer* tf{nullptr};
            const std::string* ee_frame{nullptr};   ///< 目标表达系（来自 *_current_pose.header）
            const bool* ee_ready{nullptr};          ///< 该坐标系是否已建立
            const std::string* follow_frame{nullptr}; ///< VR 增量参考系（通常是机器人底座）
            std::array<ArmState, 2>* arms{nullptr};
            TargetLedger* ledger{nullptr};
        };

        explicit Rebaser(Context context);

        /**
         * @brief 在任意两个坐标系之间换算位姿
         *
         * 失败时不写输出（保持调用方的旧值），并打节流告警。
         *
         * @param tag 日志标签（"left" / "right" / "head" / "body" / "chassis"）
         * @return false 表示坐标系缺失、TF 不可用或结果非有限
         */
        [[nodiscard]] bool transform(const char* tag,
                                     const Pose& input,
                                     const std::string& from,
                                     const std::string& to,
                                     Pose& output) const;

        /**
         * @brief 为某条手臂建立机器人锚点
         *
         * 锚点先换算到跟随系再锁存；跟随系与控制系相同时等价于直接锁存。
         *
         * @return true 表示锚点已建立（`ArmState::origin_valid` 置位）
         */
        bool anchor(Side arm, AnchorSource source);

        /**
         * @brief 把跟随系中的锚点换算到控制器系
         *
         * 用于“目标保持不动、但底盘已经移动”的重发场景（暂停、底盘遥控、
         * 控制器单臂禁用期间）。每帧调用都安全。
         *
         * @return false 表示锚点未建立或 TF 不可用
         */
        [[nodiscard]] bool anchorTarget(Side arm, Pose& output) const;

        /**
         * @brief 把跟随系中的目标位姿换算到控制器系
         * @return false 表示坐标系缺失、TF 不可用或结果非有限
         */
        [[nodiscard]] bool toControlFrame(const char* tag,
                                          const Pose& target_follow,
                                          Pose& output) const;

    private:
        [[nodiscard]] rclcpp::Node* node() const { return context_.node; }

        Context context_;
    };

    // =========================================================================
    // OpticalHandshake
    // =========================================================================

    /**
     * @brief 可选的光学 R0 握手协议。
     *
     * 协议（与头显侧 fa-py 约定）：
     *   `/teleop/optical_r0_caps`    对端能力位（bit0 = 支持本协议），transient_local；
     *   `/teleop/optical_r0_request` 本节点请求位（bit0 = 左手柄、bit1 = 右手柄、3 = 两侧）；
     *   `/teleop/optical_r0_ready`   对端就绪位，每请求一帧、消费即失效。
     *
     * 本类只做三件事：维护请求位、判定合同帧/超时、把结果回调出去。
     * 它**不碰**任何模式锁存或手臂状态——对齐动作由 Session 执行。
     *
     * 超时语义：ready 只在有新 VR 帧时流动，因此“头显静止”与“对端掉线”不可区分，
     * 唯一的截止时间是合同超时（3 s），不能用 750 ms 存活窗判死。
     */
    class OpticalHandshake
    {
    public:
        static constexpr int32_t kCapsVersion = 1;
        static constexpr std::chrono::milliseconds kContractTimeout{3000};
        static constexpr std::chrono::milliseconds kAliveWindow{750};

        /** 事件回调。 */
        struct Client
        {
            /** 两侧合同帧都到齐（进入更新模式的握手完成）。 */
            std::function<void(ContractResult)> on_update_contract;
            /** 某一侧合同帧到达或超时退回。 */
            std::function<void(Side arm, bool use_left_vr, ContractResult)> on_arm_contract;
            /** 对端能力/存活状态变化，仅用于日志。 */
            std::function<bool()> ocs2_active;
        };

        OpticalHandshake(rclcpp::Node* node, Client client);

        /** 建立三话题与 100 ms 监管器；只调用一次。 */
        void start();

        [[nodiscard]] bool supported() const;
        [[nodiscard]] bool alive() const;
        /** 是否有未完成的请求（更新进入或单臂恢复）。 */
        [[nodiscard]] bool busy() const;

        /** 开始一次“进入更新”的握手（3 s 内等两侧合同帧）。 */
        void beginUpdateEnter();
        /** 静默取消“进入更新”的握手（不告警、不 ACK；由 refresh() 负责把请求位归零）。 */
        void cancelUpdateEnter();
        /** 开始一次单臂恢复的握手。 */
        void beginArmResume(Side arm, bool use_left_vr);

        /** 放弃全部 pending，并向对端 ACK（request=0）让它恢复流式发布。 */
        void cancel(const char* reason);

        /** 清掉某一侧的就绪位（放弃该侧合同）。 */
        void clearReady(bool use_left_vr);

        /** 重算并发布请求位。 */
        void refresh();

        /** 推进超时与完成判定；100 ms 定时器与每帧入口都会调用。 */
        void tick();

    private:
        void onCaps(const std_msgs::msg::Int32::SharedPtr& msg);
        void onReady(const std_msgs::msg::Int32::SharedPtr& msg);

        [[nodiscard]] int32_t desiredBits() const;
        void publishRequest(int32_t bits);
        [[nodiscard]] bool consumeReady(bool use_left_vr);
        void tryCompleteUpdate();
        void tryCompleteArms();
        void unlearn(const char* reason);

        rclcpp::Node* node_;
        Client client_;

        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr request_pub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr caps_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr ready_sub_;
        rclcpp::TimerBase::SharedPtr timer_;

        bool peer_supports_{false};
        bool caps_seen_{false};
        int32_t ready_bits_{0};
        int64_t ready_stamp_ns_{0};
        int32_t request_bits_{0};

        bool update_pending_{false};
        std::chrono::steady_clock::time_point update_since_{};

        std::array<bool, 2> arm_pending_{false, false};
        std::array<std::chrono::steady_clock::time_point, 2> arm_since_{};
        std::array<bool, 2> arm_use_left_vr_{false, false};

        bool warned_{false};
    };

} // namespace arms_ros2_control::command::vr
