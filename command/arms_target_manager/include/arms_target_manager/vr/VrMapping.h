//
// VrMapping.h - VR 目标层：四类映射、手臂提交出口与摇杆分流。
//
// 角色：
//   ArmSubmitter       手臂目标的唯一出口（双臂耦合抑制 + 台账平滑 + 路由器提交）；
//   ArmRelativeMapper  普通模式：手柄相对增量 → 目标；
//   HeadRelativeMapper 普通模式：头显相对增量 → 头部目标；
//   WholeBodyMapper    全身模式：骨架绝对位姿 → 胸/头/双臂/底盘目标；
//   ChassisTeleop      底盘遥控（cmd_vel + 腰部两轴）；
//   VrMapping          门面：输入分派与摇杆分流顺序。
//
// 输入：InputHub（骨架与 footprint 的唯一真值）、VrSession（模式只读）、Rebaser（TF）。
// 输出：一律通过 TargetRouter 提交 Intent；底盘速度走 cmd_vel / 腰部话题。
// 注意：
//   * 这里只回答“这条通道现在该发什么”，不回答“哪个模式允许什么”——后者在 Session；
//   * 摇杆分流顺序是手感的一部分，改顺序会改变组合键行为，动之前先看注释；
//   * 被通道占用（isContentionVerdict）只跳过本帧，不要记“正在让路”的状态。
//
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <arms_controller_common/utils/PoseRamp.h>

#include "arms_target_manager/core/InputHub.h"
#include "arms_target_manager/core/TargetRouter.h"
#include "arms_target_manager/vr/VrRuntime.h"
#include "arms_target_manager/vr/VrSession.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command
{
    class ArmsTargetManager;
}

namespace arms_ros2_control::command::vr
{
    // =========================================================================
    // ArmSubmitter
    // =========================================================================

    /**
     * @brief 手臂目标的唯一提交出口。
     *
     * 职责固定为四步：双臂耦合抑制 → 冻结追赶平滑 → 路由器仲裁 → 成功记账。
     * 双臂耦合期间右臂由控制器合成；解耦后的第一帧要先重建右臂基准再恢复下发，
     * 否则会从耦合期的旧锚点直接跳过去。
     */
    class ArmSubmitter
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            TargetRouter* router{nullptr};
            TargetLedger* ledger{nullptr};
            Rebaser* rebaser{nullptr};
            std::array<ArmState, 2>* arms{nullptr};
            std::array<HandleState, 2>* handles{nullptr};
            const std::string* ee_frame{nullptr};
            const bool* ee_ready{nullptr};
            std::function<bool()> mirror;
            std::function<bool()> bimanual_coupled;
        };

        explicit ArmSubmitter(Deps deps);

        /** @brief 提交一条手臂目标（控制器坐标系）。 */
        Verdict submit(Side arm, const Pose& target);

        /**
         * @brief 放弃这条通道的 VR 控制权并清空目标缓存
         *
         * 用于「控制器把手臂禁用」这类语义切换：下一次提交不再从旧目标做
         * 交接渐入，而是直接以新目标（实测位姿）开始。
         */
        void release(Side arm);

    private:
        /** 解耦后重建右臂基准：以实测位姿为锚点，并清掉摇杆累积。 */
        void rebaseRight();

        Deps deps_;
        bool right_held_{false};
    };

    // =========================================================================
    // ArmRelativeMapper
    // =========================================================================

    /** @brief 普通模式：手柄位姿与摇杆 → 手臂目标。 */
    class ArmRelativeMapper
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            std::array<HandleState, 2>* handles{nullptr};
            std::array<ArmState, 2>* arms{nullptr};
            VrSession* session{nullptr};
            Rebaser* rebaser{nullptr};
            ArmSubmitter* submitter{nullptr};
            double pose_scale{1.0};
            double stick_linear_scale{0.005};
            double stick_angular_scale{0.05};
            std::function<void()> enable; ///< 首次收到左手柄时自动使能
        };

        explicit ArmRelativeMapper(Deps deps);

        /** @brief 手柄位姿帧（位置会乘位姿缩放）。 */
        void onHand(Side handle, const Pose& pose);
        /** @brief 一侧摇杆帧：把轴值累积到目标臂。 */
        void onStick(Side handle);

        /**
         * @brief 重发“相对底盘保持”的当前目标（不叠加手柄增量）
         *
         * 只在目标不跟手柄走的场景使用（存储态、底盘遥控、控制器禁用）。
         * 锚点表达在跟随系中，所以底盘一移动，换算到控制器系的目标也跟着移动，
         * 不会把手臂拉向世界系的旧位置。
         *
         * @param side 目标臂
         * @param allow_measured_fallback 没有锚点时是否退回实测位姿
         */
        void holdAnchorTarget(Side side, bool allow_measured_fallback);

        /** @brief 两条手臂各重发一次“相对底盘保持”的目标。 */
        void holdAllAnchorTargets();

    private:
        void submit(Side arm, const Pose& vr_current, const Pose& vr_origin);

        /** @brief 控制器禁用该臂期间：目标贴在实测末端上，恢复时不再跳变。 */
        void holdAtMeasured(Side arm);

        [[nodiscard]] HandleState& handle(Side side)
        {
            return (*deps_.handles)[index(side)];
        }
        [[nodiscard]] ArmState& arm(Side side) { return (*deps_.arms)[index(side)]; }

        Deps deps_;
        /** 上一条手柄帧里该臂是否处于“控制器禁用”抑制中（用于只释放一次通道）。 */
        std::array<bool, 2> suppressed_{false, false};
    };

    // =========================================================================
    // HeadRelativeMapper
    // =========================================================================

    /** @brief 普通模式：头显位姿 → 头部目标（6 自由度相对增量）。 */
    class HeadRelativeMapper
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            ArmsTargetManager* target_manager{nullptr};
            Rebaser* rebaser{nullptr};
            VrSession* session{nullptr};
            std::string follow_frame;
            geometry_msgs::msg::PoseStamped* robot_head_pose{nullptr};
            bool* has_robot_head_pose{nullptr};
        };

        explicit HeadRelativeMapper(Deps deps);

        void onVrHead(const Pose& pose);
        /** @brief 机器人实测头部帧（由实测位姿桥转发）。 */
        void onRobotHead(const geometry_msgs::msg::PoseStamped& msg);
        /** @brief 停止跟踪并交还显示控制权。 */
        void stop();

    private:
        [[nodiscard]] bool ready() const;
        void publish();

        Deps deps_;

        Pose vr_head_;
        bool has_vr_head_{false};
        bool tracking_{false};
        Pose vr_origin_;
        Pose robot_origin_;
        std::optional<geometry_msgs::msg::PoseStamped> last_target_;
        std::chrono::steady_clock::time_point last_target_stamp_{};
    };

    // =========================================================================
    // ChassisTeleop
    // =========================================================================

    /** @brief 底盘遥控：左摇杆平移、右摇杆转向，右握把改控腰部升降/回转。 */
    class ChassisTeleop
    {
    public:
        struct Deps
        {
            rclcpp::Node::SharedPtr node;
            /** WBC 接管底盘速度时返回 true，本模块必须完全让路。 */
            std::function<bool()> wbc_owns_velocity;
            std::function<void(bool active)> on_toggle;
        };

        explicit ChassisTeleop(Deps deps);

        bool toggle();
        void deactivate();
        [[nodiscard]] bool active() const { return active_; }

        /** 拓扑变化：分体双臂时建立腰部话题，其它拓扑停止并释放。 */
        void setSplitBodyTopology(bool split_body);

        /** @brief 处理一帧摇杆（轴值仍为原始 VR 符号）。 */
        void process(const Eigen::Vector2d& left,
                     const Eigen::Vector2d& right,
                     bool right_grip);

        /** @brief 清零底盘与腰部命令（不改变 active_）。 */
        void stop();

    private:
        enum class WaistAxis : uint8_t
        {
            None = 0,
            Lifting,
            Turning,
        };

        void publishVelocity(const geometry_msgs::msg::Twist& velocity);

        Deps deps_;
        bool active_{false};
        WaistAxis waist_axis_{WaistAxis::None};

        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr waist_lift_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr waist_turn_;

        // 满杆比例与主轴切换滞回：与原实现保持一致，改这些值会改变手感。
        static constexpr double kLinearScale = 0.25;
        static constexpr double kAngularScale = 0.5;
        static constexpr double kWaistScale = 1.0;
        static constexpr double kAxisSwitchMargin = 0.1;
    };

    // =========================================================================
    // WholeBodyMapper
    // =========================================================================

    /**
     * @brief 全身绝对位姿映射：标定、骨架变形、锚定与四类目标合成。
     *
     * 锚定语义（与胸/头/臂一致）：
     *   底盘锁定 → 锚点每帧跟随底座刷新，目标围绕机器人；
     *   底盘解锁 → 锚点冻结在解锁时刻，目标锚定世界系，由 OCS2 驱动底盘跟随。
     */
    class WholeBodyMapper
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            ArmsTargetManager* target_manager{nullptr};
            VrSession* session{nullptr};
            const InputHub* hub{nullptr};
            TargetLedger* ledger{nullptr};
            Rebaser* rebaser{nullptr};
            ArmSubmitter* submitter{nullptr};
            std::string follow_frame;
            const std::string* ee_frame{nullptr};
            AbsoluteTeleopOptions options;

            std::function<bool()> ee_ready;
            std::function<std::vector<std::string>()> missing_skeleton;
            std::function<bool(Side, Pose&)> robot_current_pose;
            std::function<bool(geometry_msgs::msg::PoseStamped&)> robot_head_pose;
            std::function<bool(Pose&, std::string&)> robot_body_pose;
        };

        explicit WholeBodyMapper(Deps deps);

        /** @brief 启动时配置四条渐入曲线与源→目标固定旋转偏置。 */
        void initialize();

        // 骨架输入触发器：数据本身在 InputHub，这里只负责“收到新帧后重算”。
        void onSpine3();
        void onHead();
        void onHand(Side side);
        void onFootprint();

        // 会话联动
        void beginTracking();
        void reset();
        void clearTargetCache();
        void rearmArmRamp(Side side);
        void rearmHeadRamp();
        void stopHeadTracking();

    private:
        /** 缩放后的人体骨架关键点，全部表达在人体根坐标系 H 下。 */
        struct Skeleton
        {
            Eigen::Vector3d pelvis{Eigen::Vector3d::Zero()};
            Eigen::Vector3d spine3{Eigen::Vector3d::Zero()};
            Eigen::Vector3d head{Eigen::Vector3d::Zero()};
            Eigen::Vector3d shoulder_left{Eigen::Vector3d::Zero()};
            Eigen::Vector3d shoulder_right{Eigen::Vector3d::Zero()};
            Eigen::Vector3d hand_left{Eigen::Vector3d::Zero()};
            Eigen::Vector3d hand_right{Eigen::Vector3d::Zero()};
        };

        void publishHead();
        void publishBody();
        void publishArm(Side side);
        void publishBase();

        [[nodiscard]] bool bodyReady() const;
        [[nodiscard]] bool headReady() const;

        [[nodiscard]] std::string controlFrame() const;
        [[nodiscard]] std::string markerFrame() const;
        bool basePoseInFrame(const std::string& frame, Eigen::Isometry3d& T_frame_base);
        bool resolveAnchors(const Eigen::Isometry3d& T_H_world,
                            Eigen::Isometry3d& T_target_H,
                            Eigen::Isometry3d& T_marker_H);
        void applyAnchorTransition();

        bool humanFrame(Eigen::Isometry3d& T_H_world);
        [[nodiscard]] Eigen::Vector3d offsetInH() const;
        void deform(const Eigen::Isometry3d& T_H_world, Skeleton& out);
        [[nodiscard]] bool geometryOk(Side side, const Eigen::Vector3d& hand) const;
        bool captureCalibration();

        void armRamps(bool anchor_at_measured);
        void resetRamps();
        /**
         * @brief 用机器人实测位姿重新布置某条手臂的接管渐入
         *
         * 全身模式单臂从「控制器禁用」恢复时使用：骨架绝对映射没有相对增量，
         * 不走渐入就会从禁用前的旧目标一步跳到当前骨架位姿。
         */
        void armRampFromMeasured(Side side);

        Verdict submitHead(const geometry_msgs::msg::Pose& pose, const std::string& frame);

        rclcpp::Node* node() const { return deps_.node; }

        Deps deps_;

        // 标定与滤波
        bool calibrated_{false};
        bool settling_{false};
        std::chrono::steady_clock::time_point settle_start_{};
        Eigen::Matrix3d hand_to_ee_left_{Eigen::Matrix3d::Identity()};
        Eigen::Matrix3d hand_to_ee_right_{Eigen::Matrix3d::Identity()};
        Eigen::Matrix3d body_src_to_ee_{Eigen::Matrix3d::Identity()};
        Eigen::Matrix3d head_src_to_ee_{Eigen::Matrix3d::Identity()};
        double arm_ref_len_left_{0.0};
        double arm_ref_len_right_{0.0};

        bool left_filter_primed_{false};
        bool right_filter_primed_{false};
        bool body_filter_primed_{false};
        bool head_filter_primed_{false};
        Pose left_lp_;
        Pose right_lp_;
        Pose body_lp_;
        Pose head_lp_;

        arms_controller_common::PoseRamp left_ramp_;
        arms_controller_common::PoseRamp right_ramp_;
        arms_controller_common::PoseRamp body_ramp_;
        arms_controller_common::PoseRamp head_ramp_;

        // 锚定
        bool anchor_valid_{false};
        bool anchor_unlocked_{false};
        Eigen::Isometry3d anchor_M_{Eigen::Isometry3d::Identity()};
        bool base_tracking_latched_{false};

        // 最后下发值（渐入锚点回退用）
        std::optional<geometry_msgs::msg::PoseStamped> last_head_target_;
        std::chrono::steady_clock::time_point last_head_stamp_{};
        bool has_last_body_{false};
        Pose last_body_;
        std::chrono::steady_clock::time_point last_body_stamp_{};

        /** 上一条骨架帧里该臂是否处于「控制器禁用」抑制中（用于只释放一次通道）。 */
        std::array<bool, 2> suppressed_{false, false};
    };

    // =========================================================================
    // VrMapping
    // =========================================================================

    /**
     * @brief 目标层门面：输入分派与摇杆分流。
     *
     * 摇杆分流顺序固定（改顺序会改变组合键手感）：
     *   全身早退 → 方向抑制 → WBC 开关 pending → 身体模式 pending → 底盘遥控
     *   → 腰部 → 双臂微调
     *
     * 身体模式 pending 必须在底盘遥控之前推进：它的解除条件是「控制器确认 +
     * 左摇杆回中」，而底盘遥控期间左摇杆被底盘占用，放在后面会永远卡住。
     */
    class VrMapping
    {
    public:
        struct Deps
        {
            rclcpp::Node* node{nullptr};
            ArmsTargetManager* target_manager{nullptr};
            VrSession* session{nullptr};
            std::array<HandleState, 2>* handles{nullptr};
            std::array<ArmState, 2>* arms{nullptr};
            ChassisTeleop* chassis{nullptr};
            GripCombo* grips{nullptr};
            ArmRelativeMapper* arms_mapper{nullptr};
            HeadRelativeMapper* head_mapper{nullptr};
            WholeBodyMapper* whole_body{nullptr};
            double stick_linear_scale{0.005};
            double stick_angular_scale{0.05};
            std::function<void()> whole_body_fsm_check;
        };

        explicit VrMapping(Deps deps);

        void onHand(Side side, const Pose& pose);
        void onHead(const Pose& pose);
        void onSpine3();
        void onSkeletonHead();
        void onSkeletonHand(Side side);
        void onFootprint();

        /** @brief 摇杆帧：按模式分流到底盘、腰部或末端微调。 */
        void onSticks(const geometry_msgs::msg::Twist& msg);

    private:
        void bodyStick();
        void chassisStick();

        Deps deps_;
    };

} // namespace arms_ros2_control::command::vr
