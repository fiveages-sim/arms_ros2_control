// VR 目标映射层：手臂/头部相对映射、全身骨架绝对映射与底盘遥控。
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

#include "arms_target_manager/vr/InputHub.h"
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
    /** 手臂目标提交出口（耦合抑制、平滑与路由仲裁）。 */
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

        Verdict submit(Side arm, const Pose& target);

        void release(Side arm);

    private:
        void rebaseRight();

        Deps deps_;
        bool right_held_{false};
    };

    /** 普通模式手臂相对映射。 */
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
            std::function<void()> enable;
        };

        explicit ArmRelativeMapper(Deps deps);

        void onHand(Side handle, const Pose& pose);
        void onStick(Side handle);

        void holdAnchorTarget(Side side, bool allow_measured_fallback);

        void holdAllAnchorTargets();

    private:
        void submit(Side arm, const Pose& vr_current, const Pose& vr_origin);

        void holdAtMeasured(Side arm);

        [[nodiscard]] HandleState& handle(Side side)
        {
            return (*deps_.handles)[index(side)];
        }
        [[nodiscard]] ArmState& arm(Side side) { return (*deps_.arms)[index(side)]; }

        Deps deps_;
        /** 用于在控制器禁用期间避免每帧重复 release。 */
        std::array<bool, 2> suppressed_{false, false};
    };

    /** 普通模式头部 6-DoF 相对映射。 */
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
        void onRobotHead(const geometry_msgs::msg::PoseStamped& msg);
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

    /** 底盘速度遥控与分体腰部轴控制。 */
    class ChassisTeleop
    {
    public:
        struct Deps
        {
            rclcpp::Node::SharedPtr node;
            std::function<bool()> wbc_owns_velocity;
            std::function<void(bool active)> on_toggle;
        };

        explicit ChassisTeleop(Deps deps);

        bool toggle();
        void deactivate();
        [[nodiscard]] bool active() const { return active_; }

        void setSplitBodyTopology(bool split_body);

        void process(const Eigen::Vector2d& left,
                     const Eigen::Vector2d& right,
                     bool right_grip);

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

        static constexpr double kLinearScale = 0.25;
        static constexpr double kAngularScale = 0.5;
        static constexpr double kWaistScale = 1.0;
        static constexpr double kAxisSwitchMargin = 0.1;
    };

    /** 全身骨架绝对位姿映射与锚定管理。 */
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

        void initialize();

        void onSpine3();
        void onHead();
        void onHand(Side side);
        void onFootprint();

        void beginTracking();
        void reset();
        void clearTargetCache();
        void rearmArmRamp(Side side);
        void rearmHeadRamp();
        void stopHeadTracking();

    private:
        /** 缩放后的人体骨架关键点（人体根坐标系 H）。 */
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
        void armRampFromMeasured(Side side);

        Verdict submitHead(const geometry_msgs::msg::Pose& pose, const std::string& frame);

        rclcpp::Node* node() const { return deps_.node; }

        Deps deps_;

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

        bool anchor_valid_{false};
        bool anchor_unlocked_{false};
        Eigen::Isometry3d anchor_M_{Eigen::Isometry3d::Identity()};
        bool base_tracking_latched_{false};

        std::optional<geometry_msgs::msg::PoseStamped> last_head_target_;
        std::chrono::steady_clock::time_point last_head_stamp_{};
        bool has_last_body_{false};
        Pose last_body_;
        std::chrono::steady_clock::time_point last_body_stamp_{};

        std::array<bool, 2> suppressed_{false, false};
    };

    /** 目标层门面：位姿/骨架输入分派与摇杆分流。 */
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

        void onSticks(const geometry_msgs::msg::Twist& msg);

    private:
        void bodyStick();
        void chassisStick();

        Deps deps_;
    };

} // namespace arms_ros2_control::command::vr
