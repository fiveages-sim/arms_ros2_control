// VR 遥操作模块装配根。
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <arms_controller_common/utils/FSMCommandPublisher.h>
#include <arms_ros2_control_msgs/msg/wbc_capability.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "arms_target_manager/core/StateTopics.h"
#include "arms_target_manager/vr/Action.h"
#include "arms_target_manager/vr/VrInput.h"
#include "arms_target_manager/vr/VrMapping.h"
#include "arms_target_manager/vr/VrRuntime.h"
#include "arms_target_manager/vr/VrSession.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command
{
    class ArmsTargetManager;

    class VrTeleopHandler
    {
    public:
        VrTeleopHandler(rclcpp::Node::SharedPtr node,
                           ArmsTargetManager* target_manager,
                           const std::vector<std::string>& hand_controllers,
                           double stick_linear_scale,
                           double stick_angular_scale,
                           double pose_scale,
                           const std::string& vr_follow_frame,
                           const vr::AbsoluteTeleopOptions& options = {});

        ~VrTeleopHandler();

        VrTeleopHandler(const VrTeleopHandler&) = delete;
        VrTeleopHandler& operator=(const VrTeleopHandler&) = delete;

        /** 接收实测末端位姿（用于建立目标坐标系、接管渐入及基准重建）。 */
        void onMeasuredArm(vr::Side side, const geometry_msgs::msg::PoseStamped& msg);

        void onMeasuredBody(const geometry_msgs::msg::PoseStamped& msg);

        [[nodiscard]] bool enabled() const;
        [[nodiscard]] bool mirror() const;
        [[nodiscard]] bool wholeBodyActive() const;
        [[nodiscard]] bool absoluteTrackingActive() const;
        [[nodiscard]] vr::Topology topology() const;

    private:
        // 设备回调
        void onButton(int32_t code);
        void onHand(vr::Side side, const vr::Pose& pose);
        void onHead(const vr::Pose& pose);
        void onSticks(const geometry_msgs::msg::Twist& msg);
        void onTriggers(double left_pull, double right_pull);
        void onRobotHead(const geometry_msgs::msg::PoseStamped& msg);
        void onSpine3();
        void onBodyHead();
        void onBodyHand(vr::Side side);
        void onFootprint();

        // 内部
        void enable();
        void tick();
        void publishModeState(bool force);
        void onFsmState(int32_t code);
        void onFsmTransition(FsmState from, FsmState to);
        void onWbcState(const arms_ros2_control_msgs::msg::WbcCurrentState::SharedPtr& msg);
        void onWbcCapability(
            const arms_ros2_control_msgs::msg::WbcCapability::SharedPtr& msg);
        void onTopologyChanged(vr::Topology next);
        void suspendNormalState();
        void resumeNormalState();
        [[nodiscard]] std::vector<std::string> missingSkeleton() const;
        [[nodiscard]] bool wbcOwnsChassisVelocity() const;

        rclcpp::Node::SharedPtr node_;
        ArmsTargetManager* target_manager_;

        // 手柄侧与手臂侧分开存储，镜像仅在读取映射关系时生效。
        std::array<vr::HandleState, 2> handles_;
        std::array<vr::ArmState, 2> arms_;

        // 基础设施
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
        rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
        std::unique_ptr<vr::TargetLedger> ledger_;
        std::unique_ptr<vr::Rebaser> rebaser_;
        std::unique_ptr<vr::OpticalHandshake> optical_;

        // 会话
        std::unique_ptr<vr::GripCombo> grips_;
        std::unique_ptr<vr::VrSession> session_;
        std::unique_ptr<vr::TopologyWatcher> topology_;
        std::unique_ptr<vr::ModeReporter> reporter_;

        // 目标层
        std::unique_ptr<vr::ArmSubmitter> submitter_;
        std::unique_ptr<vr::ArmRelativeMapper> arms_mapper_;
        std::unique_ptr<vr::HeadRelativeMapper> head_mapper_;
        std::unique_ptr<vr::WholeBodyMapper> whole_body_;
        std::unique_ptr<vr::ChassisTeleop> chassis_;
        std::unique_ptr<vr::VrMapping> mapping_;

        // 输入层
        std::unique_ptr<vr::DeviceInput> input_;
        std::unique_ptr<vr::Gripper> gripper_;
        std::unique_ptr<vr::ActionRouter> action_router_;

        // 实测位姿缓存
        geometry_msgs::msg::PoseStamped robot_head_pose_;
        bool has_robot_head_pose_{false};
        geometry_msgs::msg::PoseStamped robot_body_pose_;
        bool has_robot_body_pose_{false};

        // 目标表达坐标系（来自 *_current_pose.header.frame_id）
        std::string ee_frame_;
        bool ee_ready_{false};

        // 状态订阅（fsm_command 仅由 VR 侧发布）。
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_state_sub_;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::WbcCurrentState>::SharedPtr
            wbc_state_sub_;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::WbcCapability>::SharedPtr
            wbc_capability_sub_;
        std::unique_ptr<arms_controller_common::FSMCommandPublisher> fsm_command_pub_;
        FsmState fsm_state_{FsmState::Hold};

        rclcpp::TimerBase::SharedPtr report_timer_;

        double stick_linear_scale_;
        double stick_angular_scale_;
        double pose_scale_;
        std::string follow_frame_;
        vr::AbsoluteTeleopOptions options_;
    };

} // namespace arms_ros2_control::command
