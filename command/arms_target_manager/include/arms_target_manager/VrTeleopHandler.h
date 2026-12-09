//
// VrTeleopHandler - VR 遥操作的装配根。
//
// 角色：只做四件事
//   ① 按固定顺序构造并互相注入四个模块（Types/Runtime/Session/Mapping/Input）；
//   ② 建立 TF 缓冲与「实测位姿」入口；
//   ③ 把设备回调转发到对应模块（不做业务判断）；
//   ④ 维护 100 ms 的 HUD 上报与超时推进。
//
// 输入：teleop/*（相对名，跟随节点命名空间） 设备话题、TF、fsm_state、
//       <controller>/current_state、<controller>/wbc_capabilities、ArmsTargetManager 的实测位姿转发。
// 输出：全部目标经 TargetRouter；夹爪经 HandCommandBus；模式经 teleop/mode_state。
// 注意：本类不允许新增业务分支。需要新行为时加在 Session（状态）或 Mapping（目标）。
//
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

    /**
     * @brief VR 遥操作装配根。
     *
     * 普通模式（相对映射）与全身模式（骨架绝对映射）共用同一份单臂状态与模式锁存，
     * 两个模式之间只是“用哪个映射”。
     */
    class VrTeleopHandler
    {
    public:
        /**
         * @param node ROS 节点
         * @param target_manager 目标管理器门面（路由器 + marker 策略）
         * @param hand_controllers 手部/夹爪控制器名列表（按名字里的 left/right 解析）
         * @param stick_linear_scale 摇杆线性比例 [m/step]
         * @param stick_angular_scale 摇杆角度比例 [rad/step]
         * @param pose_scale 手柄位置缩放（左右共用）
         * @param vr_follow_frame VR 增量参考系（通常是机器人底座）
         * @param options 全身骨架绝对映射参数
         */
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

        /**
         * @brief 机器人实测末端位姿（由目标管理器的现有订阅转发，不重复建订阅）
         *
         * 作用有两个：建立目标表达坐标系，以及为接管渐入/基准重建提供锚点。
         */
        void onMeasuredArm(vr::Side side, const geometry_msgs::msg::PoseStamped& msg);

        /** @brief 机器人实测胸部位姿（同上，复用 BodyMarker 的订阅）。 */
        void onMeasuredBody(const geometry_msgs::msg::PoseStamped& msg);

        // ---- 只读查询（供节点/诊断使用） ----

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

        // 单臂状态：手柄侧与手臂侧分开存，镜像只在读取时决定对应关系。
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

        // 状态：fsm_state 与 WBC 模式各自一条订阅，本类持有状态并转发给会话。
        // fsm_command 由本类唯一持有出口（VR 是这条话题的唯一写者）。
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
