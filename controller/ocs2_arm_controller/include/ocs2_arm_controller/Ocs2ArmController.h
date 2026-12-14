//
// Created for OCS2 Arm Controller
//

#pragma once

#include <atomic>
#include <memory>
#include <optional>
#include <utility>
#include <string>
#include <unordered_map>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include "ocs2_arm_controller/control/CtrlComponent.h"

// Use common FSM types from arms_controller_common
#include <arms_controller_common/FSM/FSMState.h>
#include <arms_controller_common/CtrlInterfaces.h>
#include "arms_ros2_control_msgs/srv/kinematics_service.hpp"
#include "arms_ros2_control_msgs/msg/wbc_capability.hpp"
#include "arms_ros2_control_msgs/msg/wbc_current_state.hpp"
#include "arms_controller_common/utils/Kinematics.h"

namespace arms_controller_common
{
    class StateCompliance;
}

namespace ocs2::mobile_manipulator
{
    // Use FSM types from arms_controller_common
    using FSMState = arms_controller_common::FSMState;
    using FSMStateName = arms_controller_common::FSMStateName;
    using FSMMode = arms_controller_common::FSMMode;
    using CtrlInterfaces = arms_controller_common::CtrlInterfaces;

    // Forward declarations
    class StateHome;
    class StateOCS2;
    class StateHold;
    class StateMoveJ;

    // Use ControlMode from arms_controller_common
    using ControlMode = arms_controller_common::ControlMode;

    struct FSMStateList
    {
        std::shared_ptr<FSMState> invalid;
        std::shared_ptr<StateHome> home;
        std::shared_ptr<StateOCS2> ocs2;   // OCS2 state
        std::shared_ptr<StateHold> hold;   // Hold position state
        std::shared_ptr<StateMoveJ> movej; // MoveJ state
        std::shared_ptr<arms_controller_common::StateCompliance> compliance; // Compliance state
    };

    class Ocs2ArmController final : public controller_interface::ControllerInterface
    {
    public:
        Ocs2ArmController() = default;
        ~Ocs2ArmController() override = default;

        controller_interface::CallbackReturn on_init() override;
        controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

        controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    private:
        std::shared_ptr<FSMState> getNextState(FSMStateName stateName) const;
        void publishCurrentFsmState(bool active = true) const;
        void publishModeState();
        void setModeCommandsActive(bool active);
        void syncPoseTargetAcceptance() const;
        void finishOcs2Session();

        // Hardware parameters
        std::string controller_name_;
        // FSM 话题名（默认机器级相对名，由节点命名空间隔离多机器人；
        // 同命名空间跑多个控制器时可覆盖为 <controller>/fsm_state 以区分）。
        std::string fsm_state_topic_{"fsm_state"};
        std::string fsm_command_topic_{"fsm_command"};
        std::string command_prefix_;
        std::vector<std::string> joint_names_;
        std::vector<std::string> command_interface_types_;
        std::vector<std::string> state_interface_types_;

        // Control interfaces
        CtrlInterfaces ctrl_interfaces_;

        // State machine
        FSMStateList state_list_;
        std::shared_ptr<FSMState> current_state_;
        std::shared_ptr<FSMState> next_state_;
        FSMStateName next_state_name_{FSMStateName::INVALID};
        FSMMode mode_{FSMMode::NORMAL};
        /** True while an async-exit state (OCS2) has beginExit()'d but not tryFinishExit()'d yet. */
        bool async_exit_started_{false};

        // Waist lifting parameters
        bool waist_lifting_enabled_{false};

        // Interface mapping
        std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>*>
        command_interface_map_ = {
            {"position", &ctrl_interfaces_.joint_position_command_interface_},
            {"velocity", &ctrl_interfaces_.joint_velocity_command_interface_},
            {"effort", &ctrl_interfaces_.joint_force_command_interface_},
            {"kp", &ctrl_interfaces_.joint_kp_command_interface_},
            {"kd", &ctrl_interfaces_.joint_kd_command_interface_}
        };

        std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>*>
        state_interface_map_ = {
            {"position", &ctrl_interfaces_.joint_position_state_interface_},
            {"velocity", &ctrl_interfaces_.joint_velocity_state_interface_},
            {"effort", &ctrl_interfaces_.joint_force_state_interface_}
        };

        // ROS subscriptions
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_command_subscription_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_command_subscription_;
        std::atomic<int> pending_home_cmd_{-1};
        std::atomic<int> pending_coupling_cmd_{-1};
        std::optional<bool> pending_coupling_;
        std::atomic<bool> mode_commands_active_{false};
        rclcpp::Publisher<arms_ros2_control_msgs::msg::WbcCapability>::SharedPtr mode_capability_publisher_;
        rclcpp::Publisher<arms_ros2_control_msgs::msg::WbcCurrentState>::SharedPtr mode_state_publisher_;
        std::optional<std::pair<bool, bool>> last_mode_capabilities_;
        std::optional<std::pair<bool, bool>> last_mode_state_;
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr fsm_state_publisher_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr waist_lifting_command_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr waist_turning_command_subscription_;

        // CtrlComponent for OCS2 interface access
        std::shared_ptr<CtrlComponent> ctrl_comp_;

        // Kinematics service
        rclcpp::Service<arms_ros2_control_msgs::srv::KinematicsService>::SharedPtr kinematics_service_;
        std::shared_ptr<arms_controller_common::ArmKinematics> kinematics_;

        // Service handler
        void handleKinematicsService(
            const std::shared_ptr<arms_ros2_control_msgs::srv::KinematicsService::Request> request,
            const std::shared_ptr<arms_ros2_control_msgs::srv::KinematicsService::Response> response);
    };
}
