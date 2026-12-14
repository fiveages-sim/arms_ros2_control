#pragma once

#include <atomic>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"

namespace adaptive_gripper_controller
{
    class AdaptiveGripperController : public controller_interface::ControllerInterface
    {
    public:
        AdaptiveGripperController();

        [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration() const override;

        controller_interface::return_type update(
            const rclcpp::Time& time, const rclcpp::Duration& period) override;

        controller_interface::CallbackReturn on_init() override;
        controller_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State& previous_state) override;
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State& previous_state) override;

    private:
        static constexpr double kNoPendingPosition = std::numeric_limits<double>::quiet_NaN();
        static constexpr int32_t kNoPendingSwitch = -1;
        static constexpr double kNoPendingPercent = -1.0;

        struct GripperInterfaces
        {
            std::optional<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
                position_command_interface_;
            std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
                position_state_interface_;
            std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
                effort_state_interface_;

            void clear()
            {
                position_command_interface_ = std::nullopt;
                position_state_interface_ = std::nullopt;
                effort_state_interface_ = std::nullopt;
            }
        };

        double closing_sign() const;
        void reset_closing_state();
        void clear_pending_commands();
        bool consume_pending_commands(double current_position);
        void update_force_feedback(double current_position, double dt);
        void parse_robot_description(const std::string& robot_description);

        std::string joint_name_ = "gripper_joint";
        std::string controller_name_;

        double target_position_ = 0.0;
        int32_t gripper_target_ = 0;

        double joint_upper_limit_ = 0.1;
        double joint_lower_limit_ = 0.0;
        std::atomic<bool> limits_initialized_{false};

        double config_initial_position_ = 0.0;
        double closed_position_ = 0.0;
        double open_position_ = 0.0;

        bool use_effort_interface_ = true;
        double force_threshold_ = 0.1;
        double force_feedback_ratio_ = 0.5;
        double force_debounce_delay_ = 0.06;
        double force_sustain_duration_ = 0.04;
        double stall_velocity_threshold_ = 0.015;
        bool require_closing_effort_sign_ = false;

        bool force_threshold_triggered_ = false;
        double closing_elapsed_sec_ = 0.0;
        double force_sustain_sec_ = 0.0;
        double prev_position_ = 0.0;
        bool has_prev_position_ = false;

        bool has_effort_interface_ = false;
        bool direct_position_mode_ = false;

        std::atomic<double> pending_direct_position_{kNoPendingPosition};
        std::atomic<int32_t> pending_target_switch_{kNoPendingSwitch};
        std::atomic<double> pending_percent_command_{kNoPendingPercent};

        std::vector<std::string> available_state_interface_types_;
        GripperInterfaces gripper_interfaces_;

        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr direct_position_subscription_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr target_command_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_percent_subscription_;
    };
} // namespace adaptive_gripper_controller
