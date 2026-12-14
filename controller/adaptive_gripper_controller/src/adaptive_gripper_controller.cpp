#include "adaptive_gripper_controller/adaptive_gripper_controller.h"

#include <algorithm>
#include <string_view>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace adaptive_gripper_controller
{
    namespace
    {
        std::string_view trim(std::string_view text)
        {
            constexpr std::string_view kWhitespace = " \t\n\r";
            const size_t first = text.find_first_not_of(kWhitespace);
            if (first == std::string_view::npos)
            {
                return {};
            }
            const size_t last = text.find_last_not_of(kWhitespace);
            return text.substr(first, last - first + 1);
        }

        std::optional<std::string_view> extract_xml_attribute(
            std::string_view tag, std::string_view attr_name)
        {
            const std::string key = std::string(attr_name) + "=\"";
            const size_t start = tag.find(key);
            if (start == std::string_view::npos)
            {
                return std::nullopt;
            }

            const size_t value_start = start + key.size();
            const size_t value_end = tag.find('"', value_start);
            if (value_end == std::string_view::npos)
            {
                return std::nullopt;
            }
            return tag.substr(value_start, value_end - value_start);
        }

        std::optional<std::pair<double, double>> parse_joint_limits_from_urdf(
            std::string_view urdf, const std::string& joint_name, const rclcpp::Logger& logger)
        {
            const std::string joint_tag = "<joint name=\"" + joint_name + "\"";
            const size_t joint_pos = urdf.find(joint_tag);
            if (joint_pos == std::string_view::npos)
            {
                RCLCPP_WARN(logger, "Joint %s not found in robot description", joint_name.c_str());
                return std::nullopt;
            }

            const size_t raw_joint_end = urdf.find("</joint>", joint_pos);
            const size_t joint_end = (raw_joint_end != std::string_view::npos) ? raw_joint_end : urdf.size();
            const std::string_view joint_block = urdf.substr(joint_pos, joint_end - joint_pos);

            const size_t limit_pos = joint_block.find("<limit");
            if (limit_pos == std::string_view::npos)
            {
                RCLCPP_WARN(logger, "No limits found for joint %s", joint_name.c_str());
                return std::nullopt;
            }

            const size_t limit_end = joint_block.find('>', limit_pos);
            if (limit_end == std::string_view::npos)
            {
                RCLCPP_WARN(logger, "Malformed <limit> tag for joint %s", joint_name.c_str());
                return std::nullopt;
            }

            const std::string_view limit_tag = joint_block.substr(limit_pos, limit_end - limit_pos);
            const auto lower_attr = extract_xml_attribute(limit_tag, "lower");
            const auto upper_attr = extract_xml_attribute(limit_tag, "upper");
            if (!lower_attr || !upper_attr)
            {
                RCLCPP_WARN(logger, "Missing upper or lower limit attributes for joint %s", joint_name.c_str());
                return std::nullopt;
            }

            const double lower = std::stod(std::string(*lower_attr));
            const double upper = std::stod(std::string(*upper_attr));
            return std::minmax(lower, upper);
        }

        std::optional<double> parse_initial_position_from_urdf(
            std::string_view urdf, const std::string& joint_name, const rclcpp::Logger& logger)
        {
            const std::string joint_tag = "<joint name=\"" + joint_name + "\"";
            size_t search_start = 0;

            while (true)
            {
                const size_t rc_start = urdf.find("<ros2_control", search_start);
                if (rc_start == std::string_view::npos)
                {
                    if (search_start == 0)
                    {
                        RCLCPP_WARN(logger, "No ros2_control tag found in robot description");
                    }
                    else
                    {
                        RCLCPP_WARN(logger, "Joint %s not found in any ros2_control section", joint_name.c_str());
                    }
                    return std::nullopt;
                }

                const size_t raw_rc_end = urdf.find("</ros2_control>", rc_start);
                const size_t rc_end = (raw_rc_end != std::string_view::npos) ? raw_rc_end : urdf.size();
                const std::string_view rc_block = urdf.substr(rc_start, rc_end - rc_start);

                const size_t joint_pos = rc_block.find(joint_tag);
                if (joint_pos == std::string_view::npos)
                {
                    if (rc_end >= urdf.size())
                    {
                        RCLCPP_WARN(logger, "Joint %s not found in any ros2_control section", joint_name.c_str());
                        return std::nullopt;
                    }
                    search_start = rc_end + 1;
                    continue;
                }

                RCLCPP_DEBUG(logger, "Found joint %s in ros2_control section", joint_name.c_str());

                const size_t raw_next_joint = rc_block.find("<joint", joint_pos + 1);
                const size_t joint_end =
                    (raw_next_joint != std::string_view::npos) ? raw_next_joint : rc_block.size();
                const std::string_view joint_block = rc_block.substr(joint_pos, joint_end - joint_pos);

                const size_t state_if_pos = joint_block.find("<state_interface name=\"position\"");
                if (state_if_pos == std::string_view::npos)
                {
                    return std::nullopt;
                }

                const size_t raw_state_if_end = joint_block.find("</state_interface>", state_if_pos);
                const size_t state_if_end =
                    (raw_state_if_end != std::string_view::npos) ? raw_state_if_end : joint_block.size();
                const std::string_view state_if_block =
                    joint_block.substr(state_if_pos, state_if_end - state_if_pos);

                constexpr std::string_view kParamStart = "<param name=\"initial_value\">";
                const size_t param_pos = state_if_block.find(kParamStart);
                if (param_pos == std::string_view::npos)
                {
                    return std::nullopt;
                }

                const size_t value_start = param_pos + kParamStart.size();
                const size_t value_end = state_if_block.find("</param>", value_start);
                if (value_end == std::string_view::npos)
                {
                    return std::nullopt;
                }

                const std::string_view value_text = trim(state_if_block.substr(value_start, value_end - value_start));
                if (value_text.empty())
                {
                    return std::nullopt;
                }
                return std::stod(std::string(value_text));
            }
        }

        template <typename Container>
        auto find_interface(Container& interfaces, const std::string& joint_name, const char* interface_name)
        {
            return std::find_if(
                interfaces.begin(), interfaces.end(),
                [&joint_name, interface_name](const auto& iface)
                {
                    return iface.get_interface_name() == interface_name &&
                           iface.get_prefix_name() == joint_name;
                });
        }
    } // namespace

    AdaptiveGripperController::AdaptiveGripperController()
    {
        gripper_interfaces_.clear();
    }

    double AdaptiveGripperController::closing_sign() const
    {
        return (closed_position_ > open_position_) ? 1.0 : -1.0;
    }

    void AdaptiveGripperController::reset_closing_state()
    {
        force_threshold_triggered_ = false;
        closing_elapsed_sec_ = 0.0;
        force_sustain_sec_ = 0.0;
    }

    void AdaptiveGripperController::clear_pending_commands()
    {
        pending_direct_position_.store(kNoPendingPosition, std::memory_order_relaxed);
        pending_target_switch_.store(kNoPendingSwitch, std::memory_order_relaxed);
        pending_percent_command_.store(kNoPendingPercent, std::memory_order_relaxed);
    }

    controller_interface::CallbackReturn AdaptiveGripperController::on_init()
    {
        joint_name_ = auto_declare<std::string>("joint", "gripper_joint");
        controller_name_ = get_node()->get_name();

        use_effort_interface_ = auto_declare<bool>("use_effort_interface", true);
        force_threshold_ = std::max(0.0, auto_declare<double>("force_threshold", 0.1));
        force_feedback_ratio_ = std::clamp(auto_declare<double>("force_feedback_ratio", 0.5), 0.0, 1.0);
        force_debounce_delay_ = std::max(0.0, auto_declare<double>("force_debounce_delay", 0.06));
        force_sustain_duration_ = std::max(0.0, auto_declare<double>("force_sustain_duration", 0.04));
        stall_velocity_threshold_ = auto_declare<double>("stall_velocity_threshold", 0.015);
        require_closing_effort_sign_ = auto_declare<bool>("require_closing_effort_sign", false);

        target_position_ = 0.0;

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn AdaptiveGripperController::on_configure(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        available_state_interface_types_.clear();
        available_state_interface_types_.emplace_back(hardware_interface::HW_IF_POSITION);
        if (use_effort_interface_)
        {
            available_state_interface_types_.emplace_back(hardware_interface::HW_IF_EFFORT);
        }

        robot_description_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
            "robot_description", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg)
            {
                parse_robot_description(msg->data);
            });

        const std::string position_command_topic = joint_name_ + "/position_command";
        direct_position_subscription_ = get_node()->create_subscription<std_msgs::msg::Float64>(
            position_command_topic, 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg)
            {
                if (!limits_initialized_.load(std::memory_order_acquire))
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Joint limits not initialized yet, ignoring position command %.6f",
                                msg->data);
                    return;
                }

                const double commanded_position = msg->data;
                if (!std::isfinite(commanded_position))
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Position command is NaN/Inf, ignoring");
                    return;
                }

                const double clamped = std::clamp(commanded_position, joint_lower_limit_, joint_upper_limit_);
                if (clamped != commanded_position)
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Position command %.6f clamped to [%.6f, %.6f], using %.6f",
                                commanded_position, joint_lower_limit_, joint_upper_limit_, clamped);
                }

                pending_direct_position_.store(clamped, std::memory_order_release);
            });

        const std::string target_command_topic = controller_name_ + "/target_command";
        target_command_subscription_ = get_node()->create_subscription<std_msgs::msg::Int32>(
            target_command_topic, 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg)
            {
                if (!limits_initialized_.load(std::memory_order_acquire))
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Joint limits not initialized yet, ignoring target command %d",
                                msg->data);
                    return;
                }

                const int32_t target = msg->data;
                if (target != 0 && target != 1)
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Invalid target command: %d (expected 0=close or 1=open), ignoring",
                                target);
                    return;
                }

                pending_target_switch_.store(target, std::memory_order_release);
            });

        RCLCPP_DEBUG(get_node()->get_logger(),
                     "Target command control subscribed to topic: %s (0=close, 1=open, using controller name)",
                     target_command_topic.c_str());

        const std::string target_percent_topic = controller_name_ + "/target_percent";
        target_percent_subscription_ = get_node()->create_subscription<std_msgs::msg::Float64>(
            target_percent_topic, 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg)
            {
                if (!limits_initialized_.load(std::memory_order_acquire))
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Joint limits not initialized yet, ignoring target_percent command %.3f",
                                msg->data);
                    return;
                }

                double percent = msg->data;
                if (!std::isfinite(percent))
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "target_percent command is NaN/Inf, ignoring");
                    return;
                }

                if (percent < 0.0 || percent > 1.0)
                {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "target_percent %.3f out of range [0.0, 1.0], clamping",
                                percent);
                    percent = std::clamp(percent, 0.0, 1.0);
                }

                pending_percent_command_.store(percent, std::memory_order_release);
            });

        RCLCPP_DEBUG(get_node()->get_logger(),
                     "Target percent control subscribed to topic: %s (0.0=closed, 1.0=open, auto force feedback)",
                     target_percent_topic.c_str());

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn AdaptiveGripperController::on_activate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        auto command_it = find_interface(command_interfaces_, joint_name_, hardware_interface::HW_IF_POSITION);
        if (command_it == command_interfaces_.end())
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Expected position command interface for joint: %s",
                         joint_name_.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }

        auto position_state_it = find_interface(state_interfaces_, joint_name_, hardware_interface::HW_IF_POSITION);
        if (position_state_it == state_interfaces_.end())
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Expected position state interface for joint: %s",
                         joint_name_.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }

        if (use_effort_interface_)
        {
            auto effort_state_it = find_interface(state_interfaces_, joint_name_, hardware_interface::HW_IF_EFFORT);
            if (effort_state_it == state_interfaces_.end())
            {
                RCLCPP_ERROR(get_node()->get_logger(),
                             "Effort interface was requested but not found for joint: %s",
                             joint_name_.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }
            gripper_interfaces_.effort_state_interface_ = *effort_state_it;
            has_effort_interface_ = true;
        }
        else
        {
            has_effort_interface_ = false;
        }

        gripper_interfaces_.position_command_interface_ = *command_it;
        gripper_interfaces_.position_state_interface_ = *position_state_it;

        reset_closing_state();
        clear_pending_commands();
        direct_position_mode_ = false;
        gripper_target_ = 0;

        const auto current_position = gripper_interfaces_.position_state_interface_->get().get_optional();
        if (!current_position || !std::isfinite(*current_position))
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Cannot activate gripper controller without a valid current position");
            gripper_interfaces_.clear();
            return controller_interface::CallbackReturn::ERROR;
        }

        prev_position_ = *current_position;
        has_prev_position_ = true;
        target_position_ = *current_position;
        if (!gripper_interfaces_.position_command_interface_->get().set_value(target_position_))
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Failed to initialize gripper command to current position %.6f",
                         target_position_);
            gripper_interfaces_.clear();
            return controller_interface::CallbackReturn::ERROR;
        }

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn AdaptiveGripperController::on_deactivate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        gripper_interfaces_.clear();
        return controller_interface::CallbackReturn::SUCCESS;
    }

    bool AdaptiveGripperController::consume_pending_commands(double current_position)
    {
        bool received = false;

        const double pending_pos = pending_direct_position_.exchange(
            kNoPendingPosition, std::memory_order_acquire);
        if (!std::isnan(pending_pos))
        {
            target_position_ = pending_pos;
            direct_position_mode_ = true;
            reset_closing_state();
            received = true;
            RCLCPP_INFO(get_node()->get_logger(),
                        "Direct position command: %.6f (force feedback disabled)",
                        target_position_);
        }

        const int32_t pending_switch = pending_target_switch_.exchange(
            kNoPendingSwitch, std::memory_order_acquire);
        if (pending_switch >= 0)
        {
            direct_position_mode_ = false;
            gripper_target_ = pending_switch;
            reset_closing_state();
            received = true;
            target_position_ = (pending_switch == 1) ? open_position_ : closed_position_;
            RCLCPP_INFO(get_node()->get_logger(),
                        "%s gripper via target_command to position: %.6f (switch mode%s)",
                        (pending_switch == 1) ? "Opening" : "Closing",
                        target_position_,
                        has_effort_interface_ ? " with force feedback" : "");
        }

        const double pending_percent = pending_percent_command_.exchange(
            kNoPendingPercent, std::memory_order_acquire);
        if (pending_percent >= 0.0)
        {
            const double gripper_range = open_position_ - closed_position_;
            const double new_target = std::clamp(
                closed_position_ + pending_percent * gripper_range,
                joint_lower_limit_, joint_upper_limit_);
            const double delta = new_target - current_position;
            const bool is_closing = (delta * closing_sign()) > 1e-6;

            target_position_ = new_target;
            direct_position_mode_ = false;
            reset_closing_state();
            received = true;
            gripper_target_ = is_closing ? 0 : 1;

            RCLCPP_INFO(get_node()->get_logger(),
                        "Target percent %.1f%% -> position: %.6f (%s, force feedback: %s)",
                        pending_percent * 100.0, new_target,
                        is_closing ? "closing" : "opening",
                        (is_closing && has_effort_interface_) ? "enabled" : "disabled");
        }

        return received;
    }

    void AdaptiveGripperController::update_force_feedback(double current_position, double dt)
    {
        if (direct_position_mode_ || gripper_target_ != 0)
        {
            closing_elapsed_sec_ = 0.0;
            force_sustain_sec_ = 0.0;
            return;
        }

        if (!has_effort_interface_ || force_threshold_triggered_)
        {
            return;
        }

        closing_elapsed_sec_ += dt;
        const double sign = closing_sign();
        const double remaining_to_target = (target_position_ - current_position) * sign;
        const double closing_vel =
            has_prev_position_ ? ((current_position - prev_position_) * sign / dt) : 0.0;
        const double current_effort =
            gripper_interfaces_.effort_state_interface_->get().get_optional().value_or(0.0);
        const double effective_effort =
            require_closing_effort_sign_ ? (current_effort * sign) : std::abs(current_effort);
        const bool past_delay = closing_elapsed_sec_ >= force_debounce_delay_;
        const bool is_stalled =
            (stall_velocity_threshold_ <= 0.0) || (closing_vel <= stall_velocity_threshold_);

        if (past_delay && remaining_to_target > 1e-4 &&
            effective_effort > force_threshold_ && is_stalled)
        {
            force_sustain_sec_ += dt;
            if (force_sustain_sec_ >= force_sustain_duration_)
            {
                const double original_target = target_position_;
                target_position_ = current_position + (original_target - current_position) * force_feedback_ratio_;
                force_threshold_triggered_ = true;

                RCLCPP_INFO(get_node()->get_logger(),
                            "Force threshold triggered (closing): eff=%.2f vel=%.4f, moving %.1f%% toward target: "
                            "%.6f (current: %.6f, original target: %.6f)",
                            current_effort, closing_vel,
                            force_feedback_ratio_ * 100.0, target_position_,
                            current_position, original_target);
            }
        }
        else
        {
            force_sustain_sec_ = 0.0;
        }
    }

    controller_interface::return_type AdaptiveGripperController::update(
        const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
    {
        const double raw_dt = period.seconds();
        const double dt = (raw_dt > 0.0 && std::isfinite(raw_dt)) ? raw_dt : 0.02;

        const double current_position =
            gripper_interfaces_.position_state_interface_->get().get_optional().value_or(
                std::numeric_limits<double>::quiet_NaN());
        if (std::isnan(current_position))
        {
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                                  "Position state interface returned no value for joint: %s",
                                  joint_name_.c_str());
            return controller_interface::return_type::ERROR;
        }

        const bool new_command_this_tick = consume_pending_commands(current_position);
        if (!new_command_this_tick)
        {
            update_force_feedback(current_position, dt);
        }

        prev_position_ = current_position;
        has_prev_position_ = true;

        if (!gripper_interfaces_.position_command_interface_->get().set_value(target_position_))
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Failed to set position command value: %.6f", target_position_);
            return controller_interface::return_type::ERROR;
        }

        return controller_interface::return_type::OK;
    }

    void AdaptiveGripperController::parse_robot_description(const std::string& robot_description)
    {
        if (limits_initialized_.load(std::memory_order_acquire))
        {
            return;
        }

        try
        {
            const auto limits = parse_joint_limits_from_urdf(
                robot_description, joint_name_, get_node()->get_logger());
            if (!limits)
            {
                return;
            }

            joint_lower_limit_ = limits->first;
            joint_upper_limit_ = limits->second;
            config_initial_position_ = parse_initial_position_from_urdf(
                robot_description, joint_name_, get_node()->get_logger()).value_or(0.0);

            const double distance_to_upper = std::abs(joint_upper_limit_ - config_initial_position_);
            const double distance_to_lower = std::abs(joint_lower_limit_ - config_initial_position_);
            if (distance_to_upper < distance_to_lower)
            {
                closed_position_ = joint_upper_limit_;
                open_position_ = joint_lower_limit_;
            }
            else
            {
                closed_position_ = joint_lower_limit_;
                open_position_ = joint_upper_limit_;
            }

            limits_initialized_.store(true, std::memory_order_release);

            RCLCPP_INFO(
                get_node()->get_logger(),
                "%s closed=%.3f open=%.3f initial=%.3f effort=%s threshold=%.3f",
                joint_name_.c_str(), closed_position_, open_position_, config_initial_position_,
                use_effort_interface_ ? "true" : "false", force_threshold_);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Error parsing robot_description: %s", e.what());
        }
    }

    controller_interface::InterfaceConfiguration
    AdaptiveGripperController::command_interface_configuration() const
    {
        std::vector names = {joint_name_ + "/" + hardware_interface::HW_IF_POSITION};
        return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
    }

    controller_interface::InterfaceConfiguration
    AdaptiveGripperController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf;
        conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        for (const auto& interface_type : available_state_interface_types_)
        {
            conf.names.push_back(joint_name_ + "/" + interface_type);
        }
        return conf;
    }
} // namespace adaptive_gripper_controller

PLUGINLIB_EXPORT_CLASS(
    adaptive_gripper_controller::AdaptiveGripperController,
    controller_interface::ControllerInterface)
