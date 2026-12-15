#pragma once

#include <memory>

#include <QPushButton>
#include <QLabel>
#include <QGroupBox>
#include <QDoubleSpinBox>
#include <QTimer>

#include <chrono>

#include <string>
#include <vector>
#include <map>

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64.hpp>

namespace arms_rviz_control_plugin
{
    class GripperControlPanel : public rviz_common::Panel
    {
        Q_OBJECT

    public:
        GripperControlPanel(QWidget* parent = nullptr);
        ~GripperControlPanel() override;

        void onInitialize() override;

        void load(const rviz_common::Config& config) override;
        void save(rviz_common::Config config) const override;

    private Q_SLOTS:
        void onPublishToolControlClicked();

    private:
        void onTargetCommandReceived(const std::string& controller_name, const std_msgs::msg::Int32::SharedPtr msg);
        void publishGripperCommand(bool open, const std::string& controller_name);
        void updateGripperDisplay();
        void updateButtonVisibility();

        void createTargetCommandPublishers();
        void createTargetCommandSubscriptions();
        void createToolControlUi();
        void determineControllerMapping();
        void pollGripperControllers();
        std::string getDisplayNameFromControllerName(const std::string& controller_name);

        rclcpp::Node::SharedPtr node_;

        // controller name -> publisher
        std::map<std::string, rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr> target_command_publishers_;

        // controller name -> subscription
        std::map<std::string, rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr> target_command_subscriptions_;
        std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> target_percent_publishers_;
        std::map<std::string, QPushButton*> toggle_btn_by_controller_;
        std::map<std::string, QDoubleSpinBox*> pos_spin_by_controller_;

        // controller name -> is_open
        std::map<std::string, bool*> controller_to_state_;

        std::string left_controller_name_;
        std::string right_controller_name_;

        std::string left_display_name_;
        std::string right_display_name_;


        std::unique_ptr<QLabel> no_controller_label_;
        QGroupBox* tool_control_group_{nullptr};
        QPushButton* tool_control_send_btn_{nullptr};

        bool is_dual_arm_mode_ = false;
        std::vector<std::string> hand_controllers_;
        std::vector<std::string> observed_gripper_controllers_;
        std::unique_ptr<QTimer> gripper_poll_timer_;
        std::chrono::steady_clock::time_point gripper_poll_started_{};
        std::chrono::steady_clock::time_point gripper_one_side_since_{};

        bool left_gripper_open_ = false;
        bool right_gripper_open_ = false;
    };
} // namespace arms_rviz_control_plugin
