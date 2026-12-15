#include "arms_rviz_control_plugin/gripper_control_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cctype>

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QMetaObject>
#include <QSizePolicy>
#include <QDoubleSpinBox>
#include <QString>
#include <QTimer>

namespace arms_rviz_control_plugin
{
    GripperControlPanel::GripperControlPanel(QWidget* parent)
        : Panel(parent)
    {
        auto* main_layout = new QVBoxLayout(this);

        no_controller_label_ = std::make_unique<QLabel>("No gripper controller", this);
        no_controller_label_->setStyleSheet(
            "QLabel { color: #666666; font-style: italic; padding: 10px; }");
        no_controller_label_->setAlignment(Qt::AlignCenter);
        main_layout->addWidget(no_controller_label_.get());

        tool_control_group_ = new QGroupBox(QStringLiteral("位置 (0~1)"), this);
        tool_control_group_->setVisible(false);
        main_layout->addWidget(tool_control_group_);
    }

    GripperControlPanel::~GripperControlPanel() = default;

    void GripperControlPanel::onInitialize()
    {
        node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
        gripper_poll_timer_ = std::make_unique<QTimer>(this);
        connect(gripper_poll_timer_.get(), &QTimer::timeout, this,
                [this]() { pollGripperControllers(); });
        gripper_poll_timer_->start(500);
        pollGripperControllers();
    }

    std::vector<std::string> GripperControlPanel::discoverGripperControllers() const
    {
        std::vector<std::string> found;
        if (!node_)
        {
            return found;
        }

        const std::string suffix = "_controller";
        for (const auto& full_name : node_->get_node_names())
        {
            const auto slash = full_name.find_last_of('/');
            const std::string name =
                slash == std::string::npos ? full_name : full_name.substr(slash + 1);
            std::string lower = name;
            std::transform(lower.begin(), lower.end(), lower.begin(),
                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            const bool is_gripper =
                lower.find("gripper") != std::string::npos ||
                lower == "hand_controller" ||
                lower == "left_hand_controller" ||
                lower == "right_hand_controller";
            if (lower.rfind("spawner_", 0) == 0 ||
                !is_gripper ||
                lower.size() <= suffix.size() ||
                lower.compare(lower.size() - suffix.size(), suffix.size(), suffix) != 0)
            {
                continue;
            }
            found.push_back(name);
        }
        std::sort(found.begin(), found.end());
        found.erase(std::unique(found.begin(), found.end()), found.end());
        return found;
    }

    void GripperControlPanel::pollGripperControllers()
    {
        if (!node_ || !rclcpp::ok(node_->get_node_base_interface()->get_context()))
        {
            if (gripper_poll_timer_)
            {
                gripper_poll_timer_->stop();
            }
            return;
        }

        const auto found = discoverGripperControllers();
        if (found != observed_gripper_controllers_)
        {
            observed_gripper_controllers_ = found;
            return;
        }
        if (found == hand_controllers_)
        {
            return;
        }

        if (found.empty())
        {
            clearGripperControllers();
            return;
        }

        applyGripperControllers(found);
    }

    void GripperControlPanel::applyGripperControllers(
        const std::vector<std::string>& controllers)
    {
        target_command_subscriptions_.clear();
        hand_controllers_ = controllers;
        determineControllerMapping();
        updateButtonVisibility();
        createTargetCommandPublishers();
        createTargetCommandSubscriptions();
        createToolControlUi();
    }

    void GripperControlPanel::clearGripperControllers()
    {
        hand_controllers_.clear();
        target_command_publishers_.clear();
        target_percent_publishers_.clear();
        target_command_subscriptions_.clear();
        left_controller_name_.clear();
        right_controller_name_.clear();
        controller_open_state_.clear();
        clearToolControlUi();
        updateButtonVisibility();
    }

    void GripperControlPanel::clearToolControlUi()
    {
        if (tool_control_group_)
        {
            if (QLayout* old = tool_control_group_->layout())
            {
                QLayoutItem* item;
                while ((item = old->takeAt(0)) != nullptr)
                {
                    if (item->widget())
                    {
                        delete item->widget();
                    }
                    delete item;
                }
                delete old;
            }
            tool_control_group_->setVisible(false);
        }
        toggle_btn_by_controller_.clear();
        pos_spin_by_controller_.clear();
    }

    void GripperControlPanel::setControllerOpenState(const std::string& controller_name, bool is_open)
    {
        auto it = controller_open_state_.find(controller_name);
        if (it == controller_open_state_.end())
        {
            return;
        }
        it->second = is_open;
        if (controller_name == left_controller_name_)
        {
            left_gripper_open_ = is_open;
        }
        else if (controller_name == right_controller_name_)
        {
            right_gripper_open_ = is_open;
        }
    }

    void GripperControlPanel::load(const rviz_common::Config& config)
    {
        Panel::load(config);

        QVariant saved_left_state, saved_right_state;
        if (config.mapGetValue("left_gripper_open", &saved_left_state))
        {
            left_gripper_open_ = saved_left_state.toBool();
            if (!left_controller_name_.empty())
            {
                setControllerOpenState(left_controller_name_, left_gripper_open_);
            }
        }
        if (config.mapGetValue("right_gripper_open", &saved_right_state))
        {
            right_gripper_open_ = saved_right_state.toBool();
            if (!right_controller_name_.empty())
            {
                setControllerOpenState(right_controller_name_, right_gripper_open_);
            }
        }
        updateGripperDisplay();
    }

    void GripperControlPanel::save(rviz_common::Config config) const
    {
        Panel::save(config);

        config.mapSetValue("left_gripper_open", left_gripper_open_);
        config.mapSetValue("right_gripper_open", right_gripper_open_);
    }


    void GripperControlPanel::onTargetCommandReceived(const std::string& controller_name,
                                                      const std_msgs::msg::Int32::SharedPtr msg)
    {
        if (!msg)
        {
            return;
        }

        const bool is_open = (msg->data == 1);
        QMetaObject::invokeMethod(
            this,
            [this, controller_name, is_open]()
            {
                if (controller_open_state_.find(controller_name) == controller_open_state_.end())
                {
                    return;
                }
                setControllerOpenState(controller_name, is_open);
                updateGripperDisplay();
            },
            Qt::QueuedConnection);
    }

    void GripperControlPanel::publishGripperCommand(bool open, const std::string& controller_name)
    {
        auto it = target_command_publishers_.find(controller_name);
        if (it == target_command_publishers_.end() || !it->second)
        {
            RCLCPP_WARN(node_->get_logger(), "Target command publisher not found for controller: %s",
                        controller_name.c_str());
            return;
        }

        auto target_msg = std_msgs::msg::Int32();
        target_msg.data = open ? 1 : 0;
        it->second->publish(target_msg);

        if (controller_open_state_.find(controller_name) != controller_open_state_.end())
        {
            setControllerOpenState(controller_name, open);
            updateGripperDisplay();
        }

        RCLCPP_DEBUG(node_->get_logger(),
                     "Published target command: controller=%s, target=%d (state updated immediately)",
                     controller_name.c_str(), target_msg.data);
    }

    void GripperControlPanel::updateGripperDisplay()
    {
        const char* open_style =
            "QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 8px; }";
        const char* close_style =
            "QPushButton { background-color: #F44336; color: white; font-weight: bold; padding: 8px; }";

        for (const auto& [controller_name, btn] : toggle_btn_by_controller_)
        {
            auto state_it = controller_open_state_.find(controller_name);
            if (state_it == controller_open_state_.end() || !btn)
            {
                continue;
            }
            const bool is_open = state_it->second;
            const std::string display = getDisplayNameFromControllerName(controller_name);
            btn->setText(is_open ? QString("Close %1").arg(QString::fromStdString(display))
                                 : QString("Open %1").arg(QString::fromStdString(display)));
            btn->setStyleSheet(is_open ? close_style : open_style);
        }
    }

    void GripperControlPanel::updateButtonVisibility()
    {
        const bool has_controllers = !hand_controllers_.empty();
        no_controller_label_->setVisible(!has_controllers);
        if (tool_control_group_)
        {
            tool_control_group_->setVisible(has_controllers);
        }
    }

    std::string GripperControlPanel::getDisplayNameFromControllerName(const std::string& controller_name)
    {
        std::string name = controller_name;

        std::vector<std::string> suffixes = {"_controller", "controller", "_gripper", "gripper", "_hand", "hand"};
        for (const auto& suffix : suffixes)
        {
            if (name.length() >= suffix.length())
            {
                std::string name_lower = name;
                std::transform(name_lower.begin(), name_lower.end(), name_lower.begin(), ::tolower);
                std::string suffix_lower = suffix;
                std::transform(suffix_lower.begin(), suffix_lower.end(), suffix_lower.begin(), ::tolower);

                if (name_lower.length() >= suffix_lower.length() &&
                    name_lower.substr(name_lower.length() - suffix_lower.length()) == suffix_lower)
                {
                    name = name.substr(0, name.length() - suffix_lower.length());
                    break;
                }
            }
        }

        while (!name.empty() && name.front() == '_')
        {
            name = name.substr(1);
        }
        while (!name.empty() && name.back() == '_')
        {
            name = name.substr(0, name.length() - 1);
        }

        std::replace(name.begin(), name.end(), '_', ' ');

        bool capitalize_next = true;
        for (char& c : name)
        {
            if (c == ' ')
            {
                capitalize_next = true;
            }
            else if (capitalize_next)
            {
                c = std::toupper(c);
                capitalize_next = false;
            }
            else
            {
                c = std::tolower(c);
            }
        }

        return name.empty() ? "Gripper" : name;
    }

    void GripperControlPanel::determineControllerMapping()
    {
        const auto previous_state = std::move(controller_open_state_);
        controller_open_state_.clear();
        left_controller_name_.clear();
        right_controller_name_.clear();

        auto to_lower = [](std::string text)
        {
            std::transform(text.begin(), text.end(), text.begin(),
                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            return text;
        };

        for (const auto& controller_name : hand_controllers_)
        {
            const std::string name_lower = to_lower(controller_name);
            if (name_lower.find("left") != std::string::npos)
            {
                if (left_controller_name_.empty())
                {
                    left_controller_name_ = controller_name;
                }
            }
            else if (name_lower.find("right") != std::string::npos)
            {
                if (right_controller_name_.empty())
                {
                    right_controller_name_ = controller_name;
                }
            }
        }

        if (left_controller_name_.empty())
        {
            for (const auto& controller_name : hand_controllers_)
            {
                if (controller_name != right_controller_name_)
                {
                    left_controller_name_ = controller_name;
                    break;
                }
            }
        }

        for (const auto& controller_name : hand_controllers_)
        {
            const auto prev_it = previous_state.find(controller_name);
            if (prev_it != previous_state.end())
            {
                controller_open_state_[controller_name] = prev_it->second;
            }
            else if (controller_name == left_controller_name_)
            {
                controller_open_state_[controller_name] = left_gripper_open_;
            }
            else if (controller_name == right_controller_name_)
            {
                controller_open_state_[controller_name] = right_gripper_open_;
            }
            else
            {
                controller_open_state_[controller_name] = false;
            }
        }
    }

    void GripperControlPanel::createTargetCommandPublishers()
    {
        target_command_publishers_.clear();
        target_percent_publishers_.clear();

        for (const auto& controller_name : hand_controllers_)
        {
            std::string topic_name = "/" + controller_name + "/target_command";
            auto publisher = node_->create_publisher<std_msgs::msg::Int32>(
                topic_name, rclcpp::QoS(10));

            target_command_publishers_[controller_name] = publisher;
            target_percent_publishers_[controller_name] = node_->create_publisher<std_msgs::msg::Float64>(
                "/" + controller_name + "/target_percent", rclcpp::QoS(10));
        }
    }

    void GripperControlPanel::createTargetCommandSubscriptions()
    {
        target_command_subscriptions_.clear();

        for (const auto& controller_name : hand_controllers_)
        {
            std::string topic_name = "/" + controller_name + "/target_command";

            auto subscription = node_->create_subscription<std_msgs::msg::Int32>(
                topic_name, rclcpp::QoS(10),
                [this, controller_name](const std_msgs::msg::Int32::SharedPtr msg)
                {
                    onTargetCommandReceived(controller_name, msg);
                });

            target_command_subscriptions_[controller_name] = subscription;
        }
    }

    void GripperControlPanel::createToolControlUi()
    {
        if (!tool_control_group_ || hand_controllers_.empty())
        {
            return;
        }

        clearToolControlUi();

        std::vector<std::string> ordered;
        if (!left_controller_name_.empty())
        {
            ordered.push_back(left_controller_name_);
        }
        if (!right_controller_name_.empty())
        {
            ordered.push_back(right_controller_name_);
        }
        for (const auto& name : hand_controllers_)
        {
            if (name != left_controller_name_ && name != right_controller_name_)
            {
                ordered.push_back(name);
            }
        }

        auto* grid = new QGridLayout(tool_control_group_);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(6);
        constexpr int kPosSpinWidth = 80;
        constexpr int kToggleBtnWidth = 156;

        const char* open_style =
            "QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 8px; }";

        int row_idx = 0;
        for (const auto& name : ordered)
        {
            auto* pos_label = new QLabel(QStringLiteral("位置"), tool_control_group_);
            pos_label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            grid->addWidget(pos_label, row_idx, 0);

            auto* pos = new QDoubleSpinBox(tool_control_group_);
            pos->setRange(0.0, 1.0);
            pos->setDecimals(3);
            pos->setSingleStep(0.05);
            pos->setFixedWidth(kPosSpinWidth);
            pos->setValue(0.0);
            grid->addWidget(pos, row_idx, 1, Qt::AlignLeft | Qt::AlignVCenter);
            pos_spin_by_controller_[name] = pos;

            auto* toggle_btn = new QPushButton(tool_control_group_);
            toggle_btn->setStyleSheet(open_style);
            toggle_btn->setFixedWidth(kToggleBtnWidth);
            toggle_btn->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            toggle_btn_by_controller_[name] = toggle_btn;
            connect(toggle_btn, &QPushButton::clicked, this,
                    [this, name]()
                    {
                        auto state_it = controller_open_state_.find(name);
                        if (state_it != controller_open_state_.end())
                        {
                            publishGripperCommand(!state_it->second, name);
                        }
                    });
            grid->addWidget(toggle_btn, row_idx, 2, Qt::AlignLeft | Qt::AlignVCenter);
            ++row_idx;
        }

        grid->setColumnMinimumWidth(1, kPosSpinWidth);
        grid->setColumnMinimumWidth(2, kToggleBtnWidth);

        auto* send_btn = new QPushButton(QStringLiteral("发送位置"), tool_control_group_);
        connect(send_btn, &QPushButton::clicked, this,
                &GripperControlPanel::onPublishToolControlClicked);
        grid->addWidget(send_btn, row_idx, 0, 1, 3);

        updateGripperDisplay();
        updateButtonVisibility();
    }

    void GripperControlPanel::onPublishToolControlClicked()
    {
        for (const auto& name : hand_controllers_)
        {
            auto p = pos_spin_by_controller_.find(name);
            if (p == pos_spin_by_controller_.end())
            {
                continue;
            }
            const double pos = std::clamp(p->second->value(), 0.0, 1.0);
            auto pub = target_percent_publishers_.find(name);
            if (pub == target_percent_publishers_.end())
            {
                continue;
            }
            std_msgs::msg::Float64 msg;
            msg.data = pos;
            pub->second->publish(msg);
            RCLCPP_INFO(node_->get_logger(), "[%s] target_percent=%.3f", name.c_str(), pos);
        }
    }
} // namespace arms_rviz_control_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::GripperControlPanel, rviz_common::Panel)
