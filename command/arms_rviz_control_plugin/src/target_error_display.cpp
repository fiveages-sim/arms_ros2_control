#include "arms_rviz_control_plugin/target_error_display.hpp"
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/transformation/frame_transformer.hpp>
#include <rviz_rendering/render_system.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <pluginlib/class_list_macros.hpp>
#include <cmath>

namespace arms_rviz_control_plugin {
TargetErrorDisplay::TargetErrorDisplay() {
    scale_property_ = new rviz_common::properties::FloatProperty(
        "Scale", 1.0f, "Size of the tracking-error overlay.", this, SLOT(updateScale()));
    scale_property_->setMin(0.5f);
    scale_property_->setMax(2.0f);
    base_link_property_ = new rviz_common::properties::StringProperty(
        "Base Link", "base_footprint",
        "TF link used as the measured mobile base pose.", this);
}
TargetErrorDisplay::~TargetErrorDisplay() {
    fsm_subscription_.reset();
    mode_subscription_.reset();
    mpc_timing_subscription_.reset();
    base_target_subscription_.reset();
    for (auto& subscription : subscriptions_) subscription.reset();
    dashboard_.reset();
}
void TargetErrorDisplay::onInitialize() {
    rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    fsm_subscription_ = node->create_subscription<std_msgs::msg::Int32>(
        "fsm_state", rclcpp::QoS(1).transient_local(),
        [data = data_](std_msgs::msg::Int32::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(data->mutex);
            // fsm_state: 3 = OCS2, 5 = COMPLIANCE
            const bool ocs2 = message->data == 3;
            const bool compliance = message->data == 5;
            if (ocs2 != data->ocs2_active ||
                compliance != data->compliance_active) {
                data->ocs2_active = ocs2;
                data->compliance_active = compliance;
                ++data->fsm_generation;
                for (auto& row : data->samples) row[0].valid = false;
                data->mpc = {};
            }
        });
    const char* topics[4][2] = {
        {"left_current_pose", "left_current_target"},
        {"right_current_pose", "right_current_target"},
        {"body_current_pose", "body_current_target"},
        {"head_current_pose", "head_current_target"}};
    for (size_t row = 0; row < 4; ++row) {
        for (size_t side = 0; side < 2; ++side) {
            subscriptions_[row*2+side] = node->create_subscription<geometry_msgs::msg::PoseStamped>(
                topics[row][side], rclcpp::SensorDataQoS().keep_last(1),
                [data = data_, row, side](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
                    std::lock_guard<std::mutex> lock(data->mutex);
                    if (side == 0 && !data->ocs2_active && !data->compliance_active) return;
                    Sample sample{*message, std::chrono::steady_clock::now(), true};
                    data->samples[row][side] = std::move(sample);
                });
        }
    }
    base_target_subscription_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "base_current_target", rclcpp::SensorDataQoS().keep_last(1),
        [data = data_](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(data->mutex);
            Sample sample{*message, std::chrono::steady_clock::now(), true};
            data->samples[kBaseRow][1] = std::move(sample);
        });
    mode_subscription_ = node->create_subscription<arms_ros2_control_msgs::msg::WbcCurrentState>(
        "ocs2_wbc_controller/current_state", rclcpp::QoS(1).transient_local(),
        [data = data_](arms_ros2_control_msgs::msg::WbcCurrentState::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(data->mutex);
            using State = arms_ros2_control_msgs::msg::WbcCurrentState;
            data->wbc_state_received = true;
            data->active = {message->left_arm_state == State::ARM_ENABLED,
                            message->right_arm_state == State::ARM_ENABLED,
                            message->body_state == State::BODY_TRACKING && message->head_state != State::HEAD_FORWARD,
                            message->head_state == State::HEAD_TRACKING,
                            message->base_state == State::BASE_TRACKING};
        });
    mpc_timing_subscription_ = node->create_subscription<arms_ros2_control_msgs::msg::MpcTiming>(
        "mpc_timing", rclcpp::SensorDataQoS().keep_last(1),
        [data = data_](arms_ros2_control_msgs::msg::MpcTiming::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(data->mutex);
            if (!data->ocs2_active) return;
            data->mpc.solve_ms = message->solve_us / 1000.0;
            data->mpc.period_ms = message->period_us / 1000.0;
            data->mpc.received = std::chrono::steady_clock::now();
            data->mpc.valid = true;
        });
}
void TargetErrorDisplay::updateScale() {
    if (dashboard_) dashboard_->setScale(scale_property_->getFloat());
}
void TargetErrorDisplay::onEnable() { elapsed_ = 1; }
void TargetErrorDisplay::onDisable() { if (dashboard_) dashboard_->hide(); }
void TargetErrorDisplay::reset() {
    Display::reset();
    if (dashboard_) dashboard_->clearHistory();
    has_base_tf_stamp_ = false;
    last_base_tf_stamp_ = builtin_interfaces::msg::Time();
    std::lock_guard<std::mutex> lock(data_->mutex);
    data_->samples = {};
    data_->mpc = {};
    elapsed_ = 1;
}
void TargetErrorDisplay::update(float wall_dt, float) {
    if (!isEnabled()) return;
    bool ocs2_active;
    bool compliance_active;
    uint64_t generation;
    {
        std::lock_guard<std::mutex> lock(data_->mutex);
        ocs2_active = data_->ocs2_active;
        compliance_active = data_->compliance_active;
        generation = data_->fsm_generation;
    }
    if (generation != fsm_generation_) {
        if (dashboard_) dashboard_->clearHistory();
        has_base_tf_stamp_ = false;
        last_base_tf_stamp_ = builtin_interfaces::msg::Time();
        fsm_generation_ = generation;
        elapsed_ = 1;
    }
    if (!ocs2_active && !compliance_active) {
        if (dashboard_) dashboard_->hide();
        return;
    }
    if (!dashboard_) {
        dashboard_ = std::make_unique<ErrorDashboard>();
        dashboard_->setScale(scale_property_->getFloat());
        dashboard_->setCompactPositionOnly(compliance_active);
        dashboard_->show();
        elapsed_ = 0;
        return;
    }
    dashboard_->setCompactPositionOnly(compliance_active);
    dashboard_->show();
    elapsed_ += wall_dt;
    if (elapsed_ < 0.1f) return;
    elapsed_ = 0;
    dashboard_->refreshLayout();
    std::array<std::array<Sample, 2>, kRowCount> samples;
    std::array<bool, kRowCount> active;
    MpcSample mpc;
    {
        std::lock_guard<std::mutex> lock(data_->mutex);
        if ((!data_->ocs2_active && !data_->compliance_active) ||
            data_->fsm_generation != generation) {
            dashboard_->hide();
            return;
        }
        samples = data_->samples;
        mpc = data_->mpc;
        if (compliance_active) {
            // COMPLIANCE 只显示左右臂位置误差；无当前/目标时由卡片给出等待提示。
            active = {true, true, false, false, false};
        } else if (data_->wbc_state_received) {
            active = data_->active;
        } else {
            active = {true, samples[1][1].valid, samples[2][1].valid, samples[3][1].valid, samples[4][1].valid};
        }
    }
    dashboard_->setActive(active);
    dashboard_->setArmTitle(active[1]);
    const auto now = std::chrono::steady_clock::now();
    if (active[kBaseRow] && samples[kBaseRow][1].valid &&
        !samples[kBaseRow][1].pose.header.frame_id.empty()) {
        auto* fm = context_ ? context_->getFrameManager() : nullptr;
        auto transformer = fm ? fm->getTransformer() : nullptr;
        if (transformer) {
            std::string base_link =
                base_link_property_ ? base_link_property_->getStdString() : "base_footprint";
            if (base_link.empty()) base_link = "base_footprint";
            try {
                const auto tf = transformer->lookupTransform(
                    samples[kBaseRow][1].pose.header.frame_id, base_link, tf2::TimePointZero);
                Sample& base_measured = samples[kBaseRow][0];
                base_measured.pose.header = tf.header;
                base_measured.pose.header.frame_id = samples[kBaseRow][1].pose.header.frame_id;
                base_measured.pose.pose.position.x = tf.transform.translation.x;
                base_measured.pose.pose.position.y = tf.transform.translation.y;
                base_measured.pose.pose.position.z = tf.transform.translation.z;
                base_measured.pose.pose.orientation = tf.transform.rotation;
                if (tf.header.stamp.sec == 0 && tf.header.stamp.nanosec == 0) {
                    base_measured.received = now;
                } else if (!has_base_tf_stamp_ || tf.header.stamp != last_base_tf_stamp_) {
                    last_base_tf_stamp_ = tf.header.stamp;
                    last_base_tf_seen_ = now;
                    has_base_tf_stamp_ = true;
                    base_measured.received = now;
                } else {
                    base_measured.received = last_base_tf_seen_;
                }
                base_measured.valid = true;
            } catch (const tf2::TransformException&) {
            }
        }
    }
    const bool mpc_fresh = mpc.valid && (now - mpc.received) <= std::chrono::seconds(1);
    dashboard_->setMpcTiming(mpc.solve_ms, mpc.period_ms, mpc_fresh);
    for (size_t row = 0; row < kRowCount; ++row) {
        if (!active[row]) continue;
        const auto& measured = samples[row][0];
        const auto& target = samples[row][1];
        bool valid = false;
        double mm = 0, degrees = 0;
        QString status;
        if (!measured.valid || !target.valid) status = "等待当前 / 目标位姿";
        else if (now-measured.received > std::chrono::seconds(1)) status = "当前位姿已超时";
        else if (measured.pose.header.frame_id.empty() ||
                 measured.pose.header.frame_id != target.pose.header.frame_id)
            status = "参考坐标系不一致";
        else {
            const auto& a = measured.pose.pose;
            const auto& b = target.pose.pose;
            tf2::Quaternion qa(a.orientation.x,a.orientation.y,a.orientation.z,a.orientation.w);
            tf2::Quaternion qb(b.orientation.x,b.orientation.y,b.orientation.z,b.orientation.w);
            mm = (row == kBaseRow)
                ? 1000.0 * std::hypot(b.position.x - a.position.x, b.position.y - a.position.y)
                : 1000.0 * std::hypot(b.position.x - a.position.x,
                                      std::hypot(b.position.y - a.position.y, b.position.z - a.position.z));
            if (!std::isfinite(mm) || !std::isfinite(qa.length2()) || !std::isfinite(qb.length2()) ||
                qa.length2() < 1e-18 || qb.length2() < 1e-18) status = "位姿数据无效";
            else {
                qa.normalize(); qb.normalize();
                if (row == kBaseRow) {
                    auto yaw = [](const tf2::Quaternion& q) {
                        return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                          1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
                    };
                    const double yaw_a = yaw(qa);
                    const double yaw_b = yaw(qb);
                    const double dyaw = std::atan2(std::sin(yaw_b - yaw_a), std::cos(yaw_b - yaw_a));
                    degrees = std::abs(dyaw) * 180.0 / std::acos(-1.0);
                } else {
                    degrees = 2*std::acos(std::clamp(std::abs(qa.dot(qb)),0.0,1.0))*180/std::acos(-1.0);
                }
                valid = true;
                status = "数据有效";
            }
        }
        dashboard_->setRow(row, mm, degrees, valid, status, thresholds_);
    }
}
void TargetErrorDisplay::load(const rviz_common::Config& config) {
    Display::load(config);
    const char* keys[] = {"ErrorPositionGreenMm", "ErrorPositionRedMm",
                          "ErrorOrientationGreenDeg", "ErrorOrientationRedDeg"};
    for (size_t i = 0; i < 4; i += 2) {
        float green, red;
        if (config.mapGetFloat(keys[i], &green) && config.mapGetFloat(keys[i+1], &red) &&
            std::isfinite(green) && std::isfinite(red) && green > 0 && red > green)
            { thresholds_[i] = green; thresholds_[i+1] = red; }
    }
}
void TargetErrorDisplay::save(rviz_common::Config config) const {
    Display::save(config);
    const char* keys[] = {"ErrorPositionGreenMm", "ErrorPositionRedMm",
                          "ErrorOrientationGreenDeg", "ErrorOrientationRedDeg"};
    for (size_t i = 0; i < 4; ++i) config.mapSetValue(keys[i], thresholds_[i]);
}
}
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::TargetErrorDisplay, rviz_common::Display)
