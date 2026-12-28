#pragma once
#include <rviz_common/display.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/int32.hpp>
#include <arms_ros2_control_msgs/msg/mpc_timing.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>
#include <memory>
#include <array>
#include <chrono>
#include <mutex>
#include "arms_rviz_control_plugin/error_dashboard.hpp"

namespace arms_rviz_control_plugin {
class TargetErrorDisplay : public rviz_common::Display {
    Q_OBJECT
public:
    TargetErrorDisplay();
    ~TargetErrorDisplay() override;
    void update(float wall_dt, float ros_dt) override;
    void reset() override;
    void load(const rviz_common::Config& config) override;
    void save(rviz_common::Config config) const override;
protected:
    void onInitialize() override;
    void onEnable() override;
    void onDisable() override;
private Q_SLOTS:
    void updateScale();
private:
    static constexpr size_t kRowCount = ErrorDashboard::kRowCount;
    static constexpr size_t kBaseRow = 4;

    struct Sample {
        geometry_msgs::msg::PoseStamped pose{};
        std::chrono::steady_clock::time_point received{};
        bool valid{false};
    };
    struct MpcSample {
        double solve_ms{0};
        double period_ms{0};
        std::chrono::steady_clock::time_point received{};
        bool valid{false};
    };
    struct Data {
        std::mutex mutex;
        std::array<std::array<Sample, 2>, kRowCount> samples{};
        std::array<bool, kRowCount> active{};
        MpcSample mpc{};
        bool ocs2_active{false};
        bool compliance_active{false};
        bool wbc_state_received{false};
        uint64_t fsm_generation{0};
    };
    std::shared_ptr<Data> data_{std::make_shared<Data>()};
    std::array<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr, 8> subscriptions_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr base_target_subscription_;
    rclcpp::Subscription<arms_ros2_control_msgs::msg::WbcCurrentState>::SharedPtr mode_subscription_;
    rclcpp::Subscription<arms_ros2_control_msgs::msg::MpcTiming>::SharedPtr mpc_timing_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_subscription_;
    std::unique_ptr<ErrorDashboard> dashboard_;
    rviz_common::properties::FloatProperty* scale_property_{};
    rviz_common::properties::StringProperty* base_link_property_{};
    builtin_interfaces::msg::Time last_base_tf_stamp_{};
    std::chrono::steady_clock::time_point last_base_tf_seen_{};
    bool has_base_tf_stamp_{false};
    uint64_t fsm_generation_{0};
    std::array<double, 4> thresholds_{5, 20, 1, 5};
    float elapsed_{0};
};
}
