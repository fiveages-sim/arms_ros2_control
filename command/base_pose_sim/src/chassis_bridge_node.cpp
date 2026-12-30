//
// chassis_bridge_node: Scheme A real-chassis adapter for full-body OCS2 WBC.
//
// Responsibilities:
//   1. Subscribe to chassis odometry (default /chassis/v1/odometry, BEST_EFFORT),
//      normalize to local planar pose, and publish static world->odom + dynamic
//      odom->base_footprint TF before ros2_control_node activates.
//   2. Subscribe to WBC cmd_vel (default /wbc/cmd_vel), apply W2-019 hardware
//      conditioning (standstill START_ALIGN latch, anti-windup velocity-lead
//      clamp, minor-axis +/-pi snap, stop deadband, zero-burst handover), and
//      publish clean /cmd_vel to the real chassis.
//   3. Monitor /chassis/v1/fault_report and /chassis/v1/runtime_log, latching
//      zero output on active faults and providing ~/clear_fault to recover.
//
#include "base_pose_sim/ChassisAdapter.h"

#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

namespace base_pose_sim
{

class ChassisBridgeNode : public rclcpp::Node
{
public:
    ChassisBridgeNode() : rclcpp::Node("chassis_bridge")
    {
        chassis_odom_topic_ = declare_parameter<std::string>("chassis_odom_topic", "/chassis/v1/odometry");
        wbc_cmd_topic_ = declare_parameter<std::string>("wbc_cmd_vel_topic", "/wbc/cmd_vel");
        chassis_cmd_topic_ = declare_parameter<std::string>("chassis_cmd_vel_topic", "/cmd_vel");
        fault_report_topic_ = declare_parameter<std::string>("fault_report_topic", "/chassis/v1/fault_report");
        runtime_log_topic_ = declare_parameter<std::string>("runtime_log_topic", "/chassis/v1/runtime_log");
        soft_estop_service_ = declare_parameter<std::string>("soft_estop_service", "/chassis/v1/soft_estop");
        use_soft_estop_service_ = declare_parameter<bool>("use_soft_estop_service", false);
        fault_on_runtime_log_ = declare_parameter<bool>("fault_on_runtime_log", true);

        world_frame_ = declare_parameter<std::string>("world_frame", "world");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        publish_normalized_odom_ = declare_parameter<bool>("publish_normalized_odom", false);
        normalized_odom_topic_ = declare_parameter<std::string>("normalized_odom_topic", "/odom");

        command_hz_ = declare_parameter<double>("command_hz", 50.0);
        tf_publish_hz_ = declare_parameter<double>("tf_publish_hz", 100.0);
        command_timeout_sec_ = declare_parameter<double>("command_timeout", 0.25);
        odom_timeout_sec_ = declare_parameter<double>("odom_timeout", 0.25);

        OdomNormalizer::Params norm_params;
        norm_params.zero_origin = declare_parameter<bool>("zero_origin", true);
        norm_params.max_stamp_skew = declare_parameter<double>("max_stamp_skew", 0.25);
        norm_params.distance_scale = declare_parameter<double>("odom_distance_scale", 1.0);
        norm_params.yaw_scale = declare_parameter<double>("odom_yaw_scale", 1.0);
        normalizer_.configure(norm_params);

        PoseStabilizer::Params stab_params;
        stab_params.enabled = declare_parameter<bool>("tf_stabilizer_enabled", true);
        stab_params.use_twist_prediction = declare_parameter<bool>("tf_use_twist_prediction", true);
        stab_params.idle_deadband_xy = declare_parameter<double>("tf_idle_deadband_xy", 0.010);
        stab_params.idle_deadband_yaw = declare_parameter<double>("tf_idle_deadband_yaw", 0.015);
        stab_params.deadband_blend_sec = declare_parameter<double>("tf_deadband_blend_sec", 0.25);
        stab_params.idle_tau_sec = declare_parameter<double>("tf_idle_tau_sec", 0.35);
        stab_params.move_tau_sec = declare_parameter<double>("tf_move_tau_sec", 0.35);
        stab_params.twist_lpf_tau_sec = declare_parameter<double>("tf_twist_lpf_tau_sec", 0.038);
        pose_stabilizer_.configure(stab_params);

        VelocityConditioner::Params cond_params;
        cond_params.max_speed = declare_parameter<double>("max_speed", 0.25);
        cond_params.max_yaw_rate = declare_parameter<double>("max_yaw_rate", 0.20);
        cond_params.max_accel = declare_parameter<double>("max_accel", 0.50);
        cond_params.max_decel = declare_parameter<double>("max_decel", 1.20);
        cond_params.max_yaw_accel = declare_parameter<double>("max_yaw_accel", 0.40);
        cond_params.max_yaw_decel = declare_parameter<double>("max_yaw_decel", 1.20);
        cond_params.max_linear_lead = declare_parameter<double>("max_linear_lead", 0.09);
        cond_params.max_yaw_lead = declare_parameter<double>("max_yaw_lead", 0.18);
        cond_params.minor_linear_deadband = declare_parameter<double>("minor_linear_deadband", 0.012);
        cond_params.minor_yaw_deadband = declare_parameter<double>("minor_yaw_deadband", 0.025);
        cond_params.stop_linear_deadband = declare_parameter<double>("stop_linear_deadband", 0.028);
        cond_params.stop_yaw_deadband = declare_parameter<double>("stop_yaw_deadband", 0.045);
        cond_params.spin_linear_enter_deadband =
            declare_parameter<double>("spin_linear_enter_deadband", 0.085);
        cond_params.spin_linear_exit_deadband =
            declare_parameter<double>("spin_linear_exit_deadband", 0.045);
        cond_params.stationary_linear_threshold =
            declare_parameter<double>("stationary_linear_threshold", 0.015);
        cond_params.stationary_angular_threshold =
            declare_parameter<double>("stationary_angular_threshold", 0.025);
        stationary_linear_threshold_ = cond_params.stationary_linear_threshold;
        stationary_angular_threshold_ = cond_params.stationary_angular_threshold;
        cond_params.align_linear_hysteresis =
            declare_parameter<double>("align_linear_hysteresis", 0.018);
        cond_params.align_yaw_hysteresis =
            declare_parameter<double>("align_yaw_hysteresis", 0.030);
        cond_params.zero_burst_duration =
            declare_parameter<double>("zero_burst_duration", 0.60);
        conditioner_.configure(cond_params);

        if (publish_tf_)
        {
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        }

        if (publish_normalized_odom_)
        {
            norm_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(normalized_odom_topic_, 10);
        }

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(chassis_cmd_topic_, 10);
        status_pub_ = create_publisher<std_msgs::msg::String>(
            "~/status", rclcpp::QoS(1).transient_local());

        const auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            chassis_odom_topic_, odom_qos,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });

        wbc_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            wbc_cmd_topic_, 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) { onWbcCmd(msg); });

        if (!fault_report_topic_.empty())
        {
            fault_sub_ = create_subscription<std_msgs::msg::String>(
                fault_report_topic_, rclcpp::QoS(10).durability_volatile(),
                [this](const std_msgs::msg::String::SharedPtr msg) { onFaultReport(msg); });
        }
        if (!runtime_log_topic_.empty() && fault_on_runtime_log_)
        {
            runtime_log_sub_ = create_subscription<std_msgs::msg::String>(
                runtime_log_topic_, rclcpp::QoS(10).durability_volatile(),
                [this](const std_msgs::msg::String::SharedPtr msg) { onRuntimeLog(msg); });
        }
        if (use_soft_estop_service_ && !soft_estop_service_.empty())
        {
            soft_estop_client_ = create_client<std_srvs::srv::SetBool>(soft_estop_service_);
        }

        clear_fault_srv_ = create_service<std_srvs::srv::Trigger>(
            "~/clear_fault",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                conditioner_.clearFault();
                publishStatus("ok");
                res->success = true;
                res->message = "chassis_bridge fault cleared";
                RCLCPP_INFO(get_logger(), "Fault latch cleared via ~/clear_fault");
            });

        const double period = 1.0 / std::max(command_hz_, 1.0);
        timer_ = create_wall_timer(
            std::chrono::duration<double>(period), [this]() { onTick(); });

        if (publish_tf_ && tf_publish_hz_ > 0.0)
        {
            const double tf_period = 1.0 / std::max(tf_publish_hz_, 10.0);
            tf_timer_ = create_wall_timer(
                std::chrono::duration<double>(tf_period), [this]() { onTfTick(); });
        }

        publishStatus("waiting_odom");
        RCLCPP_INFO(
            get_logger(),
            "chassis_bridge ready: odom=%s(BEST_EFFORT) -> TF %s->%s->%s | cmd %s -> %s (%.1f Hz)",
            chassis_odom_topic_.c_str(),
            world_frame_.c_str(), odom_frame_.c_str(), base_frame_.c_str(),
            wbc_cmd_topic_.c_str(), chassis_cmd_topic_.c_str(), command_hz_);
    }

private:
    static double quaternionToYaw(const geometry_msgs::msg::Quaternion& q)
    {
        const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    static geometry_msgs::msg::TransformStamped makeTransform(
        const std::string& parent,
        const std::string& child,
        const rclcpp::Time& stamp,
        const Pose2D& pose)
    {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = parent;
        tf.child_frame_id = child;
        tf.transform.translation.x = pose.x;
        tf.transform.translation.y = pose.y;
        tf.transform.translation.z = 0.0;
        tf.transform.rotation.x = 0.0;
        tf.transform.rotation.y = 0.0;
        tf.transform.rotation.z = std::sin(0.5 * pose.yaw);
        tf.transform.rotation.w = std::cos(0.5 * pose.yaw);
        return tf;
    }

    void publishStatus(const std::string& status)
    {
        if (status == last_status_)
        {
            return;
        }
        last_status_ = status;
        std_msgs::msg::String msg;
        msg.data = status;
        status_pub_->publish(msg);
    }

    void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const rclcpp::Time recv_time = now();
        const double recv_sec = recv_time.seconds();
        const double stamp_sec =
            static_cast<double>(msg->header.stamp.sec) +
            static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
        const double yaw = quaternionToYaw(msg->pose.pose.orientation);

        const auto norm = normalizer_.update(
            msg->pose.pose.position.x,
            msg->pose.pose.position.y,
            yaw,
            msg->twist.twist.linear.x,
            msg->twist.twist.linear.y,
            msg->twist.twist.angular.z,
            stamp_sec,
            recv_sec);
        if (!norm.has_value())
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Dropped invalid or skewed chassis odometry sample (stamp=%.3f recv=%.3f)",
                stamp_sec, recv_sec);
            return;
        }

        if (!has_odom_)
        {
            RCLCPP_INFO(
                get_logger(),
                "First chassis odometry received from %s (frame=%s->%s); publishing TF %s->%s",
                chassis_odom_topic_.c_str(),
                msg->header.frame_id.c_str(),
                msg->child_frame_id.c_str(),
                odom_frame_.c_str(),
                base_frame_.c_str());
        }
        has_odom_ = true;
        latest_odom_ = *norm;
        if (!conditioner_.faultLatched())
        {
            publishStatus("ok");
        }

        const rclcpp::Time tf_stamp =
            (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)
                ? recv_time
                : rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());

        const bool first_tf = !has_tf_pose_;
        latest_raw_pose_ = norm->pose;
        latest_raw_twist_ = norm->twist;
        latest_odom_recv_sec_ = recv_sec;
        has_tf_pose_ = true;

        if (first_tf || tf_publish_hz_ <= 0.0)
        {
            const bool pose_stationary =
                norm->twist.linearNorm() < stationary_linear_threshold_ &&
                std::abs(norm->twist.wz) < stationary_angular_threshold_;
            const Pose2D stabilized_pose =
                pose_stabilizer_.update(norm->pose, norm->twist, pose_stationary, recv_sec);
            latest_tf_pose_ = stabilized_pose;
            if (publish_tf_ && tf_broadcaster_)
            {
                publishTfPose(tf_stamp, stabilized_pose);
            }
        }

        if (norm_odom_pub_)
        {
            nav_msgs::msg::Odometry out;
            out.header.stamp = tf_stamp;
            out.header.frame_id = odom_frame_;
            out.child_frame_id = base_frame_;
            out.pose.pose.position.x = latest_tf_pose_.x;
            out.pose.pose.position.y = latest_tf_pose_.y;
            out.pose.pose.position.z = 0.0;
            out.pose.pose.orientation.z = std::sin(0.5 * latest_tf_pose_.yaw);
            out.pose.pose.orientation.w = std::cos(0.5 * latest_tf_pose_.yaw);
            out.twist.twist.linear.x = norm->twist.vx;
            out.twist.twist.linear.y = norm->twist.vy;
            out.twist.twist.angular.z = norm->twist.wz;
            norm_odom_pub_->publish(out);
        }
    }

    void onWbcCmd(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        latest_wbc_cmd_ = Twist2D{msg->linear.x, msg->linear.y, msg->angular.z};
        has_wbc_cmd_ = true;
        last_wbc_cmd_sec_ = now().seconds();
    }

    void triggerFault(const std::string& reason)
    {
        const bool newly_latched = !conditioner_.faultLatched();
        conditioner_.latchFault(reason);
        publishStatus("fault:" + reason);
        if (newly_latched)
        {
            RCLCPP_ERROR(get_logger(), "Chassis fault latched: %s (zeroing /cmd_vel)", reason.c_str());
            if (soft_estop_client_ && soft_estop_client_->service_is_ready())
            {
                auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
                req->data = true;
                soft_estop_client_->async_send_request(req);
            }
        }
    }

    void onFaultReport(const std_msgs::msg::String::SharedPtr msg)
    {
        if (const auto reason = classifyFaultReport(msg->data))
        {
            triggerFault(*reason);
        }
    }

    void onRuntimeLog(const std_msgs::msg::String::SharedPtr msg)
    {
        if (const auto reason = classifyRuntimeLog(msg->data))
        {
            triggerFault(*reason);
        }
    }

    void publishTfPose(const rclcpp::Time& stamp, const Pose2D& pose)
    {
        if (!publish_tf_ || !tf_broadcaster_)
        {
            return;
        }
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        if (world_frame_ != odom_frame_)
        {
            transforms.push_back(makeTransform(world_frame_, odom_frame_, stamp, Pose2D{}));
        }
        transforms.push_back(makeTransform(odom_frame_, base_frame_, stamp, pose));
        tf_broadcaster_->sendTransform(transforms);
    }

    // Constant-rate TF stabilizer & publisher (default 100 Hz) steps PoseStabilizer
    // continuously across W2-019's 10 Hz ~30 ms odometry stalls without retroactive
    // re-integration snaps when a delayed odom packet arrives.
    void onTfTick()
    {
        if (!has_tf_pose_ || !publish_tf_ || !tf_broadcaster_)
        {
            return;
        }
        const rclcpp::Time now_time = now();
        const double now_sec = now_time.seconds();
        const bool odom_fresh = (now_sec - latest_odom_recv_sec_) <= odom_timeout_sec_;
        const Twist2D twist = odom_fresh ? latest_raw_twist_ : Twist2D{};
        const bool pose_stationary =
            twist.linearNorm() < stationary_linear_threshold_ &&
            std::abs(twist.wz) < stationary_angular_threshold_;
        const Pose2D pub = pose_stabilizer_.update(latest_raw_pose_, twist, pose_stationary, now_sec);
        latest_tf_pose_ = pub;
        publishTfPose(now_time, pub);
    }

    void onTick()
    {
        const double now_sec = now().seconds();
        const bool odom_fresh =
            has_odom_ && (now_sec - latest_odom_.recv_sec <= odom_timeout_sec_);
        const bool cmd_fresh =
            has_wbc_cmd_ && (now_sec - last_wbc_cmd_sec_ <= command_timeout_sec_);

        if (has_odom_ && !odom_fresh && !conditioner_.faultLatched())
        {
            publishStatus("odom_timeout");
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Chassis odometry timed out (>%.2fs); holding zero /cmd_vel",
                odom_timeout_sec_);
        }

        const auto out = conditioner_.step(
            latest_wbc_cmd_,
            cmd_fresh,
            odom_fresh ? latest_odom_.twist : Twist2D{},
            odom_fresh,
            now_sec);
        command_active_ = !out.cmd.isZero();

        if (out.should_publish)
        {
            geometry_msgs::msg::Twist msg;
            msg.linear.x = out.cmd.vx;
            msg.linear.y = out.cmd.vy;
            msg.angular.z = out.cmd.wz;
            cmd_pub_->publish(msg);
        }
    }

    std::string chassis_odom_topic_;
    std::string wbc_cmd_topic_;
    std::string chassis_cmd_topic_;
    std::string fault_report_topic_;
    std::string runtime_log_topic_;
    std::string soft_estop_service_;
    bool use_soft_estop_service_{false};
    bool fault_on_runtime_log_{true};

    std::string world_frame_;
    std::string odom_frame_;
    std::string base_frame_;
    bool publish_tf_{true};
    bool publish_normalized_odom_{false};
    std::string normalized_odom_topic_;

    double command_hz_{50.0};
    double tf_publish_hz_{100.0};
    double command_timeout_sec_{0.25};
    double odom_timeout_sec_{0.25};

    OdomNormalizer normalizer_;
    PoseStabilizer pose_stabilizer_;
    VelocityConditioner conditioner_;

    double stationary_linear_threshold_{0.015};
    double stationary_angular_threshold_{0.025};
    bool command_active_{false};

    bool has_odom_{false};
    NormalizedOdom latest_odom_{};
    bool has_tf_pose_{false};
    Pose2D latest_raw_pose_{};
    Twist2D latest_raw_twist_{};
    Pose2D latest_tf_pose_{};
    double latest_odom_recv_sec_{0.0};
    bool has_wbc_cmd_{false};
    Twist2D latest_wbc_cmd_{};
    double last_wbc_cmd_sec_{0.0};
    std::string last_status_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr norm_odom_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr wbc_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr runtime_log_sub_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr soft_estop_client_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_fault_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr tf_timer_;
};

}  // namespace base_pose_sim

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<base_pose_sim::ChassisBridgeNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
