//
// Created for OCS2 Arm Controller - PoseBasedReferenceManager
//

#include "ocs2_controller_common/reference/PoseBasedReferenceManager.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <fstream>
#include <iomanip>
#include <limits>

#ifdef HAS_OCS2_WHEEL_HUMANOID
#include <ocs2_wheel_humanoid/mode/SwitchedHumanoidReferenceManager.h>
#endif

namespace ocs2::controller_common
{
    namespace
    {
        struct SCurveProfile
        {
            double jerk{1.0};
            double jerk_time{0.0};
            double constant_accel_time{0.0};
            double cruise_time{0.0};
            double minimum_duration{0.0};
        };

        SCurveProfile makeUnitSCurve(double max_velocity, double max_acceleration, double max_jerk)
        {
            constexpr double kEps = 1e-9;
            const double v = std::max(max_velocity, kEps);
            const double a = std::max(max_acceleration, kEps);
            const double j = std::max(max_jerk, kEps);

            SCurveProfile profile;
            profile.jerk = j;

            // Fastest acceleration ramp that respects both acceleration and velocity.
            if (v >= a * a / j)
            {
                profile.jerk_time = a / j;
                profile.constant_accel_time = v / a - profile.jerk_time;
            }
            else
            {
                profile.jerk_time = std::sqrt(v / j);
            }

            const auto accelDistance = [j](double tj, double ta)
            {
                return j * tj * tj * tj + 1.5 * j * tj * tj * ta +
                       0.5 * j * tj * ta * ta;
            };
            double accel_decel_distance =
                2.0 * accelDistance(profile.jerk_time, profile.constant_accel_time);

            if (accel_decel_distance < 1.0 - kEps)
            {
                const double peak_velocity =
                    j * profile.jerk_time * (profile.jerk_time + profile.constant_accel_time);
                profile.cruise_time = (1.0 - accel_decel_distance) / peak_velocity;
            }
            else
            {
                // The move is too short to reach the requested peak velocity.
                const double triangular_tj = std::cbrt(1.0 / (2.0 * j));
                if (triangular_tj <= a / j + kEps && j * triangular_tj * triangular_tj <= v + kEps)
                {
                    profile.jerk_time = triangular_tj;
                    profile.constant_accel_time = 0.0;
                }
                else
                {
                    profile.jerk_time = a / j;
                    // Solve 2*x_acc(tj, ta)=1 for the non-negative constant-acceleration time.
                    const double tj = profile.jerk_time;
                    const double qa = j * tj;
                    const double qb = 3.0 * j * tj * tj;
                    const double qc = 2.0 * j * tj * tj * tj - 1.0;
                    profile.constant_accel_time =
                        std::max(0.0, (-qb + std::sqrt(std::max(0.0, qb * qb - 4.0 * qa * qc))) /
                                          (2.0 * qa));
                }
                profile.cruise_time = 0.0;
            }

            profile.minimum_duration =
                4.0 * profile.jerk_time + 2.0 * profile.constant_accel_time + profile.cruise_time;
            return profile;
        }

        double sampleUnitSCurve(const SCurveProfile& profile, double elapsed, double actual_duration)
        {
            if (actual_duration <= 0.0 || profile.minimum_duration <= 0.0) return 1.0;
            if (elapsed <= 0.0) return 0.0;
            if (elapsed >= actual_duration) return 1.0;
            const double base_time = std::clamp(elapsed / actual_duration, 0.0, 1.0) * profile.minimum_duration;
            const double tj = profile.jerk_time;
            const double ta = profile.constant_accel_time;
            const double tv = profile.cruise_time;
            const double phase_durations[7] = {tj, ta, tj, tv, tj, ta, tj};
            const double phase_jerks[7] = {profile.jerk, 0.0, -profile.jerk, 0.0,
                                           -profile.jerk, 0.0, profile.jerk};

            double position = 0.0;
            double velocity = 0.0;
            double acceleration = 0.0;
            double remaining = base_time;
            for (size_t phase = 0; phase < 7 && remaining > 0.0; ++phase)
            {
                const double dt = std::min(remaining, phase_durations[phase]);
                const double jerk = phase_jerks[phase];
                position += velocity * dt + 0.5 * acceleration * dt * dt +
                            jerk * dt * dt * dt / 6.0;
                velocity += acceleration * dt + 0.5 * jerk * dt * dt;
                acceleration += jerk * dt;
                remaining -= dt;
            }
            return std::clamp(position, 0.0, 1.0);
        }

        double quaternionDistance(const vector_t& start, const vector_t& goal)
        {
            Eigen::Quaterniond q0(start(6), start(3), start(4), start(5));
            Eigen::Quaterniond q1(goal(6), goal(3), goal(4), goal(5));
            if (q0.norm() < 1e-9) q0 = Eigen::Quaterniond::Identity(); else q0.normalize();
            if (q1.norm() < 1e-9) q1 = q0; else q1.normalize();
            return 2.0 * std::acos(std::clamp(std::abs(q0.dot(q1)), 0.0, 1.0));
        }

        bool isZeroTwist(const geometry_msgs::msg::Twist& twist)
        {
            return std::abs(twist.linear.x) < 1e-9 && std::abs(twist.linear.y) < 1e-9 &&
                   std::abs(twist.linear.z) < 1e-9 && std::abs(twist.angular.x) < 1e-9 &&
                   std::abs(twist.angular.y) < 1e-9 && std::abs(twist.angular.z) < 1e-9;
        }
    } // namespace

    PoseBasedReferenceManager::PoseBasedReferenceManager(
        std::string topicPrefix,
        std::shared_ptr<ReferenceManagerInterface> referenceManagerPtr,
        Ocs2ReferenceTargetContext target_context)
        : ReferenceManagerDecorator(std::move(referenceManagerPtr)),
          topic_prefix_(std::move(topicPrefix)),
          target_context_(std::move(target_context))
    {
        dual_arm_mode_ = target_context_.dual_arm;

        base_frame_ = target_context_.base_frame;

        left_target_state_ = vector_t::Zero(7);
        right_target_state_ = vector_t::Zero(7);
        body_pose_7_xyzw_ = vector_t::Zero(7);
        body_pose_7_xyzw_(6) = 1.0; // identity quaternion (geometry_msgs order)
        head_pose_7_xyzw_ = vector_t::Zero(7);
        head_pose_7_xyzw_(6) = 1.0;
        base_pose_7_xyzw_ = vector_t::Zero(7);
        base_pose_7_xyzw_(6) = 1.0;

#ifdef HAS_LINA_PLANNING
        left_circle_curve_ = std::make_shared<planning::CircularCurver>();
        right_circle_curve_ = std::make_shared<planning::CircularCurver>();
        left_service_state_.arm_name = "left";
        left_service_state_.curve = left_circle_curve_;

        if (dual_arm_mode_)
        {
            right_service_state_.arm_name = "right";
            right_service_state_.curve = right_circle_curve_;
        }
#endif
    }

    void PoseBasedReferenceManager::setAcceptingTargets(bool accept)
    {
        accepting_targets_.store(accept, std::memory_order_release);
        if (!accept)
        {
            left_twist_active_ = false;
            right_twist_active_ = false;
            body_twist_active_ = false;
            head_twist_active_ = false;
        }
    }

    void PoseBasedReferenceManager::setStampedTargetHandlers(
        PoseStampedHandler left,
        PoseStampedHandler right,
        DualStampedHandler dual)
    {
        stamped_left_handler_ = std::move(left);
        stamped_right_handler_ = std::move(right);
        stamped_dual_handler_ = std::move(dual);
    }

    std::shared_ptr<tf2_ros::Buffer> PoseBasedReferenceManager::getTfBuffer() const
    {
        return tf_buffer_;
    }

    void PoseBasedReferenceManager::setupTfBuffer(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
    {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());

        std::string tf_topic = "tf";
        std::string tf_static_topic = "tf_static";
        if (!node->has_parameter("tf_topic"))
        {
            node->declare_parameter("tf_topic", tf_topic);
        }
        if (!node->has_parameter("tf_static_topic"))
        {
            node->declare_parameter("tf_static_topic", tf_static_topic);
        }
        tf_topic = node->get_parameter("tf_topic").as_string();
        tf_static_topic = node->get_parameter("tf_static_topic").as_string();

        tf_sub_ = node->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_topic, rclcpp::QoS(rclcpp::KeepLast(100)).best_effort().durability_volatile(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) { tfMsgCallback(msg, false); });
        tf_static_sub_ = node->create_subscription<tf2_msgs::msg::TFMessage>(
            tf_static_topic, rclcpp::QoS(rclcpp::KeepLast(100)).transient_local().reliable(),
            [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) { tfMsgCallback(msg, true); });

        RCLCPP_DEBUG(logger_,
                    "PoseBasedReferenceManager TF buffer on relative topics '%s' + '%s'",
                    tf_topic.c_str(), tf_static_topic.c_str());
    }

    void PoseBasedReferenceManager::tfMsgCallback(
        const tf2_msgs::msg::TFMessage::SharedPtr msg, bool is_static)
    {
        if (!tf_buffer_ || !msg)
        {
            return;
        }
        for (const auto& t : msg->transforms)
        {
            try
            {
                tf_buffer_->setTransform(t, "isaac_tf_authority", is_static);
            }
            catch (const tf2::TransformException& ex)
            {
                RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "setTransform failed: %s", ex.what());
            }
        }
    }

    void PoseBasedReferenceManager::subscribe(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
    {
        node_ = node;

        logger_ = node->get_logger();

        clock_ = node->get_clock();

        updateParam();

        setupTfBuffer(node);

        auto leftCallback = [this](const geometry_msgs::msg::Pose::SharedPtr msg)
        {
            leftPoseCallback(msg);
        };
        left_pose_subscriber_ = node->create_subscription<geometry_msgs::msg::Pose>(
            "left_target", 1, leftCallback);

        if (dual_arm_mode_)
        {
            auto rightCallback = [this](const geometry_msgs::msg::Pose::SharedPtr msg)
            {
                rightPoseCallback(msg);
            };
            right_pose_subscriber_ =
                node->create_subscription<geometry_msgs::msg::Pose>("right_target", 1,
                                                                    rightCallback);
        }

        auto leftStampedCallback =
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            leftPoseStampedCallback(msg);
        };
        left_pose_stamped_subscriber_ =
            node->create_subscription<geometry_msgs::msg::PoseStamped>(
                "left_target/stamped", 1, leftStampedCallback);

        left_twist_subscriber_ = node->create_subscription<geometry_msgs::msg::Twist>(
            "left_target/twist", 1,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) { leftTwistCallback(msg); });

        left_twist_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
            "left_target/twist/stamped", 1,
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { leftTwistStampedCallback(msg); });

        left_relative_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
            "left_target/relative", 1,
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { leftRelativeCallback(msg); });

        if (dual_arm_mode_)
        {
            auto rightStampedCallback =
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
            {
                rightPoseStampedCallback(msg);
            };
            right_pose_stamped_subscriber_ =
                node->create_subscription<geometry_msgs::msg::PoseStamped>(
                    "right_target/stamped", 1, rightStampedCallback);

            right_twist_subscriber_ = node->create_subscription<geometry_msgs::msg::Twist>(
                "right_target/twist", 1,
                [this](const geometry_msgs::msg::Twist::SharedPtr msg) { rightTwistCallback(msg); });

            right_twist_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "right_target/twist/stamped", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { rightTwistStampedCallback(msg); });

            right_relative_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "right_target/relative", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { rightRelativeCallback(msg); });
        }
        if (target_context_.body_target_enabled)
        {
            body_pose_subscriber_ = node->create_subscription<geometry_msgs::msg::Pose>(
                "body_target", 1,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg) { bodyPoseCallback(msg); });
            body_pose_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
                "body_target/stamped", 1,
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { bodyPoseStampedCallback(msg); });
        }
        if (target_context_.head_target_enabled)
        {
            head_pose_subscriber_ = node->create_subscription<geometry_msgs::msg::Pose>(
                "head_target", 1,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg) { headPoseCallback(msg); });
            head_pose_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
                "head_target/stamped", 1,
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { headPoseStampedCallback(msg); });
        }
        if (target_context_.base_target_enabled)
        {
            base_pose_subscriber_ = node->create_subscription<geometry_msgs::msg::Pose>(
                "base_target", 1,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg) { basePoseCallback(msg); });
            base_pose_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
                "base_target/stamped", 1,
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { basePoseStampedCallback(msg); });
        }
        // 删除圆弧订阅者，添加Service
#ifdef HAS_LINA_PLANNING
        auto leftServiceCallback =
            [this](const std::shared_ptr<rmw_request_id_t> request_header,
                   const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
                   std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response)
        {
            this->handleLeftCircleService(request_header, request, response);
        };

        left_circle_service_ = node->create_service<arms_ros2_control_msgs::srv::ExecuteCircle>(
            "execute_left_circle",
            leftServiceCallback);

        if (dual_arm_mode_)
        {
            auto rightServiceCallback =
                [this](const std::shared_ptr<rmw_request_id_t> request_header,
                       const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
                       std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response)
            {
                this->handleRightCircleService(request_header, request, response);
            };

            right_circle_service_ = node->create_service<arms_ros2_control_msgs::srv::ExecuteCircle>(
                "execute_right_circle",
                rightServiceCallback);
        }
#else
        RCLCPP_WARN(logger_,
                    "lina_planning not available, circle execution services are disabled");
#endif


        if (dual_arm_mode_)
        {
            auto dualTargetStampedCallback =
                [this](const nav_msgs::msg::Path::SharedPtr msg)
            {
                this->dualTargetStampedCallback(msg);
            };
            dual_target_stamped_subscriber_ =
                node->create_subscription<nav_msgs::msg::Path>(
                    "dual_target/stamped", 1, dualTargetStampedCallback);
        }

        auto pathCallback = [this](const nav_msgs::msg::Path::SharedPtr msg)
        {
            this->pathCallback(msg);
        };
        path_subscriber_ = node->create_subscription<nav_msgs::msg::Path>(
            "target_path", 1, pathCallback);

        auto executePathCallback =
            [this](const std::shared_ptr<rmw_request_id_t> request_header,
                   const std::shared_ptr<arms_ros2_control_msgs::srv::ExecutePath::Request> request,
                   std::shared_ptr<arms_ros2_control_msgs::srv::ExecutePath::Response> response)
        {
            (void)request_header;
            this->handleExecutePathService(request, response);
        };
        execute_path_service_ = node->create_service<arms_ros2_control_msgs::srv::ExecutePath>(
            "execute_path", executePathCallback);

        left_target_publisher_ =
            node->create_publisher<geometry_msgs::msg::PoseStamped>(
                "left_current_target", 1);

        if (dual_arm_mode_)
        {
            right_target_publisher_ =
                node->create_publisher<geometry_msgs::msg::PoseStamped>(
                    "right_current_target", 1);
        }

        if (target_context_.body_target_enabled)
        {
            body_target_publisher_ =
                node->create_publisher<geometry_msgs::msg::PoseStamped>(
                    "body_current_target", 1);
            body_relative_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "body_target/relative", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    bodyRelativeCallback(msg);
                });
            body_twist_subscriber_ = node->create_subscription<geometry_msgs::msg::Twist>(
                "body_target/twist", 1,
                [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                    bodyTwistCallback(msg);
                });
            body_twist_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "body_target/twist/stamped", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    bodyTwistStampedCallback(msg);
                });
        }
        if (target_context_.head_target_enabled)
        {
            head_target_publisher_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
                "head_current_target", 1);
            head_relative_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "head_target/relative", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    headRelativeCallback(msg);
                });
            head_twist_subscriber_ = node->create_subscription<geometry_msgs::msg::Twist>(
                "head_target/twist", 1,
                [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                    headTwistCallback(msg);
                });
            head_twist_stamped_subscriber_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
                "head_target/twist/stamped", 1,
                [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    headTwistStampedCallback(msg);
                });
        }
        if (target_context_.base_target_enabled)
        {
            base_target_publisher_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
                "base_current_target", 1);
        }
    }

    int PoseBasedReferenceManager::effectiveTargetStateDim() const
    {
        if (isWheelHumanoidTargetLayout())
        {
            return target_context_.wheelHumanoidTargetStateDim();
        }
        if (target_context_.reference_target_state_dim > 0)
        {
            return target_context_.reference_target_state_dim;
        }
        return dual_arm_mode_ ? 14 : 7;
    }

    vector_t PoseBasedReferenceManager::identityBodyPose7() const
    {
        vector_t b = vector_t::Zero(7);
        b(6) = 1.0;
        return b;
    }

    vector_t PoseBasedReferenceManager::bodySegmentForAssembly() const
    {
        if (!target_context_.body_pose_from_current_state &&
            target_context_.body_target_enabled)
        {
            return identityBodyPose7();
        }
        return body_pose_7_xyzw_;
    }

    bool PoseBasedReferenceManager::isWheelHumanoidTargetLayout() const
    {
        return dual_arm_mode_ &&
            (target_context_.body_target_enabled || target_context_.head_target_enabled ||
             target_context_.base_target_enabled);
    }

    vector_t PoseBasedReferenceManager::assembleDualArmReferenceState(const vector_t& left7, const vector_t& right7) const
    {
        if (isWheelHumanoidTargetLayout())
        {
            return assembleWheelHumanoidTargetState(
                left7, right7, bodySegmentForAssembly(), head_pose_7_xyzw_, base_pose_7_xyzw_,
                target_context_.body_target_enabled, target_context_.head_target_enabled,
                target_context_.base_target_enabled);
        }
        vector_t s = vector_t::Zero(14);
        s.segment(0, 7) = left7;
        s.segment(7, 7) = right7;
        return s;
    }

    vector_t PoseBasedReferenceManager::assembleWheelHumanoidTargetState(const vector_t& left_pose7_xyzw,
                                                                         const vector_t& right_pose7_xyzw,
                                                                         const vector_t& body_pose7_xyzw,
                                                                         const vector_t& head_pose7_xyzw,
                                                                         const vector_t& base_pose7_xyzw,
                                                                         bool body_target_enabled,
                                                                         bool head_target_enabled,
                                                                         bool base_target_enabled)
    {
        const int dim = Ocs2ReferenceTargetContext::kDualArmTargetDim +
            (body_target_enabled ? Ocs2ReferenceTargetContext::kPoseTargetDim : 0) +
            (head_target_enabled ? Ocs2ReferenceTargetContext::kPoseTargetDim : 0) +
            (base_target_enabled ? Ocs2ReferenceTargetContext::kPoseTargetDim : 0);
        vector_t s = vector_t::Zero(dim);
        s.segment(0, 7) = left_pose7_xyzw.head<7>();
        s.segment(7, 7) = right_pose7_xyzw.head<7>();
        int offset = Ocs2ReferenceTargetContext::kDualArmTargetDim;
        if (body_target_enabled) {
            s.segment(offset, 7) = body_pose7_xyzw.head<7>();
            offset += Ocs2ReferenceTargetContext::kPoseTargetDim;
        }
        if (head_target_enabled) {
            s.segment(offset, 7) = head_pose7_xyzw.head<7>();
            offset += Ocs2ReferenceTargetContext::kPoseTargetDim;
        }
        if (base_target_enabled) {
            s.segment(offset, 7) = base_pose7_xyzw.head<7>();
        }
        return s;
    }

    vector_t PoseBasedReferenceManager::interpolatePose7(const vector_t& start,
                                                       const vector_t& goal,
                                                       double alpha)
    {
        const double a = std::clamp(alpha, 0.0, 1.0);
        vector_t out = vector_t::Zero(7);
        out.segment<3>(0) = (1.0 - a) * start.segment<3>(0) + a * goal.segment<3>(0);

        Eigen::Quaterniond q0(start(6), start(3), start(4), start(5));
        Eigen::Quaterniond q1(goal(6), goal(3), goal(4), goal(5));
        if (q0.norm() < 1e-9)
        {
            q0 = Eigen::Quaterniond::Identity();
        }
        else
        {
            q0.normalize();
        }
        if (q1.norm() < 1e-9)
        {
            q1 = q0;
        }
        else
        {
            q1.normalize();
        }
        if (q0.dot(q1) < 0.0)
        {
            q1.coeffs() *= -1.0;
        }

        Eigen::Quaterniond q = q0.slerp(a, q1);
        q.normalize();
        out(3) = q.x();
        out(4) = q.y();
        out(5) = q.z();
        out(6) = q.w();
        return out;
    }

    vector_t PoseBasedReferenceManager::samplePose7Path(const std::vector<vector_t>& path,
                                                        double alpha)
    {
        if (path.empty())
        {
            vector_t identity = vector_t::Zero(7);
            identity(6) = 1.0;
            return identity;
        }
        if (path.size() == 1)
        {
            return path.front();
        }
        const double global_alpha = std::clamp(alpha, 0.0, 1.0);
        const size_t num_segments = path.size() - 1;
        const double segment_size = 1.0 / static_cast<double>(num_segments);
        size_t segment_idx = static_cast<size_t>(global_alpha / segment_size);
        segment_idx = std::min(segment_idx, num_segments - 1);
        const double segment_start = static_cast<double>(segment_idx) * segment_size;
        const double local_alpha = std::clamp((global_alpha - segment_start) / segment_size, 0.0, 1.0);
        return interpolatePose7(path[segment_idx], path[segment_idx + 1], local_alpha);
    }

    bool PoseBasedReferenceManager::isMobileBaseFreeMode() const
    {
#ifdef HAS_OCS2_WHEEL_HUMANOID
        if (isWheelHumanoidTargetLayout())
        {
            const auto* sw = dynamic_cast<const ::ocs2::wheel_humanoid::SwitchedHumanoidReferenceManager*>(
                referenceManagerPtr_.get());
            if (sw != nullptr)
            {
                return sw->getHumanoidMode(current_observation_.time).baseMode ==
                       ::ocs2::wheel_humanoid::BaseMode::MOBILE;
            }
        }
#endif
        return false;
    }

    double PoseBasedReferenceManager::minimumPoseDuration(const vector_t& start, const vector_t& goal) const
    {
        constexpr double kEps = 1e-9;
        const double distance = (goal.head<3>() - start.head<3>()).norm();
        const double angle = quaternionDistance(start, goal);

        double lin_vel = moveL_max_linear_velocity_;
        double lin_acc = moveL_max_linear_acceleration_;
        double lin_jerk = moveL_max_linear_jerk_;
        if (isMobileBaseFreeMode() && distance > moveL_mobile_distance_threshold_)
        {
            if (moveL_mobile_max_linear_velocity_ > 0.0)
                lin_vel = std::min(lin_vel, moveL_mobile_max_linear_velocity_);
            if (moveL_mobile_max_linear_acceleration_ > 0.0)
                lin_acc = std::min(lin_acc, moveL_mobile_max_linear_acceleration_);
            if (moveL_mobile_max_linear_jerk_ > 0.0)
                lin_jerk = std::min(lin_jerk, moveL_mobile_max_linear_jerk_);
        }

        double path_velocity = std::numeric_limits<double>::infinity();
        double path_acceleration = std::numeric_limits<double>::infinity();
        double path_jerk = std::numeric_limits<double>::infinity();
        if (distance > kEps)
        {
            path_velocity = std::min(path_velocity, lin_vel / distance);
            path_acceleration = std::min(path_acceleration, lin_acc / distance);
            path_jerk = std::min(path_jerk, lin_jerk / distance);
        }
        if (angle > kEps)
        {
            path_velocity = std::min(path_velocity, moveL_max_angular_velocity_ / angle);
            path_acceleration = std::min(path_acceleration, moveL_max_angular_acceleration_ / angle);
            path_jerk = std::min(path_jerk, moveL_max_angular_jerk_ / angle);
        }
        if (!std::isfinite(path_velocity)) return 0.0;
        return makeUnitSCurve(path_velocity, path_acceleration, path_jerk).minimum_duration;
    }

    double PoseBasedReferenceManager::samplePoseProgress(const vector_t& start, const vector_t& goal,
                                                         double elapsed, double duration) const
    {
        constexpr double kEps = 1e-9;
        const double distance = (goal.head<3>() - start.head<3>()).norm();
        const double angle = quaternionDistance(start, goal);
        if (distance <= kEps && angle <= kEps) return 1.0;

        double lin_vel = moveL_max_linear_velocity_;
        double lin_acc = moveL_max_linear_acceleration_;
        double lin_jerk = moveL_max_linear_jerk_;
        if (isMobileBaseFreeMode() && distance > moveL_mobile_distance_threshold_)
        {
            if (moveL_mobile_max_linear_velocity_ > 0.0)
                lin_vel = std::min(lin_vel, moveL_mobile_max_linear_velocity_);
            if (moveL_mobile_max_linear_acceleration_ > 0.0)
                lin_acc = std::min(lin_acc, moveL_mobile_max_linear_acceleration_);
            if (moveL_mobile_max_linear_jerk_ > 0.0)
                lin_jerk = std::min(lin_jerk, moveL_mobile_max_linear_jerk_);
        }

        double path_velocity = std::numeric_limits<double>::infinity();
        double path_acceleration = std::numeric_limits<double>::infinity();
        double path_jerk = std::numeric_limits<double>::infinity();
        if (distance > kEps)
        {
            path_velocity = std::min(path_velocity, lin_vel / distance);
            path_acceleration = std::min(path_acceleration, lin_acc / distance);
            path_jerk = std::min(path_jerk, lin_jerk / distance);
        }
        if (angle > kEps)
        {
            path_velocity = std::min(path_velocity, moveL_max_angular_velocity_ / angle);
            path_acceleration = std::min(path_acceleration, moveL_max_angular_acceleration_ / angle);
            path_jerk = std::min(path_jerk, moveL_max_angular_jerk_ / angle);
        }
        return sampleUnitSCurve(makeUnitSCurve(path_velocity, path_acceleration, path_jerk), elapsed, duration);
    }

    void PoseBasedReferenceManager::resetArmReferenceBuffer(ArmReferenceBuffer& buffer,
                                                            const vector_t& pose,
                                                            double time)
    {
        buffer.startTime = time;
        buffer.duration = 0.0;
        buffer.path = {pose};
        buffer.segmentDurations.clear();
    }

    void PoseBasedReferenceManager::setArmReferenceBufferFromWaypoints(
        ArmReferenceBuffer& buffer,
        const vector_t& fallback_start_pose,
        const std::vector<vector_t>& waypoints,
        double start_time,
        double duration)
    {
        const bool has_active_old_path = isArmReferenceBufferActive(buffer, start_time);
        const vector_t start_pose =
            has_active_old_path ? sampleArmReferenceBuffer(buffer, fallback_start_pose, start_time) : fallback_start_pose;

        buffer.startTime = start_time;
        buffer.path.clear();
        buffer.path.reserve(waypoints.size() + 1);
        buffer.path.push_back(start_pose);
        buffer.path.insert(buffer.path.end(), waypoints.begin(), waypoints.end());

        buffer.segmentDurations.clear();
        buffer.segmentDurations.reserve(waypoints.size());
        double minimum_total = 0.0;
        for (size_t i = 0; i + 1 < buffer.path.size(); ++i)
        {
            const double segment_minimum = minimumPoseDuration(buffer.path[i], buffer.path[i + 1]);
            buffer.segmentDurations.push_back(segment_minimum);
            minimum_total += segment_minimum;
        }

        const double requested = std::max(duration, 0.0);
        const double actual_total = moveL_auto_extend_duration_ ? std::max(requested, minimum_total) : requested;
        if (minimum_total > 1e-9)
        {
            const double scale = actual_total / minimum_total;
            for (double& segment_duration : buffer.segmentDurations) segment_duration *= scale;
        }
        else if (!buffer.segmentDurations.empty())
        {
            const double equal_duration = actual_total / static_cast<double>(buffer.segmentDurations.size());
            std::fill(buffer.segmentDurations.begin(), buffer.segmentDurations.end(), equal_duration);
        }
        buffer.duration = actual_total;
        if (moveL_auto_extend_duration_ && actual_total > requested + 1e-6)
        {
            RCLCPP_INFO(logger_, "MoveL duration extended from %.3fs to %.3fs to satisfy limits",
                        requested, actual_total);
        }
    }

    vector_t PoseBasedReferenceManager::sampleArmReferenceBuffer(const ArmReferenceBuffer& buffer,
                                                                 const vector_t& fallback_pose,
                                                                 double time) const
    {
        if (buffer.path.empty())
        {
            return fallback_pose;
        }
        if (buffer.duration <= 0.0)
        {
            return fallback_pose;
        }
        const double end_time = buffer.startTime + buffer.duration;
        if (time >= end_time)
        {
            return fallback_pose;
        }
        double elapsed = std::max(0.0, time - buffer.startTime);
        for (size_t i = 0; i < buffer.segmentDurations.size(); ++i)
        {
            const double segment_duration = buffer.segmentDurations[i];
            if (elapsed <= segment_duration || i + 1 == buffer.segmentDurations.size())
            {
                const double progress = samplePoseProgress(
                    buffer.path[i], buffer.path[i + 1], elapsed, segment_duration);
                return interpolatePose7(buffer.path[i], buffer.path[i + 1], progress);
            }
            elapsed -= segment_duration;
        }
        return buffer.path.back();
    }

    bool PoseBasedReferenceManager::isArmReferenceBufferActive(const ArmReferenceBuffer& buffer,
                                                               double time) const
    {
        return !buffer.path.empty() && buffer.duration > 0.0 && time < buffer.startTime + buffer.duration;
    }

    bool PoseBasedReferenceManager::anyReferenceBufferActive(double time) const
    {
        if (isArmReferenceBufferActive(left_arm_reference_buffer_, time))
        {
            return true;
        }
        if (dual_arm_mode_ && isArmReferenceBufferActive(right_arm_reference_buffer_, time))
        {
            return true;
        }
        if (target_context_.body_target_enabled &&
            isArmReferenceBufferActive(body_reference_buffer_, time))
        {
            return true;
        }
        if (target_context_.head_target_enabled &&
            isArmReferenceBufferActive(head_reference_buffer_, time))
        {
            return true;
        }
        if (target_context_.base_target_enabled &&
            isArmReferenceBufferActive(base_reference_buffer_, time))
        {
            return true;
        }
        return false;
    }

    void PoseBasedReferenceManager::rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(
        double start_time, double minimum_duration)
    {
        double end_time = start_time + std::max(minimum_duration, 0.0);
        const auto extend_end_time = [&end_time, start_time](const ArmReferenceBuffer& buffer)
        {
            const double buffer_end_time = buffer.startTime + buffer.duration;
            if (!buffer.path.empty() && buffer.duration > 0.0 && buffer_end_time > start_time)
            {
                end_time = std::max(end_time, buffer_end_time);
            }
        };
        extend_end_time(left_arm_reference_buffer_);
        if (dual_arm_mode_)
        {
            extend_end_time(right_arm_reference_buffer_);
        }
        if (target_context_.body_target_enabled)
        {
            extend_end_time(body_reference_buffer_);
        }
        if (target_context_.head_target_enabled)
        {
            extend_end_time(head_reference_buffer_);
        }
        if (target_context_.base_target_enabled)
        {
            extend_end_time(base_reference_buffer_);
        }
        rebuildTargetTrajectoriesFromArmReferenceBuffers(start_time, end_time);
    }

    void PoseBasedReferenceManager::rebuildTargetTrajectoriesFromArmReferenceBuffers(double start_time,
                                                                                     double end_time)
    {
        const double actual_end_time = std::max(end_time, start_time + moveL_sample_interval_);
        // 按约 40ms 间隔估算离散点数，至少 2 个点（起点与终点）以便计算 dt。
        const size_t num_samples = std::max(
            static_cast<size_t>(std::ceil((actual_end_time - start_time) / moveL_sample_interval_)) + 1,
            static_cast<size_t>(2));
        const double dt = (actual_end_time - start_time) / static_cast<double>(num_samples - 1);

        scalar_array_t time_trajectory;
        vector_array_t state_trajectory;
        time_trajectory.reserve(num_samples);
        state_trajectory.reserve(num_samples);

        const bool wheel_humanoid = isWheelHumanoidTargetLayout();

        for (size_t i = 0; i < num_samples; ++i)
        {
            const double t = start_time + static_cast<double>(i) * dt;
            const vector_t left_pose = sampleArmReferenceBuffer(left_arm_reference_buffer_, left_target_state_, t);
            const vector_t right_pose = dual_arm_mode_
                ? sampleArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, t)
                : vector_t::Zero(7);

            vector_t state;
            if (wheel_humanoid && dual_arm_mode_)
            {
                const vector_t body_pose =
                    sampleArmReferenceBuffer(body_reference_buffer_, bodySegmentForAssembly(), t);
                const vector_t head_pose =
                    sampleArmReferenceBuffer(head_reference_buffer_, head_pose_7_xyzw_, t);
                const vector_t base_pose =
                    sampleArmReferenceBuffer(base_reference_buffer_, base_pose_7_xyzw_, t);
                state = assembleWheelHumanoidTargetState(
                    left_pose, right_pose, body_pose, head_pose, base_pose,
                    target_context_.body_target_enabled, target_context_.head_target_enabled,
                    target_context_.base_target_enabled);
            }
            else if (dual_arm_mode_)
            {
                state = assembleDualArmReferenceState(left_pose, right_pose);
            }
            else
            {
                state = left_pose;
            }

            time_trajectory.push_back(t);
            state_trajectory.push_back(state);
        }

        vector_array_t input_trajectory(num_samples, vector_t::Zero(target_context_.input_dim));
        TargetTrajectories target_trajectories(time_trajectory, state_trajectory, input_trajectory);
        publishTargetTrajectories(std::move(target_trajectories));
        publishCurrentTargets();
    }

    void PoseBasedReferenceManager::setBodyPoseReference(const vector_t& body_pose_xyzw_7)
    {
        if (body_pose_xyzw_7.size() >= 7)
        {
            body_pose_7_xyzw_ = body_pose_xyzw_7.head<7>();
        }
    }

    void PoseBasedReferenceManager::setBodyPoseTargetOnly(const vector_t& body_pose_xyzw_7, bool update_target_trajectory)
    {
        if (body_pose_xyzw_7.size() < 7)
        {
            return;
        }

        const vector_t previous_body_target_state = body_pose_7_xyzw_;
        body_twist_active_ = false;
        body_latched_twist_ = geometry_msgs::msg::Twist{};
        body_pose_7_xyzw_ = body_pose_xyzw_7.head<7>();

        if (update_target_trajectory)
        {
            updateBodyTrajectory(previous_body_target_state);
        }
    }

    void PoseBasedReferenceManager::setHeadPoseReference(const vector_t& head_pose_xyzw_7)
    {
        if (head_pose_xyzw_7.size() >= 7)
        {
            head_pose_7_xyzw_ = head_pose_xyzw_7.head<7>();
        }
    }

    void PoseBasedReferenceManager::setBasePoseReference(const vector_t& base_pose_xyzw_7)
    {
        if (base_pose_xyzw_7.size() >= 7)
        {
            base_pose_7_xyzw_ = base_pose_xyzw_7.head<7>();
        }
    }

    void PoseBasedReferenceManager::setBasePoseTargetOnly(const vector_t& base_pose_xyzw_7,
                                                           bool update_target_trajectory,
                                                           bool interpolate)
    {
        if (base_pose_xyzw_7.size() < 7 || !target_context_.base_target_enabled)
        {
            return;
        }
        const vector_t previous_base_target_state = base_pose_7_xyzw_;
        base_pose_7_xyzw_ = base_pose_xyzw_7.head<7>();

        if (!update_target_trajectory)
        {
            return;
        }
        if (interpolate)
        {
            updateBaseTrajectory(previous_base_target_state);
            return;
        }

        // Immediate reset: drop any running base moveL and rebuild from the new pose.
        const double t = current_observation_.time;
        resetArmReferenceBuffer(base_reference_buffer_, base_pose_7_xyzw_, t);
        if (anyReferenceBufferActive(t))
        {
            rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
        }
        else
        {
            updateTargetTrajectory();
        }
        publishCurrentTargets("base");
    }

    void PoseBasedReferenceManager::setHeadPoseTargetOnly(const vector_t& head_pose_xyzw_7,
                                                           bool update_target_trajectory)
    {
        if (head_pose_xyzw_7.size() < 7 || !target_context_.head_target_enabled)
        {
            return;
        }
        head_twist_active_ = false;
        head_latched_twist_ = geometry_msgs::msg::Twist{};
        head_pose_7_xyzw_ = head_pose_xyzw_7.head<7>();
        const double t = current_observation_.time;
        resetArmReferenceBuffer(head_reference_buffer_, head_pose_7_xyzw_, t);
        if (update_target_trajectory)
        {
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
        }
    }

    void PoseBasedReferenceManager::publishCurrentTargetsFromCache()
    {
        publishCurrentTargets();
    }

    void PoseBasedReferenceManager::setCoupledRightMarkerFromLeftPose(const vector_t& left_pose7_xyzw, bool publish)
    {
#ifndef HAS_OCS2_WHEEL_HUMANOID
        (void)left_pose7_xyzw;
        (void)publish;
#else
        if (!dual_arm_mode_ || left_pose7_xyzw.size() < 7) {
            return;
        }
        auto* sw = dynamic_cast<::ocs2::wheel_humanoid::SwitchedHumanoidReferenceManager*>(referenceManagerPtr_.get());
        if (sw == nullptr || !sw->hasCapturedCoupling()) {
            return;
        }
        const scalar_t t = current_observation_.time;
        if (!sw->isBimanualCoupled(t)) {
            return;
        }
        const auto [relPos, relQuatRaw] = sw->getCouplingParameters(t);
        Eigen::Quaternion<scalar_t> relQuat = relQuatRaw;
        if (relQuat.norm() < 1e-9) {
            return;
        }
        relQuat.normalize();

        Eigen::Quaternion leftQuat(left_pose7_xyzw(6), left_pose7_xyzw(3), left_pose7_xyzw(4),
                                             left_pose7_xyzw(5));
        if (leftQuat.norm() < 1e-9) {
            return;
        }
        leftQuat.normalize();

        if (!armExternalCommandAllowed(false))
        {
            return;
        }
        const Eigen::Matrix<scalar_t, 3, 1> rightPos = left_pose7_xyzw.head<3>() + leftQuat * relPos;
        const Eigen::Quaternion<scalar_t> rightQuat = (leftQuat * relQuat).normalized();
        right_target_state_.head<3>() = rightPos;
        right_target_state_(3) = rightQuat.x();
        right_target_state_(4) = rightQuat.y();
        right_target_state_(5) = rightQuat.z();
        right_target_state_(6) = rightQuat.w();
        if (publish) {
            publishCurrentTargets("right");
        }
#endif
    }

    void PoseBasedReferenceManager::setCurrentObservation(
        const SystemObservation& observation)
    {
        std::unique_lock lock(arm_target_mutex_, std::try_to_lock);
        if (!lock.owns_lock())
        {
            return;
        }
        clearTwistLatchIfTimedOut();

        double dt = 0.0;
        if (has_observation_time_)
        {
            dt = observation.time - last_observation_time_;
        }
        current_observation_ = observation;
        last_observation_time_ = observation.time;
        has_observation_time_ = true;

        if (dt > 0.0 && dt < 1.0)
        {
            integrateLatchedTwists(dt);
        }
    }

    void PoseBasedReferenceManager::updateTargetTrajectory()
    {
        vector_t combined_target_state;
        if (dual_arm_mode_)
        {
            combined_target_state = assembleDualArmReferenceState(left_target_state_, right_target_state_);
        }
        else
        {
            combined_target_state = left_target_state_;
        }

        double target_time = current_observation_.time;

        scalar_array_t time_trajectory = {target_time};
        vector_array_t state_trajectory = {combined_target_state};
        vector_array_t input_trajectory(
            1, vector_t::Zero(target_context_.input_dim));

        TargetTrajectories target_trajectories(time_trajectory, state_trajectory,
                                               input_trajectory);

        publishTargetTrajectories(std::move(target_trajectories));
    }

    void PoseBasedReferenceManager::updateTrajectory(
        const vector_t& previous_left_target_state,
        const vector_t& previous_right_target_state)
    {
        // dual_target/stamped 等双臂 moveL 必须写入 per-arm buffer。
        // 否则后续单臂 continuous（裸 left/right_target）会因 buffer 空闲走
        // updateTargetTrajectory()，把另一臂尚未结束的插值轨迹压成终点而加速。
        const double start_time = current_observation_.time;
        setArmReferenceBufferFromWaypoints(
            left_arm_reference_buffer_, previous_left_target_state, {left_target_state_},
            start_time, moveL_duration_);
        if (dual_arm_mode_)
        {
            setArmReferenceBufferFromWaypoints(
                right_arm_reference_buffer_, previous_right_target_state, {right_target_state_},
                start_time, moveL_duration_);
        }
        else
        {
            resetArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, start_time);
        }
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
    }

    void PoseBasedReferenceManager::updateTrajectoryWithBody(
        const vector_t& previous_left_target_state,
        const vector_t& previous_right_target_state,
        const vector_t& previous_body_target_state)
    {
        if (!target_context_.body_target_enabled)
        {
            updateTrajectory(previous_left_target_state, previous_right_target_state);
            return;
        }

        double actual_duration = moveL_duration_;
        if (moveL_auto_extend_duration_)
        {
            actual_duration = std::max(actual_duration, minimumPoseDuration(previous_left_target_state, left_target_state_));
            actual_duration = std::max(actual_duration, minimumPoseDuration(previous_right_target_state, right_target_state_));
            actual_duration = std::max(actual_duration, minimumPoseDuration(previous_body_target_state, body_pose_7_xyzw_));
        }

        const double start_time = current_observation_.time;
        setArmReferenceBufferFromWaypoints(
            left_arm_reference_buffer_, previous_left_target_state, {left_target_state_},
            start_time, actual_duration);
        setArmReferenceBufferFromWaypoints(
            right_arm_reference_buffer_, previous_right_target_state, {right_target_state_},
            start_time, actual_duration);
        setArmReferenceBufferFromWaypoints(
            body_reference_buffer_, previous_body_target_state, {body_pose_7_xyzw_},
            start_time, actual_duration);
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, actual_duration);
    }

    void PoseBasedReferenceManager::updateBodyTrajectory(const vector_t& previous_body_target_state)
    {
        if (!target_context_.body_target_enabled)
        {
            updateTargetTrajectory();
            return;
        }

        const double start_time = current_observation_.time;
        setArmReferenceBufferFromWaypoints(
            body_reference_buffer_, previous_body_target_state, {body_pose_7_xyzw_},
            start_time, moveL_duration_);
        // Preserve any active left/right moveL by rebuilding from all buffers.
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
    }

    void PoseBasedReferenceManager::updateHeadTrajectory(const vector_t& previous_head_target_state)
    {
        if (!target_context_.head_target_enabled)
        {
            updateTargetTrajectory();
            return;
        }
        const double start_time = current_observation_.time;
        setArmReferenceBufferFromWaypoints(
            head_reference_buffer_, previous_head_target_state, {head_pose_7_xyzw_},
            start_time, moveL_duration_);
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
    }

    void PoseBasedReferenceManager::updateBaseTrajectory(const vector_t& previous_base_target_state)
    {
        if (!target_context_.base_target_enabled)
        {
            updateTargetTrajectory();
            return;
        }
        const double start_time = current_observation_.time;
        setArmReferenceBufferFromWaypoints(
            base_reference_buffer_, previous_base_target_state, {base_pose_7_xyzw_},
            start_time, moveL_duration_);
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
    }

    void PoseBasedReferenceManager::updateParam()
    {
        trajectory_duration_ = std::max(0.0,
            node_->get_parameter("movel_trajectory_duration").as_double());
        moveL_duration_ = std::max(0.0, node_->get_parameter("movel_duration").as_double());
        moveL_sample_interval_ = std::max(1e-3, node_->get_parameter("movel_sample_interval").as_double());
        moveL_max_linear_velocity_ = std::max(1e-6, node_->get_parameter("movel_max_linear_velocity").as_double());
        moveL_max_linear_acceleration_ = std::max(1e-6, node_->get_parameter("movel_max_linear_acceleration").as_double());
        moveL_max_linear_jerk_ = std::max(1e-6, node_->get_parameter("movel_max_linear_jerk").as_double());
        moveL_max_angular_velocity_ = std::max(1e-6, node_->get_parameter("movel_max_angular_velocity").as_double());
        moveL_max_angular_acceleration_ = std::max(1e-6, node_->get_parameter("movel_max_angular_acceleration").as_double());
        moveL_max_angular_jerk_ = std::max(1e-6, node_->get_parameter("movel_max_angular_jerk").as_double());
        moveL_auto_extend_duration_ = node_->get_parameter("movel_auto_extend_duration").as_bool();
        if (node_->has_parameter("movel_mobile_max_linear_velocity"))
            moveL_mobile_max_linear_velocity_ = std::max(0.0, node_->get_parameter("movel_mobile_max_linear_velocity").as_double());
        if (node_->has_parameter("movel_mobile_max_linear_acceleration"))
            moveL_mobile_max_linear_acceleration_ = std::max(0.0, node_->get_parameter("movel_mobile_max_linear_acceleration").as_double());
        if (node_->has_parameter("movel_mobile_max_linear_jerk"))
            moveL_mobile_max_linear_jerk_ = std::max(0.0, node_->get_parameter("movel_mobile_max_linear_jerk").as_double());
        if (node_->has_parameter("movel_mobile_distance_threshold"))
            moveL_mobile_distance_threshold_ = std::max(0.0, node_->get_parameter("movel_mobile_distance_threshold").as_double());
    }

    namespace
    {
        vector_t transformCoupledPose(const vector_t& pose, const Eigen::Isometry3d& offset)
        {
            const Eigen::Quaterniond orientation = Eigen::Quaterniond(pose.tail<4>()).normalized();
            vector_t result(7);
            result.head<3>() = pose.head<3>() + orientation * offset.translation();
            result.tail<4>() = (orientation * Eigen::Quaterniond(offset.linear())).normalized().coeffs();
            return result;
        }
    }

    void PoseBasedReferenceManager::cacheTargetTrajectoriesSnapshot(
        const TargetTrajectories& target_trajectories)
    {
        std::atomic_store_explicit(
            &latest_target_trajectories_,
            std::make_shared<const TargetTrajectories>(target_trajectories),
            std::memory_order_release);
    }

    void PoseBasedReferenceManager::publishTargetTrajectories(
        TargetTrajectories target_trajectories)
    {
        cacheTargetTrajectoriesSnapshot(target_trajectories);
        referenceManagerPtr_->setTargetTrajectories(std::move(target_trajectories));
    }

    bool PoseBasedReferenceManager::sampleDesiredEndEffectorPoses(
        double time,
        vector_t& left_pose_7_xyzw,
        vector_t& right_pose_7_xyzw,
        const std::optional<Eigen::Isometry3d>& coupling_override) const
    {
        const auto traj = std::atomic_load_explicit(
            &latest_target_trajectories_, std::memory_order_acquire);
        if (!traj || traj->timeTrajectory.empty() ||
            traj->stateTrajectory.size() != traj->timeTrajectory.size())
        {
            return false;
        }

        const auto& times = traj->timeTrajectory;
        const auto& states = traj->stateTrajectory;
        const size_t min_dim = dual_arm_mode_ ? 14 : 7;
        if (states.front().size() < static_cast<Eigen::Index>(min_dim))
        {
            return false;
        }

        auto extractPose = [&](size_t idx, size_t offset, vector_t& out) -> bool {
            if (states[idx].size() < static_cast<Eigen::Index>(offset + 7))
            {
                return false;
            }
            out = states[idx].segment<7>(static_cast<Eigen::Index>(offset));
            Eigen::Quaterniond q(out(6), out(3), out(4), out(5));
            if (q.norm() < 1e-9)
            {
                q = Eigen::Quaterniond::Identity();
            }
            else
            {
                q.normalize();
            }
            out(3) = q.x();
            out(4) = q.y();
            out(5) = q.z();
            out(6) = q.w();
            return true;
        };

        auto sampleAtOffset = [&](size_t offset, vector_t& out) -> bool {
            if (times.size() == 1 || time <= times.front())
            {
                return extractPose(0, offset, out);
            }
            if (time >= times.back())
            {
                return extractPose(times.size() - 1, offset, out);
            }
            const auto upper = std::upper_bound(times.begin(), times.end(), time);
            const size_t idx1 = static_cast<size_t>(std::distance(times.begin(), upper));
            const size_t idx0 = idx1 > 0 ? idx1 - 1 : 0;
            const double t0 = times[idx0];
            const double t1 = times[idx1];
            vector_t p0;
            vector_t p1;
            if (!extractPose(idx0, offset, p0) || !extractPose(idx1, offset, p1))
            {
                return false;
            }
            const double dt = t1 - t0;
            if (dt <= 1e-9)
            {
                out = p1;
                return true;
            }
            out = interpolatePose7(p0, p1, (time - t0) / dt);
            return true;
        };

        if (!sampleAtOffset(0, left_pose_7_xyzw))
        {
            return false;
        }
        if (dual_arm_mode_)
        {
            if (coupling_override.has_value())
            {
                right_pose_7_xyzw = transformCoupledPose(left_pose_7_xyzw, *coupling_override);
            }
            else if (!sampleAtOffset(7, right_pose_7_xyzw))
            {
                return false;
            }
        }
        else
        {
            right_pose_7_xyzw.resize(0);
        }
        return true;
    }

    std::optional<Eigen::Isometry3d> PoseBasedReferenceManager::getCapturedCoupling() const
    {
        if (split_coupling_)
        {
            return split_coupling_;
        }
#ifdef HAS_OCS2_WHEEL_HUMANOID
        if (isWheelHumanoidTargetLayout())
        {
            const auto* manager = dynamic_cast<const wheel_humanoid::SwitchedHumanoidReferenceManager*>(
                referenceManagerPtr_.get());
            const auto time = current_observation_.time;
            if (manager && manager->isBimanualCoupled(time) && manager->hasCapturedCoupling())
            {
                const auto [position, orientation] = manager->getCouplingParameters(time);
                if (orientation.norm() >= 1e-9)
                {
                    Eigen::Isometry3d coupling = Eigen::Isometry3d::Identity();
                    coupling.translation() = position;
                    coupling.linear() = orientation.normalized().toRotationMatrix();
                    return coupling;
                }
            }
        }
#endif
        return std::nullopt;
    }

    bool PoseBasedReferenceManager::syncCoupledOppositeArmIfNeeded(bool left_target_was_updated)
    {
        const auto coupling = getCapturedCoupling();
        if (!coupling || !armExternalCommandAllowed(!left_target_was_updated))
        {
            return false;
        }
        if (left_target_was_updated)
        {
            right_target_state_ = transformCoupledPose(left_target_state_, *coupling);
        }
        else
        {
            left_target_state_ = transformCoupledPose(right_target_state_, coupling->inverse());
        }
        return true;
    }

    bool PoseBasedReferenceManager::isBimanualCoupled() const
    {
        return getCapturedCoupling().has_value();
    }

    bool PoseBasedReferenceManager::applySplitCouplingToWaypoints(
        std::vector<vector_t>& left, std::vector<vector_t>& right)
    {
        if (!split_coupling_)
        {
            return true;
        }
        if (!left.empty())
        {
            markLeftCouplingCommand();
            right.clear();
            for (const auto& pose : left)
            {
                right.push_back(transformCoupledPose(pose, *split_coupling_));
            }
        }
        else if (!right.empty())
        {
            if (isCoupledLeftLeaderFresh())
            {
                return false;
            }
            const auto inverse = split_coupling_->inverse();
            for (const auto& pose : right)
            {
                left.push_back(transformCoupledPose(pose, inverse));
            }
        }
        return true;
    }

    void PoseBasedReferenceManager::markLeftCouplingCommand()
    {
        last_left_coupling_command_stamp_ = std::chrono::steady_clock::now();
    }

    bool PoseBasedReferenceManager::isCoupledLeftLeaderFresh() const
    {
        if (last_left_coupling_command_stamp_.time_since_epoch().count() == 0)
        {
            return false;
        }
        const double age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_left_coupling_command_stamp_).count();
        return age < kCoupledLeftLeaderTimeoutSec_;
    }

    void PoseBasedReferenceManager::leftPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyLeftAbsoluteTarget(target_state, false);
    }

    void PoseBasedReferenceManager::rightPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyRightAbsoluteTarget(target_state, false);
    }

    void PoseBasedReferenceManager::bodyPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyBodyAbsoluteTarget(target_state, false);
    }

    void PoseBasedReferenceManager::headPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        vector_t target_state(7);
        target_state << msg->position.x, msg->position.y, msg->position.z,
            msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w;
        applyHeadAbsoluteTarget(target_state, false);
    }

    void PoseBasedReferenceManager::basePoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        vector_t target_state(7);
        target_state << msg->position.x, msg->position.y, msg->position.z,
            msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w;
        applyBaseAbsoluteTarget(target_state, false);
    }

    void PoseBasedReferenceManager::setArmExternalCommandPredicate(
        std::function<bool(bool is_left)> predicate)
    {
        arm_external_command_predicate_ = std::move(predicate);
    }

    bool PoseBasedReferenceManager::armExternalCommandAllowed(bool is_left) const
    {
        return !arm_external_command_predicate_ || arm_external_command_predicate_(is_left);
    }

    void PoseBasedReferenceManager::warnBlockedArmExternalCommand(bool is_left) const
    {
        if (!clock_)
        {
            return;
        }
        RCLCPP_WARN_THROTTLE(
            logger_, *clock_, 1000,
            "%s EE command ignored while the arm is disabled or enable has not released",
            is_left ? "left" : "right");
    }

    void PoseBasedReferenceManager::applyLeftAbsoluteTarget(const vector_t& goal7, bool interpolate)
    {
        if (!armExternalCommandAllowed(true))
        {
            warnBlockedArmExternalCommand(true);
            return;
        }
        markLeftCouplingCommand();

        if (!interpolate)
        {
            // Continuous / marker Pose preempts this arm's moveL only.
            // If the opposite arm still has an active buffer, rebuild so its trajectory is not collapsed.
            resetArmReferenceBuffer(left_arm_reference_buffer_, goal7, current_observation_.time);
            left_target_state_ = goal7;
            if (syncCoupledOppositeArmIfNeeded(true) && split_coupling_)
            {
                resetArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, current_observation_.time);
            }
            const double t = current_observation_.time;
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets();
            return;
        }

        updateParam();

        const double start_time = current_observation_.time;
        const vector_t previous_left_target_state = left_target_state_;
        const vector_t previous_right_target_state = right_target_state_;

        setArmReferenceBufferFromWaypoints(
            left_arm_reference_buffer_, previous_left_target_state, {goal7},
            start_time, moveL_duration_);
        left_target_state_ = goal7;

        const bool coupled = syncCoupledOppositeArmIfNeeded(true);
        if (coupled && dual_arm_mode_)
        {
            const vector_t coupled_right_target = right_target_state_;
            setArmReferenceBufferFromWaypoints(
                right_arm_reference_buffer_, previous_right_target_state, {coupled_right_target},
                start_time, moveL_duration_);
        }

        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
        publishCurrentTargets(coupled ? "" : "left");
    }

    void PoseBasedReferenceManager::applyRightAbsoluteTarget(const vector_t& goal7, bool interpolate)
    {
        if (!armExternalCommandAllowed(false))
        {
            warnBlockedArmExternalCommand(false);
            return;
        }
        if (isBimanualCoupled() && isCoupledLeftLeaderFresh())
        {
            // Left still owns coupling (VR both-hands heartbeat, or recent left teleop).
            // Do not inverse-sync or push a second trajectory from right_target.
            return;
        }

        if (!interpolate)
        {
            resetArmReferenceBuffer(right_arm_reference_buffer_, goal7, current_observation_.time);
            right_target_state_ = goal7;
            if (syncCoupledOppositeArmIfNeeded(false) && split_coupling_)
            {
                resetArmReferenceBuffer(left_arm_reference_buffer_, left_target_state_, current_observation_.time);
            }
            const double t = current_observation_.time;
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets();
            return;
        }

        updateParam();

        const double start_time = current_observation_.time;
        const vector_t previous_left_target_state = left_target_state_;
        const vector_t previous_right_target_state = right_target_state_;

        setArmReferenceBufferFromWaypoints(
            right_arm_reference_buffer_, previous_right_target_state, {goal7},
            start_time, moveL_duration_);
        right_target_state_ = goal7;

        const bool coupled = syncCoupledOppositeArmIfNeeded(false);
        if (coupled && dual_arm_mode_)
        {
            const vector_t coupled_left_target = left_target_state_;
            setArmReferenceBufferFromWaypoints(
                left_arm_reference_buffer_, previous_left_target_state, {coupled_left_target},
                start_time, moveL_duration_);
        }

        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, moveL_duration_);
        publishCurrentTargets(coupled ? "" : "right");
    }

    void PoseBasedReferenceManager::applyBodyAbsoluteTarget(const vector_t& goal7, bool interpolate)
    {
        if (goal7.size() < 7)
        {
            return;
        }

        if (!interpolate)
        {
            // Immediate body update: preempt body moveL only; preserve arm buffers.
            body_pose_7_xyzw_ = goal7.head<7>();
            const double t = current_observation_.time;
            resetArmReferenceBuffer(body_reference_buffer_, body_pose_7_xyzw_, t);
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets("body");
            return;
        }

        updateParam();
        const vector_t previous_body_target_state = body_pose_7_xyzw_;
        body_pose_7_xyzw_ = goal7.head<7>();
        updateBodyTrajectory(previous_body_target_state);
        publishCurrentTargets("body");
    }

    void PoseBasedReferenceManager::applyHeadAbsoluteTarget(const vector_t& goal7, bool interpolate)
    {
        if (goal7.size() < 7 || !target_context_.head_target_enabled)
        {
            return;
        }
        if (!interpolate)
        {
            head_pose_7_xyzw_ = goal7.head<7>();
            const double t = current_observation_.time;
            resetArmReferenceBuffer(head_reference_buffer_, head_pose_7_xyzw_, t);
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets("head");
            return;
        }

        updateParam();
        const vector_t previous = head_pose_7_xyzw_;
        head_pose_7_xyzw_ = goal7.head<7>();
        updateHeadTrajectory(previous);
        publishCurrentTargets("head");
    }

    void PoseBasedReferenceManager::applyBaseAbsoluteTarget(const vector_t& goal7, bool interpolate)
    {
        if (goal7.size() < 7 || !target_context_.base_target_enabled)
        {
            return;
        }
        if (!interpolate)
        {
            base_pose_7_xyzw_ = goal7.head<7>();
            const double t = current_observation_.time;
            resetArmReferenceBuffer(base_reference_buffer_, base_pose_7_xyzw_, t);
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets("base");
            return;
        }

        updateParam();
        const vector_t previous = base_pose_7_xyzw_;
        base_pose_7_xyzw_ = goal7.head<7>();
        updateBaseTrajectory(previous);
        publishCurrentTargets("base");
    }

    vector_t PoseBasedReferenceManager::composeTwistDelta(
        const vector_t& base7, const geometry_msgs::msg::Twist& delta)
    {
        return integrateTwistVelocity(base7, delta, 1.0);
    }

    vector_t PoseBasedReferenceManager::integrateTwistVelocity(
        const vector_t& base7, const geometry_msgs::msg::Twist& velocity, double dt)
    {
        vector_t out = base7;
        out(0) += velocity.linear.x * dt;
        out(1) += velocity.linear.y * dt;
        out(2) += velocity.linear.z * dt;

        const double d_roll = velocity.angular.x * dt;
        const double d_pitch = velocity.angular.y * dt;
        const double d_yaw = velocity.angular.z * dt;
        if (std::abs(d_roll) > 1e-12 || std::abs(d_pitch) > 1e-12 || std::abs(d_yaw) > 1e-12)
        {
            Eigen::Quaterniond q(
                base7(6), base7(3), base7(4), base7(5));
            if (q.norm() < 1e-9)
            {
                q = Eigen::Quaterniond::Identity();
            }
            else
            {
                q.normalize();
            }

            const Eigen::AngleAxisd roll_angle(d_roll, Eigen::Vector3d::UnitX());
            const Eigen::AngleAxisd pitch_angle(d_pitch, Eigen::Vector3d::UnitY());
            const Eigen::AngleAxisd yaw_angle(d_yaw, Eigen::Vector3d::UnitZ());
            const Eigen::Quaterniond dq = yaw_angle * pitch_angle * roll_angle;
            q = (dq * q).normalized();
            out(3) = q.x();
            out(4) = q.y();
            out(5) = q.z();
            out(6) = q.w();
        }
        return out;
    }

    void PoseBasedReferenceManager::clearTwistLatchIfTimedOut()
    {
        const auto now = std::chrono::steady_clock::now();
        if (left_twist_active_)
        {
            const double age = std::chrono::duration<double>(now - left_twist_stamp_).count();
            if (age > kTwistTimeoutSec_)
            {
                left_twist_active_ = false;
                left_latched_twist_ = geometry_msgs::msg::Twist{};
            }
        }
        if (right_twist_active_)
        {
            const double age = std::chrono::duration<double>(now - right_twist_stamp_).count();
            if (age > kTwistTimeoutSec_)
            {
                right_twist_active_ = false;
                right_latched_twist_ = geometry_msgs::msg::Twist{};
            }
        }
        if (body_twist_active_)
        {
            const double age = std::chrono::duration<double>(now - body_twist_stamp_).count();
            if (age > kTwistTimeoutSec_)
            {
                body_twist_active_ = false;
                body_latched_twist_ = geometry_msgs::msg::Twist{};
            }
        }
        if (head_twist_active_)
        {
            const double age = std::chrono::duration<double>(now - head_twist_stamp_).count();
            if (age > kTwistTimeoutSec_)
            {
                head_twist_active_ = false;
                head_latched_twist_ = geometry_msgs::msg::Twist{};
            }
        }
    }

    void PoseBasedReferenceManager::integrateLatchedTwists(double dt)
    {
        const double t = current_observation_.time;
        bool updated = false;
        if (left_twist_active_ && !armExternalCommandAllowed(true))
        {
            left_twist_active_ = false;
            left_latched_twist_ = geometry_msgs::msg::Twist{};
        }
        else if (left_twist_active_)
        {
            // Preempt this arm's moveL; opposite arm preserved via rebuild below.
            markLeftCouplingCommand();
            resetArmReferenceBuffer(left_arm_reference_buffer_, left_target_state_, t);
            left_target_state_ = integrateTwistVelocity(left_target_state_, left_latched_twist_, dt);
            if (syncCoupledOppositeArmIfNeeded(true) && split_coupling_)
            {
                resetArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, t);
            }
            updated = true;
        }
        if (dual_arm_mode_ && right_twist_active_ && !armExternalCommandAllowed(false))
        {
            right_twist_active_ = false;
            right_latched_twist_ = geometry_msgs::msg::Twist{};
        }
        const bool allow_right_twist =
            dual_arm_mode_ && right_twist_active_ &&
            !(isBimanualCoupled() && isCoupledLeftLeaderFresh());
        if (allow_right_twist)
        {
            resetArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, t);
            right_target_state_ = integrateTwistVelocity(right_target_state_, right_latched_twist_, dt);
            if (syncCoupledOppositeArmIfNeeded(false) && split_coupling_)
            {
                resetArmReferenceBuffer(left_arm_reference_buffer_, left_target_state_, t);
            }
            updated = true;
        }
        if (body_twist_active_ && target_context_.body_target_enabled)
        {
            resetArmReferenceBuffer(body_reference_buffer_, body_pose_7_xyzw_, t);
            body_pose_7_xyzw_ = integrateTwistVelocity(body_pose_7_xyzw_, body_latched_twist_, dt);
            updated = true;
        }
        if (head_twist_active_ && target_context_.head_target_enabled)
        {
            resetArmReferenceBuffer(head_reference_buffer_, head_pose_7_xyzw_, t);
            head_pose_7_xyzw_ = integrateTwistVelocity(head_pose_7_xyzw_, head_latched_twist_, dt);
            updated = true;
        }
        if (updated)
        {
            if (anyReferenceBufferActive(t))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(t, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
            publishCurrentTargets();
        }
    }

    void PoseBasedReferenceManager::latchLeftTwist(
        const geometry_msgs::msg::Twist& twist_base)
    {
        left_latched_twist_ = twist_base;
        left_twist_stamp_ = std::chrono::steady_clock::now();
        left_twist_active_ = !isZeroTwist(twist_base);
        if (left_twist_active_)
        {
            markLeftCouplingCommand();
        }
    }

    void PoseBasedReferenceManager::latchRightTwist(
        const geometry_msgs::msg::Twist& twist_base)
    {
        right_latched_twist_ = twist_base;
        right_twist_stamp_ = std::chrono::steady_clock::now();
        right_twist_active_ = !isZeroTwist(twist_base);
    }

    void PoseBasedReferenceManager::latchBodyTwist(
        const geometry_msgs::msg::Twist& twist_base)
    {
        body_latched_twist_ = twist_base;
        body_twist_stamp_ = std::chrono::steady_clock::now();
        body_twist_active_ = !isZeroTwist(twist_base);
    }

    void PoseBasedReferenceManager::latchHeadTwist(
        const geometry_msgs::msg::Twist& twist_base)
    {
        head_latched_twist_ = twist_base;
        head_twist_stamp_ = std::chrono::steady_clock::now();
        head_twist_active_ = !isZeroTwist(twist_base);
    }

    void PoseBasedReferenceManager::leftTwistCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        if (!armExternalCommandAllowed(true))
        {
            left_twist_active_ = false;
            left_latched_twist_ = geometry_msgs::msg::Twist{};
            warnBlockedArmExternalCommand(true);
            return;
        }
        latchLeftTwist(*msg);
    }

    void PoseBasedReferenceManager::rightTwistCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        if (!armExternalCommandAllowed(false))
        {
            right_twist_active_ = false;
            right_latched_twist_ = geometry_msgs::msg::Twist{};
            warnBlockedArmExternalCommand(false);
            return;
        }
        latchRightTwist(*msg);
    }

    void PoseBasedReferenceManager::bodyTwistCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.body_target_enabled)
        {
            return;
        }
        latchBodyTwist(*msg);
    }

    void PoseBasedReferenceManager::headTwistCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.head_target_enabled)
        {
            return;
        }
        latchHeadTwist(*msg);
    }

    void PoseBasedReferenceManager::leftTwistStampedCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        if (!armExternalCommandAllowed(true))
        {
            left_twist_active_ = false;
            left_latched_twist_ = geometry_msgs::msg::Twist{};
            warnBlockedArmExternalCommand(true);
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        latchLeftTwist(twist_base);
    }

    void PoseBasedReferenceManager::rightTwistStampedCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        if (!armExternalCommandAllowed(false))
        {
            right_twist_active_ = false;
            right_latched_twist_ = geometry_msgs::msg::Twist{};
            warnBlockedArmExternalCommand(false);
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        latchRightTwist(twist_base);
    }

    void PoseBasedReferenceManager::bodyTwistStampedCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.body_target_enabled)
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        latchBodyTwist(twist_base);
    }

    void PoseBasedReferenceManager::headTwistStampedCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.head_target_enabled)
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        latchHeadTwist(twist_base);
    }

    bool PoseBasedReferenceManager::twistStampedToBaseTwist(
        const geometry_msgs::msg::TwistStamped& msg,
        geometry_msgs::msg::Twist& out_twist_base) const
    {
        out_twist_base = msg.twist;
        if (msg.header.frame_id.empty() || msg.header.frame_id == base_frame_)
        {
            return true;
        }
        if (!tf_buffer_)
        {
            RCLCPP_WARN(logger_, "Cannot transform stamped twist from %s: TF buffer unavailable",
                        msg.header.frame_id.c_str());
            return false;
        }
        try
        {
            const geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(base_frame_, msg.header.frame_id, tf2::TimePointZero);

            geometry_msgs::msg::Vector3Stamped lin_in, lin_out, ang_in, ang_out;
            lin_in.header = msg.header;
            lin_in.vector = msg.twist.linear;
            ang_in.header = msg.header;
            ang_in.vector = msg.twist.angular;
            tf2::doTransform(lin_in, lin_out, transform);
            tf2::doTransform(ang_in, ang_out, transform);
            out_twist_base.linear = lin_out.vector;
            out_twist_base.angular = ang_out.vector;
            return true;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN(logger_, "Cannot transform stamped twist from %s to %s: %s",
                        msg.header.frame_id.c_str(), base_frame_.c_str(), ex.what());
            return false;
        }
    }

    void PoseBasedReferenceManager::leftRelativeCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        const vector_t goal = composeTwistDelta(left_target_state_, twist_base);
        applyLeftAbsoluteTarget(goal, true);
    }

    void PoseBasedReferenceManager::rightRelativeCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        const vector_t goal = composeTwistDelta(right_target_state_, twist_base);
        applyRightAbsoluteTarget(goal, true);
    }

    void PoseBasedReferenceManager::bodyRelativeCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.body_target_enabled)
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        const vector_t goal = composeTwistDelta(body_pose_7_xyzw_, twist_base);
        applyBodyAbsoluteTarget(goal, true);
    }

    void PoseBasedReferenceManager::headRelativeCallback(
        const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets() || !target_context_.head_target_enabled)
        {
            return;
        }
        geometry_msgs::msg::Twist twist_base;
        if (!twistStampedToBaseTwist(*msg, twist_base))
        {
            return;
        }
        const vector_t goal = composeTwistDelta(head_pose_7_xyzw_, twist_base);
        applyHeadAbsoluteTarget(goal, true);
    }

    void PoseBasedReferenceManager::leftPoseStampedPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyLeftAbsoluteTarget(target_state, true);
    }

    void PoseBasedReferenceManager::rightPoseStampedPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyRightAbsoluteTarget(target_state, true);
    }

    void PoseBasedReferenceManager::bodyPoseStampedPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        vector_t target_state = vector_t::Zero(7);
        target_state(0) = msg->position.x;
        target_state(1) = msg->position.y;
        target_state(2) = msg->position.z;
        target_state(3) = msg->orientation.x;
        target_state(4) = msg->orientation.y;
        target_state(5) = msg->orientation.z;
        target_state(6) = msg->orientation.w;
        applyBodyAbsoluteTarget(target_state, true);
    }

    void PoseBasedReferenceManager::headPoseStampedPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        vector_t target_state(7);
        target_state << msg->position.x, msg->position.y, msg->position.z,
            msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w;
        applyHeadAbsoluteTarget(target_state, true);
    }

    void PoseBasedReferenceManager::basePoseStampedPoseCallback(
        const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        vector_t target_state(7);
        target_state << msg->position.x, msg->position.y, msg->position.z,
            msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w;
        applyBaseAbsoluteTarget(target_state, true);
    }

    void PoseBasedReferenceManager::processPoseStamped(
        const geometry_msgs::msg::PoseStamped::SharedPtr& msg,
        std::function<void(geometry_msgs::msg::Pose::SharedPtr)> callback)
    {
        if (msg->header.frame_id == base_frame_)
        {
            auto pose_msg = std::make_shared<geometry_msgs::msg::Pose>();
            pose_msg->position = msg->pose.position;
            pose_msg->orientation = msg->pose.orientation;
            callback(pose_msg);
            return;
        }

        try
        {
            geometry_msgs::msg::PoseStamped transformed_pose;

            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(base_frame_, msg->header.frame_id,
                                            tf2::TimePointZero);

            tf2::doTransform(*msg, transformed_pose, transform);

            auto pose_msg = std::make_shared<geometry_msgs::msg::Pose>();
            pose_msg->position = transformed_pose.pose.position;
            pose_msg->orientation = transformed_pose.pose.orientation;
            callback(pose_msg);
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN(logger_, "无法将pose从 %s 转换到 %s: %s",
                        msg->header.frame_id.c_str(), base_frame_.c_str(), ex.what());
        }
    }

    bool PoseBasedReferenceManager::parsePoseStampedToState(
        const geometry_msgs::msg::PoseStamped& pose_stamped,
        const char* tag,
        vector_t& out_state) const
    {
        auto poseToState = [](const geometry_msgs::msg::Pose& pose) -> vector_t
        {
            vector_t state = vector_t::Zero(7);
            state(0) = pose.position.x;
            state(1) = pose.position.y;
            state(2) = pose.position.z;
            state(3) = pose.orientation.x;
            state(4) = pose.orientation.y;
            state(5) = pose.orientation.z;
            state(6) = pose.orientation.w;
            return state;
        };

        if (pose_stamped.header.frame_id == base_frame_)
        {
            out_state = poseToState(pose_stamped.pose);
            return true;
        }

        try
        {
            geometry_msgs::msg::PoseStamped transformed_pose;
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(base_frame_, pose_stamped.header.frame_id, tf2::TimePointZero);
            tf2::doTransform(pose_stamped, transformed_pose, transform);
            out_state = poseToState(transformed_pose.pose);
            return true;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN(logger_, "无法将%s pose从 %s 转换到 %s: %s",
                        tag, pose_stamped.header.frame_id.c_str(), base_frame_.c_str(), ex.what());
            return false;
        }
    }

    std::function<void()> PoseBasedReferenceManager::prepareMoveJTargetFeedback(
        const arms_ros2_control_msgs::msg::LinearMessage& params)
    {
        const bool left = params.arm_name == "left" || params.arm_name == "both";
        const bool right = params.arm_name == "right" || params.arm_name == "both";
        if ((!left && !right) || (right && !dual_arm_mode_))
        {
            return {};
        }
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = params.frame_id;
        vector_t left_state, right_state;
        if (left)
        {
            pose.pose = params.endpoint;
            if (!parsePoseStampedToState(pose, "MOVEJ left", left_state)) return {};
        }
        if (right)
        {
            pose.pose = params.arm_name == "both" ? params.right_endpoint : params.endpoint;
            if (!parsePoseStampedToState(pose, "MOVEJ right", right_state)) return {};
        }
        return [this, left, right, left_state, right_state]()
        {
            // Keep OCS2 interpolation buffers and TargetTrajectories untouched.
            if (left) left_target_state_ = left_state;
            if (right) right_target_state_ = right_state;
            if (left) publishCurrentTargets("left");
            if (right) publishCurrentTargets("right");
        };
    }

    void PoseBasedReferenceManager::leftPoseStampedCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (shouldAcceptExternalTargets())
        {
            processPoseStamped(msg, [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
            {
                leftPoseStampedPoseCallback(pose_msg);
            });
            return;
        }
        if (stamped_left_handler_)
        {
            stamped_left_handler_(*msg);
        }
    }

    void PoseBasedReferenceManager::rightPoseStampedCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (shouldAcceptExternalTargets())
        {
            processPoseStamped(msg, [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
            {
                rightPoseStampedPoseCallback(pose_msg);
            });
            return;
        }
        if (stamped_right_handler_)
        {
            stamped_right_handler_(*msg);
        }
    }

    void PoseBasedReferenceManager::bodyPoseStampedCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        processPoseStamped(msg, [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
        {
            bodyPoseStampedPoseCallback(pose_msg);
        });
    }

    void PoseBasedReferenceManager::headPoseStampedCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        processPoseStamped(msg, [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
        {
            headPoseStampedPoseCallback(pose_msg);
        });
    }

    void PoseBasedReferenceManager::basePoseStampedCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        processPoseStamped(msg, [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
        {
            basePoseStampedPoseCallback(pose_msg);
        });
    }

    void PoseBasedReferenceManager::dualTargetStampedCallback(
        const nav_msgs::msg::Path::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            if (stamped_dual_handler_)
            {
                stamped_dual_handler_(*msg);
            }
            return;
        }
        updateParam();

        if (!dual_arm_mode_)
        {
            RCLCPP_WARN(
                logger_,
                "Dual target stamped callback called but dual arm mode is not enabled");
            return;
        }
        if (split_coupling_ && msg->poses.size() == 2)
        {
            processPoseStamped(
                std::make_shared<geometry_msgs::msg::PoseStamped>(msg->poses.front()),
                [this](geometry_msgs::msg::Pose::SharedPtr pose_msg)
                {
                    leftPoseStampedPoseCallback(pose_msg);
                });
            return;
        }
        if (!armExternalCommandAllowed(true) || !armExternalCommandAllowed(false))
        {
            if (!armExternalCommandAllowed(true))
            {
                warnBlockedArmExternalCommand(true);
            }
            if (!armExternalCommandAllowed(false))
            {
                warnBlockedArmExternalCommand(false);
            }
            return;
        }

        if (msg->poses.size() != 2 &&
            !(target_context_.body_target_enabled && msg->poses.size() == 3))
        {
            RCLCPP_WARN(logger_, "Dual target path must contain 2 or 3 poses ([left,right] or [left,right,body]), got %zu",
                        msg->poses.size());
            return;
        }

        const vector_t previous_left_target_state = left_target_state_;
        const vector_t previous_right_target_state = right_target_state_;
        const vector_t previous_body_target_state = body_pose_7_xyzw_;

        vector_t left_target_state;
        if (!parsePoseStampedToState(msg->poses[0], "左臂", left_target_state))
        {
            return;
        }
        markLeftCouplingCommand();

        vector_t right_target_state;
        if (!parsePoseStampedToState(msg->poses[1], "右臂", right_target_state))
        {
            return;
        }

#ifdef HAS_OCS2_WHEEL_HUMANOID
        // 在双臂耦合下，单次发布若左右臂目标与已捕获耦合关系冲突，
        // 将右臂目标匹配（投影）到由左臂目标定义的耦合流形上。
        if (isWheelHumanoidTargetLayout())
        {
            auto* sw = dynamic_cast<::ocs2::wheel_humanoid::SwitchedHumanoidReferenceManager*>(referenceManagerPtr_.get());
            if (sw != nullptr)
            {
                const scalar_t t = current_observation_.time;
                if (sw->isBimanualCoupled(t) && sw->hasCapturedCoupling())
                {
                    const auto [relPos, relQuatRaw] = sw->getCouplingParameters(t);
                    Eigen::Quaternion<scalar_t> relQuat = relQuatRaw;
                    if (relQuat.norm() > static_cast<scalar_t>(1e-9))
                    {
                        relQuat.normalize();

                        const Eigen::Matrix<scalar_t, 3, 1> leftPos = left_target_state.head<3>();
                        Eigen::Quaternion<scalar_t> leftQuat(
                            left_target_state(6), left_target_state(3), left_target_state(4), left_target_state(5));
                        if (leftQuat.norm() < static_cast<scalar_t>(1e-9))
                        {
                            leftQuat = Eigen::Quaternion<scalar_t>::Identity();
                        }
                        else
                        {
                            leftQuat.normalize();
                        }

                        vector_t matched_right = right_target_state;
                        const Eigen::Matrix<scalar_t, 3, 1> rightPosMatched = leftPos + leftQuat * relPos;
                        const Eigen::Quaternion<scalar_t> rightQuatMatched = (leftQuat * relQuat).normalized();
                        matched_right.head<3>() = rightPosMatched;
                        matched_right(3) = rightQuatMatched.x();
                        matched_right(4) = rightQuatMatched.y();
                        matched_right(5) = rightQuatMatched.z();
                        matched_right(6) = rightQuatMatched.w();

                        const scalar_t posErr = (right_target_state.head<3>() - rightPosMatched).norm();
                        Eigen::Quaternion<scalar_t> rightQuatGiven(
                            right_target_state(6), right_target_state(3), right_target_state(4), right_target_state(5));
                        if (rightQuatGiven.norm() < static_cast<scalar_t>(1e-9))
                        {
                            rightQuatGiven = Eigen::Quaternion<scalar_t>::Identity();
                        }
                        else
                        {
                            rightQuatGiven.normalize();
                        }
                        const scalar_t quatDot = std::abs(rightQuatGiven.dot(rightQuatMatched));
                        const scalar_t oriErr = static_cast<scalar_t>(
                            2.0 * std::acos(std::clamp(static_cast<double>(quatDot), 0.0, 1.0)));

                        constexpr scalar_t kPosConflictEps = static_cast<scalar_t>(1e-6);
                        constexpr scalar_t kOriConflictEps = static_cast<scalar_t>(1e-6);
                        if (posErr > kPosConflictEps || oriErr > kOriConflictEps)
                        {
                            right_target_state = matched_right;
                            RCLCPP_WARN_THROTTLE(
                                logger_, *clock_, 2000,
                                "dual_target/stamped conflicts with coupled constraint; right target is matched to coupling manifold");
                        }
                    }
                }
            }
        }
#endif

        left_target_state_ = left_target_state;
        right_target_state_ = right_target_state;

        if (msg->poses.size() == 3)
        {
            vector_t body_target_state;
            if (!parsePoseStampedToState(msg->poses[2], "腰部", body_target_state))
            {
                return;
            }
            body_pose_7_xyzw_ = body_target_state;

            updateTrajectoryWithBody(previous_left_target_state, previous_right_target_state, previous_body_target_state);
        }
        else
        {
            updateTrajectory(previous_left_target_state, previous_right_target_state);
        }

        publishCurrentTargets();
    }

    void PoseBasedReferenceManager::pathCallback(
        const nav_msgs::msg::Path::SharedPtr msg)
    {
        std::lock_guard lock(arm_target_mutex_);
        if (!shouldAcceptExternalTargets())
        {
            return;
        }
        updateParam();

        if (msg->poses.empty())
        {
            RCLCPP_WARN(logger_, "Received empty path");
            return;
        }

        const size_t total_points = msg->poses.size();

        auto poseToState =
            [](const geometry_msgs::msg::PoseStamped& pose_stamped) -> vector_t
        {
            vector_t state = vector_t::Zero(7);
            state(0) = pose_stamped.pose.position.x;
            state(1) = pose_stamped.pose.position.y;
            state(2) = pose_stamped.pose.position.z;
            state(3) = pose_stamped.pose.orientation.x;
            state(4) = pose_stamped.pose.orientation.y;
            state(5) = pose_stamped.pose.orientation.z;
            state(6) = pose_stamped.pose.orientation.w;
            return state;
        };

        // 处理路径点：默认所有点都在base frame下，不做TF转换
        std::vector<vector_t> left_arm_waypoints;
        std::vector<vector_t> right_arm_waypoints;

        for (size_t i = 0; i < total_points; ++i)
        {
            const auto& pose_stamped = msg->poses[i];
            vector_t state = poseToState(pose_stamped);

            if (dual_arm_mode_)
            {
                // 双臂模式：将路径点分成两半，前半段给左臂，后半段给右臂
                const size_t left_points = (total_points + 1) / 2; // 前半段（向上取整）
                if (i < left_points)
                {
                    left_arm_waypoints.push_back(state);
                }
                else
                {
                    right_arm_waypoints.push_back(state);
                }
            }
            else
            {
                left_arm_waypoints.push_back(state);
            }
        }

        if (left_arm_waypoints.empty() && right_arm_waypoints.empty())
        {
            RCLCPP_WARN(logger_, "没有有效的路径点可以处理");
            return;
        }
        if (!applySplitCouplingToWaypoints(left_arm_waypoints, right_arm_waypoints))
        {
            return;
        }
        if ((!left_arm_waypoints.empty() && !armExternalCommandAllowed(true)) ||
            (!right_arm_waypoints.empty() && !armExternalCommandAllowed(false)))
        {
            if (!left_arm_waypoints.empty() && !armExternalCommandAllowed(true))
            {
                warnBlockedArmExternalCommand(true);
            }
            if (!right_arm_waypoints.empty() && !armExternalCommandAllowed(false))
            {
                warnBlockedArmExternalCommand(false);
            }
            return;
        }

        if (dual_arm_mode_)
        {
            if (left_arm_waypoints.empty())
            {
                left_arm_waypoints.push_back(left_target_state_);
            }
            if (right_arm_waypoints.empty())
            {
                right_arm_waypoints.push_back(right_target_state_);
            }
        }
        else
        {
            if (left_arm_waypoints.empty())
            {
                left_arm_waypoints.push_back(left_target_state_);
            }
        }

        runInterpolatedPathTrajectory(left_arm_waypoints, right_arm_waypoints, trajectory_duration_);
    }

    void PoseBasedReferenceManager::runInterpolatedPathTrajectory(
        const std::vector<vector_t>& left_arm_waypoints,
        const std::vector<vector_t>& right_arm_waypoints,
        double trajectory_duration_sec)
    {
        const double start_time = current_observation_.time;
        if (!left_arm_waypoints.empty())
        {
            setArmReferenceBufferFromWaypoints(left_arm_reference_buffer_, left_target_state_,
                                               left_arm_waypoints, start_time, trajectory_duration_sec);
            left_target_state_ = left_arm_waypoints.back();
        }
        if (dual_arm_mode_ && !right_arm_waypoints.empty())
        {
            setArmReferenceBufferFromWaypoints(right_arm_reference_buffer_, right_target_state_,
                                               right_arm_waypoints, start_time, trajectory_duration_sec);
            right_target_state_ = right_arm_waypoints.back();
        }
        rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(start_time, trajectory_duration_sec);

        RCLCPP_INFO(logger_, "MoveL S-curve path: left=%zu, right=%zu, duration=%.3fs",
                    left_arm_waypoints.size(), right_arm_waypoints.size(),
                    std::max(left_arm_reference_buffer_.duration, right_arm_reference_buffer_.duration));
    }

    void PoseBasedReferenceManager::handleExecutePathService(
        const std::shared_ptr<arms_ros2_control_msgs::srv::ExecutePath::Request> request,
        std::shared_ptr<arms_ros2_control_msgs::srv::ExecutePath::Response> response)
    {
        std::lock_guard lock(arm_target_mutex_);
        updateParam();

        double duration = request->trajectory_duration;
        if (duration <= 0.0) duration = trajectory_duration_;

        std::vector<vector_t> left_arm_waypoints;
        std::vector<vector_t> right_arm_waypoints;

        for (const auto& ps : request->left_arm_path.poses)
        {
            vector_t state;
            if (!parsePoseStampedToState(ps, "左臂路径点", state))
            {
                response->success = false;
                response->message = "failed to transform left_arm_path waypoint to base frame";
                response->estimated_duration = 0.0;
                return;
            }
            left_arm_waypoints.push_back(state);
        }

        if (dual_arm_mode_ && (!split_coupling_ || left_arm_waypoints.empty()))
        {
            for (const auto& ps : request->right_arm_path.poses)
            {
                vector_t state;
                if (!parsePoseStampedToState(ps, "右臂路径点", state))
                {
                    response->success = false;
                    response->message = "failed to transform right_arm_path waypoint to base frame";
                    response->estimated_duration = 0.0;
                    return;
                }
                right_arm_waypoints.push_back(state);
            }
        }

        if (dual_arm_mode_ && request->left_arm_path.poses.empty() && request->right_arm_path.poses.empty())
        {
            response->success = false;
            response->message = "both left_arm_path and right_arm_path are empty";
            response->estimated_duration = 0.0;
            return;
        }
        if ((!left_arm_waypoints.empty() && !armExternalCommandAllowed(true)) ||
            (!right_arm_waypoints.empty() && !armExternalCommandAllowed(false)))
        {
            response->success = false;
            response->message = "EE path ignored while the arm is disabled or enable has not released";
            response->estimated_duration = 0.0;
            if (!left_arm_waypoints.empty() && !armExternalCommandAllowed(true))
            {
                warnBlockedArmExternalCommand(true);
            }
            if (!right_arm_waypoints.empty() && !armExternalCommandAllowed(false))
            {
                warnBlockedArmExternalCommand(false);
            }
            return;
        }

        if (!applySplitCouplingToWaypoints(left_arm_waypoints, right_arm_waypoints))
        {
            response->success = false;
            response->message = "Right EE path ignored while the left arm leads coupling";
            response->estimated_duration = 0.0;
            return;
        }

        const double start_time = current_observation_.time;
        double end_time = start_time + duration;

        if (!left_arm_waypoints.empty())
        {
            setArmReferenceBufferFromWaypoints(
                left_arm_reference_buffer_, left_target_state_, left_arm_waypoints, start_time, duration);
            left_target_state_ = left_arm_waypoints.back();
            end_time = std::max(end_time, left_arm_reference_buffer_.startTime + left_arm_reference_buffer_.duration);
        }

        if (dual_arm_mode_ && !right_arm_waypoints.empty())
        {
            setArmReferenceBufferFromWaypoints(
                right_arm_reference_buffer_, right_target_state_, right_arm_waypoints, start_time, duration);
            right_target_state_ = right_arm_waypoints.back();
            end_time = std::max(end_time, right_arm_reference_buffer_.startTime + right_arm_reference_buffer_.duration);
        }

        const auto extendEndTimeFromActiveBuffer = [&end_time, start_time](const ArmReferenceBuffer& buffer)
        {
            if (!buffer.path.empty() && buffer.duration > 0.0)
            {
                const double buffer_end_time = buffer.startTime + buffer.duration;
                if (buffer_end_time > start_time)
                {
                    end_time = std::max(end_time, buffer_end_time);
                }
            }
        };
        extendEndTimeFromActiveBuffer(left_arm_reference_buffer_);
        if (dual_arm_mode_)
        {
            extendEndTimeFromActiveBuffer(right_arm_reference_buffer_);
        }
        if (target_context_.body_target_enabled)
        {
            extendEndTimeFromActiveBuffer(body_reference_buffer_);
        }
        if (target_context_.head_target_enabled)
        {
            extendEndTimeFromActiveBuffer(head_reference_buffer_);
        }
        if (target_context_.base_target_enabled)
        {
            extendEndTimeFromActiveBuffer(base_reference_buffer_);
        }

        if (!dual_arm_mode_ && left_arm_waypoints.empty())
        {
            response->success = false;
            response->message = "left_arm_path is empty";
            response->estimated_duration = 0.0;
            return;
        }

        rebuildTargetTrajectoriesFromArmReferenceBuffers(start_time, end_time);

        response->success = true;
        response->message = "trajectory stitched";
        response->estimated_duration = end_time - start_time;
    }

    bool PoseBasedReferenceManager::tryResetSplitArmTargets(
        const vector_t& left_pose, const vector_t& right_pose, std::optional<Eigen::Isometry3d> coupling,
        const std::function<void()>& reset_mpc)
    {
        std::unique_lock lock(arm_target_mutex_, std::try_to_lock);
        if (!lock.owns_lock())
        {
            return false;
        }
        left_twist_active_ = false;
        right_twist_active_ = false;
        left_target_state_ = left_pose;
        right_target_state_ = right_pose;
        resetArmReferenceBuffer(left_arm_reference_buffer_, left_pose, current_observation_.time);
        resetArmReferenceBuffer(right_arm_reference_buffer_, right_pose, current_observation_.time);
        reset_mpc();
        split_coupling_ = std::move(coupling);
        if (split_coupling_)
        {
            markLeftCouplingCommand();
        }
        else
        {
            last_left_coupling_command_stamp_ = {};
        }
        publishCurrentTargets();
        return true;
    }

    void PoseBasedReferenceManager::clearSplitArmCoupling()
    {
        std::lock_guard lock(arm_target_mutex_);
        split_coupling_.reset();
        last_left_coupling_command_stamp_ = {};
    }

    void PoseBasedReferenceManager::resetTargetStateCache()
    {
        std::lock_guard lock(arm_target_mutex_);
        left_target_state_ = vector_t::Zero(7);
        right_target_state_ = vector_t::Zero(7);
        body_pose_7_xyzw_ = vector_t::Zero(7);
        body_pose_7_xyzw_(6) = 1.0;
        head_pose_7_xyzw_ = vector_t::Zero(7);
        head_pose_7_xyzw_(6) = 1.0;
        base_pose_7_xyzw_ = vector_t::Zero(7);
        base_pose_7_xyzw_(6) = 1.0;
        left_arm_reference_buffer_ = ArmReferenceBuffer{};
        right_arm_reference_buffer_ = ArmReferenceBuffer{};
        body_reference_buffer_ = ArmReferenceBuffer{};
        head_reference_buffer_ = ArmReferenceBuffer{};
        base_reference_buffer_ = ArmReferenceBuffer{};

        RCLCPP_INFO(logger_,
                    "Target state cache reset - cleared all cached target states");
    }

    void PoseBasedReferenceManager::setCurrentEndEffectorPoses(
        const vector_t& left_ee_pose, const vector_t& right_ee_pose,
        bool update_target_trajectory)
    {
        const double t = current_observation_.time;
        const bool left_buffer_active = isArmReferenceBufferActive(left_arm_reference_buffer_, t);
        const bool right_buffer_active = isArmReferenceBufferActive(right_arm_reference_buffer_, t);

        if (!left_buffer_active)
        {
            left_target_state_ = left_ee_pose;
        }

        if (dual_arm_mode_)
        {
            if (!right_buffer_active)
            {
                right_target_state_ = right_ee_pose;
            }
            // Optional wheel-humanoid pose blocks require rebuilding the full explicit layout.
            if (update_target_trajectory &&
                isWheelHumanoidTargetLayout() &&
                !anyReferenceBufferActive(t))
            {
                updateTargetTrajectory();
            }
        }

        publishCurrentTargets();
    }

    void PoseBasedReferenceManager::resetLeftEndEffectorTarget(
        const vector_t& pose, bool update_target_trajectory)
    {
        if (pose.size() != 7)
        {
            RCLCPP_ERROR(logger_, "left EE target must have 7 elements");
            return;
        }
        left_target_state_ = pose;
        resetArmReferenceBuffer(left_arm_reference_buffer_, pose, current_observation_.time);
        if (update_target_trajectory &&
            isWheelHumanoidTargetLayout())
        {
            updateTargetTrajectory();
        }
        publishCurrentTargets("left");
    }

    void PoseBasedReferenceManager::resetRightEndEffectorTarget(
        const vector_t& pose, bool update_target_trajectory)
    {
        if (pose.size() != 7)
        {
            RCLCPP_ERROR(logger_, "right EE target must have 7 elements");
            return;
        }
        right_target_state_ = pose;
        resetArmReferenceBuffer(right_arm_reference_buffer_, pose, current_observation_.time);
        if (update_target_trajectory &&
            isWheelHumanoidTargetLayout())
        {
            updateTargetTrajectory();
        }
        publishCurrentTargets("right");
    }

    void PoseBasedReferenceManager::setHeldEndEffectorTarget(bool left, const vector_t& pose)
    {
        if (pose.size() != 7)
        {
            return;
        }
        if (left)
        {
            left_target_state_ = pose;
            resetArmReferenceBuffer(left_arm_reference_buffer_, pose, current_observation_.time);
        }
        else
        {
            right_target_state_ = pose;
            resetArmReferenceBuffer(right_arm_reference_buffer_, pose, current_observation_.time);
        }

        if (isWheelHumanoidTargetLayout())
        {
            // Preserve an in-flight moveL on the other arm: rebuilding from active buffers
            // keeps its end time instead of collapsing it to the current held pose.
            if (anyReferenceBufferActive(current_observation_.time))
            {
                rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(
                    current_observation_.time, 0.0);
            }
            else
            {
                updateTargetTrajectory();
            }
        }
        // Marker feedback: the held arm target follows the robot while the enable is pending.
        publishCurrentTargets(left ? "left" : "right");
    }

    void PoseBasedReferenceManager::publishCurrentTargets(
        const std::string& target_type)
    {
        const bool publish_left =
            (target_type.empty() || target_type == "both" || target_type == "left");
        const bool publish_right =
            (target_type.empty() || target_type == "both" || target_type == "right");
        const bool publish_body =
            (target_type.empty() || target_type == "both" || target_type == "body");
        const bool publish_head =
            (target_type.empty() || target_type == "both" || target_type == "head");
        const bool publish_base =
            (target_type.empty() || target_type == "both" || target_type == "base");

        if (publish_left)
        {
            geometry_msgs::msg::PoseStamped left_target_msg;
            left_target_msg.header.stamp = clock_->now();
            left_target_msg.header.frame_id = base_frame_;
            left_target_msg.pose.position.x = left_target_state_(0);
            left_target_msg.pose.position.y = left_target_state_(1);
            left_target_msg.pose.position.z = left_target_state_(2);
            left_target_msg.pose.orientation.x = left_target_state_(3);
            left_target_msg.pose.orientation.y = left_target_state_(4);
            left_target_msg.pose.orientation.z = left_target_state_(5);
            left_target_msg.pose.orientation.w = left_target_state_(6);
            left_target_publisher_->publish(left_target_msg);
        }

        if (dual_arm_mode_ && publish_right)
        {
            geometry_msgs::msg::PoseStamped right_target_msg;
            right_target_msg.header.stamp = clock_->now();
            right_target_msg.header.frame_id = base_frame_;
            right_target_msg.pose.position.x = right_target_state_(0);
            right_target_msg.pose.position.y = right_target_state_(1);
            right_target_msg.pose.position.z = right_target_state_(2);
            right_target_msg.pose.orientation.x = right_target_state_(3);
            right_target_msg.pose.orientation.y = right_target_state_(4);
            right_target_msg.pose.orientation.z = right_target_state_(5);
            right_target_msg.pose.orientation.w = right_target_state_(6);
            right_target_publisher_->publish(right_target_msg);
        }

        if (target_context_.body_target_enabled && publish_body && body_target_publisher_)
        {
            geometry_msgs::msg::PoseStamped body_target_msg;
            body_target_msg.header.stamp = clock_->now();
            body_target_msg.header.frame_id = base_frame_;
            body_target_msg.pose.position.x = body_pose_7_xyzw_(0);
            body_target_msg.pose.position.y = body_pose_7_xyzw_(1);
            body_target_msg.pose.position.z = body_pose_7_xyzw_(2);
            body_target_msg.pose.orientation.x = body_pose_7_xyzw_(3);
            body_target_msg.pose.orientation.y = body_pose_7_xyzw_(4);
            body_target_msg.pose.orientation.z = body_pose_7_xyzw_(5);
            body_target_msg.pose.orientation.w = body_pose_7_xyzw_(6);
            body_target_publisher_->publish(body_target_msg);
        }

        if (target_context_.head_target_enabled && publish_head && head_target_publisher_)
        {
            geometry_msgs::msg::PoseStamped msg;
            msg.header.stamp = clock_->now();
            msg.header.frame_id = base_frame_;
            msg.pose.position.x = head_pose_7_xyzw_(0);
            msg.pose.position.y = head_pose_7_xyzw_(1);
            msg.pose.position.z = head_pose_7_xyzw_(2);
            msg.pose.orientation.x = head_pose_7_xyzw_(3);
            msg.pose.orientation.y = head_pose_7_xyzw_(4);
            msg.pose.orientation.z = head_pose_7_xyzw_(5);
            msg.pose.orientation.w = head_pose_7_xyzw_(6);
            head_target_publisher_->publish(msg);
        }

        if (target_context_.base_target_enabled && publish_base && base_target_publisher_)
        {
            geometry_msgs::msg::PoseStamped msg;
            msg.header.stamp = clock_->now();
            msg.header.frame_id = base_frame_;
            msg.pose.position.x = base_pose_7_xyzw_(0);
            msg.pose.position.y = base_pose_7_xyzw_(1);
            msg.pose.position.z = base_pose_7_xyzw_(2);
            msg.pose.orientation.x = base_pose_7_xyzw_(3);
            msg.pose.orientation.y = base_pose_7_xyzw_(4);
            msg.pose.orientation.z = base_pose_7_xyzw_(5);
            msg.pose.orientation.w = base_pose_7_xyzw_(6);
            base_target_publisher_->publish(msg);
        }
    }

#ifdef HAS_LINA_PLANNING
    bool PoseBasedReferenceManager::initCircleCurve(
        vector_t start_pose,
        arms_ros2_control_msgs::msg::CircleMessage::SharedPtr msg,
        std::shared_ptr<planning::CircularCurver> circle_ptr)
    {
        if (start_pose.size() < 7)
        {
            RCLCPP_WARN(logger_,
                        "No starting point provided,please update current point!");
            return false;
        }
        planning::TrajectPoint ps;
        ps.cart_pos(0) = start_pose(0);
        ps.cart_pos(1) = start_pose(1);
        ps.cart_pos(2) = start_pose(2);
        ps.quaternion_point.q.x = start_pose(3);
        ps.quaternion_point.q.y = start_pose(4);
        ps.quaternion_point.q.z = start_pose(5);
        ps.quaternion_point.q.w = start_pose(6);
        // 更新终点，无论是哪种计算方式都给一个终点，终点只有在直接给值且在姿态不是slerp插值的时候才不会用到，这时候可以给任意值
        planning::TrajectPoint pe;
        pe.cart_pos(0) = msg->endpoint.position.x;
        pe.cart_pos(1) = msg->endpoint.position.y;
        pe.cart_pos(2) = msg->endpoint.position.z;
        pe.quaternion_point.q.x = msg->endpoint.orientation.x;
        pe.quaternion_point.q.y = msg->endpoint.orientation.y;
        pe.quaternion_point.q.z = msg->endpoint.orientation.z;
        pe.quaternion_point.q.w = msg->endpoint.orientation.w;
        if (msg->time_mode)
        {
            if (msg->duration < 0.001)
            {
                RCLCPP_WARN(logger_,
                            "The time mode does not have the exercise time inputted. "
                            "Please input the time or change the exercise mode");
                return false;
            }
            planning::TrajectoryParameter time_mode_para(msg->use_slerp_for_orientation,
                                                         msg->duration);

            if (fabs(msg->max_linear_velocity) > min_val &&
                fabs(msg->max_linear_acceleration) > min_val &&
                fabs(msg->max_linear_jerk) > min_val &&
                fabs(msg->max_angular_velocity) > min_val &&
                fabs(msg->max_angular_acceleration) > min_val &&
                fabs(msg->max_angular_jerk) > min_val)
            {
                time_mode_para.max_linear_vel = msg->max_linear_velocity;
                time_mode_para.max_linear_acc = msg->max_linear_acceleration;
                time_mode_para.max_linear_jerk = msg->max_linear_jerk;
                time_mode_para.max_angular_vel = msg->max_angular_velocity;
                time_mode_para.max_angular_acc = msg->max_angular_acceleration;
                time_mode_para.max_angular_jerk = msg->max_angular_jerk;
            }

            if (!msg->use_three_point_method)
            {
                time_mode_para.circular_rotation_axis(0) = msg->axis.x;
                time_mode_para.circular_rotation_axis(1) = msg->axis.y;
                time_mode_para.circular_rotation_axis(2) = msg->axis.z;

                time_mode_para.center_of_circle(0) = msg->center.x;
                time_mode_para.center_of_circle(1) = msg->center.y;
                time_mode_para.center_of_circle(2) = msg->center.z;

                time_mode_para.circular_angle = msg->rotate_angle;
                time_mode_para.no_need_to_calculate_circle_parameters_with_three_point =
                    true;
                planning::TrajectoryInitParameters init_para(ps, pe, time_mode_para,
                                                             0.01);
                if (!circle_ptr->init(init_para))
                {
                    RCLCPP_WARN(logger_, "Circular curve init error!");
                    return false;
                }
            }
            else
            {
                planning::TrajectPoint pm;
                pm.cart_pos(0) = msg->midpoint.position.x;
                pm.cart_pos(1) = msg->midpoint.position.y;
                pm.cart_pos(2) = msg->midpoint.position.z;
                pm.quaternion_point.q.x = msg->midpoint.orientation.x;
                pm.quaternion_point.q.y = msg->midpoint.orientation.y;
                pm.quaternion_point.q.z = msg->midpoint.orientation.z;
                pm.quaternion_point.q.w = msg->midpoint.orientation.w;
                planning::TrajectoryInitParameters init_para(ps, pm, pe, time_mode_para,
                                                             0.01);
                if (!circle_ptr->init(init_para))
                {
                    RCLCPP_WARN(logger_, "Circular curve init error!");
                    return false;
                }
            }
        }
        else
        {
            planning::TrajectoryParameter speed_mode_para(
                msg->max_linear_velocity, msg->max_linear_acceleration,
                msg->max_linear_jerk, msg->max_angular_velocity,
                msg->max_angular_acceleration, msg->max_angular_jerk,
                msg->use_slerp_for_orientation);
            if (!msg->use_three_point_method)
            {
                speed_mode_para.circular_rotation_axis(0) = msg->axis.x;
                speed_mode_para.circular_rotation_axis(1) = msg->axis.y;
                speed_mode_para.circular_rotation_axis(2) = msg->axis.z;

                speed_mode_para.center_of_circle(0) = msg->center.x;
                speed_mode_para.center_of_circle(1) = msg->center.y;
                speed_mode_para.center_of_circle(2) = msg->center.z;

                speed_mode_para.circular_angle = msg->rotate_angle;
                speed_mode_para.no_need_to_calculate_circle_parameters_with_three_point =
                    true;
                planning::TrajectoryInitParameters init_para(ps, pe, speed_mode_para,
                                                             0.01);
                if (!circle_ptr->init(init_para))
                {
                    RCLCPP_WARN(logger_, "Circular curve init error!");
                    return false;
                }
            }
            else
            {
                planning::TrajectPoint pm;
                pm.cart_pos(0) = msg->midpoint.position.x;
                pm.cart_pos(1) = msg->midpoint.position.y;
                pm.cart_pos(2) = msg->midpoint.position.z;
                pm.quaternion_point.q.x = msg->midpoint.orientation.x;
                pm.quaternion_point.q.y = msg->midpoint.orientation.y;
                pm.quaternion_point.q.z = msg->midpoint.orientation.z;
                pm.quaternion_point.q.w = msg->midpoint.orientation.w;
                planning::TrajectoryInitParameters init_para(ps, pm, pe, speed_mode_para,
                                                             0.01);
                if (!circle_ptr->init(init_para))
                {
                    RCLCPP_WARN(logger_, "Circular curve init error!");
                    return false;
                }
            }
        }

        return true;
    };


    static geometry_msgs::msg::Pose
    transformPose(const geometry_msgs::msg::Pose& pose,
                  const geometry_msgs::msg::TransformStamped& transform)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.pose = pose;
        pose_stamped.header.frame_id = transform.header.frame_id;
        pose_stamped.header.stamp = transform.header.stamp;

        geometry_msgs::msg::PoseStamped transformed;
        tf2::doTransform(pose_stamped, transformed, transform);

        return transformed.pose;
    };

    // 转换向量（只旋转不平移）
    static geometry_msgs::msg::Vector3
    transformVector3(const geometry_msgs::msg::Vector3& vector,
                     const geometry_msgs::msg::TransformStamped& transform)
    {
        geometry_msgs::msg::Vector3Stamped vector_in, vector_out;
        vector_in.vector = vector;
        vector_in.header.frame_id = transform.header.frame_id;
        vector_in.header.stamp = transform.header.stamp;

        tf2::doTransform(vector_in, vector_out, transform);
        return vector_out.vector;
    };

    void PoseBasedReferenceManager::transCircleMessageToBaseFrame(const
                                                                  arms_ros2_control_msgs::msg::CircleMessage& msg,
                                                                  arms_ros2_control_msgs::msg::CircleMessage::SharedPtr
                                                                  base_msg)
    {
        if (msg.frame_id == base_frame_)
        {
            *base_msg = msg;
            return;
        }
        try
        {
            *base_msg = msg;

            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(base_frame_, msg.frame_id,
                                            tf2::TimePointZero);
            if (msg.use_three_point_method)
            {
                base_msg->midpoint = transformPose(msg.midpoint, transform);
                base_msg->endpoint = transformPose(msg.endpoint, transform);
            }
            else
            {
                geometry_msgs::msg::Pose center_pose;
                center_pose.position = msg.center;
                center_pose.orientation = geometry_msgs::msg::Quaternion();
                auto transformed_center = transformPose(center_pose, transform);
                base_msg->center = transformed_center.position;

                // 转换旋转轴（只旋转不平移）
                base_msg->axis = transformVector3(msg.axis, transform);
            }
            base_msg->frame_id = base_frame_;
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN(logger_, "无法将pose从 %s 转换到 %s: %s", msg.frame_id.c_str(),
                        base_frame_.c_str(), ex.what());
        }
    };


    void PoseBasedReferenceManager::handleLeftCircleService(
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
        std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response)
    {
        std::lock_guard lock(arm_target_mutex_);
        (void)request_header;

        if (!armExternalCommandAllowed(true))
        {
            response->success = false;
            response->message = "left EE command ignored while the arm is disabled or enable has not released";
            warnBlockedArmExternalCommand(true);
            return;
        }

        RCLCPP_INFO(logger_, "Received left arm arc execution request");
        const vector_t start_state = left_target_state_;
        std::string error_message;
        if (!validateCircleRequest(start_state, request, error_message))
        {
            response->success = false;
            response->message = "Request verification failed: " + error_message;
            RCLCPP_WARN(logger_, "%s", response->message.c_str());
            return;
        }

        arms_ros2_control_msgs::msg::CircleMessage::SharedPtr base_frame_msg =
            std::make_shared<arms_ros2_control_msgs::msg::CircleMessage>();
        transCircleMessageToBaseFrame(request->circle_params, base_frame_msg);


        startServiceExecution(left_service_state_, start_state, *base_frame_msg, "left");
        sendPlannedTrajectoryToOCS2(left_service_state_.time_trajectory, left_service_state_.state_trajectory, "left");


        response->success = true;
        response->message = "The left arm starts to execute a circular arc trajectory, with an estimated time of: " +
            std::to_string(left_service_state_.total_duration) + "s";
        response->estimated_duration = left_service_state_.total_duration;

        RCLCPP_INFO(logger_, "%s", response->message.c_str());
    }

    void PoseBasedReferenceManager::handleRightCircleService(
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
        std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response)
    {
        std::lock_guard lock(arm_target_mutex_);
        (void)request_header;

        if (!dual_arm_mode_)
        {
            response->success = false;
            response->message = "The robot is not in a dual-arm mode and does not support right arm arc";
            RCLCPP_WARN(logger_, "%s", response->message.c_str());
            return;
        }
        if (!armExternalCommandAllowed(false))
        {
            response->success = false;
            response->message = "right EE command ignored while the arm is disabled or enable has not released";
            warnBlockedArmExternalCommand(false);
            return;
        }

        if (split_coupling_ && isCoupledLeftLeaderFresh())
        {
            response->success = false;
            response->message = "Right EE arc ignored while the left arm leads coupling";
            return;
        }

        RCLCPP_INFO(logger_, "Received right arm arc execution request");
        const vector_t start_state = right_target_state_;
        std::string error_message;
        if (!validateCircleRequest(start_state, request, error_message))
        {
            response->success = false;
            response->message = "Request verification failed: " + error_message;
            RCLCPP_WARN(logger_, "%s", response->message.c_str());
            return;
        }

        arms_ros2_control_msgs::msg::CircleMessage::SharedPtr base_frame_msg =
            std::make_shared<arms_ros2_control_msgs::msg::CircleMessage>();
        transCircleMessageToBaseFrame(request->circle_params, base_frame_msg);


        startServiceExecution(right_service_state_, start_state, *base_frame_msg, "right");
        sendPlannedTrajectoryToOCS2(right_service_state_.time_trajectory, right_service_state_.state_trajectory,
                                    "right");
        response->success = true;
        response->message = "The right arm starts to execute a circular arc trajectory, with an estimated time of: " +
            std::to_string(right_service_state_.total_duration) + "s";
        response->estimated_duration = right_service_state_.total_duration;

        RCLCPP_INFO(logger_, "%s", response->message.c_str());
    }

    bool PoseBasedReferenceManager::validateCircleRequest(vector_t start_pose,
                                                          const
                                                          arms_ros2_control_msgs::srv::ExecuteCircle::Request::SharedPtr
                                                          request,
                                                          std::string& error_message)
    {
        const auto& msg = request->circle_params;
        if (start_pose.size() < 7)
        {
            error_message =
                "The starting point of the arc has not been entered. Please update the starting point of the arc！";
            return false;
        }
        bool all_start_pose_is_zero = true;
        for (int i = 0; i < 7; i++)
        {
            if (fabs(start_pose(i)) > min_val)
            {
                all_start_pose_is_zero = false;
            }
            if (std::isnan(start_pose(i)))
            {
                error_message = "Please check the starting point！";
                return false;
            }
        }
        if (all_start_pose_is_zero)
        {
            error_message = "Please check the starting point！";
            return false;
        }

        if (msg.time_mode && msg.duration < 0.001)
        {
            error_message = "In time mode, a valid time parameter (duration > 0.001) must be provided";
            return false;
        }

        if (!msg.time_mode)
        {
            if (fabs(msg.max_linear_velocity) < min_val)
            {
                error_message = "In speed mode, the maximum linear speed must be provided";
                return false;
            }
            if (fabs(msg.max_angular_velocity) < min_val)
            {
                error_message =
                    "When using attitude interpolation in velocity mode, the maximum angular velocity must be provided";
                return false;
            }
            if (fabs(msg.max_linear_acceleration) < min_val)
            {
                error_message = "In speed mode, the maximum linear acceleration must be provided";
                return false;
            }
            if (fabs(msg.max_angular_acceleration) < min_val)
            {
                error_message =
                    "When using pose interpolation in velocity mode, the maximum angular acceleration must be provided";
                return false;
            }
            if (fabs(msg.max_linear_jerk) < min_val)
            {
                error_message = "In speed mode, the maximum linear acceleration must be provided";
                return false;
            }
            if (fabs(msg.max_angular_jerk) < min_val)
            {
                error_message =
                    "When using attitude interpolation in velocity mode, the maximum angular jerk must be provided";
                return false;
            }
        }


        if (msg.use_three_point_method)
        {
            if (fabs(msg.midpoint.position.x) < min_val && fabs(msg.midpoint.position.y) < min_val && fabs(
                    msg.midpoint.position.z) < min_val && fabs(msg.midpoint.orientation.x) < min_val &&
                fabs(msg.midpoint.orientation.y) < min_val && fabs(msg.midpoint.orientation.z) < min_val && fabs(
                    msg.midpoint.orientation.w) < min_val)
            {
                error_message = "The midpoint of the arc must be inputted";
                return false;
            }
            if (std::isnan(msg.midpoint.position.x) || std::isnan(msg.midpoint.position.y) || std::isnan(
                msg.midpoint.position.z) || std::isnan(msg.midpoint.orientation.x) || std::isnan(
                msg.midpoint.orientation.y) || std::isnan(msg.midpoint.orientation.z) || std::isnan(
                msg.midpoint.orientation.w))
            {
                error_message = "The midpoint of the arc must be inputted";
                return false;
            }
            if (fabs(msg.endpoint.position.x) < min_val && fabs(msg.endpoint.position.y) < min_val && fabs(
                    msg.endpoint.position.z) < min_val && fabs(msg.endpoint.orientation.x) < min_val &&
                fabs(msg.endpoint.orientation.y) < min_val && fabs(msg.endpoint.orientation.z) < min_val && fabs(
                    msg.endpoint.orientation.w) < min_val)
            {
                error_message = "The endpoint of the arc must be inputted";
                return false;
            }
            if (std::isnan(msg.endpoint.position.x) || std::isnan(msg.endpoint.position.y) || std::isnan(
                msg.endpoint.position.z) || std::isnan(msg.endpoint.orientation.x) || std::isnan(
                msg.endpoint.orientation.y) || std::isnan(msg.endpoint.orientation.z) || std::isnan(
                msg.endpoint.orientation.w))
            {
                error_message = "The endpoint of the arc must be inputted";
                return false;
            }

            if (fabs(msg.midpoint.position.x - start_pose(0)) < min_val && fabs(msg.midpoint.position.y - start_pose(1))
                < min_val && fabs(msg.midpoint.position.z - start_pose(2)) < min_val && fabs(
                    msg.midpoint.orientation.x - start_pose(3)) < min_val && fabs(
                    msg.midpoint.orientation.y - start_pose(4)) < min_val && fabs(
                    msg.midpoint.orientation.z - start_pose(5)) < min_val && fabs(
                    msg.midpoint.orientation.w - start_pose(6)) < min_val)
            {
                error_message = "The starting point and the middle point of the arc are equal！";
                return false;
            }

            if (fabs(msg.endpoint.position.x - start_pose(0)) < min_val && fabs(msg.endpoint.position.y - start_pose(1))
                < min_val && fabs(msg.endpoint.position.z - start_pose(2)) < min_val && fabs(
                    msg.endpoint.orientation.x - start_pose(3)) < min_val && fabs(
                    msg.endpoint.orientation.y - start_pose(4)) < min_val && fabs(
                    msg.endpoint.orientation.z - start_pose(5)) < min_val && fabs(
                    msg.endpoint.orientation.w - start_pose(6)) < min_val)
            {
                error_message = "The starting point and the end point of the arc are equal！";
                return false;
            }
        }
        else
        {
            if (fabs(msg.axis.x) < min_val && fabs(msg.axis.y) < min_val && fabs(msg.axis.z) < min_val)
            {
                error_message = "Please input the axis of rotation for the circular arc";
                return false;
            }

            if (msg.rotate_angle < min_val)
            {
                error_message = "Please input the axis of rotation for the circular arc";
                return false;
            }
        }

        return true;
    }

    void PoseBasedReferenceManager::startServiceExecution(
        ServiceExecutionState& state,
        const vector_t& start_pose,
        const arms_ros2_control_msgs::msg::CircleMessage& msg,
        const std::string& arm_name)
    {
        std::lock_guard<std::mutex> lock(state.mutex);

        if (!initCircleCurve(start_pose,
                             std::make_shared<arms_ros2_control_msgs::msg::CircleMessage>(msg),
                             state.curve))
        {
            RCLCPP_ERROR(logger_, "Initialization failure of the circular arc curve of the %s arm", arm_name.c_str());
            return;
        }

        state.total_duration = state.curve->getTotalTime();

        constexpr double kSampleInterval = 0.04; // 25Hz
        const size_t kNumSamples = std::max(
            static_cast<size_t>(std::ceil(state.total_duration / kSampleInterval)) + 1,
            static_cast<size_t>(2)
        );

        state.time_trajectory.clear();
        state.state_trajectory.clear();
        state.time_trajectory.reserve(kNumSamples);
        state.state_trajectory.reserve(kNumSamples);

        const double dt = state.total_duration / static_cast<double>(kNumSamples - 1);

        planning::TrajectPoint point;
        for (size_t i = 0; i < kNumSamples; ++i)
        {
            const double t = static_cast<double>(i) * dt;
            point = state.curve->calculatePointAtTInRealTime(t);

            vector_t state_vec = vector_t::Zero(7);
            state_vec(0) = point.cart_pos(0);
            state_vec(1) = point.cart_pos(1);
            state_vec(2) = point.cart_pos(2);
            state_vec(3) = point.quaternion_point.q.x;
            state_vec(4) = point.quaternion_point.q.y;
            state_vec(5) = point.quaternion_point.q.z;
            state_vec(6) = point.quaternion_point.q.w;
            state.time_trajectory.push_back(t);
            state.state_trajectory.push_back(state_vec);
        }

        state.start_state = start_pose;
        state.start_time = std::chrono::steady_clock::now();
        state.current_point_index = 0;
    }

    void PoseBasedReferenceManager::sendPlannedTrajectoryToOCS2(const scalar_array_t& time_traj,
                                                                const vector_array_t& pose_trajectory,
                                                                const std::string& arm_name)
    {
        const vector_t previous_left_target_state = left_target_state_;
        const vector_t previous_right_target_state = right_target_state_;
        size_t time_size = time_traj.size();
        size_t traj_size = pose_trajectory.size();
        if (traj_size == 0 || traj_size != time_size)
        {
            RCLCPP_WARN(logger_, "The number of input times matches the number of trajectories");
            return;
        }
        const double t0 = current_observation_.time;
        scalar_array_t time_trajectory;
        time_trajectory.reserve(time_size);
        vector_array_t state_trajectory;
        state_trajectory.reserve(time_size);
        if (split_coupling_)
        {
            auto left = arm_name == "left" ? pose_trajectory : vector_array_t{};
            auto right = arm_name == "right" ? pose_trajectory : vector_array_t{};
            if (!applySplitCouplingToWaypoints(left, right))
            {
                return;
            }
            for (size_t i = 0; i < time_size; ++i)
            {
                time_trajectory.push_back(t0 + time_traj[i]);
                state_trajectory.push_back(assembleDualArmReferenceState(left[i], right[i]));
            }
            left_target_state_ = left.back();
            right_target_state_ = right.back();
            resetArmReferenceBuffer(left_arm_reference_buffer_, left_target_state_, t0);
            resetArmReferenceBuffer(right_arm_reference_buffer_, right_target_state_, t0);
        }
        else if (dual_arm_mode_)
        {
            if (arm_name == "left")
            {
                for (size_t i = 0; i < time_size; i++)
                {
                    vector_t current_state =
                        assembleDualArmReferenceState(pose_trajectory[i], previous_right_target_state);
                    time_trajectory.push_back(t0 + time_traj[i]);
                    state_trajectory.push_back(current_state);
                }
            }
            else if (arm_name == "right")
            {
                for (size_t i = 0; i < time_size; i++)
                {
                    vector_t current_state =
                        assembleDualArmReferenceState(previous_left_target_state, pose_trajectory[i]);
                    time_trajectory.push_back(t0 + time_traj[i]);
                    state_trajectory.push_back(current_state);
                }
            }
        }
        else
        {
            for (size_t i = 0; i < time_size; i++)
            {
                vector_t current_state = vector_t::Zero(7);
                current_state = pose_trajectory[i];
                time_trajectory.push_back(t0 + time_traj[i]);
                state_trajectory.push_back(current_state);
            }
        }

        vector_array_t input_trajectory(
            time_size,
            vector_t::Zero(target_context_.input_dim));
        TargetTrajectories target_trajectories(time_trajectory, state_trajectory,
                                               input_trajectory);
        publishTargetTrajectories(std::move(target_trajectories));


        if (split_coupling_)
        {
            publishCurrentTargets();
        }
        else if (arm_name == "left")
        {
            left_target_state_ = pose_trajectory.back();
            publishCurrentTargets("left");
        }
        else if (arm_name == "right")
        {
            right_target_state_ = pose_trajectory.back();
            publishCurrentTargets("right");
        }
    }
#endif
} // namespace ocs2::controller_common
