//
// Common StateMoveJ for Arm Controllers
//
#pragma once

#include "arms_controller_common/FSM/FSMState.h"
#include "arms_controller_common/utils/Interpolation.h"
#include "arms_controller_common/utils/JointServoFilter.h"
#include "arms_controller_common/utils/GravityCompensation.h"
#include "arms_controller_common/utils/JointTrajectoryManager.h"
#include "arms_controller_common/utils/JointSpeedStopPlanner.h"
#include "arms_controller_common/utils/JointLimitsManager.h"
#include "arms_controller_common/utils/HeadCouplingLimits.h"
#include <vector>
#include <memory>
#include <mutex>
#include <string>
#include <functional>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <eigen3/Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/buffer.hpp>
#include "arms_controller_common/utils/WaistLiftingPlaner.h"
#include "arms_ros2_control_msgs/action/joint_trajectory.hpp"
#include "arms_ros2_control_msgs/msg/joint_waypoint.hpp"
#include "arms_controller_common/utils/Kinematics.h"
#include "arms_controller_common/utils/CartesianTrajectoryManager.h"
#include "arms_ros2_control_msgs/action/cartesian_trajectory.hpp"
#include "arms_ros2_control_msgs/action/execute_linear.hpp"
#include "arms_ros2_control_msgs/action/movec_use_ik.hpp"
#include "arms_ros2_control_msgs/action/waist_lifting_pose.hpp"
#include "arms_ros2_control_msgs/srv/execute_linear.hpp"
#include "arms_ros2_control_msgs/srv/movec_use_ik.hpp"

namespace arms_controller_common
{
    /**
     * @brief StateMoveJ - Moves arm joints to target position with smooth interpolation
     * 
     * Supports:
     * - Smooth interpolation to target joint positions
     * - Thread-safe target position updates
     * - Optional gravity compensation (if hardware supports)
     * - Configurable interpolation duration
     */
    class StateMoveJ : public FSMState
    {
    public:
        using CollisionCheckCallback = std::function<bool(double)>;

        /**
         * @brief Constructor
         * @param ctrl_interfaces Control interfaces
         * @param node ROS lifecycle node for parameter access
         * @param joint_names Joint names (empty vector to auto-initialize from interfaces)
         * @param gravity_compensation Optional gravity compensation utility (nullptr if not needed)
         */
        explicit StateMoveJ(CtrlInterfaces& ctrl_interfaces,
                            const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node = nullptr,
                            const std::vector<std::string>& joint_names = {},
                            const std::shared_ptr<GravityCompensation>& gravity_compensation = nullptr);

        // Call after URDF and loaned position interfaces are available; throws on invalid enabled setup.
        void validateHeadCouplingSetup() const;
        void enter() override;
        void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
        void exit() override;
        FSMStateName checkChange() override;

        /**
         * @brief Set target position (thread-safe)
         * @param target_pos Target joint positions
         */
        void setTargetPosition(const std::vector<double>& target_pos);

        /**
         * @brief Set target position for joints with specific prefix (thread-safe)
         * @param prefix Joint name prefix (e.g., "left" for "left_joint1", "left_joint2", etc.)
         * @param target_pos Target joint positions (should match the number of joints with the prefix)
         */
        void setTargetPosition(const std::string& prefix, const std::vector<double>& target_pos);

        /**
         * @brief Set joint names (should be called before setupSubscriptions if joint names are known)
         * @param joint_names Vector of joint names
         */
        void setJointNames(const std::vector<std::string>& joint_names);

        /**
         * @brief Setup ROS subscriptions for target position topics
         * @param topic_base_name Base name for topics (default: "target_joint_position")
         * @param enable_prefix_topics If true, automatically detect prefixes (left, right, body) and subscribe to corresponding topics
         *                             If false, only subscribe to the base topic (default: false)
         */
        void setupSubscriptions(const std::string& topic_base_name = "target_joint_position",
                                bool enable_prefix_topics = false);

        void loadJointCategoryConfig();
        bool isJointInCategory(const std::string& joint_name, const std::string& category) const;

        /**
         * @brief Update joint limits from URDF
         * 
         * Updates joint limits by parsing the provided URDF string.
         * Joint limits manager is automatically created in constructor.
         * 
         * @param robot_description URDF XML string
         */
        void updateJointLimitsFromURDF(const std::string& robot_description);

        /**
         * @brief Set joint limit checker callback function
         * 
         * This callback will be called whenever a target position is set to apply joint limits.
         * The callback should take the target position vector and return a clamped position vector.
         * 
         * Example usage:
         * - For ocs2_arm_controller: Get limits from Pinocchio model
         * 
         * @param limit_checker Callback function: std::vector<double>(const std::vector<double>& target_pos)
         *                       Input: target position vector, Output: clamped position vector
         *                       If nullptr, joint limit checking is disabled
         * 
         * @note This will override any automatic limits set by enableJointLimitsFromURDF()
         */
        void setJointLimitChecker(std::function<std::vector<double>(const std::vector<double>&)> limit_checker);

        /**
         * @brief Set trajectory from ROS2 JointTrajectory message
         * @param trajectory JointTrajectory message containing waypoints
         * @note Current joint position will be used as the first waypoint
         * @note Requires at least 2 points in trajectory (total >= 3 with current position)
         * @note Uses trajectory_duration from JointTrajectoryManager for total duration
         */
        void setTrajectory(const trajectory_msgs::msg::JointTrajectory& trajectory);

        /**
         * @brief Setup ROS subscription for trajectory messages
         * @param topic_name Topic name for trajectory messages (default: "target_joint_trajectory")
         */
        void setupTrajectorySubscription(const std::string& topic_name = "target_joint_trajectory");

        // ---------- added for moveL / waist motion ----------
        /**
         * @brief Switch to MOVEJ vs MOVEL mode (default MOVEJ)
         */
        enum class MotionMode
        {
            MOVEJ,
            MOVECARTESIAN,
            WAIST_CONTROL
        };

        /**
         * @brief Set motion type for next command
         */
        void setMotionMode(MotionMode mode) { motion_mode_ = mode; }

        /**
         * @brief Relative waist move; lifting_delta=[dx,dz,dphi]
         */
        bool moveWaistLifting(const Eigen::Vector3d& lifting_delta);
        /**
         * @brief Absolute waist target in body_base; target_xz_phi=[x,z,phi]
         */
        bool moveWaistLiftingToBodyBaseXz(const Eigen::Vector3d& target_xz_phi);

        /**
         * @brief Configure TF used by waist absolute pose commands.
         *
         * Absolute pose commands interpret input x/z in source_frame and transform
         * the point into target_frame before converting it to a lifting delta.
         * phi is currently passed through unchanged, matching the existing topic behavior.
         */
        void setupWaistAbsoluteTransform(
            const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
            const std::string& source_frame,
            const std::string& target_frame);

        /**
         * @brief Waist lift command: 0=stop, 1=up, 2=down
         */
        bool setWaistLiftingCommand(int command);

        /**
         * @brief Waist lift speed factor in [-1, 1]
         * Target speed = factor * default_waist_lifting_para_[0]
         */
        bool setWaistLiftingFactor(double factor);

        /**
         * @brief Waist turn speed factor in [-1, 1]
         * Target speed = factor * default_waist_turning_para_[0]
         */
        bool setWaistTurningFactor(double factor);
        bool setWaistPhiFactor(double factor);


        void setupJointTrajectoryAction(const std::string& action_name = "joint_trajectory");
        void setupWaistLiftingPoseAction(const std::string& action_name = "waist_lifting_pose");

        void setKinematicsSolver(const std::shared_ptr<ArmKinematics>& kinematics = nullptr);
        /**
        * @brief Setup linear trajectory service for MoveL planning
        * @param service_name Service name (default: "execute_linear")
        */
        void setupLinearTrajectoryService(const std::string& service_name = "execute_linear");

        /**
        * @brief Setup linear trajectory action for MoveL planning and execution
        * @param action_name Action name (default: "execute_linear")
        */
        void setupLinearTrajectoryAction(const std::string& action_name = "execute_linear");

        /**
         * Share the controller TF buffer (from PoseBasedReferenceManager). Does not create a listener.
         */
        void setCartesianTfBuffer(std::shared_ptr<tf2_ros::Buffer> buffer);

        // Prepare feedback before planning; invoke the returned commit only after success.
        using StampedFeedbackPreparer = std::function<std::function<void()>(
            const arms_ros2_control_msgs::msg::LinearMessage&)>;
        void setStampedFeedbackPreparer(StampedFeedbackPreparer prepare)
        {
            stamped_feedback_preparer_ = std::move(prepare);
        }

        /**
         * Consume left/right_target/stamped (MOVEJ IK MoveL). Called from the shared OCS2 subscriber.
         * No-op when MOVEJ is not active or lina_planning is unavailable.
         */
        void handleCartesianStampedTarget(
            const std::string& arm_name,
            const geometry_msgs::msg::PoseStamped& pose_stamped);

        /**
         * Consume dual_target/stamped. Called from the shared OCS2 subscriber.
         */
        void handleDualCartesianStampedTarget(const nav_msgs::msg::Path& path);

        using CartesianTrajectoryAction = arms_ros2_control_msgs::action::CartesianTrajectory;
        using CartesianTrajectoryGoalHandle = rclcpp_action::ServerGoalHandle<CartesianTrajectoryAction>;

        /**
         * Delegated handlers for the shared <controller>/cartesian_trajectory action
         * when the controller is in MOVEJ (IK) mode.
         */
        rclcpp_action::GoalResponse handleCartesianTrajectoryGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const CartesianTrajectoryAction::Goal> goal);
        rclcpp_action::CancelResponse handleCartesianTrajectoryCancel(
            const std::shared_ptr<CartesianTrajectoryGoalHandle> goal_handle);
        void handleCartesianTrajectoryAccepted(
            const std::shared_ptr<CartesianTrajectoryGoalHandle> goal_handle);

        /**
        * @brief Setup linear trajectory service for MoveL planning
        * @param service_name Service name (default: "execute_linear")
        */
        void setupCircleTrajectoryService(const std::string& service_name = "execute_circle_use_ik");
        /**
         * @brief Set collision check callback
         */
        void setCollisionCheckCallback(CollisionCheckCallback callback);

        /**
         * @brief Enable/disable collision checking
         */
        void setCollisionEnabled(bool enabled);

        /**
         * @brief Set collision check threshold
         */
        void setCollisionThreshold(double threshold);

        /**
        * @brief Setup circle trajectory action for MoveC planning and execution
        * @param action_name Action name (default: "execute_circle_use_ik")
        */
        void setupCircleTrajectoryAction(const std::string& action_name = "execute_circle_use_ik");

    private:
        void loadHeadCouplingConfig();
        bool headCouplingApplies() const;
        HeadCouplingLimits headCouplingLimits() const;
        HeadPose measuredHeadPose() const;
        bool submitHeadTarget(const std::vector<double>& requested, const std::vector<bool>& mask);
        bool prepareHeadTarget(const std::vector<double>& requested, const std::vector<bool>& mask,
                               std::vector<double>& effective,
                               std::unique_ptr<JointTrajectoryManager::HeadTimedCandidate>& candidate) const;
        void clearHeadExecution();
        bool runHeadWait(const rclcpp::Duration& period);
        void failHeadExecution(const std::string& reason);
        bool head_execution_active_{false};
        bool head_waiting_{false};
        double head_wait_elapsed_{0.0};
        HeadPose head_final_endpoint_{};
        std::unique_ptr<JointTrajectoryManager::HeadTimedCandidate> head_candidate_;
        double head_elapsed_{0.0};
        HeadCouplingConfig head_coupling_config_;
        std::optional<HeadJointIndices> head_joint_indices_;
        void updateParam();
        void declareMoveJVelocityParameters();
        void updateMoveJVelocityParameters();
        double resolveTargetJointDuration(
            const std::vector<double>& start_pos,
            const std::vector<double>& target_pos,
            double requested) const;
        bool initTargetJointPositionInterpolation(
            const std::vector<double>& start_pos,
            const std::vector<double>& target_pos);

        bool isMotionBusy() const;
        bool isNonWaistMotionBusy() const;
        void requestWaistOnlyMotionOrDefer(std::function<void()> apply_motion);
        void beginWaistSpeedjStop();
        bool requestMotionOrDefer(std::function<void()> apply_motion, std::function<void()> on_replaced = {});
        void requestWaistMotionOrDefer(std::function<void()> apply_motion);
        void abortActiveMotionForStop();
        bool beginStopToZero();
        bool validatePositionRequest(const std::vector<std::string>& names,
                                     const std::vector<double>& positions) const;
        bool validateTrajectoryTiming(
            const std::vector<arms_ros2_control_msgs::msg::JointWaypoint>& waypoints,
            bool time_mode, double movej_trajectory_duration, std::string& message) const;
        bool validateWaypointRequest(const std::vector<std::string>& names,
            const std::vector<arms_ros2_control_msgs::msg::JointWaypoint>& waypoints, bool use_waypoint_blend_ratio) const;
        void clearPendingMotion();
        bool runStopToZero(const rclcpp::Duration& period);

        void setTargetPositionImpl(const std::vector<double>& target_pos);
        void setTargetPositionImpl(const std::string& prefix, const std::vector<double>& target_pos);
        void setTrajectoryImpl(const trajectory_msgs::msg::JointTrajectory& trajectory);
        bool moveWaistLiftingImpl(const Eigen::Vector3d& lifting_delta);
        bool moveWaistLiftingToBodyBaseXzImpl(const Eigen::Vector3d& target_xz_phi);

        /**
         * @brief Waist pose in body_base [x, z, phi] from current joints.
         *
         * Three-joint: FK for x/z/phi; single-joint: [0, joint_angle, 0].
         * Shared by absolute/relative goal parsing and result fill-back.
         */
        bool getCurrentWaistPoseForCommand(
            const Eigen::VectorXd& current_angles,
            Eigen::Vector3d& current_pose,
            std::string& error_message) const;

        /**
         * @brief TF absolute [x,z,phi] from source_frame into body_base.
         *
         * Transforms x/z as a point (y=0); phi is passed through.
         * Requires TF buffer/frames from setupWaistAbsoluteTransform().
         */
        bool resolveWaistAbsoluteTargetToBodyBase(
            const Eigen::Vector3d& source_xz_phi,
            Eigen::Vector3d& body_base_xz_phi,
            std::string& error_message) const;

        /**
         * @brief Parse WaistLiftingPose goal into lifting_delta and requested_target.
         *
         * MODE_RELATIVE: 3-joint uses [dx,dz,dphi]; 1-joint uses z (+phi), x=0.
         * MODE_ABSOLUTE: 3-joint TF then subtract pose; 1-joint TF z then subtract.
         * No lock; safe when caller already holds target_mutex_.
         */
        bool resolveWaistPoseGoalToDelta(
            uint8_t mode,
            const Eigen::Vector3d& input_xz_phi,
            const Eigen::VectorXd& current_angles,
            Eigen::Vector3d& lifting_delta,
            Eigen::Vector3d& requested_target,
            std::string& error_message) const;
        bool setWaistLiftingFactorImpl(double factor);
        bool setWaistTurningFactorImpl(double factor);
        bool setWaistPhiFactorImpl(double factor);
        bool startJointTrajectoryRequestImpl(
            const std::vector<std::string>& request_joint_names,
            const std::vector<arms_ros2_control_msgs::msg::JointWaypoint>& request_waypoints,
            bool time_mode, double movej_trajectory_duration, bool use_waypoint_blend_ratio,
            std::string& message,
            double& planned_duration);
        bool startLinearTrajectoryImpl(
            const arms_ros2_control_msgs::msg::LinearMessage& linear_params,
            std::string& message,
            double& estimated_duration, bool stamped = false);
        bool startCircleTrajectoryImpl(
            const arms_ros2_control_msgs::msg::CircleMessage& circle_params,
            std::string& message,
            double& estimated_duration);

        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
        std::shared_ptr<GravityCompensation> gravity_compensation_;

        void initializeServo(const std::vector<double>& positions);
        bool canUpdateServoTarget() const;
        std::vector<double> advanceServo(double period);
        std::vector<JointServoFilter> servo_filters_;
        bool servo_initialized_{false};

        double duration_{3.0}; // Interpolation duration in seconds
        double movej_max_velocity_{2.0};
        double movej_max_acceleration_{4.0};
        double movej_max_jerk_{20.0};
        bool movej_auto_extend_duration_{true};

        std::vector<double> start_pos_; // Starting position when entering state or starting new movement
        std::vector<double> target_pos_; // Target position to move to
        std::vector<double> hold_positions_; // Position cache used to hold uncommanded joints

        std::mutex target_mutex_; // Mutex for thread-safe target position updates
        bool has_target_{false}; // Whether a target position has been set
        bool interpolation_active_{false}; // Whether interpolation is currently active
        bool state_active_{false}; // Whether the state is currently active (entered)

        // Joint filtering support
        std::vector<std::string> joint_names_; // Joint names extracted from interfaces
        std::string active_prefix_; // Active prefix for filtered control (empty means all joints)
        std::vector<bool> joint_mask_; // Mask indicating which joints to control (true = control, false = hold)
        bool use_prefix_filter_{false}; // Whether to use prefix filtering

        // ROS subscriptions
        std::string topic_base_name_; // Base name for target position topics
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_position_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_position_left_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_position_right_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_position_body_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_position_head_subscription_;

        // Trajectory message subscription
        rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_subscription_;

        std::shared_ptr<tf2_ros::Buffer> cartesian_tf_buffer_;
        bool transformCartesianPoseStamped(
            const geometry_msgs::msg::PoseStamped& in,
            geometry_msgs::msg::PoseStamped& out);

        // Current target joint publisher (shared convention across controllers)
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr current_target_joint_publisher_;
        void publishCurrentTargetJoint(const std::vector<double>& target_positions);

        // Global FSM command publisher for collision-triggered HOLD transitions
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr fsm_command_publisher_;
        void publishFsmCommand(int32_t command);

        // Joint limit checking
        std::shared_ptr<JointLimitsManager> joint_limits_manager_;
        // Optional joint limits manager for URDF-based limits
        std::function<std::vector<double>(const std::vector<double>&)> joint_limit_checker_;
        // Optional joint limit checker callback

        // Interpolation configuration
        InterpolationType interpolation_type_{InterpolationType::TANH};
        double tanh_scale_{3.0};

        // Unified trajectory manager
        JointTrajectoryManager trajectory_manager_;

        /**
         * @brief Update joint mask based on prefix
         * @param prefix Joint name prefix to filter
         */
        void updateJointMask(const std::string& prefix);

        /**
         * @brief Apply joint limit checking to target position
         * @param target_pos Input target position to check
         * @param log_message Optional log message prefix (empty string to skip logging)
         * @return Clamped target position after applying joint limits
         */
        std::vector<double> applyJointLimits(const std::vector<double>& target_pos,
                                             const std::string& log_message = "");

        /**
         * @brief Validate trajectory message
         * @param trajectory Trajectory message to validate
         * @return True if valid, false otherwise
         */
        bool validateTrajectory(const trajectory_msgs::msg::JointTrajectory& trajectory);

        /**
         * @brief Map trajectory joint names to controller joint indices
         * @param trajectory_joint_names Joint names from trajectory message
         * @return Vector of controller joint indices (empty if mapping fails)
         */
        std::vector<size_t> mapJointNames(const std::vector<std::string>& trajectory_joint_names);

        /**
         * @brief Calculate segment durations based on path length
         * @param waypoints Vector of waypoints
         * @param total_duration Total trajectory duration
         * @return Vector of segment durations (size = waypoints.size() - 1)
         */
        std::vector<double> calculateSegmentDurations(
            const std::vector<std::vector<double>>& waypoints,
            double total_duration);

        /**
         * @brief Capture the latest commanded/observed joint positions for hold behavior
         */
        void refreshHoldPositions();

        /** Sync hold/start/target from last_sent and command all joints (no stale hold). */
        void maintainCommandFromLastSent();

        static constexpr double TARGET_EPSILON = 1e-6; // Tolerance for comparing target positions

        MotionMode motion_mode_{MotionMode::MOVEJ};
        // indices of joints that belong to body/waist (determined from joint_names_)
        std::vector<size_t> body_joint_indices_;
        std::unordered_map<std::string, std::unordered_set<std::string>> configured_category_joints_;
        std::unordered_map<std::string, std::string> joint_category_override_;
        std::string controller_category_;


        // Waist lifting support
        std::shared_ptr<arms_controller_common::WaistLiftingPlaner> waist_lifting_planer_;
        std::shared_ptr<tf2_ros::Buffer> waist_absolute_tf_buffer_;
        std::string waist_absolute_source_frame_{"base_footprint"};
        std::string waist_absolute_target_frame_{"body_base"};
        bool waist_lifting_active_{false}; // shared lift/phi execution branch
        double last_waist_phi_factor_{0.0};
        enum class PendingWaistKind { NONE, LIFTING, TURNING, PHI };
        PendingWaistKind pending_waist_kind_{PendingWaistKind::NONE};
        PendingWaistKind pending_motion_waist_kind_{PendingWaistKind::NONE};
        void cancelPendingWaist(PendingWaistKind kind);
        Eigen::Vector3d default_waist_phi_para_{0.25, 1.0, 5.0};
        bool waist_lifting_debug_print_active_{false};
        std::shared_ptr<arms_controller_common::WaistLiftingPlaner> waist_turning_planer_;
        bool waist_turning_active_{false};
        double waist_lifting_duration_{3.0};
        Eigen::Vector3d default_waist_lifting_para_;
        Eigen::Vector3d default_waist_turning_para_;
        double waist_turning_direction_{1.0};
        void updateWaistParam();

        double last_waist_factor_{0.0};
        double last_waist_turning_factor_{0.0};
        static constexpr double waist_factor_epsilon_{1e-6};
        size_t waist_turning_joint_index_{0};
        size_t waist_lift_joint_index_{0};
        size_t waist_pitch_joint_index_{0};
        std::string waist_single_joint_pitch_joint_name_{"body_joint2"};
        bool waist_single_joint_has_pitch_{false};

        std::vector<std::string> waist_joint_names_;
        void setWaistLiftingPlaner();

        /**
         * @brief Update waist lifting limits from joint limits manager
        */
        void updateWaistLiftingLimits();
        size_t waist_joint_count_ = 3;
        /**
         * @brief Get current waist joint angles
         * @return Current waist joint angles as Eigen::Vector3d
         */

        /**
         * @brief Get current waist joint angles
         */
        Eigen::VectorXd getCurrentWaistAngles();
        std::vector<double> applyWaistJointLimits(const std::vector<double>& waist_positions);


        // Service server

        using JointTrajectoryAction = arms_ros2_control_msgs::action::JointTrajectory;
        using JointTrajectoryGoalHandle = rclcpp_action::ServerGoalHandle<JointTrajectoryAction>;
        rclcpp_action::Server<JointTrajectoryAction>::SharedPtr joint_trajectory_action_server_;
        std::shared_ptr<JointTrajectoryGoalHandle> active_joint_trajectory_goal_;
        rclcpp::Time joint_trajectory_action_start_time_;
        double joint_trajectory_planned_duration_{0.0};
        bool joint_trajectory_action_active_{false};

        rclcpp_action::GoalResponse handleJointTrajectoryGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const JointTrajectoryAction::Goal> goal);
        rclcpp_action::CancelResponse handleJointTrajectoryCancel(
            const std::shared_ptr<JointTrajectoryGoalHandle> goal_handle);
        void handleJointTrajectoryAccepted(
            const std::shared_ptr<JointTrajectoryGoalHandle> goal_handle);
        void publishJointTrajectoryFeedback();
        void finishJointTrajectoryAction(bool success, bool canceled, const std::string& message);

        using WaistLiftingPoseAction = arms_ros2_control_msgs::action::WaistLiftingPose;
        using WaistLiftingPoseGoalHandle = rclcpp_action::ServerGoalHandle<WaistLiftingPoseAction>;
        rclcpp_action::Server<WaistLiftingPoseAction>::SharedPtr waist_lifting_pose_action_server_;
        std::shared_ptr<WaistLiftingPoseGoalHandle> active_waist_lifting_pose_goal_;
        rclcpp::Time waist_lifting_pose_action_start_time_;
        bool waist_lifting_pose_action_active_{false};
        bool waist_lifting_pose_reachable_{false};
        Eigen::Vector3d waist_lifting_pose_planned_target_{0.0, 0.0, 0.0};
        rclcpp_action::GoalResponse handleWaistLiftingPoseGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const WaistLiftingPoseAction::Goal> goal);
        rclcpp_action::CancelResponse handleWaistLiftingPoseCancel(
            const std::shared_ptr<WaistLiftingPoseGoalHandle> goal_handle);
        void handleWaistLiftingPoseAccepted(
            const std::shared_ptr<WaistLiftingPoseGoalHandle> goal_handle);
        void publishWaistLiftingPoseFeedback();
        void finishWaistLiftingPoseAction(bool success, int32_t error_code, const std::string& message);

        bool validateJointNames(const std::vector<std::string>& request_joint_names, std::string& error_msg);
        std::vector<double> getCurrentJointPositions(const std::vector<std::string>& joint_names);
        std::vector<double> mapToFullJointPositions(
            const std::vector<std::string>& request_joint_names,
            const std::vector<double>& request_positions);

        CartesianTrajectoryManager cartesian_manager_;

        struct CartesianCommandDefaults
        {
            std::string frame_id{"base_link"};
            std::string ik_type{"AUTO"};
            double max_linear_velocity{0.25};
            double max_linear_acceleration{1.0};
            double max_linear_jerk{5.0};
            double max_angular_velocity{0.5};
            double max_angular_acceleration{1.0};
            double max_angular_jerk{5.0};
        };

        CartesianCommandDefaults cartesian_defaults_;
        void declareCartesianDefaultParameters();
        void updateCartesianDefaults();
        arms_ros2_control_msgs::msg::LinearMessage applyCartesianDefaults(
            const arms_ros2_control_msgs::msg::LinearMessage& linear_params) const;
        arms_ros2_control_msgs::msg::CircleMessage applyCartesianDefaults(
            const arms_ros2_control_msgs::msg::CircleMessage& circle_params) const;

        using ExecuteLinearAction = arms_ros2_control_msgs::action::ExecuteLinear;
        using ExecuteLinearGoalHandle = rclcpp_action::ServerGoalHandle<ExecuteLinearAction>;
        using MovecUseIKAction = arms_ros2_control_msgs::action::MovecUseIK;
        using MovecUseIKGoalHandle = rclcpp_action::ServerGoalHandle<MovecUseIKAction>;

        // Service server for MoveL
        rclcpp::Service<arms_ros2_control_msgs::srv::ExecuteLinear>::SharedPtr linear_trajectory_service_;

        // Action server for MoveL
        rclcpp_action::Server<ExecuteLinearAction>::SharedPtr linear_trajectory_action_server_;
        std::shared_ptr<ExecuteLinearGoalHandle> active_linear_goal_;
        rclcpp::Time linear_action_start_time_;
        double linear_action_estimated_duration_{0.0};
        bool linear_action_active_{false};

        std::shared_ptr<CartesianTrajectoryGoalHandle> active_cartesian_goal_;
        rclcpp::Time cartesian_action_start_time_;
        double cartesian_action_planned_duration_{0.0};
        bool cartesian_action_active_{false};

        bool startCartesianTrajectoryImpl(
            const CartesianTrajectoryAction::Goal& goal,
            std::string& message,
            double& planned_duration);
        void publishCartesianTrajectoryFeedback();
        void finishCartesianTrajectoryAction(bool success, bool canceled, const std::string& message);

        // Service handler for MoveL
        void handleLinearTrajectory(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteLinear::Request> request,
            const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteLinear::Response> response);

        rclcpp_action::GoalResponse handleLinearGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const ExecuteLinearAction::Goal> goal);
        rclcpp_action::CancelResponse handleLinearCancel(
            const std::shared_ptr<ExecuteLinearGoalHandle> goal_handle);
        void handleLinearAccepted(
            const std::shared_ptr<ExecuteLinearGoalHandle> goal_handle);
        bool startLinearTrajectory(
            const arms_ros2_control_msgs::msg::LinearMessage& linear_params,
            std::string& message,
            double& estimated_duration, bool stamped = false);
        void publishLinearFeedback();
        void finishLinearAction(bool success, bool canceled, const std::string& message);

        bool validateLinearRequest(const arms_ros2_control_msgs::msg::LinearMessage& linear_params,
                                   std::string& error_msg);

        StampedFeedbackPreparer stamped_feedback_preparer_;
        bool move_cartesian_active_{false};
        std::vector<std::string> move_cartesian_joint_names_;
        //Service for movec
        rclcpp::Service<arms_ros2_control_msgs::srv::MovecUseIK>::SharedPtr circle_trajectory_service_;

        // Action server for MoveC
        rclcpp_action::Server<MovecUseIKAction>::SharedPtr circle_trajectory_action_server_;
        std::shared_ptr<MovecUseIKGoalHandle> active_circle_goal_;
        rclcpp::Time circle_action_start_time_;
        double circle_action_estimated_duration_{0.0};
        bool circle_action_active_{false};

        // Service handler for Movec
        void handleCircleTrajectory(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<arms_ros2_control_msgs::srv::MovecUseIK::Request> request,
            const std::shared_ptr<arms_ros2_control_msgs::srv::MovecUseIK::Response> response);

        rclcpp_action::GoalResponse handleCircleGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const MovecUseIKAction::Goal> goal);
        rclcpp_action::CancelResponse handleCircleCancel(
            const std::shared_ptr<MovecUseIKGoalHandle> goal_handle);
        void handleCircleAccepted(
            const std::shared_ptr<MovecUseIKGoalHandle> goal_handle);
        bool startCircleTrajectory(
            const arms_ros2_control_msgs::msg::CircleMessage& circle_params,
            std::string& message,
            double& estimated_duration);
        void publishCircleFeedback();
        void finishCircleAction(bool success, bool canceled, const std::string& message);

        bool validateCircleRequest(const arms_ros2_control_msgs::msg::CircleMessage& circle_params,
                                   std::string& error_msg);
        CollisionCheckCallback collision_check_callback_;
        bool collision_detection_enabled_{false};
        double collision_threshold_{0.01};

        Eigen::VectorXd getCurrentJointAngles() const;
        bool checkAndHandleCollision();


        bool stop_to_zero_active_{false};
        std::function<void()> pending_motion_;
        std::function<void()> pending_motion_cancel_;
        std::function<void()> pending_waist_motion_;
        JointSpeedStopPlanner speed_stop_planner_;
    };
} // namespace arms_controller_common
