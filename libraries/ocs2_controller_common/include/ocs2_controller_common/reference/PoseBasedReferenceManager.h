#pragma once

#include <arms_ros2_control_msgs/action/cartesian_trajectory.hpp>
#include <arms_ros2_control_msgs/msg/cartesian_waypoint.hpp>
#include <arms_ros2_control_msgs/msg/circle_message.hpp>
#include <arms_ros2_control_msgs/msg/linear_message.hpp>
#include <arms_ros2_control_msgs/srv/execute_circle.hpp>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#ifdef HAS_LINA_PLANNING
#include <lina_planning/planning/path_planner/circular_curve.h>
#include <lina_planning/planning/path_planner/smooth_curve_of_multi_cartesian_using_blending.h>
#endif
#include <memory>
#include <nav_msgs/msg/path.hpp>
#include <ocs2_controller_common/reference/Ocs2ReferenceTargetContext.hpp>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerDecorator.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>
#include <vector>
#include <tf2_ros/buffer.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace ocs2::controller_common {

class PoseBasedReferenceManager : public ReferenceManagerDecorator {
public:
    PoseBasedReferenceManager(std::string topicPrefix,
                              std::shared_ptr<ReferenceManagerInterface> referenceManagerPtr,
                              Ocs2ReferenceTargetContext target_context);

    ~PoseBasedReferenceManager() override = default;

    void subscribe(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

    void setAcceptingTargets(bool accept);

    using PoseStampedHandler = std::function<void(const geometry_msgs::msg::PoseStamped&)>;
    using DualStampedHandler = std::function<void(const nav_msgs::msg::Path&)>;

    void setStampedTargetHandlers(PoseStampedHandler left,
                                  PoseStampedHandler right = {},
                                  DualStampedHandler dual = {});

    using CartesianTrajectoryAction = arms_ros2_control_msgs::action::CartesianTrajectory;
    using CartesianTrajectoryGoalHandle = rclcpp_action::ServerGoalHandle<CartesianTrajectoryAction>;

    struct CartesianTrajectoryDelegate
    {
        std::function<rclcpp_action::GoalResponse(
            const rclcpp_action::GoalUUID&,
            std::shared_ptr<const CartesianTrajectoryAction::Goal>)> handle_goal;
        std::function<rclcpp_action::CancelResponse(
            std::shared_ptr<CartesianTrajectoryGoalHandle>)> handle_cancel;
        std::function<void(
            std::shared_ptr<CartesianTrajectoryGoalHandle>)> handle_accepted;
    };

    /**
     * Optional delegate invoked for <controller>/cartesian_trajectory when OCS2 is not
     * accepting targets (e.g. MOVEJ+IK mode in ocs2_arm_controller).
     */
    void setCartesianTrajectoryDelegate(CartesianTrajectoryDelegate delegate);

    [[nodiscard]] std::shared_ptr<tf2_ros::Buffer> getTfBuffer() const;

    void setCurrentObservation(const SystemObservation& observation);

    void resetTargetStateCache();

    bool tryResetSplitArmTargets(const vector_t& left_pose, const vector_t& right_pose,
                                std::optional<Eigen::Isometry3d> coupling,
                                const std::function<void()>& reset_mpc);
    void clearSplitArmCoupling();

    void setCurrentEndEffectorPoses(const vector_t& left_ee_pose, const vector_t& right_ee_pose,
                                    bool update_target_trajectory = true);

    void resetLeftEndEffectorTarget(
        const vector_t& left_ee_pose, bool update_target_trajectory = true);
    void resetRightEndEffectorTarget(
        const vector_t& right_ee_pose, bool update_target_trajectory = true);

    /**
     * External EE commands are dropped for an arm while this returns false.
     * Covers pose, stamped, twist, twist/stamped, relative, path, circle, and dual-target inputs.
     * Internal resets (resetLeft/RightEndEffectorTarget, setCurrentEndEffectorPoses) stay open.
     * Invoked from subscription threads; the predicate must be thread-safe.
     * An empty predicate accepts every arm. is_left selects the arm.
     */
    void setArmExternalCommandPredicate(std::function<bool(bool is_left)> predicate);

    void setBodyPoseReference(const vector_t& body_pose_xyzw_7);
    /** Update only body target (keep arm targets unchanged), optionally pushing trajectory to MPC. */
    void setBodyPoseTargetOnly(const vector_t& body_pose_xyzw_7, bool update_target_trajectory = true);
    void setHeadPoseReference(const vector_t& head_pose_xyzw_7);
    void setHeadPoseTargetOnly(const vector_t& head_pose_xyzw_7, bool update_target_trajectory = true);
    /** Optional planar base pose block (only x, y, yaw are used by the base constraint). */
    void setBasePoseReference(const vector_t& base_pose_xyzw_7);
    /**
     * Update only the base target. interpolate=true creates a moveL from the previous
     * target; false resets the buffer immediately (use when entering BASE_TRACKING so a
     * stale target cannot pull the chassis before the measured pose takes over).
     */
    void setBasePoseTargetOnly(const vector_t& base_pose_xyzw_7,
                               bool update_target_trajectory = true,
                               bool interpolate = true);
    /**
     * Keep a held arm's target attached to the current held EE pose while an enable is
     * pending. Other channels' active reference buffers are preserved, and the current
     * target is published so the RViz marker follows the robot.
     */
    void setHeldEndEffectorTarget(bool left, const vector_t& pose);
    /** Publish cached current targets for visualization/marker refresh, without modifying MPC targets. */
    void publishCurrentTargetsFromCache();

    void cacheTargetTrajectoriesSnapshot(const TargetTrajectories& target_trajectories);

    [[nodiscard]] bool sampleDesiredEndEffectorPoses(
        double time,
        vector_t& left_pose_7_xyzw,
        vector_t& right_pose_7_xyzw,
        const std::optional<Eigen::Isometry3d>& coupling_override = std::nullopt) const;

    std::function<void()> prepareMoveJTargetFeedback(
        const arms_ros2_control_msgs::msg::LinearMessage& params);


    /**
     * Under wheel-humanoid COUPLED: update only the right-arm marker/cache from a left pose + captured
     * relative. Does not push MPC TargetTrajectories.
     */
    void setCoupledRightMarkerFromLeftPose(const vector_t& left_pose7_xyzw, bool publish = true);

    /**
     * Coupled leadership: record that the left arm just commanded.
     * Call when entering BIMANUAL_COUPLED so VR right packets cannot steal leadership
     * before the first left heartbeat.
     */
    void markLeftCouplingCommand();

    /** Build the explicit dual-arm + optional body/head/base layout. */
    static vector_t assembleWheelHumanoidTargetState(
        const vector_t& left_pose7_xyzw, const vector_t& right_pose7_xyzw,
        const vector_t& body_pose7_xyzw, const vector_t& head_pose7_xyzw,
        const vector_t& base_pose7_xyzw,
        bool body_target_enabled, bool head_target_enabled, bool base_target_enabled);

private:
    void setupTfBuffer(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);
    void tfMsgCallback(const tf2_msgs::msg::TFMessage::SharedPtr msg, bool is_static);
    void updateParam();
    void leftPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void rightPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void bodyPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void headPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void basePoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void leftPoseStampedCallback(geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void rightPoseStampedCallback(geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void leftTwistCallback(geometry_msgs::msg::Twist::SharedPtr msg);
    void rightTwistCallback(geometry_msgs::msg::Twist::SharedPtr msg);
    void bodyTwistCallback(geometry_msgs::msg::Twist::SharedPtr msg);
    void headTwistCallback(geometry_msgs::msg::Twist::SharedPtr msg);
    void leftTwistStampedCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void rightTwistStampedCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void bodyTwistStampedCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void headTwistStampedCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void leftRelativeCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void rightRelativeCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void bodyRelativeCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void headRelativeCallback(geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void dualTargetStampedCallback(nav_msgs::msg::Path::SharedPtr msg);
    void bodyPoseStampedCallback(geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void headPoseStampedCallback(geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void basePoseStampedCallback(geometry_msgs::msg::PoseStamped::SharedPtr msg);
    rclcpp_action::GoalResponse handleCartesianTrajectoryGoal(
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const CartesianTrajectoryAction::Goal> goal);
    rclcpp_action::CancelResponse handleCartesianTrajectoryCancel(
        const std::shared_ptr<CartesianTrajectoryGoalHandle> goal_handle);
    void handleCartesianTrajectoryAccepted(
        const std::shared_ptr<CartesianTrajectoryGoalHandle> goal_handle);
    void updateActiveCartesianGoals();
    void abortAllActiveCartesianGoals(const std::string& reason);
    void updateTargetTrajectory();
    void updateTrajectory(const vector_t& previous_left_target_state, const vector_t& previous_right_target_state);
    void updateTrajectoryWithBody(const vector_t& previous_left_target_state, const vector_t& previous_right_target_state,
                                  const vector_t& previous_body_target_state);
    void updateBodyTrajectory(const vector_t& previous_body_target_state);
    void updateHeadTrajectory(const vector_t& previous_head_target_state);
    void updateBaseTrajectory(const vector_t& previous_base_target_state);

    [[nodiscard]] int effectiveTargetStateDim() const;
    [[nodiscard]] vector_t identityBodyPose7() const;
    [[nodiscard]] vector_t bodySegmentForAssembly() const;
    [[nodiscard]] bool isWheelHumanoidTargetLayout() const;
    [[nodiscard]] vector_t assembleDualArmReferenceState(const vector_t& left7, const vector_t& right7) const;

    void leftPoseStampedPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void rightPoseStampedPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void bodyPoseStampedPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void headPoseStampedPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);
    void basePoseStampedPoseCallback(geometry_msgs::msg::Pose::SharedPtr msg);

    void applyLeftAbsoluteTarget(const vector_t& goal7, bool interpolate);
    void applyRightAbsoluteTarget(const vector_t& goal7, bool interpolate);
    void applyBodyAbsoluteTarget(const vector_t& goal7, bool interpolate);
    void applyHeadAbsoluteTarget(const vector_t& goal7, bool interpolate);
    void applyBaseAbsoluteTarget(const vector_t& goal7, bool interpolate);

    [[nodiscard]] static vector_t composeTwistDelta(const vector_t& base7,
                                                    const geometry_msgs::msg::Twist& delta);

    [[nodiscard]] bool twistStampedToBaseTwist(const geometry_msgs::msg::TwistStamped& msg,
                                               geometry_msgs::msg::Twist& out_twist_base) const;

    [[nodiscard]] static vector_t integrateTwistVelocity(const vector_t& base7,
                                                         const geometry_msgs::msg::Twist& velocity,
                                                         double dt);

    void latchLeftTwist(const geometry_msgs::msg::Twist& twist_base);
    void latchRightTwist(const geometry_msgs::msg::Twist& twist_base);
    void latchBodyTwist(const geometry_msgs::msg::Twist& twist_base);
    void latchHeadTwist(const geometry_msgs::msg::Twist& twist_base);
    void integrateLatchedTwists(double dt);
    void clearTwistLatchIfTimedOut();

    void processPoseStamped(const geometry_msgs::msg::PoseStamped::SharedPtr& msg,
                            std::function<void(geometry_msgs::msg::Pose::SharedPtr)> callback);

    [[nodiscard]] bool parsePoseStampedToState(const geometry_msgs::msg::PoseStamped& pose_stamped,
                                               const char* tag,
                                               vector_t& out_state) const;

    void publishCurrentTargets(const std::string& target_type = "");

    /** Wheel-humanoid COUPLED: after updating one arm target, set the other from the captured relative pose.
     *  Returns true if the opposite arm target was synchronized. */
    [[nodiscard]] bool syncCoupledOppositeArmIfNeeded(bool left_target_was_updated);

    /** True when dual-arm wheel-humanoid is in captured BIMANUAL_COUPLED. */
    [[nodiscard]] bool isBimanualCoupled() const;
    [[nodiscard]] std::optional<Eigen::Isometry3d> getCapturedCoupling() const;
    bool applySplitCouplingToWaypoints(std::vector<vector_t>& left, std::vector<vector_t>& right);

    /** True if a left-originated command arrived within kCoupledLeftLeaderTimeoutSec_. */
    [[nodiscard]] bool isCoupledLeftLeaderFresh() const;

    void rebuildTargetTrajectoriesFromActiveArmReferenceBuffers(double start_time,
                                                                  double minimum_duration);

    const std::string topic_prefix_;
    Ocs2ReferenceTargetContext target_context_;
    bool dual_arm_mode_{false};

    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr left_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr right_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr body_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr head_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr base_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr left_pose_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr right_pose_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr left_twist_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr right_twist_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr body_twist_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr head_twist_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr left_twist_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr right_twist_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr body_twist_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr head_twist_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr left_relative_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr right_relative_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr body_relative_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr head_relative_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr dual_target_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr body_pose_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr head_pose_stamped_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr base_pose_stamped_subscriber_;

    rclcpp_action::Server<CartesianTrajectoryAction>::SharedPtr cartesian_trajectory_action_server_;
    CartesianTrajectoryDelegate cartesian_trajectory_delegate_;
    std::mutex cartesian_delegate_mutex_;
    std::set<rclcpp_action::GoalUUID> delegated_cartesian_goals_;

    struct ActiveCartesianGoal
    {
        std::shared_ptr<CartesianTrajectoryGoalHandle> goal_handle;
        double start_sim_time{0.0};
        double end_sim_time{0.0};
        double planned_duration{0.0};
        std::chrono::steady_clock::time_point start_wall_time{};
        std::chrono::steady_clock::time_point last_feedback_wall_time{};
        bool owns_left{false};
        bool owns_right{false};
    };
    std::vector<ActiveCartesianGoal> active_cartesian_goals_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_target_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_target_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr body_target_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr head_target_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr base_target_publisher_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    std::shared_ptr<rclcpp::Clock> clock_;
    std::string base_frame_;

    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    rclcpp::Logger logger_{rclcpp::get_logger("PoseBasedReferenceManager")};

    struct ArmReferenceBuffer {
        double startTime{0.0};
        double duration{0.0};
        std::vector<vector_t> path;
        std::vector<double> segmentDurations;
        bool linearInterpolation{false};
#ifdef HAS_LINA_PLANNING
        std::shared_ptr<planning::SmoothCurveOfMultiCartesianUsingBlending> smoothPlanner;
#endif
    };

    ArmReferenceBuffer left_arm_reference_buffer_;
    ArmReferenceBuffer right_arm_reference_buffer_;
    ArmReferenceBuffer body_reference_buffer_;
    ArmReferenceBuffer head_reference_buffer_;
    /** Optional planar base moveL buffer; only x, y, yaw are used by the constraint. */
    ArmReferenceBuffer base_reference_buffer_;

    [[nodiscard]] bool anyReferenceBufferActive(double time) const;

    static vector_t interpolatePose7(const vector_t& start, const vector_t& goal, double alpha);
    [[nodiscard]] double minimumPoseDuration(const vector_t& start, const vector_t& goal) const;
    [[nodiscard]] double samplePoseProgress(const vector_t& start, const vector_t& goal,
                                            double elapsed, double duration) const;

    void resetArmReferenceBuffer(ArmReferenceBuffer& buffer, const vector_t& pose, double time);
    void setArmReferenceBufferFromWaypoints(ArmReferenceBuffer& buffer,
                                            const vector_t& fallback_start_pose,
                                            const std::vector<vector_t>& waypoints,
                                            double start_time,
                                            double duration);
    bool setArmReferenceBufferFromCartesianWaypoints(
        ArmReferenceBuffer& buffer,
        const vector_t& fallback_start_pose,
        const std::vector<vector_t>& waypoint_poses,
        const std::vector<arms_ros2_control_msgs::msg::CartesianWaypoint>& waypoints,
        bool use_waypoint_blend_ratio,
        bool time_mode,
        double trajectory_duration,
        double start_time,
        std::string& error_message);
    [[nodiscard]] vector_t sampleArmReferenceBuffer(const ArmReferenceBuffer& buffer,
                                                    const vector_t& fallback_pose,
                                                    double time) const;
    [[nodiscard]] bool isArmReferenceBufferActive(const ArmReferenceBuffer& buffer, double time) const;
    void rebuildTargetTrajectoriesFromArmReferenceBuffers(double start_time, double end_time);
    void publishTargetTrajectories(TargetTrajectories target_trajectories);

    SystemObservation current_observation_;
    bool has_observation_time_{false};
    double last_observation_time_{0.0};
    vector_t left_target_state_;
    vector_t right_target_state_;
    vector_t body_pose_7_xyzw_;
    vector_t head_pose_7_xyzw_;
    vector_t base_pose_7_xyzw_;

    geometry_msgs::msg::Twist left_latched_twist_{};
    geometry_msgs::msg::Twist right_latched_twist_{};
    geometry_msgs::msg::Twist body_latched_twist_{};
    geometry_msgs::msg::Twist head_latched_twist_{};
    std::atomic<bool> left_twist_active_{false};
    std::atomic<bool> right_twist_active_{false};
    std::atomic<bool> body_twist_active_{false};
    std::atomic<bool> head_twist_active_{false};
    std::chrono::steady_clock::time_point left_twist_stamp_{};
    std::chrono::steady_clock::time_point right_twist_stamp_{};
    std::chrono::steady_clock::time_point body_twist_stamp_{};
    std::chrono::steady_clock::time_point head_twist_stamp_{};
    static constexpr double kTwistTimeoutSec_{0.2};
    /** Coupled: left remains leader while it keeps commanding; after this gap, right may lead. */
    std::chrono::steady_clock::time_point last_left_coupling_command_stamp_{};
    static constexpr double kCoupledLeftLeaderTimeoutSec_{0.2};

    double trajectory_duration_{2.0};
    double moveL_duration_{2.0};
    double moveL_trajectory_blend_ratio_{0.1};
    double moveL_sample_interval_{0.04};
    double moveL_max_linear_velocity_{0.5};
    double moveL_max_linear_acceleration_{1.5};
    double moveL_max_linear_jerk_{6.0};
    double moveL_max_angular_velocity_{1.5};
    double moveL_max_angular_acceleration_{4.0};
    double moveL_max_angular_jerk_{12.0};
    bool moveL_auto_extend_duration_{true};

#ifdef HAS_LINA_PLANNING
    std::shared_ptr<planning::CircularCurver> left_circle_curve_;
    std::shared_ptr<planning::CircularCurver> right_circle_curve_;

    rclcpp::Service<arms_ros2_control_msgs::srv::ExecuteCircle>::SharedPtr left_circle_service_;
    rclcpp::Service<arms_ros2_control_msgs::srv::ExecuteCircle>::SharedPtr right_circle_service_;

    void handleLeftCircleService(const std::shared_ptr<rmw_request_id_t> request_header,
                                 const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
                                 std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response);

    void handleRightCircleService(const std::shared_ptr<rmw_request_id_t> request_header,
                                  const std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Request> request,
                                  std::shared_ptr<arms_ros2_control_msgs::srv::ExecuteCircle::Response> response);

    struct ServiceExecutionState {
        bool is_executing = false;
        std::chrono::steady_clock::time_point start_time;
        double total_duration = 0.0;
        vector_t start_state;
        std::shared_ptr<planning::CircularCurver> curve;
        std::string arm_name;
        scalar_array_t time_trajectory;
        vector_array_t state_trajectory;
        size_t current_point_index = 0;
        std::mutex mutex;
    };

    ServiceExecutionState left_service_state_;
    ServiceExecutionState right_service_state_;

    void startServiceExecution(ServiceExecutionState& state, const vector_t& start_pose,
                               const arms_ros2_control_msgs::msg::CircleMessage& msg, const std::string& arm_name);

    void sendPlannedTrajectoryToOCS2(const scalar_array_t& time_traj, const vector_array_t& pose_trajectory,
                                       const std::string& arm_name);

    bool validateCircleRequest(vector_t start_pose, const arms_ros2_control_msgs::srv::ExecuteCircle::Request::SharedPtr request,
                               std::string& error_message);

    void transCircleMessageToBaseFrame(const arms_ros2_control_msgs::msg::CircleMessage& msg,
                                       arms_ros2_control_msgs::msg::CircleMessage::SharedPtr base_msg);
    bool initCircleCurve(vector_t start_pose, arms_ros2_control_msgs::msg::CircleMessage::SharedPtr msg,
                         std::shared_ptr<planning::CircularCurver> circle_ptr);
    double min_val = 1.0e-6;
#endif

    [[nodiscard]] bool shouldAcceptExternalTargets() const
    {
        return accepting_targets_.load(std::memory_order_acquire);
    }

    /** False while this arm must keep the pose written by an internal reset. */
    [[nodiscard]] bool armExternalCommandAllowed(bool is_left) const;
    void warnBlockedArmExternalCommand(bool is_left) const;

    std::mutex arm_target_mutex_;
    std::shared_ptr<const TargetTrajectories> latest_target_trajectories_;
    std::optional<Eigen::Isometry3d> split_coupling_;
    std::atomic<bool> accepting_targets_{true};
    std::function<bool(bool)> arm_external_command_predicate_;
    PoseStampedHandler stamped_left_handler_;
    PoseStampedHandler stamped_right_handler_;
    DualStampedHandler stamped_dual_handler_;
};

} // namespace ocs2::controller_common
