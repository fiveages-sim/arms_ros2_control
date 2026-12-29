#pragma once
#include "arms_controller_common/utils/Kinematics.h"
#include <Eigen/Dense>
#include <arms_ros2_control_msgs/msg/cartesian_waypoint.hpp>
#include <arms_ros2_control_msgs/msg/circle_message.hpp>
#include <arms_ros2_control_msgs/msg/linear_message.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#ifdef HAS_LINA_PLANNING
#include "lina_planning/planning/path_planner/circular_curve.h"
#include "lina_planning/planning/path_planner/movel.h"
#include "lina_planning/planning/path_planner/planner.h"
#include "lina_planning/planning/path_planner/smooth_curve_of_multi_cartesian_using_blending.h"
#endif

namespace arms_controller_common
{
    struct CartesianTrajectoryLimits
    {
        double max_linear_velocity{0.5};
        double max_linear_acceleration{1.5};
        double max_linear_jerk{6.0};
        double max_angular_velocity{1.5};
        double max_angular_acceleration{4.0};
        double max_angular_jerk{12.0};
        double default_duration{2.0};
        double default_blend_ratio{0.1};
        bool auto_extend_duration{true};
    };

    class CartesianTrajectoryManager
    {
    public:
        CartesianTrajectoryManager();
        ~CartesianTrajectoryManager();

        void setKinematicsSolver(
            const std::shared_ptr<ArmKinematics>& kinematics = nullptr);

        bool planSingleArmMoveL(
            const std::vector<double>& start_joint_pos,
            const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg,
            const double period = 0.01);
        bool planSingleArmMoveC(
            const std::vector<double>& start_joint_pos,
            const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg,
            const double period = 0.01);
        bool planDualArmMoveL(
            const std::vector<double>& start_joint_pos,
            const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg,
            const double period = 0.01);
        bool planDualArmMoveC(
            const std::vector<double>& start_joint_pos,
            const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg,
            const double period = 0.01);
        bool planCartesianTrajectory(
            const std::vector<double>& left_start_joint_pos,
            const std::vector<double>& right_start_joint_pos,
            const std::vector<arms_ros2_control_msgs::msg::CartesianWaypoint>& left_waypoints,
            const std::vector<arms_ros2_control_msgs::msg::CartesianWaypoint>& right_waypoints,
            bool use_waypoint_blend_ratio,
            bool time_mode,
            double trajectory_duration,
            const std::string& ik_type,
            const CartesianTrajectoryLimits& limits,
            double period = 0.01);

        bool getNextJointPos(std::vector<double>& res);
        void setSampleStamp(double t) { last_sample_stamp_ = t; }

        double getPlanningTime() const { return planningTime_; }
        bool isCompleted() const { return completed_; }
        std::string getLastError() const { return last_error_; }
        std::vector<std::string> getMovelJointNames(std::string arm_name);
        void clearPlanner();

        bool hasKinematics() { return arm_kinematics_ != nullptr; }

    private:
        enum PathType { LINE, CIRCLE };

        struct LinearPathArm
        {
            std::vector<EndEffectorPose> poses;
            std::vector<double> segment_durations;
            double elapsed{0.0};
            double total_duration{0.0};
            double period{0.01};
            bool completed{false};
        };

        PathType path_type_{PathType::LINE};

        std::shared_ptr<ArmKinematics> arm_kinematics_;
#ifdef HAS_LINA_PLANNING
        std::unique_ptr<planning::Planner> left_movel_planner_;
        std::unique_ptr<planning::Planner> right_movel_planner_;
        std::unique_ptr<planning::CircularCurver> left_movec_planner_;
        std::unique_ptr<planning::CircularCurver> right_movec_planner_;
#else
        std::unique_ptr<LinearPathArm> left_linear_path_;
        std::unique_ptr<LinearPathArm> right_linear_path_;
#endif
        Eigen::VectorXd left_current_joint_pos_;
        Eigen::VectorXd right_current_joint_pos_;
        std::string arm_type_;
        bool dual_arm_mode_{false};
        bool left_arm_active_{false};
        bool right_arm_active_{false};
        bool completed_ = false;
        std::string last_error_;
        double planningTime_ = 0.0;
        double last_sample_stamp_{0.0};

#ifdef HAS_LINA_PLANNING
        bool validateCircleMsg(
            const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg, std::string& error_message);
        planning::TrajectPoint setCartesianPoint(const EndEffectorPose& input_point);
        planning::TrajectPoint setCartesianPoint(const geometry_msgs::msg::Pose& input_point);
        planning::TrajectoryParameter setCartesianParameter(
            const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg);
        planning::TrajectoryParameter setCartesianParameter(
            const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg);
        bool stepLineArm(const std::string& arm_name,
                         std::unique_ptr<planning::Planner>& planner,
                         Eigen::VectorXd& current_joint_pos,
                         std::vector<double>& result);
        bool stepCircleArm(const std::string& arm_name,
                           std::unique_ptr<planning::CircularCurver>& planner,
                           Eigen::VectorXd& current_joint_pos,
                           std::vector<double>& result);
#else
        bool stepLinearFallbackArm(const std::string& arm_name,
                                   std::unique_ptr<LinearPathArm>& path,
                                   Eigen::VectorXd& current_joint_pos,
                                   std::vector<double>& result);
#endif
        bool validatePose(const geometry_msgs::msg::Pose& pose,
                          const std::string& pose_name,
                          std::string& error_message) const;
        bool solveRealtimeTrackingIK(
            const std::string& arm_name,
            const EndEffectorPose& pose,
            Eigen::VectorXd& current_joint_pos,
            std::vector<double>& result,
            const char* motion_name);
#ifdef HAS_LINA_PLANNING
        double min_val = 1.0e-6;
#endif
        rclcpp::Logger logger_;
    };
} // namespace arms_controller_common
