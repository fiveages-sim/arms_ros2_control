#include "arms_controller_common/utils/CartesianTrajectoryManager.h"
#include "arms_controller_common/utils/TrajectoryRecorder.h"
#include <Eigen/Geometry>
#include <arms_ros2_control_msgs/msg/linear_message.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>

#include "../../include/arms_controller_common/utils/Kinematics.h"

namespace
{
    // Marker / DLS tracking must stay cheap at control rate. AUTO/BFGS keep the
    // full IK budget so execute_linear still honors ik_type.
    constexpr int kRealtimeIkMaxIterations = 50;
    // Slow moves can advance less than the fallback tolerance per cycle.
    // Solve more tightly so DLS does not repeatedly return the previous seed.
    constexpr double kRealtimeIkSolveTol = 1.0e-5;
    constexpr double kRealtimeIkAcceptTol = 1.0e-3;
}

namespace arms_controller_common
{
    CartesianTrajectoryManager::CartesianTrajectoryManager()
        : logger_(rclcpp::get_logger("cartesian_trajectory_manager"))
    {
    }

    CartesianTrajectoryManager::~CartesianTrajectoryManager() = default;

    void CartesianTrajectoryManager::setKinematicsSolver(
        const std::shared_ptr<ArmKinematics>& kinematics)
    {
        arm_kinematics_ = kinematics;
    }

    bool CartesianTrajectoryManager::planSingleArmMoveL(
        const std::vector<double>& start_joint_pos,
        const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg,
        const double period)
    {
        return planLineArm(start_joint_pos, target_point_msg, period, false);
    }

    bool CartesianTrajectoryManager::planLineArm(
        const std::vector<double>& start_joint_pos,
        const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg,
        const double period, bool allow_hold)
    {
        last_error_.clear();
        completed_ = false;
        dual_arm_mode_ = false;
        left_arm_active_ = false;
        right_arm_active_ = false;
        if (!arm_kinematics_)
        {
            last_error_ = "kinematics is not set";
            RCLCPP_WARN(logger_, "%s", last_error_.c_str());
            return false;
        }
        arm_type_ = target_point_msg.arm_name;
        RobotState js(arm_kinematics_->getLeftArmJointCount(),
                      arm_kinematics_->getRightArmJointCount());
        if (arm_type_ == "left")
        {
            js.leftArmJoints = Eigen::Map<const Eigen::VectorXd>(
                start_joint_pos.data(), start_joint_pos.size());
        }
        else if (arm_type_ == "right")
        {
            js.rightArmJoints = Eigen::Map<const Eigen::VectorXd>(
                start_joint_pos.data(), start_joint_pos.size());
        }
        else
        {
            last_error_ = "invalid arm type: " + arm_type_;
            RCLCPP_WARN(logger_, "%s", last_error_.c_str());
            return false;
        }
        Eigen::VectorXd current_joint_pos = Eigen::Map<const Eigen::VectorXd>(
            start_joint_pos.data(), start_joint_pos.size());

        EndEffectorPose start_pose =
            arm_kinematics_->computeSingleEndEffectorPose(js, arm_type_);

        planning::TrajectPoint ps = setCartesianPoint(start_pose);

        planning::TrajectPoint pe = setCartesianPoint(target_point_msg.endpoint);

        // Match moveL::init's distance and shortest-path quaternion half-angle.
        // A stationary side of a dual goal still contributes its full joint vector.
        auto q0 = ps.quaternion_point.q;
        auto q1 = pe.quaternion_point.q;
        q0.normalized();
        q1.normalized();
        const bool hold = allow_hold && (pe.cart_pos - ps.cart_pos).norm() < min_val &&
            std::acos(std::clamp(std::abs(q0.dot(q1)), 0.0, 1.0)) < min_val;
        std::unique_ptr<planning::moveL> planner;
        planningTime_ = 0.0;
        if (!hold)
        {
            planner = std::make_unique<planning::moveL>();
            planning::TrajectoryParameter para = setCartesianParameter(target_point_msg);
            planning::TrajectoryInitParameters init_para(ps, pe, para, period);
            if (!planner->init(init_para))
            {
                last_error_ = "Failed to initialize moveL planner";
                RCLCPP_WARN(logger_, "%s", last_error_.c_str());
                return false;
            }
            planner->setRealStartTime(0.0);
            planningTime_ = planner->getTotalTime();
        }
        ArmKinematics::SolverType ik_tp;
        if (target_point_msg.ik_type == "BFGS")
        {
            ik_tp = ArmKinematics::SolverType::BFGS;
            RCLCPP_DEBUG(logger_, "IK solver set to BFGS");
        }
        else if (target_point_msg.ik_type == "DLS")
        {
            ik_tp = ArmKinematics::SolverType::DLS;
            RCLCPP_DEBUG(logger_, "IK solver set to DLS");
        }
        else
        {
            ik_tp = ArmKinematics::SolverType::AUTO;
            RCLCPP_DEBUG(logger_, "IK solver set to AUTO");
        }
        arm_kinematics_->setSolverType(ik_tp);
        path_type_ = PathType::LINE;
        if (arm_type_ == "left")
        {
            left_movel_planner_ = std::move(planner);
            left_current_joint_pos_ = current_joint_pos;
            right_movel_planner_.reset();
            right_current_joint_pos_.resize(0);
            left_arm_active_ = !hold;
            right_arm_active_ = false;
        }
        else
        {
            right_movel_planner_ = std::move(planner);
            right_current_joint_pos_ = current_joint_pos;
            left_movel_planner_.reset();
            left_current_joint_pos_.resize(0);
            left_arm_active_ = false;
            right_arm_active_ = !hold;
        }
        return true;
    }

    bool CartesianTrajectoryManager::planSingleArmMoveC(
        const std::vector<double>& start_joint_pos,
        const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg,
        const double period)
    {
        last_error_.clear();
        completed_ = false;
        dual_arm_mode_ = false;
        left_arm_active_ = false;
        right_arm_active_ = false;
        if (!arm_kinematics_)
        {
            last_error_ = "kinematics is not set";
            RCLCPP_WARN(logger_, "%s", last_error_.c_str());
            return false;
        }
        std::string error_msg;
        if (!validateCircleMsg(target_circle_msg, error_msg))
        {
            last_error_ = error_msg;
            RCLCPP_WARN(logger_, "%s", last_error_.c_str());
            return false;
        }

        arm_type_ = target_circle_msg.arm_name;
        RobotState js(arm_kinematics_->getLeftArmJointCount(),
                      arm_kinematics_->getRightArmJointCount());
        if (arm_type_ == "left")
        {
            js.leftArmJoints = Eigen::Map<const Eigen::VectorXd>(
                start_joint_pos.data(), start_joint_pos.size());
        }
        else if (arm_type_ == "right")
        {
            js.rightArmJoints = Eigen::Map<const Eigen::VectorXd>(
                start_joint_pos.data(), start_joint_pos.size());
        }
        else
        {
            last_error_ = "invalid arm type: " + arm_type_;
            RCLCPP_WARN(logger_, "%s", last_error_.c_str());
            return false;
        }
        Eigen::VectorXd current_joint_pos = Eigen::Map<const Eigen::VectorXd>(
            start_joint_pos.data(), start_joint_pos.size());

        EndEffectorPose start_pose =
            arm_kinematics_->computeSingleEndEffectorPose(js, arm_type_);

        // 更新起点
        planning::TrajectPoint ps = setCartesianPoint(start_pose);
        // 更新终点
        planning::TrajectPoint pe = setCartesianPoint(target_circle_msg.endpoint);

        planning::TrajectoryParameter para = setCartesianParameter(target_circle_msg);

        std::unique_ptr<planning::CircularCurver> planner = std::make_unique<planning::CircularCurver>();

        if (!target_circle_msg.use_three_point_method)
        {
            planning::TrajectoryInitParameters init_para(ps, pe, para, period);
            if (!planner->init(init_para))
            {
                last_error_ = "Failed to initialize MoveC planner";
                return false;
            }
        }
        else
        {
            planning::TrajectPoint pm = setCartesianPoint(target_circle_msg.midpoint);
            planning::TrajectoryInitParameters init_para(ps, pm, pe, para, period);
            if (!planner->init(init_para))
            {
                last_error_ = "Failed to initialize MoveC planner";
                return false;
            }
        }
        ArmKinematics::SolverType ik_tp;
        if (target_circle_msg.ik_type == "BFGS")
        {
            ik_tp = ArmKinematics::SolverType::BFGS;
        }
        else if (target_circle_msg.ik_type == "DLS")
        {
            ik_tp = ArmKinematics::SolverType::DLS;
        }
        else
        {
            ik_tp = ArmKinematics::SolverType::AUTO;
        }

        arm_kinematics_->setSolverType(ik_tp);
        planner->setRealStartTime(0.0);
        planningTime_ = planner->getTotalTime();
        path_type_ = PathType::CIRCLE;
        if (arm_type_ == "left")
        {
            left_movec_planner_ = std::move(planner);
            left_current_joint_pos_ = current_joint_pos;
            right_movec_planner_.reset();
            right_current_joint_pos_.resize(0);
            left_arm_active_ = true;
            right_arm_active_ = false;
        }
        else
        {
            right_movec_planner_ = std::move(planner);
            right_current_joint_pos_ = current_joint_pos;
            left_movec_planner_.reset();
            left_current_joint_pos_.resize(0);
            left_arm_active_ = false;
            right_arm_active_ = true;
        }
        return true;
    }

    bool CartesianTrajectoryManager::planDualArmMoveL(
        const std::vector<double>& start_joint_pos,
        const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg,
        const double period)
    {
        last_error_.clear();
        completed_ = false;
        dual_arm_mode_ = true;
        left_arm_active_ = true;
        right_arm_active_ = true;

        if (!arm_kinematics_)
        {
            last_error_ = "kinematics is not set";
            return false;
        }

        const size_t left_count = arm_kinematics_->getLeftArmJointCount();
        const size_t right_count = arm_kinematics_->getRightArmJointCount();
        if (start_joint_pos.size() != left_count + right_count)
        {
            last_error_ = "Dual-arm MoveL requires " + std::to_string(left_count + right_count) +
                " start joints, got " + std::to_string(start_joint_pos.size());
            return false;
        }

        arms_ros2_control_msgs::msg::LinearMessage left_msg = target_point_msg;
        left_msg.arm_name = "left";
        arms_ros2_control_msgs::msg::LinearMessage right_msg = target_point_msg;
        right_msg.arm_name = "right";
        right_msg.endpoint = target_point_msg.right_endpoint;

        std::vector<double> left_start(start_joint_pos.begin(), start_joint_pos.begin() + left_count);
        std::vector<double> right_start(start_joint_pos.begin() + left_count, start_joint_pos.end());

        if (!planLineArm(left_start, left_msg, period, true))
        {
            dual_arm_mode_ = false;
            return false;
        }

        const double left_time = planningTime_;
        auto left_planner = std::move(left_movel_planner_);
        auto left_joint_pos = left_current_joint_pos_;

        if (!planLineArm(right_start, right_msg, period, true))
        {
            dual_arm_mode_ = false;
            left_movel_planner_.reset();
            left_current_joint_pos_.resize(0);
            return false;
        }

        const double right_time = planningTime_;
        auto right_planner = std::move(right_movel_planner_);
        auto right_joint_pos = right_current_joint_pos_;

        left_movel_planner_ = std::move(left_planner);
        left_current_joint_pos_ = left_joint_pos;
        right_movel_planner_ = std::move(right_planner);
        right_current_joint_pos_ = right_joint_pos;
        path_type_ = PathType::LINE;
        planningTime_ = std::max(left_time, right_time);
        arm_type_ = "both";
        dual_arm_mode_ = true;
        left_arm_active_ = left_movel_planner_ != nullptr;
        right_arm_active_ = right_movel_planner_ != nullptr;
        // Even a two-sided hold emits one full sample before action completion.
        completed_ = false;
        return true;
    }

    bool CartesianTrajectoryManager::planDualArmMoveC(
        const std::vector<double>& start_joint_pos,
        const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg,
        const double period)
    {
        last_error_.clear();
        completed_ = false;
        dual_arm_mode_ = true;
        left_arm_active_ = true;
        right_arm_active_ = true;

        if (!arm_kinematics_)
        {
            last_error_ = "kinematics is not set";
            return false;
        }

        const size_t left_count = arm_kinematics_->getLeftArmJointCount();
        const size_t right_count = arm_kinematics_->getRightArmJointCount();
        if (start_joint_pos.size() != left_count + right_count)
        {
            last_error_ = "Dual-arm MoveC requires " + std::to_string(left_count + right_count) +
                " start joints, got " + std::to_string(start_joint_pos.size());
            return false;
        }

        arms_ros2_control_msgs::msg::CircleMessage left_msg = target_circle_msg;
        left_msg.arm_name = "left";
        arms_ros2_control_msgs::msg::CircleMessage right_msg = target_circle_msg;
        right_msg.arm_name = "right";
        right_msg.midpoint = target_circle_msg.right_midpoint;
        right_msg.endpoint = target_circle_msg.right_endpoint;
        right_msg.center = target_circle_msg.right_center;
        right_msg.axis = target_circle_msg.right_axis;
        right_msg.rotate_angle = target_circle_msg.right_rotate_angle;

        std::vector<double> left_start(start_joint_pos.begin(), start_joint_pos.begin() + left_count);
        std::vector<double> right_start(start_joint_pos.begin() + left_count, start_joint_pos.end());

        if (!planSingleArmMoveC(left_start, left_msg, period))
        {
            dual_arm_mode_ = false;
            return false;
        }

        const double left_time = planningTime_;
        auto left_planner = std::move(left_movec_planner_);
        auto left_joint_pos = left_current_joint_pos_;

        if (!planSingleArmMoveC(right_start, right_msg, period))
        {
            dual_arm_mode_ = false;
            left_movec_planner_.reset();
            left_current_joint_pos_.resize(0);
            return false;
        }

        const double right_time = planningTime_;
        auto right_planner = std::move(right_movec_planner_);
        auto right_joint_pos = right_current_joint_pos_;

        left_movec_planner_ = std::move(left_planner);
        left_current_joint_pos_ = left_joint_pos;
        right_movec_planner_ = std::move(right_planner);
        right_current_joint_pos_ = right_joint_pos;
        path_type_ = PathType::CIRCLE;
        planningTime_ = std::max(left_time, right_time);
        arm_type_ = "both";
        dual_arm_mode_ = true;
        left_arm_active_ = true;
        right_arm_active_ = true;
        completed_ = false;
        return true;
    }

    bool CartesianTrajectoryManager::getNextJointPos(std::vector<double>& res)
    {
        last_error_.clear();
        if (dual_arm_mode_ && path_type_ == PathType::LINE)
        {
            std::vector<double> left_res;
            std::vector<double> right_res;
            if (left_arm_active_ && !stepLineArm("left", left_movel_planner_, left_current_joint_pos_, left_res))
            {
                return false;
            }
            if (right_arm_active_ && !stepLineArm("right", right_movel_planner_, right_current_joint_pos_, right_res))
            {
                return false;
            }
            if (!left_arm_active_)
                left_res.assign(left_current_joint_pos_.begin(), left_current_joint_pos_.end());
            if (!right_arm_active_)
                right_res.assign(right_current_joint_pos_.begin(), right_current_joint_pos_.end());
            res.clear();
            res.insert(res.end(), left_res.begin(), left_res.end());
            res.insert(res.end(), right_res.begin(), right_res.end());
            const bool left_done = !left_arm_active_ || !left_movel_planner_ || left_movel_planner_->isMotionOver();
            const bool right_done = !right_arm_active_ || !right_movel_planner_ || right_movel_planner_->isMotionOver();
            completed_ = left_done && right_done;
            return true;
        }
        else
        if (dual_arm_mode_&& path_type_

        ==
        PathType::CIRCLE
        )
        {
            std::vector<double> left_res;
            std::vector<double> right_res;
            if (left_arm_active_ && !stepCircleArm("left", left_movec_planner_, left_current_joint_pos_, left_res))
            {
                return false;
            }
            if (right_arm_active_ && !stepCircleArm("right", right_movec_planner_, right_current_joint_pos_, right_res))
            {
                return false;
            }
            res.clear();
            res.insert(res.end(), left_res.begin(), left_res.end());
            res.insert(res.end(), right_res.begin(), right_res.end());
            const bool left_done = !left_arm_active_ || !left_movec_planner_ || left_movec_planner_->isMotionOver();
            const bool right_done = !right_arm_active_ || !right_movec_planner_ || right_movec_planner_->isMotionOver();
            completed_ = left_done && right_done;
            return true;
        }
        else
        if (left_movel_planner_&& path_type_

        ==
        PathType::LINE&& left_arm_active_
        )
        {
            return stepLineArm("left", left_movel_planner_, left_current_joint_pos_, res);
        }
        else
        if (right_movel_planner_&& path_type_

        ==
        PathType::LINE&& right_arm_active_
        )
        {
            return stepLineArm("right", right_movel_planner_, right_current_joint_pos_, res);
        }
        else
        if (left_movec_planner_&& path_type_

        ==
        PathType::CIRCLE&& left_arm_active_
        )
        {
            return stepCircleArm("left", left_movec_planner_, left_current_joint_pos_, res);
        }
        else
        if (right_movec_planner_&& path_type_

        ==
        PathType::CIRCLE&& right_arm_active_
        )
        {
            return stepCircleArm("right", right_movec_planner_, right_current_joint_pos_, res);
        }
        else
        {
            last_error_ = "moveL planner or moveC planner not initialized for DOUBLES interpolation";
            RCLCPP_ERROR(logger_, "moveL planner or moveC planner not initialized for "
                         "DOUBLES interpolation");
            return false;
        }
    };

    std::vector<std::string>
    CartesianTrajectoryManager::getMovelJointNames(std::string arm_name)
    {
        if (!arm_kinematics_)
        {
            RCLCPP_WARN(logger_, "kinematics is not set");
            return {};
        }
        if (arm_name == "left")
        {
            return arm_kinematics_->getLeftArmJointNames();
        }
        else if (arm_name == "right")
        {
            return arm_kinematics_->getRightArmJointNames();
        }
        else if (arm_name == "both")
        {
            auto left_names = arm_kinematics_->getLeftArmJointNames();
            auto right_names = arm_kinematics_->getRightArmJointNames();
            left_names.insert(left_names.end(), right_names.begin(), right_names.end());
            return left_names;
        }
        else
        {
            RCLCPP_WARN(logger_, "invalid arm name: %s", arm_name.c_str());
            return {};
        }
    }

    void CartesianTrajectoryManager::clearPlanner()
    {
        left_movel_planner_.reset();
        right_movel_planner_.reset();
        left_movec_planner_.reset();
        right_movec_planner_.reset();
        left_current_joint_pos_.resize(0);
        right_current_joint_pos_.resize(0);
        dual_arm_mode_ = false;
        left_arm_active_ = false;
        right_arm_active_ = false;
        completed_ = false;
        last_error_.clear();
    }

    bool CartesianTrajectoryManager::validatePose(
        const geometry_msgs::msg::Pose& pose,
        const std::string& pose_name,
        std::string& error_message) const
    {
        if (std::isnan(pose.position.x) || std::isnan(pose.position.y) || std::isnan(pose.position.z))
        {
            error_message = pose_name + " position contains NaN values";
            return false;
        }

        const double qx = pose.orientation.x;
        const double qy = pose.orientation.y;
        const double qz = pose.orientation.z;
        const double qw = pose.orientation.w;
        if (std::isnan(qx) || std::isnan(qy) || std::isnan(qz) || std::isnan(qw))
        {
            error_message = pose_name + " orientation contains NaN values";
            return false;
        }
        return true;
    }

    bool CartesianTrajectoryManager::solveRealtimeTrackingIK(
        const std::string& arm_name,
        const EndEffectorPose& pose,
        Eigen::VectorXd& current_joint_pos,
        std::vector<double>& result,
        const char* motion_name)
    {
        const auto solver = arm_kinematics_->getSolverType();
        const bool dls_rt = (solver == ArmKinematics::SolverType::DLS);
        const int max_iters = dls_rt ? kRealtimeIkMaxIterations : 1500;
        const double tol = dls_rt ? kRealtimeIkSolveTol : 1.0e-4;

        Eigen::VectorXd solution;
        ArmKinematics::SolutionInfo info;
        const bool strict_ok = arm_kinematics_->solveSingleArmIKWithInfo(
            pose, current_joint_pos, solution, info, arm_name, max_iters, tol);

        const bool size_ok = solution.size() == current_joint_pos.size();
        const bool residual_ok =
            dls_rt && size_ok && std::isfinite(info.poseErrorNorm) &&
            info.poseErrorNorm <= kRealtimeIkAcceptTol;

        if (!strict_ok && !residual_ok)
        {
            std::ostringstream oss;
            oss << "IK failed while calculating " << motion_name << " joint position for " << arm_name
                << " arm: solver=" << ArmKinematics::solverTypeName(info.usedSolver)
                << ", status=" << info.status
                << ", final_error=" << info.poseErrorNorm;
            last_error_ = oss.str();
            RCLCPP_ERROR(logger_, "%s", last_error_.c_str());
            return false;
        }

        current_joint_pos = solution;
        result.assign(solution.data(), solution.data() + solution.size());

        auto& rec = arms_controller_common::TrajectoryRecorder::instance();
        if (rec.enabled())
        {
            RobotState js(arm_kinematics_->getLeftArmJointCount(),
                          arm_kinematics_->getRightArmJointCount());
            if (arm_name == "right")
            {
                js.rightArmJoints = solution;
            }
            else
            {
                js.leftArmJoints = solution;
            }
            const EndEffectorPose ik_pose =
                arm_kinematics_->computeSingleEndEffectorPose(js, arm_name);
            arms_controller_common::TrajSample is;
            is.stamp_sec = last_sample_stamp_;
            is.position = {ik_pose.position(0), ik_pose.position(1), ik_pose.position(2)};
            is.quat_xyzw = {ik_pose.quaternion.x(), ik_pose.quaternion.y(),
                            ik_pose.quaternion.z(), ik_pose.quaternion.w()};
            rec.appendIk(arm_name, is);
        }
        return true;
    }

    bool CartesianTrajectoryManager::stepLineArm(
        const std::string& arm_name,
        std::unique_ptr<planning::moveL>& planner,
        Eigen::VectorXd& current_joint_pos,
        std::vector<double>& result)
    {
        if (!planner)
        {
            last_error_ = "MoveL planner is not initialized for " + arm_name + " arm";
            return false;
        }

        if (planner->isMotionOver())
        {
            result.assign(current_joint_pos.data(), current_joint_pos.data() + current_joint_pos.size());
            return true;
        }

        planning::TrajectPoint movel_point = planner->run();
        EndEffectorPose pose;
        pose.position = movel_point.cart_pos;
        Eigen::Quaterniond q(
            movel_point.quaternion_point.q.w, movel_point.quaternion_point.q.x,
            movel_point.quaternion_point.q.y, movel_point.quaternion_point.q.z);
        pose.setQuaternion(q);

        auto& rec = arms_controller_common::TrajectoryRecorder::instance();
        if (rec.enabled())
        {
            arms_controller_common::TrajSample cs;
            cs.stamp_sec = last_sample_stamp_;
            cs.position = {movel_point.cart_pos(0), movel_point.cart_pos(1), movel_point.cart_pos(2)};
            cs.quat_xyzw = {movel_point.quaternion_point.q.x, movel_point.quaternion_point.q.y,
                            movel_point.quaternion_point.q.z, movel_point.quaternion_point.q.w};
            rec.appendCal(arm_name, cs);
        }

        if (!solveRealtimeTrackingIK(arm_name, pose, current_joint_pos, result, "MoveL"))
        {
            return false;
        }
        if (planner->isMotionOver())
        {
            completed_ = !dual_arm_mode_;
        }
        return true;
    }

    bool CartesianTrajectoryManager::stepCircleArm(
        const std::string& arm_name,
        std::unique_ptr<planning::CircularCurver>& planner,
        Eigen::VectorXd& current_joint_pos,
        std::vector<double>& result)
    {
        if (!planner)
        {
            last_error_ = "MoveC planner is not initialized for " + arm_name + " arm";
            return false;
        }

        if (planner->isMotionOver())
        {
            result.assign(current_joint_pos.data(), current_joint_pos.data() + current_joint_pos.size());
            return true;
        }

        planning::TrajectPoint movec_point = planner->run();
        EndEffectorPose pose;
        pose.position = movec_point.cart_pos;
        Eigen::Quaterniond q(
            movec_point.quaternion_point.q.w, movec_point.quaternion_point.q.x,
            movec_point.quaternion_point.q.y, movec_point.quaternion_point.q.z);
        pose.setQuaternion(q);

        auto& rec = arms_controller_common::TrajectoryRecorder::instance();
        if (rec.enabled())
        {
            arms_controller_common::TrajSample cs;
            cs.stamp_sec = last_sample_stamp_;
            cs.position = {movec_point.cart_pos(0), movec_point.cart_pos(1), movec_point.cart_pos(2)};
            cs.quat_xyzw = {movec_point.quaternion_point.q.x, movec_point.quaternion_point.q.y,
                            movec_point.quaternion_point.q.z, movec_point.quaternion_point.q.w};
            rec.appendCal(arm_name, cs);
        }

        if (!solveRealtimeTrackingIK(arm_name, pose, current_joint_pos, result, "MoveC"))
        {
            return false;
        }
        if (planner->isMotionOver())
        {
            completed_ = !dual_arm_mode_;
        }
        return true;
    }

    bool CartesianTrajectoryManager::validateCircleMsg(
        const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg,
        std::string& error_message)
    {
        // 检查时间模式下的时间参数
        if (target_circle_msg.time_mode && target_circle_msg.duration < 0.001)
        {
            error_message = "In time mode, a valid time parameter (duration > 0.001) "
                "must be provided";
            return false;
        }

        // 检查速度模式下的速度参数
        if (!target_circle_msg.time_mode)
        {
            if (fabs(target_circle_msg.max_linear_velocity) < min_val)
            {
                error_message =
                    "In speed mode, the maximum linear speed must be provided";
                return false;
            }
            if (fabs(target_circle_msg.max_angular_velocity) < min_val)
            {
                error_message = "When using attitude interpolation in velocity mode, the "
                    "maximum angular velocity must be provided";
                return false;
            }
            if (fabs(target_circle_msg.max_linear_acceleration) < min_val)
            {
                error_message =
                    "In speed mode, the maximum linear acceleration must be provided";
                return false;
            }
            if (fabs(target_circle_msg.max_angular_acceleration) < min_val)
            {
                error_message = "When using pose interpolation in velocity mode, the "
                    "maximum angular acceleration must be provided";
                return false;
            }
            if (fabs(target_circle_msg.max_linear_jerk) < min_val)
            {
                error_message =
                    "In speed mode, the maximum linear acceleration must be provided";
                return false;
            }
            if (fabs(target_circle_msg.max_angular_jerk) < min_val)
            {
                error_message = "When using attitude interpolation in velocity mode, the "
                    "maximum angular jerk must be provided";
                return false;
            }
        }

        if (target_circle_msg.use_three_point_method)
        {
            // 检查输入的中间点和终点是不是有问题
            if (fabs(target_circle_msg.midpoint.position.x) < min_val &&
                fabs(target_circle_msg.midpoint.position.y) < min_val &&
                fabs(target_circle_msg.midpoint.position.z) < min_val &&
                fabs(target_circle_msg.midpoint.orientation.x) < min_val &&
                fabs(target_circle_msg.midpoint.orientation.y) < min_val &&
                fabs(target_circle_msg.midpoint.orientation.z) < min_val &&
                fabs(target_circle_msg.midpoint.orientation.w) < min_val)
            {
                error_message = "The midpoint of the arc must be inputted";
                return false;
            }
            if (std::isnan(target_circle_msg.midpoint.position.x) ||
                std::isnan(target_circle_msg.midpoint.position.y) ||
                std::isnan(target_circle_msg.midpoint.position.z) ||
                std::isnan(target_circle_msg.midpoint.orientation.x) ||
                std::isnan(target_circle_msg.midpoint.orientation.y) ||
                std::isnan(target_circle_msg.midpoint.orientation.z) ||
                std::isnan(target_circle_msg.midpoint.orientation.w))
            {
                error_message = "The midpoint of the arc must be inputted";
                return false;
            }
            if (fabs(target_circle_msg.endpoint.position.x) < min_val &&
                fabs(target_circle_msg.endpoint.position.y) < min_val &&
                fabs(target_circle_msg.endpoint.position.z) < min_val &&
                fabs(target_circle_msg.endpoint.orientation.x) < min_val &&
                fabs(target_circle_msg.endpoint.orientation.y) < min_val &&
                fabs(target_circle_msg.endpoint.orientation.z) < min_val &&
                fabs(target_circle_msg.endpoint.orientation.w) < min_val)
            {
                error_message = "The endpoint of the arc must be inputted";
                return false;
            }
            if (std::isnan(target_circle_msg.endpoint.position.x) ||
                std::isnan(target_circle_msg.endpoint.position.y) ||
                std::isnan(target_circle_msg.endpoint.position.z) ||
                std::isnan(target_circle_msg.endpoint.orientation.x) ||
                std::isnan(target_circle_msg.endpoint.orientation.y) ||
                std::isnan(target_circle_msg.endpoint.orientation.z) ||
                std::isnan(target_circle_msg.endpoint.orientation.w))
            {
                error_message = "The endpoint of the arc must be inputted";
                return false;
            }
        }
        else
        {
            if (fabs(target_circle_msg.axis.x) < min_val && fabs(target_circle_msg.axis.y) < min_val &&
                fabs(target_circle_msg.axis.z) < min_val)
            {
                error_message = "Please input the axis of rotation for the circular arc";
                return false;
            }

            if (target_circle_msg.rotate_angle < min_val)
            {
                error_message = "Please input the axis of rotation for the circular arc";
                return false;
            }
        }

        return true;
    }

    planning::TrajectPoint CartesianTrajectoryManager::setCartesianPoint(
        const EndEffectorPose& input_point)
    {
        planning::TrajectPoint res;
        res.cart_pos = input_point.position;
        res.quaternion_point.q.w = input_point.quaternion.w();
        res.quaternion_point.q.x = input_point.quaternion.x();
        res.quaternion_point.q.y = input_point.quaternion.y();
        res.quaternion_point.q.z = input_point.quaternion.z();
        return res;
    }

    planning::TrajectPoint CartesianTrajectoryManager::setCartesianPoint(
        const geometry_msgs::msg::Pose& input_point)
    {
        planning::TrajectPoint res;
        res.cart_pos(0) = input_point.position.x;
        res.cart_pos(1) = input_point.position.y;
        res.cart_pos(2) = input_point.position.z;
        res.quaternion_point.q.x = input_point.orientation.x;
        res.quaternion_point.q.y = input_point.orientation.y;
        res.quaternion_point.q.z = input_point.orientation.z;
        res.quaternion_point.q.w = input_point.orientation.w;
        return res;
    }

    planning::TrajectoryParameter CartesianTrajectoryManager::setCartesianParameter(
        const arms_ros2_control_msgs::msg::LinearMessage& target_point_msg)
    {
        if (target_point_msg.time_mode)
        {
            // 时间模式
            double duration = target_point_msg.duration;
            duration = duration > 0.01 ? duration : 5.0;
            planning::TrajectoryParameter time_mode_para(true, duration);
            if (fabs(target_point_msg.max_linear_velocity) > min_val &&
                fabs(target_point_msg.max_linear_acceleration) > min_val &&
                fabs(target_point_msg.max_linear_jerk) > min_val &&
                fabs(target_point_msg.max_angular_velocity) > min_val &&
                fabs(target_point_msg.max_angular_acceleration) > min_val &&
                fabs(target_point_msg.max_angular_jerk) > min_val)
            {
                time_mode_para.max_linear_vel = target_point_msg.max_linear_velocity;
                time_mode_para.max_linear_acc = target_point_msg.max_linear_acceleration;
                time_mode_para.max_linear_jerk = target_point_msg.max_linear_jerk;
                time_mode_para.max_angular_vel = target_point_msg.max_angular_velocity;
                time_mode_para.max_angular_acc =
                    target_point_msg.max_angular_acceleration;
                time_mode_para.max_angular_jerk = target_point_msg.max_angular_jerk;
            }
            return time_mode_para;
        }
        else
        {
            // 速度模式
            planning::TrajectoryParameter speed_mode_para(
                target_point_msg.max_linear_velocity,
                target_point_msg.max_linear_acceleration,
                target_point_msg.max_linear_jerk, target_point_msg.max_angular_velocity,
                target_point_msg.max_angular_acceleration,
                target_point_msg.max_angular_jerk, true);
            return speed_mode_para;
        }
    }

    planning::TrajectoryParameter CartesianTrajectoryManager::setCartesianParameter(
        const arms_ros2_control_msgs::msg::CircleMessage& target_circle_msg)
    {
        if (target_circle_msg.time_mode)
        {
            // 时间模式
            double duration = target_circle_msg.duration;
            duration = duration > 0.01 ? duration : 5.0;

            planning::TrajectoryParameter time_mode_para(
                target_circle_msg.use_slerp_for_orientation, duration);
            if (fabs(target_circle_msg.max_linear_velocity) > min_val &&
                fabs(target_circle_msg.max_linear_acceleration) > min_val &&
                fabs(target_circle_msg.max_linear_jerk) > min_val &&
                fabs(target_circle_msg.max_angular_velocity) > min_val &&
                fabs(target_circle_msg.max_angular_acceleration) > min_val &&
                fabs(target_circle_msg.max_angular_jerk) > min_val)
            {
                time_mode_para.max_linear_vel = target_circle_msg.max_linear_velocity;
                time_mode_para.max_linear_acc = target_circle_msg.max_linear_acceleration;
                time_mode_para.max_linear_jerk = target_circle_msg.max_linear_jerk;
                time_mode_para.max_angular_vel = target_circle_msg.max_angular_velocity;
                time_mode_para.max_angular_acc =
                    target_circle_msg.max_angular_acceleration;
                time_mode_para.max_angular_jerk = target_circle_msg.max_angular_jerk;
            }
            if (!target_circle_msg.use_three_point_method)
            {
                // 直接输入参数
                time_mode_para.circular_rotation_axis(0) = target_circle_msg.axis.x;
                time_mode_para.circular_rotation_axis(1) = target_circle_msg.axis.y;
                time_mode_para.circular_rotation_axis(2) = target_circle_msg.axis.z;

                time_mode_para.center_of_circle(0) = target_circle_msg.center.x;
                time_mode_para.center_of_circle(1) = target_circle_msg.center.y;
                time_mode_para.center_of_circle(2) = target_circle_msg.center.z;


                time_mode_para.no_need_to_calculate_circle_parameters_with_three_point =
                    true;
            }
            time_mode_para.circular_angle = target_circle_msg.rotate_angle;
            return time_mode_para;
        }
        else
        {
            // 速度模式
            planning::TrajectoryParameter speed_mode_para(
                target_circle_msg.max_linear_velocity,
                target_circle_msg.max_linear_acceleration,
                target_circle_msg.max_linear_jerk,
                target_circle_msg.max_angular_velocity,
                target_circle_msg.max_angular_acceleration,
                target_circle_msg.max_angular_jerk,
                target_circle_msg.use_slerp_for_orientation);

            if (!target_circle_msg.use_three_point_method)
            {
                // 直接输入参数
                speed_mode_para.circular_rotation_axis(0) = target_circle_msg.axis.x;
                speed_mode_para.circular_rotation_axis(1) = target_circle_msg.axis.y;
                speed_mode_para.circular_rotation_axis(2) = target_circle_msg.axis.z;

                speed_mode_para.center_of_circle(0) = target_circle_msg.center.x;
                speed_mode_para.center_of_circle(1) = target_circle_msg.center.y;
                speed_mode_para.center_of_circle(2) = target_circle_msg.center.z;


                speed_mode_para.no_need_to_calculate_circle_parameters_with_three_point =
                    true;
            }
            speed_mode_para.circular_angle = target_circle_msg.rotate_angle;
            return speed_mode_para;
        }
    }
} // namespace arms_controller_common
