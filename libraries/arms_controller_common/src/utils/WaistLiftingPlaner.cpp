#include "arms_controller_common/utils/WaistLiftingPlaner.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace arms_controller_common
{
    bool WaistLiftingPlaner::initSpeedJPlannerFromState(
        const double start_pos, const double start_vel, const double target_vel,
        const double max_acc, const double max_jerk, const double total_time,
        const double period)
    {
#ifdef HAS_LINA_PLANNING
        speedj_planner_ = std::make_unique<planning::SpeedJ>();
        size_t nr_of_joints = 1;
        planning::TrajectPoint start_joint_point(nr_of_joints);
        planning::TrajectPoint end_joint_point(nr_of_joints);
        planning::TrajectoryParameter traj_param(nr_of_joints);
        start_joint_point.joint_pos(0) = start_pos;
        start_joint_point.joint_vel(0) = start_vel;
        end_joint_point.joint_vel(0) = target_vel;
        traj_param.joint_max_acc(0) = max_acc;
        traj_param.joint_max_jerk(0) = max_jerk;
        if (std::fabs(target_vel - start_vel) > min_val)
        {
            traj_param.total_time = total_time;
        }
        else
        {
            traj_param.total_time = 0.0;
        }
        planning::TrajectoryInitParameters speedj_init_para(
            start_joint_point, end_joint_point, traj_param, period);
        if (!speedj_planner_->init(speedj_init_para))
        {
            std::cerr << "Failed to init speedj planning" << std::endl;
            return false;
        }
        speedj_planner_->setRealStartTime(0.0);
        return true;
#else
        (void)start_pos;
        (void)start_vel;
        (void)target_vel;
        (void)max_acc;
        (void)max_jerk;
        (void)total_time;
        (void)period;
        return false;
#endif
    }

    bool WaistLiftingPlaner::resolveSpeedModeMaxReachablePos(
        const Eigen::Vector3d& init_joint_angle, const double start_pos,
        const double target_speed, double& max_reachable_pos)
    {
        if (std::abs(target_speed) <= min_val)
        {
            max_reachable_pos = start_pos;
            return true;
        }
        const double direction = (target_speed > 0.0) ? 1.0 : -1.0;
        if (phi_speed_)
        {
            if (!type_three_joint_)
            {
                double lower, upper;
                getSingleJointPhiRange(lower, upper);
                max_reachable_pos = direction > 0.0 ? upper : lower;
                return true;
            }
            // 将目标俯仰方向换算为第三关节原始角度的变化方向：正向取上限，反向取下限。
            // raw_limit 是对应方向的原始关节角限位，随后再换算为俯仰角 phi。
            const double raw_limit = direction * rotation_direction_(2) > 0.0
                ? limit_angle_upper_(2) : limit_angler_lower_(2);
            const double requested_phi = start_pos +
                (raw_limit - init_joint_angle(2)) * rotation_direction_(2);
            Eigen::Vector3d feasible;
            if (!resolveFeasibleLiftingEndThreeJoint(
                    init_joint_angle, Eigen::Vector3d(x_, phi_fixed_z_, start_pos),
                    Eigen::Vector3d(x_, phi_fixed_z_, requested_phi), feasible))
            {
                return false;
            }
            max_reachable_pos = feasible.z();
            return true;
        }
        if (type_three_joint_)
        {
            const double max_workspace = std::abs(l1_) + std::abs(l2_);
            const double requested_end = start_pos + direction * (2.0 * max_workspace + 0.01);
            return resolveFeasibleLiftingEnd(init_joint_angle, start_pos, requested_end,
                                             max_reachable_pos);
        }
        max_reachable_pos = (direction > 0.0) ? single_joint_limit_upper_ : single_joint_limit_lower_;
        return true;
    }

    bool WaistLiftingPlaner::resolveFeasibleLiftingEndSingleJoint(
        const double start_pos, const double requested_end, double& feasible_end)
    {
        (void)start_pos;
        double min_height = 0.0;
        double max_height = 0.0;
        getSingleJointHeightRange(min_height, max_height);
        feasible_end = std::clamp(requested_end, min_height, max_height);
        return true;
    }

    bool WaistLiftingPlaner::resolveFeasibleSingleJointPhi(
        const double requested_phi, double& feasible_phi)
    {
        double min_phi = 0.0;
        double max_phi = 0.0;
        getSingleJointPhiRange(min_phi, max_phi);
        feasible_phi = std::clamp(requested_phi, min_phi, max_phi);
        return true;
    }

    bool WaistLiftingPlaner::resolveFeasibleLiftingEndThreeJoint(
        const Eigen::Vector3d& init_joint_angle, const Eigen::Vector3d& start_pose,
        const Eigen::Vector3d& requested_end, Eigen::Vector3d& feasible_end)
    {
        Eigen::Vector3d endpoint_joint_angle;
        if (threeLinkPlanerEndpointIK(init_joint_angle, requested_end.x(), requested_end.y(),
                                      requested_end.z(), endpoint_joint_angle, false))
        {
            feasible_end = requested_end;
            return true;
        }

        double low = 0.0;
        double high = 1.0;
        bool found = false;
        Eigen::Vector3d best = start_pose;
        constexpr int kMaxBinarySearchIterations = 32;
        for (int i = 0; i < kMaxBinarySearchIterations; ++i)
        {
            const double mid = 0.5 * (low + high);
            const Eigen::Vector3d candidate = start_pose + (requested_end - start_pose) * mid;
            if (threeLinkPlanerEndpointIK(init_joint_angle, candidate.x(), candidate.y(),
                                          candidate.z(), endpoint_joint_angle, false))
            {
                best = candidate;
                low = mid;
                found = true;
            }
            else
            {
                high = mid;
            }
        }

        if (!found)
        {
            if (!threeLinkPlanerEndpointIK(init_joint_angle, start_pose.x(), start_pose.y(),
                                           start_pose.z(), endpoint_joint_angle, true))
            {
                std::cerr << "Current waist pose is not reachable by endpoint IK" << std::endl;
                return false;
            }
        }

        feasible_end = best;
        return true;
    }

    bool WaistLiftingPlaner::resolveFeasibleLiftingEnd(
        const Eigen::Vector3d& init_joint_angle, const double start_pos,
        const double requested_end, double& feasible_end)
    {
        if (type_three_joint_)
        {
            Eigen::Vector3d feasible_end_pose;
            const bool ok = resolveFeasibleLiftingEndThreeJoint(
                init_joint_angle,
                Eigen::Vector3d(x_, start_pos, phi_),
                Eigen::Vector3d(x_, requested_end, phi_),
                feasible_end_pose);
            feasible_end = feasible_end_pose.y();
            return ok;
        }
        return resolveFeasibleLiftingEndSingleJoint(start_pos, requested_end, feasible_end);
    }

    bool WaistLiftingPlaner::initTargetLiftingLength(
        const Eigen::Vector3d& init_joint_angle, const Eigen::Vector3d& lifting_delta,
        const double duration, const double period)
    {
        speed_bounds_valid_ = false;
        type_speed_ = false;
        phi_speed_ = false;
        speed_mode_max_reachable_valid_ = false;
        speed_mode_stop_replanned_ = false;
        length_plan_uses_xz_ = false;
        current_joint_angle_ = init_joint_angle;
        double start_pos = 0.0;
        double end_pos = 0.0;

        if (type_three_joint_)
        {
            // 对于三关节，我们规划的是z方向的变化
            double init_x, init_z, init_phi;
            threeLinkPlanerFK(init_joint_angle, &init_x, &init_z, &init_phi);
            x_ = init_x;
            phi_ = init_phi;
            start_x_ = init_x;
            start_z_ = init_z;
            start_phi_ = init_phi;
            const Eigen::Vector3d start_pose(init_x, init_z, init_phi);
            const Eigen::Vector3d requested_end_pose(
                init_x + lifting_delta(0), init_z + lifting_delta(1), init_phi + lifting_delta(2));
            Eigen::Vector3d end_pose;
            if (!resolveFeasibleLiftingEndThreeJoint(
                    init_joint_angle, start_pose, requested_end_pose, end_pose))
            {
                last_planned_lifting_length_ = 0.0;
                length_plan_uses_xz_ = false;
                return false;
            }
            target_x_ = end_pose.x();
            target_z_ = end_pose.y();
            target_phi_ = end_pose.z();
            phi_ = target_phi_;
            const Eigen::Vector3d planned_delta = end_pose - start_pose;
            last_planned_lifting_length_ = planned_delta.norm();
            start_pos = 0.0;
            end_pos = 1.0;
            length_plan_uses_xz_ = true;
        }
        else
        {
            double start_height = 0.0;
            calculateSingleJointHeight(init_joint_angle(0), start_height);
            double start_phi = 0.0;
            calculateSingleJointPhi(init_joint_angle(1), start_phi);

            const double requested_end_height = start_height + lifting_delta(1);
            if (!resolveFeasibleLiftingEnd(init_joint_angle, start_height,
                                           requested_end_height, end_pos))
            {
                last_planned_lifting_length_ = 0.0;
                return false;
            }

            double feasible_phi = 0.0;
            if (!resolveFeasibleSingleJointPhi(start_phi + lifting_delta(2), feasible_phi))
            {
                last_planned_lifting_length_ = 0.0;
                return false;
            }

            start_z_ = start_height;
            start_phi_ = start_phi;
            target_x_ = 0.0;
            target_z_ = end_pos;
            target_phi_ = feasible_phi;
            const Eigen::Vector2d planned_delta(end_pos - start_height,
                                                feasible_phi - start_phi);
            last_planned_lifting_length_ = planned_delta.norm();
            start_pos = 0.0;
            end_pos = 1.0;
            length_plan_uses_xz_ = true;
        }

#ifdef HAS_LINA_PLANNING
        movej_planner_ = std::make_unique<planning::moveJ>();
        size_t nr_of_joints = 1;
        planning::TrajectPoint start_joint_point(nr_of_joints);
        planning::TrajectPoint end_joint_point(nr_of_joints);
        planning::TrajectoryParameter traj_param(duration, nr_of_joints);
        start_joint_point.joint_pos(0) = start_pos;
        end_joint_point.joint_pos(0) = end_pos;

        planning::TrajectoryInitParameters movej_init_para(
            start_joint_point, end_joint_point, traj_param, period);

        if (!movej_planner_->init(movej_init_para))
        {
            return false;
        }

        movej_planner_->setRealStartTime(0.0);
#else
        speed_plan_state_.period = std::max(period, 1.0e-4);
        speed_plan_state_.elapsed_time = 0.0;
        speed_plan_state_.total_time = std::max(duration, 0.0);
        speed_plan_state_.start_pos = start_pos;
        speed_plan_state_.target_pos = end_pos;
        speed_plan_state_.target_speed = 0.0;
        speed_plan_state_.max_acc = 0.0;
        speed_plan_state_.motion_over = (speed_plan_state_.total_time <= min_val);
        waist_position_cache_ = (speed_plan_state_.total_time <= min_val) ? end_pos : start_pos;
        waist_velocity_cache_ = 0.0;
#endif
#ifdef HAS_LINA_PLANNING
        waist_position_cache_ = start_pos;
        waist_velocity_cache_ = 0.0;
#endif
        return true;
    }

    bool WaistLiftingPlaner::initTargetLiftingSpeed(
        const Eigen::Vector3d& angles, double speed, double acc, double jerk,
        double duration, double period)
    {
        phi_speed_ = false;
        return initTargetSpeed(angles, speed, acc, jerk, duration, period);
    }

    bool WaistLiftingPlaner::initTargetPhiSpeed(
        const Eigen::Vector3d& angles, double speed, double acc, double jerk,
        double duration, double period)
    {
        phi_speed_ = true;
        return initTargetSpeed(angles, speed, acc, jerk, duration, period);
    }

    bool WaistLiftingPlaner::initTargetSpeed(
        const Eigen::Vector3d& init_joint_angle, const double target_lifting_speed,
        const double max_lifting_acc, const double max_lifting_jerk,
        const double total_time, const double period)
    {
        if (!std::isfinite(target_lifting_speed) || !std::isfinite(max_lifting_acc) ||
            !std::isfinite(max_lifting_jerk) || !std::isfinite(total_time) ||
            !std::isfinite(period) || max_lifting_acc <= 0.0 || max_lifting_jerk <= 0.0 ||
            total_time < 0.0 || period <= 0.0) return false;
        speed_bounds_valid_ = false;
        type_speed_ = true;
        speed_mode_direction_ = (target_lifting_speed > 0.0) ? 1.0 :
            ((target_lifting_speed < 0.0) ? -1.0 : 0.0);
        speed_mode_max_acc_ = max_lifting_acc;
        speed_mode_max_jerk_ = max_lifting_jerk;
        speed_mode_total_time_ = total_time;
        speed_mode_period_ = period;
        speed_mode_max_reachable_valid_ = false;
        speed_mode_stop_replanned_ = false;
        current_joint_angle_ = init_joint_angle;
        double start_pos = 0.0;

        if (type_three_joint_)
        {
            // 对于三关节，我们规划的是z方向的变化
            double init_x, init_z, init_phi;
            threeLinkPlanerFK(init_joint_angle, &init_x, &init_z, &init_phi);
            x_ = init_x;
            phi_ = init_phi;
            phi_fixed_z_ = init_z;
            start_pos = phi_speed_ ? init_phi : init_z;
            std::cout << "Waist lifting speedj init: "
                << "x=" << x_
                << ", z=" << init_z
                << ", phi=" << phi_
                << ", target_speed=" << target_lifting_speed
                << ", max_acc=" << max_lifting_acc
                << ", max_jerk=" << max_lifting_jerk
                << ", period=" << period
                << std::endl;
        }
        else
        {
            // 对于单关节，speedj 只规划 lift_joint；pitch 使用当前关节角保持连续。
            start_pos = init_joint_angle(0);
            if (!calculateSingleJointPhi(init_joint_angle(1), phi_))
            {
                return false;
            }
            phi_fixed_z_ = init_joint_angle(0);
            if (phi_speed_) start_pos = phi_;
            std::cout << "Waist lifting speedj init: "
                << "single_joint_lift=" << start_pos
                << ", phi=" << phi_
                << ", target_speed=" << target_lifting_speed
                << ", max_acc=" << max_lifting_acc
                << ", max_jerk=" << max_lifting_jerk
                << ", period=" << period
                << std::endl;
        }

        {
            double lower, upper;
            if (!resolveSpeedModeMaxReachablePos(init_joint_angle, start_pos, -1.0, lower) ||
                !resolveSpeedModeMaxReachablePos(init_joint_angle, start_pos, 1.0, upper) ||
                !std::isfinite(lower) || !std::isfinite(upper) || lower > upper)
                return false;
            speed_lower_bound_ = lower;
            speed_upper_bound_ = upper;
            speed_bounds_valid_ = true;
        }

        if (std::abs(target_lifting_speed) > min_val)
        {
            speed_mode_max_reachable_pos_ = target_lifting_speed > 0.0
                ? speed_upper_bound_ : speed_lower_bound_;
            speed_mode_max_reachable_valid_ = true;
        }
#ifdef HAS_LINA_PLANNING
        if (!initSpeedJPlannerFromState(start_pos, waist_velocity_cache_,
                                        target_lifting_speed, max_lifting_acc,
                                        max_lifting_jerk, total_time, period))
        {
            return false;
        }
#else
        (void)max_lifting_jerk;
        speed_plan_state_.period = std::max(period, 1.0e-4);
        speed_plan_state_.elapsed_time = 0.0;
        speed_plan_state_.total_time = std::max(total_time, 0.0);
        speed_plan_state_.start_pos = start_pos;
        speed_plan_state_.target_pos = start_pos;
        waist_position_cache_ = start_pos;
        speed_plan_state_.target_speed = target_lifting_speed;
        speed_plan_state_.max_acc = std::max(max_lifting_acc, 0.0);
        speed_plan_state_.motion_over = (std::abs(target_lifting_speed) <= min_val);
        if (speed_plan_state_.total_time <= min_val || std::abs(target_lifting_speed) <= min_val)
        {
            speed_plan_state_.target_speed = 0.0;
            waist_velocity_cache_ = 0.0;
            speed_plan_state_.motion_over = true;
        }
#endif
#ifdef HAS_LINA_PLANNING
        waist_position_cache_ = start_pos;
#endif
        return true;
    }

    bool WaistLiftingPlaner::initTargetLiftingSpeedFromCache(
        const double target_lifting_speed, const double max_lifting_acc,
        const double max_lifting_jerk, const double total_time, const double period)
    {
        if (!std::isfinite(target_lifting_speed) || !std::isfinite(max_lifting_acc) ||
            !std::isfinite(max_lifting_jerk) || !std::isfinite(total_time) ||
            !std::isfinite(period) || max_lifting_acc <= 0.0 || max_lifting_jerk <= 0.0 ||
            total_time < 0.0 || period <= 0.0) return false;
        type_speed_ = true;
        speed_mode_direction_ = (target_lifting_speed > 0.0) ? 1.0 :
            ((target_lifting_speed < 0.0) ? -1.0 : 0.0);
        speed_mode_max_acc_ = max_lifting_acc;
        speed_mode_max_jerk_ = max_lifting_jerk;
        speed_mode_total_time_ = total_time;
        speed_mode_period_ = period;
        speed_mode_max_reachable_valid_ = false;
        speed_mode_stop_replanned_ = false;

        const double start_pos = waist_position_cache_;
        // SINGLE_JOINT 停止路径沿用上一次 speed 初始化保存的 phi_，只对 lift_joint 减速。
        if (std::abs(target_lifting_speed) > min_val)
        {
            if (!speed_bounds_valid_) return false;
            speed_mode_max_reachable_pos_ = target_lifting_speed > 0.0
                ? speed_upper_bound_ : speed_lower_bound_;
            speed_mode_max_reachable_valid_ = true;
        }

#ifdef HAS_LINA_PLANNING
        if (std::abs(target_lifting_speed - waist_velocity_cache_) <= min_val)
        {
            speedj_planner_.reset();
            speed_plan_state_.motion_over = std::abs(target_lifting_speed) <= min_val;
            speed_plan_state_.period = period;
            waist_velocity_cache_ = target_lifting_speed;
            return true;
        }

        if (!initSpeedJPlannerFromState(start_pos, waist_velocity_cache_,
                                        target_lifting_speed, max_lifting_acc,
                                        max_lifting_jerk, total_time, period))
        {
            return false;
        }
#else
        (void)max_lifting_jerk;
        speed_plan_state_.period = std::max(period, 1.0e-4);
        speed_plan_state_.elapsed_time = 0.0;
        speed_plan_state_.total_time = std::max(total_time, 0.0);
        speed_plan_state_.start_pos = start_pos;
        speed_plan_state_.target_pos = start_pos;
        speed_plan_state_.target_speed = target_lifting_speed;
        speed_plan_state_.max_acc = std::max(max_lifting_acc, 0.0);
        speed_plan_state_.motion_over =
            (std::abs(target_lifting_speed - waist_velocity_cache_) <= min_val) &&
            (std::abs(target_lifting_speed) <= min_val);
        if (speed_plan_state_.motion_over)
        {
            waist_velocity_cache_ = target_lifting_speed;
        }
#endif
        return true;
    }

    void WaistLiftingPlaner::setCurrentVelToZero()
    {
        waist_velocity_cache_ = 0.0;
        speed_plan_state_.target_speed = 0.0;
        speed_plan_state_.motion_over = true;
    }

    bool WaistLiftingPlaner::calNextPoint(std::vector<double>& next_point)
    {
        if (type_speed_ && !speed_bounds_valid_) return false;
        double planner_pos = 0.0;
        double curr_x = x_;
        double curr_z = 0.0;
#ifdef HAS_LINA_PLANNING
        planning::TrajectPoint point(1);
        if (type_speed_)
        {
            if (!speedj_planner_)
            {
                if (!speed_plan_state_.motion_over &&
                    std::abs(waist_velocity_cache_) > min_val)
                {
                    // Constant speed still needs anticipatory boundary braking.
                    const double direction = waist_velocity_cache_ > 0.0 ? 1.0 : -1.0;
                    const double boundary = direction > 0.0 ? speed_upper_bound_ : speed_lower_bound_;
                    planning::SpeedJ braking;
                    const double distance = braking.calculateDecDistanceOfV(
                        waist_velocity_cache_, speed_mode_max_acc_, speed_mode_max_jerk_);
                    if (speed_mode_max_reachable_valid_ &&
                        direction * (waist_position_cache_ + direction * distance - boundary) >= -0.001)
                    {
                        speed_mode_stop_replanned_ = true;
                        if (!initSpeedJPlannerFromState(waist_position_cache_, waist_velocity_cache_,
                                0.0, speed_mode_max_acc_, speed_mode_max_jerk_,
                                0.0, speed_mode_period_)) return false;
                        point = speedj_planner_->run();
                        waist_position_cache_ = point.joint_pos(0);
                        waist_velocity_cache_ = point.joint_vel(0);
                    }
                    else
                        waist_position_cache_ += waist_velocity_cache_ * speed_plan_state_.period;
                }
                planner_pos = waist_position_cache_;
            }
            else
            {
                point = speedj_planner_->run();
                const double current_pos = point.joint_pos(0);
                const double current_vel = point.joint_vel(0);
                if (speed_mode_max_reachable_valid_ && !speed_mode_stop_replanned_)
                {
                    const double moving_direction =
                        (std::abs(current_vel) > min_val) ? ((current_vel > 0.0) ? 1.0 : -1.0)
                                                          : speed_mode_direction_;
                    if (std::abs(moving_direction) > min_val)
                    {
                        const double stop_dist = speedj_planner_->calculateDecDistanceOfV(
                            current_vel, speed_mode_max_acc_, speed_mode_max_jerk_);
                        const double stop_pos = current_pos + moving_direction * stop_dist;
                        const double reachable_pos = moving_direction > 0.0
                            ? speed_upper_bound_ : speed_lower_bound_;
                        const bool need_stop_replan =
                            (moving_direction > 0.0) ?
                            (stop_pos >= reachable_pos - 0.001) :
                            (stop_pos <= reachable_pos + 0.001);
                        if (need_stop_replan && std::abs(current_vel) > min_val)
                        {
                            std::cout << "Waist speedj reaches deceleration point, replan to stop. "
                                << "current_pos: " << current_pos
                                << ", current_vel: " << current_vel
                                << ", stop_pos: " << stop_pos
                                << ", max_reachable_pos: " << reachable_pos
                                << std::endl;
                            speed_mode_stop_replanned_ = true;
                            if (!initSpeedJPlannerFromState(
                                    current_pos, current_vel, 0.0, speed_mode_max_acc_,
                                    speed_mode_max_jerk_, 0.0, speed_mode_period_))
                            {
                                return false;
                            }
                            point = speedj_planner_->run();
                        }
                    }
                }
                planner_pos = point.joint_pos(0);
                waist_position_cache_ = planner_pos;
                waist_velocity_cache_ = point.joint_vel(0);
            }
        }
        else
        {
            // 定距模式下推进一维 moveJ 轨迹，得到标量进度/位置 planner_pos；
            // 后续再把该标量映射为 x/z（three_joint）或直接作为 z（single_joint）。
            point = movej_planner_->run();
            planner_pos = point.joint_pos(0);
            waist_position_cache_ = planner_pos;
            waist_velocity_cache_ = point.joint_vel(0);
        }
#else
        if (type_speed_)
        {
            if (!speed_plan_state_.motion_over)
            {
                const double dt = speed_plan_state_.period;
                if (speed_mode_max_reachable_valid_ && !speed_mode_stop_replanned_ &&
                    std::abs(waist_velocity_cache_) > min_val && speed_plan_state_.max_acc > min_val)
                {
                    // Fallback uses acceleration limits only, so estimate the matching stop distance.
                    const double direction = waist_velocity_cache_ > 0.0 ? 1.0 : -1.0;
                    const double boundary = direction > 0.0 ? speed_upper_bound_ : speed_lower_bound_;
                    const double distance = waist_velocity_cache_ * waist_velocity_cache_ /
                        (2.0 * speed_plan_state_.max_acc);
                    if (direction * (waist_position_cache_ + direction * distance - boundary) >= -0.001)
                    {
                        speed_mode_stop_replanned_ = true;
                        speed_plan_state_.target_speed = 0.0;
                    }
                }
                if (speed_plan_state_.max_acc > min_val)
                {
                    const double max_delta_v = speed_plan_state_.max_acc * dt;
                    const double delta_v = std::clamp(speed_plan_state_.target_speed - waist_velocity_cache_,
                                                      -max_delta_v, max_delta_v);
                    waist_velocity_cache_ += delta_v;
                }
                else
                {
                    waist_velocity_cache_ = speed_plan_state_.target_speed;
                }

                if (std::abs(speed_plan_state_.target_speed) <= min_val &&
                    std::abs(waist_velocity_cache_) <= min_val)
                {
                    speed_plan_state_.motion_over = true;
                }
                waist_position_cache_ += waist_velocity_cache_ * dt;
                speed_plan_state_.elapsed_time += dt;
                if (speed_plan_state_.total_time > min_val &&
                    speed_plan_state_.elapsed_time >= speed_plan_state_.total_time)
                {
                    speed_plan_state_.motion_over = true;
                }
            }
            planner_pos = waist_position_cache_;
        }
        else
        {
            if (!speed_plan_state_.motion_over)
            {
                const double duration = std::max(speed_plan_state_.total_time, min_val);
                speed_plan_state_.elapsed_time = std::min(
                    speed_plan_state_.elapsed_time + speed_plan_state_.period, duration);
                const double p = std::clamp(speed_plan_state_.elapsed_time / duration, 0.0, 1.0);
                const double smooth_p = p * p * (3.0 - 2.0 * p);
                waist_position_cache_ = speed_plan_state_.start_pos +
                    (speed_plan_state_.target_pos - speed_plan_state_.start_pos) * smooth_p;
                if (p >= 1.0 - min_val)
                {
                    speed_plan_state_.motion_over = true;
                }
            }
            planner_pos = waist_position_cache_;
            waist_velocity_cache_ = 0.0;
        }
#endif
        // A final hard boundary also covers fallback planning and discretization.
        if (type_speed_ &&
            (planner_pos < speed_lower_bound_ || planner_pos > speed_upper_bound_ ||
             (planner_pos == speed_lower_bound_ && waist_velocity_cache_ < 0.0) ||
             (planner_pos == speed_upper_bound_ && waist_velocity_cache_ > 0.0)))
        {
            planner_pos = std::clamp(planner_pos, speed_lower_bound_, speed_upper_bound_);
            waist_position_cache_ = planner_pos;
            setCurrentVelToZero();
#ifdef HAS_LINA_PLANNING
            speedj_planner_.reset();
#endif
        }
        double curr_phi = phi_;
        if (isPhiSpeedMode())
        {
            curr_z = phi_fixed_z_;
            curr_phi = planner_pos;
        }
        else if (!type_speed_ && length_plan_uses_xz_)
        {
            const double s = std::clamp(planner_pos, 0.0, 1.0);
            if (type_three_joint_)
            {
                curr_x = start_x_ + (target_x_ - start_x_) * s;
                curr_z = start_z_ + (target_z_ - start_z_) * s;
                curr_phi = start_phi_ + (target_phi_ - start_phi_) * s;
            }
            else
            {
                curr_z = start_z_ + (target_z_ - start_z_) * s;
                curr_phi = start_phi_ + (target_phi_ - start_phi_) * s;
            }
        }
        else
        {
            curr_z = planner_pos;
        }

        if (type_three_joint_)
        {
            // 三关节腰部
            Eigen::Vector3d cal_angles;
            if (!threeLinkPlanerIK(current_joint_angle_, curr_x, curr_z, curr_phi,
                                   cal_angles))
            {
                return false;
            }
            current_joint_angle_ = cal_angles;
            next_point.resize(3);
            for (size_t i = 0; i < 3; i++)
            {
                next_point[i] = cal_angles(i);
            }
            return true;
        }
        else
        {
            // SINGLE_JOINT speed 模式直接在 raw lift_joint 空间规划；定距模式才使用 height 语义空间。
            double lift_joint_position = 0.0;
            if (type_speed_)
            {
                lift_joint_position = curr_z;
                if (isSingleJointsOverLimts(lift_joint_position))
                {
                    std::cerr << "Failed single_joint lift raw limit: raw="
                        << lift_joint_position << std::endl;
                    return false;
                }
            }
            else if (!singleJointIK(curr_z, lift_joint_position))
            {
                std::cerr << "Failed single_joint lift IK: height=" << curr_z << std::endl;
                return false;
            }

            double pitch_joint_position = 0.0;
            if (!singleJointPitchIK(curr_phi, pitch_joint_position))
            {
                std::cerr << "Failed single_joint pitch IK: phi=" << curr_phi << std::endl;
                return false;
            }

            next_point.resize(2);
            next_point[0] = lift_joint_position;
            next_point[1] = pitch_joint_position;
            current_joint_angle_(0) = lift_joint_position;
            current_joint_angle_(1) = pitch_joint_position;
            return true;
        }
    }

    void WaistLiftingPlaner::setThreeJointParameter(
        double l1, double l2, const Eigen::Vector3d& rotation_direction,
        const Eigen::Vector3d& angle_offset)
    {
        l1_ = l1;
        l2_ = l2;
        rotation_direction_ = rotation_direction;
        angle_offset_ = angle_offset;
    }

    void WaistLiftingPlaner::setThreeJointLimit(
        const Eigen::Vector3d& angle_lower, const Eigen::Vector3d& angle_upper)
    {
        if (speed_bounds_valid_ && (limit_angler_lower_ != angle_lower || limit_angle_upper_ != angle_upper))
            speed_bounds_valid_ = false;
        limit_angler_lower_ = angle_lower;
        limit_angle_upper_ = angle_upper;
    }

    void WaistLiftingPlaner::setSingleJointLimit(const double angle_lower,
                                                 const double angle_upper)
    {
        if (single_joint_limit_lower_ != angle_lower || single_joint_limit_upper_ != angle_upper)
            speed_bounds_valid_ = false;
        single_joint_limit_lower_ = angle_lower;
        single_joint_limit_upper_ = angle_upper;
    };

    void WaistLiftingPlaner::setSingleJointParameter(const double direction,
                                                     const double offset)
    {
        const double effective_direction = std::fabs(direction) <= min_val ? 1.0 : direction;
        if (single_joint_direction_ != effective_direction || single_joint_offset_ != offset)
            speed_bounds_valid_ = false;
        if (std::fabs(direction) <= min_val)
        {
            std::cerr << "single_joint_direction must be non-zero, fallback to 1.0" << std::endl;
            single_joint_direction_ = 1.0;
        }
        else
        {
            single_joint_direction_ = direction;
        }
        single_joint_offset_ = offset;
    }

    bool WaistLiftingPlaner::calculateSingleJointHeight(const double joint_position,
                                                        double& height) const
    {
        height = joint_position * single_joint_direction_ + single_joint_offset_;
        return true;
    }

    bool WaistLiftingPlaner::singleJointIK(const double height,
                                           double& joint_position) const
    {
        if (std::fabs(single_joint_direction_) <= min_val)
        {
            return false;
        }
        joint_position = (height - single_joint_offset_) / single_joint_direction_;
        return !isSingleJointsOverLimts(joint_position);
    }

    void WaistLiftingPlaner::setSingleJointPitchParameter(const double direction,
                                                          const double offset)
    {
        const double effective_direction = std::fabs(direction) <= min_val ? 1.0 : direction;
        if (single_joint_pitch_direction_ != effective_direction || single_joint_pitch_offset_ != offset)
            speed_bounds_valid_ = false;
        if (std::fabs(direction) <= min_val)
        {
            std::cerr << "single_joint_pitch_direction must be non-zero, fallback to 1.0" << std::endl;
            single_joint_pitch_direction_ = 1.0;
        }
        else
        {
            single_joint_pitch_direction_ = direction;
        }
        single_joint_pitch_offset_ = offset;
    }

    void WaistLiftingPlaner::setSingleJointPitchLimit(const double angle_lower,
                                                      const double angle_upper)
    {
        if (single_joint_pitch_limit_lower_ != angle_lower || single_joint_pitch_limit_upper_ != angle_upper)
            speed_bounds_valid_ = false;
        single_joint_pitch_limit_lower_ = angle_lower;
        single_joint_pitch_limit_upper_ = angle_upper;
    }

    bool WaistLiftingPlaner::calculateSingleJointPhi(const double pitch_joint_position,
                                                     double& phi) const
    {
        phi = pitch_joint_position * single_joint_pitch_direction_ +
            single_joint_pitch_offset_;
        return true;
    }

    bool WaistLiftingPlaner::singleJointPitchIK(const double phi,
                                                double& pitch_joint_position) const
    {
        if (std::fabs(single_joint_pitch_direction_) <= min_val)
        {
            return false;
        }
        pitch_joint_position = (phi - single_joint_pitch_offset_) /
            single_joint_pitch_direction_;
        return !isSingleJointPitchOverLimits(pitch_joint_position);
    }

    void WaistLiftingPlaner::getSingleJointHeightRange(double& min_height,
                                                      double& max_height) const
    {
        double h_lower = 0.0;
        double h_upper = 0.0;
        calculateSingleJointHeight(single_joint_limit_lower_, h_lower);
        calculateSingleJointHeight(single_joint_limit_upper_, h_upper);
        min_height = std::min(h_lower, h_upper);
        max_height = std::max(h_lower, h_upper);
    }

    void WaistLiftingPlaner::getSingleJointPhiRange(double& min_phi, double& max_phi) const
    {
        double phi_lower = 0.0;
        double phi_upper = 0.0;
        calculateSingleJointPhi(single_joint_pitch_limit_lower_, phi_lower);
        calculateSingleJointPhi(single_joint_pitch_limit_upper_, phi_upper);
        min_phi = std::min(phi_lower, phi_upper);
        max_phi = std::max(phi_lower, phi_upper);
    }

    bool WaistLiftingPlaner::isSingleJointPitchOverLimits(const double joint_angle) const
    {
        return joint_angle < single_joint_pitch_limit_lower_ - min_val ||
            joint_angle > single_joint_pitch_limit_upper_ + min_val;
    }

    bool WaistLiftingPlaner::calculateThreeJointEndpointXzPhi(
        const Eigen::Vector3d& joint_angle, Eigen::Vector3d& output_xz_phi)
    {
        if (!type_three_joint_)
        {
            return false;
        }

        double x = 0.0;
        double z = 0.0;
        double phi = 0.0;
        threeLinkPlanerFK(joint_angle, &x, &z, &phi);
        output_xz_phi << x, z, phi;
        return true;
    }

    void WaistLiftingPlaner::threeLinkPlanerFK(const Eigen::Vector3d& joint_angle,
                                               double* x, double* z, double* phi)
    {
        double q1 = joint_angle(0) * rotation_direction_(0) + angle_offset_(0);
        double q2 = joint_angle(1) * rotation_direction_(1) + angle_offset_(1);
        double q3 = joint_angle(2) * rotation_direction_(2) + angle_offset_(2);

        *x = l1_ * sin(q1) + l2_ * sin(q1 + q2);
        *z = l1_ * cos(q1) + l2_ * cos(q1 + q2);
        *phi = q1 + q2 + q3;
    }

    bool WaistLiftingPlaner::threeLinkPlanerEndpointIK(
        const Eigen::Vector3d& init_joint_angle, const double x, const double z,
        const double phi, Eigen::Vector3d& output_joint_angle, const bool log_errors)
    {
        std::array<Eigen::Vector3d, 2> solutions;
        std::array<Eigen::Vector3d, 2> solutions_with_constraints;
        if (!threeLinkPlanerFullIK(x, z, phi, solutions, log_errors))
        {
            if (log_errors)
            {
                std::cerr << "Joint singularity without inverse solution" << std::endl;
            }
            return false;
        }
        size_t size_of_solutions_with_constraints = 0;
        for (size_t i = 0; i < 2; i++)
        {
            const Eigen::Vector3d& curr_sol = solutions[i];
            if (!isThreeJointsOverLimits(curr_sol))
            {
                solutions_with_constraints[size_of_solutions_with_constraints] = curr_sol;
                size_of_solutions_with_constraints++;
            }
        }
        if (size_of_solutions_with_constraints == 0)
        {
            if (log_errors)
            {
                std::cerr << "All solutions over joint limt" << std::endl;
            }
            return false;
        }
        if (size_of_solutions_with_constraints == 1)
        {
            output_joint_angle = solutions_with_constraints[0];
        }
        else
        {
            output_joint_angle = choose_nearest_solution_of_body_joint3(
                init_joint_angle, solutions_with_constraints);
        }
        return true;
    }

    bool WaistLiftingPlaner::threeLinkPlanerIK(
        const Eigen::Vector3d& init_joint_angle, const double x, const double z,
        const double phi, Eigen::Vector3d& output_joint_angle)
    {
        if (!threeLinkPlanerEndpointIK(init_joint_angle, x, z, phi, output_joint_angle, true))
        {
            return false;
        }
        const Eigen::Vector3d delta_joint = output_joint_angle - init_joint_angle;
        // 轨迹跟踪时防止跳到较远的另一组逆解
        for (int i = 0; i < 3; ++i)
        {
            if (fabs(delta_joint(i)) > 0.05)
            {
                std::cerr << "The inverse solution position is too far from the current point"
                    << std::endl;
                return false;
            }
        }
        return true;
    }

    bool WaistLiftingPlaner::threeLinkPlanerFullIK(
        const double x, const double z, const double phi,
        std::array<Eigen::Vector3d, 2>& solutions, const bool log_errors)
    {
        Eigen::Vector3d joint_angle1, joint_angle2;
        if (sqrt(x * x + z * z) > l1_ + l2_)
        {
            if (log_errors)
            {
                std::cerr << "The target pose is unreachable, as it falls outside the "
                    "working space range"
                    << std::endl;
            }
            return false;
        }
        double cos_th2 = (x * x + z * z - l1_ * l1_ - l2_ * l2_) / (2.0 * l1_ * l2_);
        cos_th2 = std::clamp(cos_th2, -1.0, 1.0);
        double th2_1 = acos(cos_th2);
        double th2_2 = -th2_1;
        double beta = atan2(x, z);
        double cos_psi = (x * x + z * z + l1_ * l1_ - l2_ * l2_) /
            (2.0 * l1_ * sqrt(x * x + z * z));

        cos_psi = std::clamp(cos_psi, -1.0, 1.0);
        double psi = acos(cos_psi);
        double th1_1 = beta - psi;
        double th1_2 = beta + psi;
        double th3_1 = phi - th1_1 - th2_1;
        double th3_2 = phi - th1_2 - th2_2;
        joint_angle1 << th1_1, th2_1, th3_1;
        joint_angle2 << th1_2, th2_2, th3_2;
        for (size_t i = 0; i < 3; i++)
        {
            joint_angle1(i) -= angle_offset_(i);
            joint_angle1(i) *= rotation_direction_(i);
            joint_angle2(i) -= angle_offset_(i);
            joint_angle2(i) *= rotation_direction_(i);
        }

        solutions[0] = joint_angle1;
        solutions[1] = joint_angle2;
        return true;
    };

    Eigen::Vector3d WaistLiftingPlaner::choose_nearest_solution_of_body_joint3(
        const Eigen::Vector3d& q0, std::array<Eigen::Vector3d, 2>& solutions)
    {
        if (std::abs(q0(0)) <= min_val && std::abs(q0(1)) <= min_val)
        {
            // Joint 3 controls pitch and does not affect whether the first two links are straight.
            // Prefer the same folding direction even when the joint axis is reversed.
            if (solutions[0](0) * rotation_direction_(0) < 0.0)
            {
                return solutions[0];
            }
            if (solutions[1](0) * rotation_direction_(0) < 0.0)
            {
                return solutions[1];
            }
        }

        double d1 = (q0 - solutions[0]).squaredNorm();
        double d2 = (q0 - solutions[1]).squaredNorm();

        return (d1 < d2) ? solutions[0] : solutions[1];
    };

    bool WaistLiftingPlaner::isThreeJointsOverLimits(
        const Eigen::Vector3d& joint_angle)
    {
        for (size_t i = 0; i < 3; i++)
        {
            if (joint_angle(i) < limit_angler_lower_(i) - min_val ||
                joint_angle(i) > limit_angle_upper_(i) + min_val)
            {
                return true;
            }
        }
        return false;
    };

    bool WaistLiftingPlaner::isSingleJointsOverLimts(const double joint_angle) const
    {
        return (joint_angle < single_joint_limit_lower_ - min_val ||
            joint_angle > single_joint_limit_upper_ + min_val);
    };
} // namespace arms_controller_common
