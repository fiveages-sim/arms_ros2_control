//
// Created for OCS2 Arm Controller - CtrlComponent
//

#include "ocs2_arm_controller/control/CtrlComponent.h"
#include "ocs2_arm_controller/Ocs2ArmController.h"
#include <ocs2_controller_common/rt/ThreadScheduling.h>
#include <ocs2_core/thread_support/ThreadPool.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <arms_controller_common/utils/TrajectoryRecorder.h>
#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mobile_manipulator/reference/HomeJointReferenceSource.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <exception>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>

namespace ocs2::mobile_manipulator
{
    namespace
    {
        constexpr const char* kCppadCacheSchema = "cppad-cache-v1";

        void fnv1aUpdate(std::uint64_t& hash, const char* data, std::streamsize size)
        {
            for (std::streamsize i = 0; i < size; ++i)
            {
                hash ^= static_cast<unsigned char>(data[i]);
                hash *= 1099511628211ull;
            }
        }

        std::string fnv1aFile(const std::string& path)
        {
            std::uint64_t hash = 14695981039346656037ull;
            fnv1aUpdate(hash, kCppadCacheSchema,
                        static_cast<std::streamsize>(std::char_traits<char>::length(kCppadCacheSchema)));
            std::ifstream input(path, std::ios::binary);
            char buffer[4096];
            while (input)
            {
                input.read(buffer, sizeof buffer);
                fnv1aUpdate(hash, buffer, input.gcount());
            }
            std::ostringstream out;
            out << std::hex << hash;
            return out.str();
        }

        std::string cppadCacheBase()
        {
            if (const char* override_dir = std::getenv("OCS2_PLANNING_URDF_DIR");
                override_dir != nullptr && override_dir[0] != '\0')
            {
                std::string base(override_dir);
                while (!base.empty() && base.back() == '/')
                {
                    base.pop_back();
                }
                return base;
            }
            return "/tmp";
        }

        /** Cache dirs are content-addressed, so a hit must load. Keep an explicit folder's info flag. */
        std::string taskFileForCppadCache(const std::string& lib_folder, const std::string& task_file)
        {
            const std::string cache_root = cppadCacheBase() + "/ocs2_ros2/";
            if (lib_folder.rfind(cache_root, 0) != 0)
            {
                return task_file;
            }
            std::ifstream input(task_file);
            if (!input)
            {
                return task_file;
            }
            std::stringstream buffer;
            buffer << input.rdbuf();
            const std::string rewritten = std::regex_replace(
                buffer.str(), std::regex(R"((recompileLibraries\s+)(true|false|1|0))"), "$1false");
            std::filesystem::create_directories(lib_folder);
            const std::string cached_task = lib_folder + "/task.info";
            std::ofstream output(cached_task);
            if (!output)
            {
                return task_file;
            }
            output << rewritten;
            return cached_task;
        }
    } // namespace

    std::string defaultOcs2LibraryFolder(const std::string& robot_name, const std::string& task_file,
                                         const std::string& urdf_file)
    {
        const std::string hash = fnv1aFile(task_file) + fnv1aFile(urdf_file);
        return cppadCacheBase() + "/ocs2_ros2/" + robot_name + "/ocs2/" + hash;
    }

    FrameOverrides loadInfoFrameDefaults(const std::string& task_file)
    {
        boost::property_tree::ptree pt;
        boost::property_tree::read_info(task_file, pt);
        FrameOverrides frames;
        loadData::loadPtreeValue<std::string>(pt, frames.baseFrame, "model_information.baseFrame", false);
        loadData::loadPtreeValue<std::string>(pt, frames.eeFrame, "model_information.eeFrame", false);
        loadData::loadPtreeValue<std::string>(pt, frames.eeFrame1, "model_information.eeFrame1", false);
        bool recompile_libraries = true;
        loadData::loadPtreeValue(pt, recompile_libraries, "model_settings.recompileLibraries", false);
        frames.recompileLibraries = recompile_libraries;
        return frames;
    }

    rcl_interfaces::msg::SetParametersResult CtrlComponent::on_parameter_change(
        const std::vector<rclcpp::Parameter>& parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        // Apply dir before enabled so a same-batch update uses the new directory.
        std::optional<bool> traj_record_enabled_update;
        for (const auto& param : parameters)
        {
            if (param.get_name() == "hardware_latency")
            {
                hardware_latency_ = param.as_double();
                RCLCPP_INFO(node_->get_logger(), "Updated hardware_latency to: %f", hardware_latency_);
            }
            else if (param.get_name() == "traj_record_dir")
            {
                traj_record_dir_ = param.as_string();
            }
            else if (param.get_name() == "traj_record_enabled")
            {
                traj_record_enabled_update = param.as_bool();
            }
            else if (param.get_name() == "rt_timing_enabled")
            {
                rt_timing_.enabled.store(param.as_bool(), std::memory_order_relaxed);
                RCLCPP_INFO(node_->get_logger(),
                            "rt_timing_enabled=%s. Remote-desktop: HOLD 20s / OCS2 idle 20s / "
                            "drag markers 20s / HOLD. Collect [rt_timing] and Overrun detected.",
                            param.as_bool() ? "true" : "false");
            }
        }
        const auto home_ref_update =
            home_joint_ref_manager_.handleParameterUpdates(node_, parameters);
        if (home_ref_update.rejected)
        {
            result.successful = false;
            result.reason = home_ref_update.reason;
        }
        else if (home_ref_update.touched)
        {
            // Already in OCS2: push q_home immediately. Outside OCS2 MPC is stopped (harmless).
            // Keep enable only when the new vector is valid; invalid home forces disable.
            const auto& session = home_joint_ref_manager_.sessionJoints();
            if (interface_ && interface_->hasHomeJointReference() && !session.empty())
            {
                if (!home_joint_ref_manager_.validateAgainstJointLimits(
                        session, joint_names_, node_->get_logger()))
                {
                    disableHomeJointReference(
                        "live home_joint_reference update exceeds planning URDF joint limits");
                }
                else
                {
                    try
                    {
                        interface_->setHomeJointReferenceFromArmJoints(session);
                        home_joint_ref_manager_.logAppliedReference(
                            node_->get_logger(), interface_->isHomeJointReferenceEnabled(), session);
                    }
                    catch (const std::exception& e)
                    {
                        RCLCPP_WARN(node_->get_logger(),
                                    "Failed to apply HOME joint reference live: %s", e.what());
                    }
                }
            }
        }
        if (traj_record_enabled_update.has_value())
        {
            arms_controller_common::TrajectoryRecorder::instance()
                .setEnabled(*traj_record_enabled_update, traj_record_dir_);
            RCLCPP_INFO(node_->get_logger(), "traj_record_enabled=%d, dir=%s",
                        *traj_record_enabled_update, traj_record_dir_.c_str());
        }

        return result;
    }


    void CtrlComponent::setupInterface(const std::string& task_file,
                                       const std::string& lib_folder,
                                       const std::string& urdf_file,
                                       const FrameOverrides& frame_overrides)
    {
        // Create Mobile Manipulator interface (frame overrides applied in-memory)
        interface_ = std::make_shared<MobileManipulatorInterface>(
            taskFileForCppadCache(lib_folder, task_file), lib_folder, urdf_file, frame_overrides);
        task_file_ = task_file;
        urdf_file_ = urdf_file;
        // Setup publishers
        setupPublisher();
    }

    void CtrlComponent::setupPublisher()
    {
        // Initialize MPC observation publisher
        mpc_observation_publisher_ = node_->create_publisher<ocs2_msgs::msg::MpcObservation>(
            robot_name_ + "_mpc_observation", 1);

        // Initialize FSM command publisher (for stopping all controllers)
        fsm_command_publisher_ = node_->create_publisher<std_msgs::msg::Int32>("fsm_command", 10);
        mpc_timing_publisher_ = node_->create_publisher<arms_ros2_control_msgs::msg::MpcTiming>(
            "mpc_timing", 1);
    }

    void CtrlComponent::updateObservation(const rclcpp::Time& time)
    {
        if (!mpc_mrt_interface_)
        {
            return;
        }
        // Update observation state
        observation_.time = time.seconds();
        measured_state_valid_ = true;
        for (size_t i = 0; i < joint_names_.size(); ++i)
        {
            auto value = ctrl_interfaces_.joint_position_state_interface_[i].get().get_optional();
            measured_state_valid_ = measured_state_valid_ && value && std::isfinite(*value);
            observation_.state[i] = value.value_or(0.0);
        }
        observation_.input = vector_t::Zero(interface_->getManipulatorModelInfo().inputDim);

        // 更新PoseBasedReferenceManager的当前观测
        if (pose_reference_manager_)
        {
            pose_reference_manager_->setCurrentObservation(observation_);
        }

        if (visualizer_)
        {
            ocs2::controller_common::Ocs2PinocchioVisualizer::EndEffectorPoses poses;
            {
                auto fk_scope = rt_timing_.scope(&rt_timing_.ee_fk_us);
                poses = visualizer_->computeEndEffectorPoses(observation_.state);
            }
            if (interface_ && interface_->hasHomeJointReference() &&
                interface_->getHomeJointReferenceFadeConfig().enabled())
            {
                LatestEePoseBuffer::Snapshot snap;
                if (poses.left.size() >= 7)
                {
                    std::copy_n(poses.left.data(), 7, snap.left.data());
                    snap.left_active = true;
                }
                if (dual_arm_mode_ && poses.right.size() >= 7)
                {
                    std::copy_n(poses.right.data(), 7, snap.right.data());
                    snap.right_active = true;
                }
                if (dual_arm_mode_ && bimanual_coupled_ && bimanual_coupling_cache_.has_value())
                {
                    const auto& pos = bimanual_coupling_cache_->translation();
                    const Eigen::Quaterniond quat(bimanual_coupling_cache_->linear());
                    const double qnorm = quat.norm();
                    if (qnorm >= 1e-9)
                    {
                        snap.has_coupling = true;
                        snap.coupling_pos = {pos.x(), pos.y(), pos.z()};
                        snap.coupling_quat = {
                            quat.x() / qnorm, quat.y() / qnorm,
                            quat.z() / qnorm, quat.w() / qnorm};
                    }
                }
                latest_ee_pose_buffer_.write(snap);
            }
            auto pub_scope = rt_timing_.scope(&rt_timing_.ee_pub_us);
            telemetry_.queuePoses(time, poses);
        }
    }

    void CtrlComponent::evaluatePolicy(const rclcpp::Time& time)
    {
        auto eval_scope = rt_timing_.scope(&rt_timing_.eval_us);
        if (!mpc_mrt_interface_)
        {
            RCLCPP_WARN(node_->get_logger(), "MPC MRT interface not available");
            return;
        }
        {
            auto upd_scope = rt_timing_.scope(&rt_timing_.eval_upd_us);
            if (mpc_mrt_interface_->updatePolicy())
            {
                policy_active_ = true;
            }
        }
        // Keep the planner on the last commanded joints across HOLD. last_sent is
        // what HOLD keeps publishing; do not fall back to measured q after hardware_latency.
        if (cached_ob_state_)
        {
            const auto& command = ctrl_interfaces_.last_sent_joint_positions_;
            for (size_t i = 0; i < joint_names_.size() && i < command.size()
                 && i < static_cast<size_t>(observation_.state.size()); ++i)
            {
                if (!std::isfinite(command[i]))
                {
                    continue;
                }
                observation_.state(static_cast<Eigen::Index>(i)) = command[i];
            }
        }

        mpc_mrt_interface_->setCurrentObservation(observation_);
        {
            auto pub_scope = rt_timing_.scope(&rt_timing_.eval_obs_pub_us);
            if (shouldPublishDds(time))
            {
                telemetry_.queueObservation(observation_);
            }
        }

        if (!policy_active_)
        {
            pending_viz_pred_count_ = 0;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "Policy not ready (no active MRT policy yet), holding");
            holdLastSentPositions();
            return;
        }

        size_t planned_mode = 0;
        vector_t future_state;
        vector_t future_input;
        {
            auto mrt_scope = rt_timing_.scope(&rt_timing_.eval_mrt_us);
            mpc_mrt_interface_->evaluatePolicy(time.seconds(), observation_.state, optimized_state_, optimized_input_,
                                               planned_mode);
            const auto& policy = mpc_mrt_interface_->getPolicy();
            const double future_time = observation_.time + future_time_offset_ / ctrl_interfaces_.frequency_;
            future_state = LinearInterpolation::interpolate(
                future_time, policy.timeTrajectory_, policy.stateTrajectory_);
            future_input = LinearInterpolation::interpolate(
                future_time, policy.timeTrajectory_, policy.inputTrajectory_);
            const size_t tail =
                (pending_viz_pred_head_ + pending_viz_pred_count_) % kPendingPredRingCapacity;
            pending_viz_pred_ring_[tail].time = future_time;
            pending_viz_pred_ring_[tail].state = future_state;
            if (pending_viz_pred_count_ == kPendingPredRingCapacity)
            {
                pending_viz_pred_head_ = (pending_viz_pred_head_ + 1) % kPendingPredRingCapacity;
            }
            else
            {
                ++pending_viz_pred_count_;
            }
        }

        auto cmd_scope = rt_timing_.scope(&rt_timing_.eval_cmd_us);
        if (ctrl_interfaces_.control_mode_ == ControlMode::POSITION)
        {
            for (size_t i = 0; i < joint_names_.size() && i < static_cast<size_t>(future_state.size()); ++i)
            {
                ctrl_interfaces_.setJointPositionCommand(i, future_state(i));
            }
            cached_last_action_ = future_state;
            last_execute_time_ = time;
        }
        else if (ctrl_interfaces_.control_mode_ == ControlMode::MIX)
        {
            vector_t static_torques = calculateStaticTorques();
            for (size_t i = 0; i < joint_names_.size() && i < static_cast<size_t>(static_torques.size()); ++i)
            {
                std::ignore = ctrl_interfaces_.joint_force_command_interface_[i].get().set_value(static_torques(i));
            }
            for (size_t i = 0; i < joint_names_.size() && i < static_cast<size_t>(future_state.size()); ++i)
            {
                ctrl_interfaces_.setJointPositionCommand(i, future_state(i));
            }
            for (size_t i = 0; i < joint_names_.size() && i < static_cast<size_t>(future_input.size()); ++i)
            {
                std::ignore = ctrl_interfaces_.joint_velocity_command_interface_[i].get().
                    set_value(future_input(i));
            }
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(), "Unknown control output mode");
        }
    }

    void CtrlComponent::resetMpc()
    {
        // Update observation time to current time
        observation_.time = node_->now().seconds();

        // Use last sent joint positions for initial state (avoids jumps when entering OCS2 state)
        for (size_t i = 0; i < joint_names_.size() && i < ctrl_interfaces_.last_sent_joint_positions_.size(); ++i)
        {
            observation_.state[i] = ctrl_interfaces_.last_sent_joint_positions_[i];
        }

        TargetTrajectories target_trajectories;

        if (dual_arm_mode_)
        {
            const auto poses = visualizer_->computeEndEffectorPoses(observation_.state);
            vector_t left_initial_ee_state = poses.left;
            vector_t right_initial_ee_state = poses.right;

            // Output initial target trajectory information
            RCLCPP_INFO(node_->get_logger(),
                        "Initial Target Trajectory - Time: %.3f", observation_.time);
            RCLCPP_INFO(node_->get_logger(),
                        "Left EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        left_initial_ee_state(0), left_initial_ee_state(1), left_initial_ee_state(2),
                        // Position x, y, z
                        left_initial_ee_state(3), left_initial_ee_state(4), left_initial_ee_state(5),
                        left_initial_ee_state(6)); // Quaternion w, x, y, z
            RCLCPP_INFO(node_->get_logger(),
                        "Right EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        right_initial_ee_state(0), right_initial_ee_state(1), right_initial_ee_state(2),
                        // Position x, y, z
                        right_initial_ee_state(3), right_initial_ee_state(4), right_initial_ee_state(5),
                        right_initial_ee_state(6)); // Quaternion w, x, y, z

            // 将当前末端执行器pose设置到PoseBasedReferenceManager缓存
            if (pose_reference_manager_)
            {
                pose_reference_manager_->setCurrentObservation(observation_);
                pose_reference_manager_->setCurrentEndEffectorPoses(left_initial_ee_state, right_initial_ee_state,
                                                                    false);
                // Explicit enter publish: markers subscribe to *_current_target.
                pose_reference_manager_->publishCurrentTargetsFromCache();
            }

            // Dual arm mode: create target trajectory containing two end effectors
            // 14-dimensional state vector: [left_x, left_y, left_z, left_qw, left_qx, left_qy, left_qz,
            //                               right_x, right_y, right_z, right_qw, right_qx, right_qy, right_qz]
            vector_t dual_arm_target = (vector_t(14) <<
                left_initial_ee_state, right_initial_ee_state).finished();

            target_trajectories = TargetTrajectories({observation_.time},
                                                     {dual_arm_target},
                                                     {observation_.input});
        }
        else
        {
            // Single arm mode: maintain original logic
            // Calculate initial end effector position and orientation
            vector_t initial_ee_state = visualizer_->computeEndEffectorPose(observation_.state);

            // Output initial target trajectory information
            RCLCPP_INFO(node_->get_logger(),
                        "Initial Target Trajectory - Time: %.3f, EE State: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                        observation_.time,
                        initial_ee_state(0), initial_ee_state(1), initial_ee_state(2), // Position x, y, z
                        initial_ee_state(3), initial_ee_state(4), initial_ee_state(5),
                        initial_ee_state(6)); // Quaternion w, x, y, z

            // 将当前末端执行器pose设置到PoseBasedReferenceManager缓存（单臂模式，右臂使用零向量）
            if (pose_reference_manager_)
            {
                pose_reference_manager_->setCurrentObservation(observation_);
                vector_t zero_pose = vector_t::Zero(7);
                pose_reference_manager_->setCurrentEndEffectorPoses(initial_ee_state, zero_pose, false);
                pose_reference_manager_->publishCurrentTargetsFromCache();
            }

            // Initialize TargetTrajectories - use end effector position and orientation
            target_trajectories = TargetTrajectories({observation_.time},
                                                     {initial_ee_state},
                                                     {observation_.input});
        }

        // Set initial observation and target trajectory (non-blocking).
        // Waiting for initialPolicyReceived() must happen on the MPC worker thread —
        // blocking here runs inside controller_manager::update and causes overruns.
        mpc_mrt_interface_->reset();
        latest_ee_pose_buffer_.reset();
        if (interface_)
        {
            interface_->setHomeJointReferenceScale(1.0);
        }
        policy_active_ = false;
        pending_viz_pred_count_ = 0;
        collision_active_.store(false, std::memory_order_release);
        mpc_mrt_interface_->setCurrentObservation(observation_);
        if (pose_reference_manager_)
        {
            pose_reference_manager_->cacheTargetTrajectoriesSnapshot(target_trajectories);
        }
        mpc_mrt_interface_->resetMpcNode(target_trajectories);
        RCLCPP_INFO(node_->get_logger(),
                    "MPC reset complete; waiting for initial policy on MPC thread");
    }

    bool CtrlComponent::initialPolicyReceived() const
    {
        return mpc_mrt_interface_ && mpc_mrt_interface_->initialPolicyReceived();
    }

    void CtrlComponent::holdLastSentPositions() const
    {
        for (size_t i = 0; i < joint_names_.size() && i < ctrl_interfaces_.last_sent_joint_positions_.size(); ++i)
        {
            ctrl_interfaces_.setJointPositionCommand(i, ctrl_interfaces_.last_sent_joint_positions_[i]);
        }
        if (ctrl_interfaces_.control_mode_ == ControlMode::MIX)
        {
            for (const auto& velocity : ctrl_interfaces_.joint_velocity_command_interface_)
            {
                std::ignore = velocity.get().set_value(0.0);
            }
        }
    }

    void CtrlComponent::publishCachedCurrentTargets() const
    {
        if (pose_reference_manager_)
        {
            pose_reference_manager_->publishCurrentTargetsFromCache();
        }
    }

    void CtrlComponent::setMpcPeriodSec(double period_sec)
    {
        if (period_sec <= 0.0)
        {
            return;
        }
        mpc_period_us_.store(static_cast<int64_t>(period_sec * 1e6 + 0.5), std::memory_order_relaxed);
    }

    void CtrlComponent::updateHomeJointReferenceFadeScale()
    {
        if (!interface_ || !interface_->hasHomeJointReference())
        {
            return;
        }
        const auto& fade_cfg = interface_->getHomeJointReferenceFadeConfig();
        if (!fade_cfg.enabled())
        {
            return;
        }
        if (!pose_reference_manager_)
        {
            interface_->setHomeJointReferenceScale(1.0);
            return;
        }

        LatestEePoseBuffer::Snapshot snap;
        if (!latest_ee_pose_buffer_.read(snap) || (!snap.left_active && !snap.right_active))
        {
            interface_->setHomeJointReferenceScale(1.0);
            return;
        }

        std::optional<Eigen::Isometry3d> coupling;
        if (snap.has_coupling)
        {
            Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
            iso.translation() = Eigen::Vector3d(
                snap.coupling_pos[0], snap.coupling_pos[1], snap.coupling_pos[2]);
            const Eigen::Quaterniond q(
                snap.coupling_quat[3], snap.coupling_quat[0],
                snap.coupling_quat[1], snap.coupling_quat[2]);
            iso.linear() = q.normalized().toRotationMatrix();
            coupling = iso;
        }

        vector_t left_goal;
        vector_t right_goal;
        if (!pose_reference_manager_->sampleDesiredEndEffectorPoses(
                std::numeric_limits<double>::infinity(), left_goal, right_goal, coupling))
        {
            interface_->setHomeJointReferenceScale(1.0);
            return;
        }

        const bool use_left = snap.left_active && left_goal.size() >= 7;
        const bool use_right = snap.right_active && right_goal.size() >= 7;
        const auto scales = computeHomeJointReferenceScales(
            fade_cfg, snap.has_coupling,
            use_left, snap.left.data(), use_left ? left_goal.data() : nullptr,
            use_right, snap.right.data(), use_right ? right_goal.data() : nullptr);
        interface_->setHomeJointReferenceScales(scales);
    }

    void CtrlComponent::advanceMpc()
    {
        const auto t0 = std::chrono::steady_clock::now();
        {
            std::lock_guard lock(mpc_run_mutex_);
            updateHomeJointReferenceFadeScale();
            mpc_mrt_interface_->advanceMpc();
        }
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
        if (!mpc_timing_publisher_)
        {
            return;
        }
        arms_ros2_control_msgs::msg::MpcTiming msg;
        msg.solve_us = us;
        msg.period_us = mpc_period_us_.load(std::memory_order_relaxed);
        mpc_timing_publisher_->publish(msg);
    }

    void CtrlComponent::startVisualizationThread(int thread_sleep_ms, double visualization_period_sec)
    {
        if (visualization_running_.load())
        {
            return;
        }
        visualization_thread_sleep_ms_ = std::max(1, thread_sleep_ms);
        visualization_period_sec_ = std::max(0.001, visualization_period_sec);
        if (visualizer_)
        {
            visualizer_->setPosePublishPeriod(visualization_period_sec_);
            visualizer_->suppressEndEffectorTrajectory();
        }
        VisualizationSnapshot initial;
        initial.observation = observation_;
        initial.collision_state = observation_.state;
        initial.pred_state.setZero(observation_.state.size());
        visualization_snapshots_.reset(initial);
        for (auto& sample : pending_viz_pred_ring_)
        {
            sample.time = 0.0;
            sample.state.setZero(observation_.state.size());
        }
        pending_viz_pred_head_ = 0;
        pending_viz_pred_count_ = 0;
        last_visualization_request_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        visualization_running_ = true;
        visualization_thread_ = std::thread(&CtrlComponent::visualizationThreadLoop, this);
    }

    void CtrlComponent::stopVisualizationThread()
    {
        if (!visualization_running_.exchange(false) && !visualization_thread_.joinable())
        {
            return;
        }
        if (visualization_thread_.joinable())
        {
            visualization_thread_.join();
        }
        collision_active_.store(false, std::memory_order_release);
    }

    void CtrlComponent::requestVisualizationUpdate()
    {
        if (!visualization_running_.load(std::memory_order_relaxed))
        {
            return;
        }
        auto& snap = visualization_snapshots_.writeSlot();
        snap.observation = observation_;
        buildCollisionState(snap.collision_state);
        snap.has_pred = false;
        snap.pred_time = 0.0;
        snap.has_bimanual_coupling = false;
        const double dt = ctrl_interfaces_.frequency_ > 0
            ? 1.0 / static_cast<double>(ctrl_interfaces_.frequency_)
            : 0.002;
        const double obs_time = observation_.time;
        while (pending_viz_pred_count_ >= 2 &&
               pending_viz_pred_ring_[(pending_viz_pred_head_ + 1) % kPendingPredRingCapacity].time <= obs_time)
        {
            pending_viz_pred_head_ = (pending_viz_pred_head_ + 1) % kPendingPredRingCapacity;
            --pending_viz_pred_count_;
        }
        if (pending_viz_pred_count_ > 0)
        {
            const size_t last_idx =
                (pending_viz_pred_head_ + pending_viz_pred_count_ - 1) % kPendingPredRingCapacity;
            if (obs_time - pending_viz_pred_ring_[last_idx].time > 1.5 * dt)
            {
                pending_viz_pred_count_ = 0;
            }
            else
            {
                const auto& first = pending_viz_pred_ring_[pending_viz_pred_head_];
                if (std::abs(first.time - obs_time) <= 0.25 * dt)
                {
                    snap.has_pred = true;
                    snap.pred_time = obs_time;
                    snap.pred_state = first.state;
                }
                else if (pending_viz_pred_count_ >= 2)
                {
                    const size_t next_idx = (pending_viz_pred_head_ + 1) % kPendingPredRingCapacity;
                    const auto& second = pending_viz_pred_ring_[next_idx];
                    if (std::abs(second.time - obs_time) <= 0.25 * dt)
                    {
                        pending_viz_pred_head_ = next_idx;
                        --pending_viz_pred_count_;
                        snap.has_pred = true;
                        snap.pred_time = obs_time;
                        snap.pred_state = second.state;
                    }
                    else if (first.time < obs_time && obs_time < second.time &&
                             first.state.size() == second.state.size() &&
                             second.time > first.time + 1e-9)
                    {
                        const double alpha = (obs_time - first.time) / (second.time - first.time);
                        snap.has_pred = true;
                        snap.pred_time = obs_time;
                        snap.pred_state = (1.0 - alpha) * first.state + alpha * second.state;
                    }
                }
            }
        }
        if (bimanual_coupled_ && bimanual_coupling_cache_.has_value())
        {
            snap.has_bimanual_coupling = true;
            snap.bimanual_coupling = *bimanual_coupling_cache_;
        }
        {
            auto traj_scope = rt_timing_.scope(&rt_timing_.eval_traj_us);
            snap.trajectory_generation = visualizer_->trajectoryGeneration();
            snap.has_policy_traj = policy_active_ && mpc_mrt_interface_ && !visualizer_->trajectorySuppressed();
        }
        visualization_snapshots_.commit();
    }

    void CtrlComponent::maybeRequestVisualizationUpdate(const rclcpp::Time& time)
    {
        if (!visualization_running_)
        {
            return;
        }
        if (last_visualization_request_time_.nanoseconds() != 0 &&
            (time - last_visualization_request_time_).seconds() < visualization_period_sec_)
        {
            return;
        }
        requestVisualizationUpdate();
        last_visualization_request_time_ = time;
    }

    void CtrlComponent::visualizationThreadLoop()
    {
        applyWorkerThreadScheduling("viz");
        RCLCPP_DEBUG(node_->get_logger(),
                     "Visualization thread started (sleep=%d ms, MPC-rate)",
                     visualization_thread_sleep_ms_);
        while (visualization_running_.load())
        {
            if (const auto* snap = visualization_snapshots_.take()) {
                runVisualizationOnce(*snap);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(visualization_thread_sleep_ms_));
        }
        RCLCPP_DEBUG(node_->get_logger(), "Visualization thread stopped");
    }

    void CtrlComponent::runVisualizationOnce(const VisualizationSnapshot& snap)
    {
        const auto& obs = snap.observation;
        if (!visualizer_ || obs.state.size() == 0)
        {
            return;
        }

        // One FCL per viz tick on command-overlay q: updates markers + collision_active_ for RT.
        const vector_t& collision_q =
            snap.collision_state.size() > 0 ? snap.collision_state : obs.state;
        bool active = false;
        if (visualizer_->publishSelfCollisionVisualization(collision_q))
        {
            const scalar_t thr = interface_->getSelfCollisionMinimumDistance();
            active = visualizer_->getLastMinDistance() <= thr;
        }
        collision_active_.store(active, std::memory_order_release);

        if (!visualizer_->consumeTrajectorySuppression(node_->now()) && snap.has_policy_traj &&
            snap.trajectory_generation == visualizer_->trajectoryGeneration()) {
            const auto trajectory = mpc_mrt_interface_->getVisualizationStateTrajectory();
            if (trajectory && !trajectory->empty()) {
                visualizer_->updateEndEffectorTrajectoryFromStates(*trajectory);
                if (snap.trajectory_generation == visualizer_->trajectoryGeneration()) {
                    visualizer_->publishEndEffectorTrajectory(node_->now());
                }
            }
        }

        auto& rec = arms_controller_common::TrajectoryRecorder::instance();
        if (rec.enabled())
        {
            const double t = obs.time;
            const auto poses = visualizer_->computeEndEffectorPosesForVisualization(obs.state);
            const auto& lp = poses.left;
            arms_controller_common::TrajSample ls;
            ls.stamp_sec = t;
            ls.position = {lp(0), lp(1), lp(2)};
            ls.quat_xyzw = {lp(3), lp(4), lp(5), lp(6)};
            rec.appendReal("left", ls);
            if (dual_arm_mode_)
            {
                const auto& rp = poses.right;
                arms_controller_common::TrajSample rs;
                rs.stamp_sec = t;
                rs.position = {rp(0), rp(1), rp(2)};
                rs.quat_xyzw = {rp(3), rp(4), rp(5), rp(6)};
                rec.appendReal("right", rs);
            }

            if (snap.has_pred && snap.pred_state.size() > 0 &&
                snap.trajectory_generation == visualizer_->trajectoryGeneration())
            {
                const auto pred_poses = visualizer_->computeEndEffectorPosesForVisualization(snap.pred_state);
                arms_controller_common::TrajSample lps;
                lps.stamp_sec = snap.pred_time;
                const auto& lpe = pred_poses.left;
                lps.position = {lpe(0), lpe(1), lpe(2)};
                lps.quat_xyzw = {lpe(3), lpe(4), lpe(5), lpe(6)};
                rec.appendPred("left", lps);
                if (dual_arm_mode_)
                {
                    arms_controller_common::TrajSample rps;
                    rps.stamp_sec = snap.pred_time;
                    const auto& rpe = pred_poses.right;
                    rps.position = {rpe(0), rpe(1), rpe(2)};
                    rps.quat_xyzw = {rpe(3), rpe(4), rpe(5), rpe(6)};
                    rec.appendPred("right", rps);
                }

                if (pose_reference_manager_)
                {
                    vector_t left_target;
                    vector_t right_target;
                    const std::optional<Eigen::Isometry3d> coupling_override =
                        snap.has_bimanual_coupling
                            ? std::optional<Eigen::Isometry3d>(snap.bimanual_coupling)
                            : std::nullopt;
                    if (pose_reference_manager_->sampleDesiredEndEffectorPoses(
                            t, left_target, right_target, coupling_override))
                    {
                        arms_controller_common::TrajSample lts;
                        lts.stamp_sec = t;
                        lts.position = {left_target(0), left_target(1), left_target(2)};
                        lts.quat_xyzw = {left_target(3), left_target(4), left_target(5), left_target(6)};
                        rec.appendTarget("left", lts);
                        if (dual_arm_mode_ && right_target.size() >= 7)
                        {
                            arms_controller_common::TrajSample rts;
                            rts.stamp_sec = t;
                            rts.position = {right_target(0), right_target(1), right_target(2)};
                            rts.quat_xyzw = {right_target(3), right_target(4), right_target(5), right_target(6)};
                            rec.appendTarget("right", rts);
                        }
                    }
                }
            }
        }
    }

    void CtrlComponent::clearTrajectoryVisualization()
    {
        visualizer_->suppressEndEffectorTrajectory();
        pending_viz_pred_head_ = 0;
        pending_viz_pred_count_ = 0;
        pose_reference_manager_->resetTargetStateCache();
    }

    void CtrlComponent::resumeTrajectoryVisualization()
    {
        visualizer_->resumeEndEffectorTrajectory();
    }

    std::string CtrlComponent::resolvePlanningUrdfPath() const
    {
        if (planning_urdf_variant_ != "xacro" || planning_urdf_path_.empty())
        {
            throw std::runtime_error(
                "OCS2 planning URDF must come from xacro (planning_urdf_variant:=xacro, "
                "planning_urdf_path set by robot_common_launch). Static urdf/ lookup was removed.");
        }
        if (!std::filesystem::exists(planning_urdf_path_))
        {
            throw std::runtime_error(
                "planning_urdf_path does not exist: " + planning_urdf_path_);
        }
        RCLCPP_DEBUG(node_->get_logger(),
                    "Using xacro-generated planning URDF: %s",
                    planning_urdf_path_.c_str());
        return planning_urdf_path_;
    }

    vector_t CtrlComponent::calculateStaticTorques() const
    {
        const auto& pinocchio_model = interface_->getPinocchioInterface().getModel();
        if (!rnea_data_)
        {
            rnea_data_.emplace(pinocchio_model);
        }
        Eigen::VectorXd q = observation_.state;
        return pinocchio::rnea(pinocchio_model, *rnea_data_, q,
                               Eigen::VectorXd::Zero(pinocchio_model.nv),
                               Eigen::VectorXd::Zero(pinocchio_model.nv));
    }

    bool CtrlComponent::shouldPublishDds(const rclcpp::Time& time)
    {
        if (dds_publish_period_sec_ <= 0.0)
        {
            return true;
        }
        if (last_dds_publish_time_.nanoseconds() != 0 &&
            (time - last_dds_publish_time_).seconds() < dds_publish_period_sec_)
        {
            return false;
        }
        last_dds_publish_time_ = time;
        return true;
    }

    void CtrlComponent::applyWorkerThreadScheduling(const char* thread_name) const
    {
        const bool is_mpc = thread_name != nullptr && std::string(thread_name) == "MPC";
        if (is_mpc)
        {
            const std::vector<int>& cpus = mpc_thread_cpus_.empty() ? cpu_affinity_ : mpc_thread_cpus_;
            ocs2::controller_common::applyThisThreadSchedulingLogged(
                thread_priority_, cpus, node_->get_logger(), thread_name);
            return;
        }
        const auto thread = pthread_self();
        pthread_setname_np(thread, "ocs2_arm_viz");

        // The visualization thread can inherit FIFO scheduling from the control loop.
        const sched_param normal_priority{};
        const int policy_error = pthread_setschedparam(thread, SCHED_OTHER, &normal_priority);
        if (policy_error != 0)
        {
            RCLCPP_WARN(node_->get_logger(), "Could not set ocs2_arm_viz to SCHED_OTHER: %s",
                        std::strerror(policy_error));
        }

        // Use the process leader's CPU mask to undo the control thread's inherited affinity.
        cpu_set_t main_thread_mask;
        if (sched_getaffinity(getpid(), sizeof(main_thread_mask), &main_thread_mask) == -1)
        {
            const int error = errno;
            RCLCPP_WARN(node_->get_logger(), "Could not read main thread CPU affinity: %s",
                        std::strerror(error));
            return;
        }

        const int affinity_error = pthread_setaffinity_np(thread, sizeof(main_thread_mask), &main_thread_mask);
        if (affinity_error != 0)
        {
            RCLCPP_WARN(node_->get_logger(), "Could not restore ocs2_arm_viz CPU affinity: %s",
                        std::strerror(affinity_error));
        }
    }

    void CtrlComponent::applyRtLoopSchedulingOnce()
    {
        if (rt_loop_scheduling_applied_)
        {
            return;
        }
        rt_loop_scheduling_applied_ = true;
        if (rt_loop_cpus_.empty())
        {
            return;
        }
        ocs2::controller_common::applyThisThreadCpuAffinity(rt_loop_cpus_);
        RCLCPP_INFO(node_->get_logger(), "Pinned RT control loop to CPU [%s]",
                    ocs2::controller_common::formatCpuList(rt_loop_cpus_).c_str());
    }

    void CtrlComponent::prepareThreadIsolation()
    {
        const auto plan = ocs2::controller_common::planIsolatedCpus(cpu_affinity_);
        mpc_thread_cpus_ = plan.mpc;
        rt_loop_cpus_ = plan.rt;
        worker_thread_cpus_ = plan.workers;
        if (plan.isolated)
        {
            ocs2::ThreadPool::setLaunchWorkerCpuAffinity(plan.workers);
            RCLCPP_INFO(node_->get_logger(),
                        "CPU isolation: RT=[%s] MPC=[%s] DDP=[%s] (viz shares MPC core at CFS)",
                        ocs2::controller_common::formatCpuList(plan.rt).c_str(),
                        ocs2::controller_common::formatCpuList(plan.mpc).c_str(),
                        ocs2::controller_common::formatCpuList(plan.workers).c_str());
        }
    }

    void CtrlComponent::buildCollisionState(vector_t& q) const
    {
        q = observation_.state;
        const auto& cmd = ctrl_interfaces_.last_sent_joint_positions_;
        for (size_t i = 0; i < joint_names_.size() && i < cmd.size() && i < static_cast<size_t>(q.size()); ++i)
        {
            q[static_cast<Eigen::Index>(i)] = cmd[i];
        }
    }

    void CtrlComponent::publishFsmCommand(int32_t command) const
    {
        if (fsm_command_publisher_)
        {
            std_msgs::msg::Int32 fsm_cmd;
            fsm_cmd.data = command;
            fsm_command_publisher_->publish(fsm_cmd);
        }
    }

    void CtrlComponent::disableHomeJointReference(const char* reason)
    {
        if (!interface_ || !interface_->hasHomeJointReference())
        {
            return;
        }
        interface_->setHomeJointReferenceEnabled(false);
        RCLCPP_ERROR(node_->get_logger(),
                     "HOME joint reference disabled: %s",
                     reason != nullptr ? reason : "invalid home");
    }

    bool CtrlComponent::trySetBimanualCoupling(bool enabled)
    {
        if (!interface_->hasBimanualCoupling())
        {
            RCLCPP_WARN(node_->get_logger(), "Bimanual coupling is unavailable in this configuration");
            return true;
        }
        if (enabled == bimanual_coupled_)
        {
            return true;
        }

        std::unique_lock lock(mpc_run_mutex_, std::try_to_lock);
        if (!lock.owns_lock())
        {
            return false;
        }
        if (!measured_state_valid_)
        {
            RCLCPP_WARN(node_->get_logger(), "Bimanual coupling switch rejected: measured joints unavailable");
            return true;
        }
        const auto poses = visualizer_->computeEndEffectorPoses(observation_.state);
        const Eigen::Quaterniond left_orientation(poses.left.tail<4>());
        const Eigen::Quaterniond right_orientation(poses.right.tail<4>());
        if (!poses.left.allFinite() || !poses.right.allFinite() ||
            left_orientation.squaredNorm() < 0.5 || right_orientation.squaredNorm() < 0.5)
        {
            RCLCPP_WARN(node_->get_logger(), "Bimanual coupling switch rejected: invalid measured end-effector poses");
            return true;
        }
        BimanualCouplingReference reference;
        reference.enabled = enabled;
        std::optional<Eigen::Isometry3d> coupling;
        if (enabled)
        {
            reference.relativePosition = left_orientation.inverse() * (poses.right.head<3>() - poses.left.head<3>());
            reference.relativeOrientation = (left_orientation.inverse() * right_orientation).normalized();
            coupling = Eigen::Isometry3d::Identity();
            coupling->translation() = reference.relativePosition;
            coupling->linear() = reference.relativeOrientation.toRotationMatrix();
        }
        const vector_t target = (vector_t(14) << poses.left, poses.right).finished();
        const auto coupling_for_cache = coupling;
        return pose_reference_manager_->tryResetSplitArmTargets(poses.left, poses.right, std::move(coupling), [&] {
            interface_->setBimanualCouplingReference(reference);
            mpc_mrt_interface_->reset();
            latest_ee_pose_buffer_.reset();
            interface_->setHomeJointReferenceScale(1.0);
            policy_active_ = false;
            pending_viz_pred_count_ = 0;
            mpc_mrt_interface_->setCurrentObservation(observation_);
            const TargetTrajectories reset_target({observation_.time}, {target}, {observation_.input});
            pose_reference_manager_->cacheTargetTrajectoriesSnapshot(reset_target);
            mpc_mrt_interface_->resetMpcNode(reset_target);
            bimanual_coupled_ = enabled;
            bimanual_coupling_cache_ = enabled ? coupling_for_cache : std::nullopt;
        });
    }

    void CtrlComponent::clearBimanualCoupling()
    {
        if (bimanual_coupled_)
        {
            interface_->setBimanualCouplingReference({});
            bimanual_coupled_ = false;
        }
        bimanual_coupling_cache_.reset();
        pose_reference_manager_->clearSplitArmCoupling();
    }

    void CtrlComponent::setHomeJointReferenceEnabled(bool enabled)
    {
        if (!interface_ || !interface_->hasHomeJointReference())
        {
            RCLCPP_WARN(node_->get_logger(),
                "HOME joint reference command rejected: homeJointReference.activate is false");
            return;
        }
        if (enabled)
        {
            const auto source = std::dynamic_pointer_cast<HomeJointReferenceSource>(
                interface_->getReferenceManagerPtr());
            if (!source)
            {
                disableHomeJointReference("HOME_JOINT_ON rejected: reference source unavailable");
                return;
            }
            const auto& q_home = source->getHomeJointReference();
            const std::vector<double> joints(q_home.data(), q_home.data() + q_home.size());
            std::string reason;
            if (!home_joint_ref_manager_.validateEnable(joints, joint_names_, node_->get_logger(), reason))
            {
                disableHomeJointReference(reason.c_str());
                return;
            }
            interface_->setHomeJointReferenceEnabled(true);
            home_joint_ref_manager_.logAppliedReference(node_->get_logger(), true, joints);
            return;
        }
        interface_->setHomeJointReferenceEnabled(false);
        RCLCPP_INFO(node_->get_logger(), "HOME joint reference OFF");
    }

    void CtrlComponent::setHomeJointReferenceJoints(const std::vector<double>& home_joints)
    {
        if (!interface_ || !interface_->hasHomeJointReference() || home_joints.empty())
        {
            return;
        }
        if (!home_joint_ref_manager_.validateAgainstJointLimits(
                home_joints, joint_names_, node_->get_logger()))
        {
            const std::string reason =
                home_joint_ref_manager_.sourceDescription() + " exceeds planning URDF joint limits";
            disableHomeJointReference(reason.c_str());
            return;
        }
        try
        {
            interface_->setHomeJointReferenceFromArmJoints(home_joints);
            interface_->setHomeJointReferenceEnabled(
                interface_->homeJointReferenceDefaultEnabled());
            home_joint_ref_manager_.logAppliedReference(
                node_->get_logger(), interface_->isHomeJointReferenceEnabled(), home_joints);
        }
        catch (const std::exception& e)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Failed to set HOME joint reference: %s", e.what());
        }
    }

    void CtrlComponent::setHomeJointReferenceConfigs(
        std::vector<std::vector<double>> home_configs)
    {
        home_joint_ref_manager_.setHomeConfigurations(std::move(home_configs));
        applyConfiguredHomeJointReference();
    }

    void CtrlComponent::applyConfiguredHomeJointReference()
    {
        if (!interface_ || !interface_->hasHomeJointReference())
        {
            return;
        }
        home_joint_ref_manager_.refreshFromParameters(node_);
        const auto& session = home_joint_ref_manager_.sessionJoints();
        if (session.empty())
        {
            disableHomeJointReference("no valid HOME joint reference configured");
            return;
        }
        setHomeJointReferenceJoints(session);
    }

    void CtrlComponent::resetHomeJointReferenceToHome()
    {
        latest_ee_pose_buffer_.reset();
        if (!interface_ || !interface_->hasHomeJointReference())
        {
            return;
        }
        interface_->setHomeJointReferenceScale(1.0);
        const auto& home_1 = home_joint_ref_manager_.home1Joints();
        if (home_1.empty() ||
            !home_joint_ref_manager_.validateAgainstJointLimits(
                home_1, joint_names_, node_->get_logger(), "home_1"))
        {
            disableHomeJointReference("home_1 exceeds planning URDF joint limits on reset");
            return;
        }
        interface_->setHomeJointReferenceFromArmJoints(home_1);
        interface_->setHomeJointReferenceEnabled(interface_->homeJointReferenceDefaultEnabled());
        home_joint_ref_manager_.logAppliedReference(
            node_->get_logger(), interface_->isHomeJointReferenceEnabled(), home_1, true);
    }
} // namespace ocs2::mobile_manipulator
