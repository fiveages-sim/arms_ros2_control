//
// Common StateCompliance — first-order hybrid force/position control
//
#include "arms_controller_common/FSM/StateCompliance.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace arms_controller_common
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kForceSetpointLimit = 20.0;  // N, per axis
        constexpr double kTorqueSetpointLimit = 5.0;  // Nm, per axis
        // 曲面贴合：力小于此值时不做对准（力方向/接触点估计不可靠）。
        constexpr double kAlignMinForce = 1.0;        // N
        // 复测：实测力方向会随工具转动/接触点移动而漂移，全量追着它转
        // 会发散（多轮越转越远）。改为阻尼更新（只改残差的一部分）+ 轮数
        // 与累计修正角双重上限，收敛或到上限后冻结参考并锁存。
        constexpr int kAlignMaxRefines = 4;
        constexpr double kAlignRefineBlend = 0.25;           // 每轮修正残差的比例（小步、多轮更流畅）
        constexpr double kAlignRefineMaxStep = 0.02;         // 单轮复测最大修正角 [rad] ≈1.15°
        constexpr double kAlignRefineTotalCap = 0.06;        // 累计修正角上限 [rad] ≈3.4°
        // 接触点估计（M = r × F）与绕接触点旋转的位置补偿。
        constexpr double kAlignContactPointTau = 1.5;        // 法方程遗忘时间常数 [s]
        constexpr double kAlignContactPointRidge = 0.02;     // 岭正则（相对 |F|^2）
        constexpr double kAlignContactPointMaxNorm = 0.40;   // 接触点估计模长上限 [m]（长工件可达 30cm+）
        constexpr double kAlignPositionBiasMax = 0.30;       // 目标位置补偿上限 [m]
        // 路径回放守卫：目标超前实测超过该距离并持续该时长 → 判定"跟不上"，
        // 停回放（否则目标会一路跑完而机器人卡在原地）。
        constexpr double kPathTrackErrorLimit = 0.02;  // m
        constexpr double kPathTrackErrorTime = 0.8;    // s
        // 跟踪守卫的阈值随规划加速度放宽：闭环在加速段的固有滞后 ≈ τe·a
        // （τe = 2ζ/ωn + T = 38.3 ms，辨识值）。固定 20 mm 会被正常加速段误触发。
        constexpr double kPathTrackLeadTime = 0.10;    // ≈ 2.6·τe [s]
        // 实测速度已跟上时，清除滞后计时。
        constexpr double kPathTrackProgressRatio = 0.15;  // 实测/指令速度比
        constexpr double kPathTrackMinSpeed = 0.005;      // 指令 <5 mm/s 不判 [m/s]

        std::string trimAscii(const std::string& value)
        {
            const auto first = value.find_first_not_of(" \t\r\n");
            if (first == std::string::npos) return {};
            const auto last = value.find_last_not_of(" \t\r\n");
            return value.substr(first, last - first + 1);
        }

        std::string lowerAscii(std::string value)
        {
            for (char& c : value)
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return value;
        }

        /// 一份人类可读的规划摘要：日志和面板上报共用，避免两处文案走形。
        std::string describePlan(const compliance_detail::PathPlan& plan)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "%zu 段 / %zu 角点 / 单趟 %.1f mm / %.0f mm/s / a=%.3f m/s²"
                          " / %.2f s × %d 趟 = %.2f s / %s / %s",
                          plan.segment_count(), plan.corner_count(),
                          plan.length() * 1000.0, plan.speed() * 1000.0, plan.accel(),
                          plan.loop_duration(), plan.loops(), plan.duration(),
                          plan.stops_at_waypoints() ? "每段停车" : "整条梯形",
                          plan.closed() ? "闭合" : "开链");
            return buf;
        }

        rcl_interfaces::msg::SetParametersResult validateForceSetpoint(
            const std::vector<rclcpp::Parameter>& parameters)
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto& parameter : parameters)
            {
                const auto& name = parameter.get_name();
                const bool servo_positive = name == "compliance_servo_delay" ||
                    name == "compliance_servo_bandwidth_hz";
                if (servo_positive || name == "compliance_servo_bandwidth_ratio")
                {
                    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
                        !std::isfinite(parameter.as_double()) || parameter.as_double() <= 0.0 ||
                        (name == "compliance_servo_bandwidth_ratio" && parameter.as_double() > 0.25))
                    {
                        result.successful = false;
                        result.reason = name + " must be finite and positive (bandwidth ratio <= 0.25)";
                        return result;
                    }
                    continue;
                }
                if (name == "compliance_servo_stiffness_bound" ||
                    name == "compliance_servo_max_lead" ||
                    name == "compliance_hybrid_force_vmax")
                {
                    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
                        parameter.as_double_array().size() != 6 ||
                        !std::all_of(parameter.as_double_array().begin(), parameter.as_double_array().end(),
                            [](double value) { return std::isfinite(value) && value > 0.0; }))
                    {
                        result.successful = false;
                        result.reason = name + " requires six finite positive doubles";
                        return result;
                    }
                    continue;
                }
                if (name == "compliance_align_method")
                {
                    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING)
                    {
                        result.successful = false;
                        result.reason = "compliance_align_method must be a string";
                        return result;
                    }
                    const std::string method = lowerAscii(trimAscii(parameter.as_string()));
                    const bool valid = method.empty() || method == "force_normal" ||
                        method == "force" || method == "normal" ||
                        method == "contact_force" || method == "torque_admittance" ||
                        method == "torque" || method == "torque_integration" ||
                        method == "admittance";
                    if (!valid)
                    {
                        result.successful = false;
                        result.reason = "compliance_align_method must be force_normal or torque_admittance";
                        return result;
                    }
                    continue;
                }
                if (name == "compliance_align_torque_deadband" ||
                    name == "compliance_align_rotational_damping")
                {
                    const bool damping = name == "compliance_align_rotational_damping";
                    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
                        !std::isfinite(parameter.as_double()) ||
                        (damping ? parameter.as_double() <= 0.0 : parameter.as_double() < 0.0))
                    {
                        result.successful = false;
                        result.reason = name + (damping
                            ? " must be a finite positive double"
                            : " must be a finite nonnegative double");
                        return result;
                    }
                    continue;
                }
                if (name == "compliance_task_quat_left" ||
                    name == "compliance_task_quat_right")
                {
                    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
                        parameter.as_double_array().size() != 4 ||
                        !std::all_of(parameter.as_double_array().begin(),
                                     parameter.as_double_array().end(),
                                     [](double value) { return std::isfinite(value); }))
                    {
                        result.successful = false;
                        result.reason = name + " requires four finite doubles [x,y,z,w]";
                        return result;
                    }
                    const auto& quat = parameter.as_double_array();
                    const double norm = std::sqrt(
                        quat[0] * quat[0] + quat[1] * quat[1] +
                        quat[2] * quat[2] + quat[3] * quat[3]);
                    if (!(norm > 1e-9))
                    {
                        result.successful = false;
                        result.reason = name + " quaternion norm must be > 0";
                        return result;
                    }
                    continue;
                }
                const auto& parameter_name = parameter.get_name();
                const bool is_force_setpoint =
                    parameter_name == "compliance_force_setpoint" ||
                    parameter_name == "compliance_force_setpoint_left" ||
                    parameter_name == "compliance_force_setpoint_right";
                if (!is_force_setpoint) continue;
                if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
                    parameter.as_double_array().size() != 6)
                {
                    result.successful = false;
                    result.reason = parameter_name +
                        " requires six doubles [Fx,Fy,Fz,Mx,My,Mz]";
                    return result;
                }
                const char* axes[] = {"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
                const auto& values = parameter.as_double_array();
                for (size_t i = 0; i < values.size(); ++i)
                {
                    const double limit = i < 3 ? kForceSetpointLimit : kTorqueSetpointLimit;
                    if (std::isfinite(values[i]) && std::abs(values[i]) <= limit) continue;
                    std::ostringstream reason;
                    reason << parameter_name << ": " << axes[i] << "=" << values[i]
                           << " must be finite and within [" << -limit << ", " << limit << "] "
                           << (i < 3 ? "N" : "Nm");
                    result.successful = false;
                    result.reason = reason.str();
                    return result;
                }
            }
            return result;
        }
    }

    StateCompliance::StateCompliance(
        CtrlInterfaces& ctrl_interfaces,
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::shared_ptr<GravityCompensation>& gravity_compensation,
        const std::shared_ptr<ArmKinematics>& kinematics)
        : FSMState(FSMStateName::COMPLIANCE, "COMPLIANCE", ctrl_interfaces),
          node_(std::move(node)),
          gravity_compensation_(gravity_compensation),
          kinematics_(kinematics)
    {
        arms_[0].wrench_topic = kDefaultWrenchTopic[0];
        arms_[1].wrench_topic = kDefaultWrenchTopic[1];
        if (kinematics_)
        {
            arms_[0].joint_count = kinematics_->getLeftArmJointCount();
            arms_[1].joint_count = kinematics_->getRightArmJointCount();
        }
        if (node_)
        {
            force_setpoint_callback_ = node_->add_on_set_parameters_callback(validateForceSetpoint);
            // 参数只在变化时重读：这里只置 dirty 位，真正的读取在 updateParam() 里。
            param_dirty_callback_ = node_->add_on_set_parameters_callback(
                [this](const std::vector<rclcpp::Parameter>& parameters)
                {
                    for (const auto& parameter : parameters)
                    {
                        const std::string& name = parameter.get_name();
                        if (name.rfind("compliance_", 0) == 0 ||
                            name == "left_dyn_param" || name == "right_dyn_param")
                        {
                            params_dirty_.store(true, std::memory_order_release);
                            break;
                        }
                    }
                    rcl_interfaces::msg::SetParametersResult result;
                    result.successful = true;
                    return result;
                });
            // Parameters may already have been declared with YAML overrides before this state exists.
            for (const char* name : {"compliance_force_setpoint",
                                     "compliance_force_setpoint_left",
                                     "compliance_force_setpoint_right"})
            {
                if (!node_->has_parameter(name)) continue;
                const auto result = validateForceSetpoint({node_->get_parameter(name)});
                if (!result.successful) throw std::invalid_argument(result.reason);
            }
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        }

        // FT telemetry belongs to the controller lifetime, not to one FSM state.
        // Keep this subscription/publisher alive so wrench_filtered also runs in
        // HOLD/HOME/MOVEJ/OCS2.
        updateParam();
        setupWrenchSubscriptions();
        setupZeroWrenchService();
        setupSurfaceTrackingService();
        setupTaskAxisFrameService();
    }

    FSMStateName StateCompliance::checkChange()
    {
        if (safety_fault_) return FSMStateName::HOLD;
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 2:  return FSMStateName::HOLD;
        default: return FSMStateName::COMPLIANCE;
        }
    }

    void StateCompliance::updateParam()
    {
        if (!node_) return;

        // 70+ 次参数查询只在参数变化时做；dirty 先清零，避免刷新期间又有 set 被漏掉。
        const auto now = std::chrono::steady_clock::now();
        const bool dirty = params_dirty_.exchange(false, std::memory_order_acq_rel);
        const bool fallback_due =
            last_param_refresh_.time_since_epoch().count() == 0 ||
            now - last_param_refresh_ >= std::chrono::seconds(1);
        if (!dirty && !fallback_due) return;
        last_param_refresh_ = now;

        // 读取（缺失时用默认值声明）：yaml 未提供的参数也会出现在节点上，
        // 保证 ros2 param set 可在线调整（未声明的参数 set 会被拒绝）。
        auto get_double = [this](const std::string& n, double d) -> double {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(d));
            try { return node_->get_parameter(n).get_value<double>(); }
            catch (...) { return d; }
        };
        auto get_bool = [this](const std::string& n, bool b) -> bool {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(b));
            try { return node_->get_parameter(n).as_bool(); }
            catch (...) { return b; }
        };
        auto get_array = [this](const std::string& n, std::vector<double>& v) {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(v));
            try {
                const auto p = node_->get_parameter(n).as_double_array();
                if (p.size() == v.size()) v = p;
            } catch (...) {}
        };
        auto get_array_default = [this](const std::string& n, std::vector<double>& v,
                                        const std::vector<double>& fallback) {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(fallback));
            try {
                const auto p = node_->get_parameter(n).as_double_array();
                if (p.size() == v.size()) v = p;
            } catch (...) {}
        };
        // Declares when missing and accepts any size (payload parameters).
        auto get_array_any = [this](const std::string& n, std::vector<double>& v) {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(v));
            try { v = node_->get_parameter(n).as_double_array(); } catch (...) {}
        };
        auto get_string = [this](const std::string& n, std::string& s) {
            if (!node_->has_parameter(n))
                node_->declare_parameter(n, rclcpp::ParameterValue(s));
            try { s = node_->get_parameter(n).as_string(); } catch (...) {}
        };

        servo_guard_enabled_ = get_bool("compliance_servo_guard_enable", servo_guard_enabled_);
        collision_guard_enabled_ =
            get_bool("compliance_collision_guard_enable", collision_guard_enabled_);
        collision_avoid_enabled_ = get_bool(
            "compliance_collision_avoid_enable", collision_avoid_enabled_);
        collision_safe_distance_ = get_double(
            "compliance_collision_safe_distance", collision_safe_distance_);
        collision_activate_distance_ = get_double(
            "compliance_collision_activate_distance", collision_activate_distance_);
        collision_approach_vel_ = get_double(
            "compliance_collision_approach_vel", collision_approach_vel_);
        {
            const double check_hz = get_double("compliance_collision_check_hz", 50.0);
            collision_check_period_ = check_hz > 0.0 ? 1.0 / check_hz : 0.0;
        }
        collision_budget_us_ = std::max(
            0.0, get_double("compliance_collision_budget_us", collision_budget_us_));
        collision_max_pairs_ = std::max(0, static_cast<int>(get_double(
            "compliance_collision_max_pairs", collision_max_pairs_)));
        // 安全距离必须落在停机阈值与激活距离之间；配置反了就退回默认值。
        if (collision_safe_distance_ < std::max(0.0, collision_threshold_) ||
            collision_activate_distance_ <= collision_safe_distance_)
        {
            static rclcpp::Clock kCollisionParamClock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), kCollisionParamClock, 10000,
                "COMPLIANCE: invalid collision distances (safe=%.3f, activate=%.3f, "
                "minimumDistance=%.3f); falling back to safe=%.3f/activate=%.3f m",
                collision_safe_distance_, collision_activate_distance_, collision_threshold_,
                std::max(0.02, collision_threshold_ + 0.005),
                std::max(0.02, collision_threshold_ + 0.005) + 0.04);
            collision_safe_distance_ = std::max(0.02, collision_threshold_ + 0.005);
            collision_activate_distance_ = collision_safe_distance_ + 0.04;
        }
        // 校验距离后再计算碰撞约束的软激活区。
        collision_soft_band_ = std::clamp(
            get_double("compliance_collision_soft_band", collision_soft_band_),
            0.0, std::max(0.0, collision_activate_distance_ - collision_safe_distance_));
        servo_delay_ = get_double("compliance_servo_delay", servo_delay_);
        path_corner_dwell_ = std::max(
            0.0, get_double("compliance_path_corner_dwell", path_corner_dwell_));
        path_jerk_ = std::max(0.0, get_double("compliance_path_jerk", path_jerk_));
        servo_bandwidth_hz_ = get_double("compliance_servo_bandwidth_hz", servo_bandwidth_hz_);
        servo_bandwidth_ratio_ = get_double("compliance_servo_bandwidth_ratio", servo_bandwidth_ratio_);
        get_array("compliance_servo_stiffness_bound", servo_stiffness_bound_);
        get_array("compliance_servo_max_lead", servo_max_lead_);
        get_array("compliance_hybrid_force_vmax", force_vmax_);
        // Validate YAML overrides as well as runtime changes, including array size.
        for (const char* name : {"compliance_servo_delay", "compliance_servo_bandwidth_hz",
                "compliance_servo_bandwidth_ratio", "compliance_servo_stiffness_bound",
                "compliance_servo_max_lead", "compliance_hybrid_force_vmax"})
        {
            const auto validation = validateForceSetpoint({node_->get_parameter(name)});
            if (!validation.successful) throw std::invalid_argument(validation.reason);
        }

        {
            // 左右臂独立选择；旧版全局参数作为初值兜底，并在被运行时修改时同步两侧。
            const std::vector<double> default_selection{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            std::vector<double> legacy_sel = legacy_task_selection_;
            get_array_default("compliance_task_selection", legacy_sel, default_selection);
            for (int s = 0; s < 2; ++s)
            {
                std::vector<double> selection = legacy_sel;
                get_array_default(s == 0 ? "compliance_task_selection_left"
                                         : "compliance_task_selection_right",
                                  selection, legacy_sel);
                task_selection_[s] = selection;
            }
            if (legacy_task_selection_valid_ && legacy_sel != legacy_task_selection_prev_)
            {
                for (int s = 0; s < 2; ++s)
                {
                    task_selection_[s] = legacy_sel;
                    const char* name = s == 0 ? "compliance_task_selection_left"
                                              : "compliance_task_selection_right";
                    try { (void)node_->set_parameter(rclcpp::Parameter(name, legacy_sel)); }
                    catch (...) {}
                }
            }
            legacy_task_selection_ = legacy_sel;
            legacy_task_selection_prev_ = legacy_sel;
            legacy_task_selection_valid_ = true;
        }
        get_array("compliance_hybrid_pos_stiffness", hybrid_pos_stiffness_);
        get_array("compliance_hybrid_pos_damping", hybrid_pos_damping_);
        hybrid_pos_vel_damping_ = std::max(0.0, get_double("compliance_hybrid_pos_vel_damping", hybrid_pos_vel_damping_));
        hybrid_pos_accel_ramp_ = std::max(0.0, get_double("compliance_hybrid_pos_accel_ramp", hybrid_pos_accel_ramp_));
        hybrid_pos_jerk_tau_   = std::max(0.0, get_double("compliance_hybrid_pos_jerk_tau", hybrid_pos_jerk_tau_));
        hybrid_pos_ki_     = get_double("compliance_hybrid_pos_ki", hybrid_pos_ki_);
        hybrid_pos_ki_max_ = get_double("compliance_hybrid_pos_ki_max", hybrid_pos_ki_max_);
        get_array("compliance_hybrid_force_damping", hybrid_force_damping_);
        hybrid_force_vel_damping_ = std::max(
            0.0, get_double("compliance_hybrid_force_vel_damping",
                            hybrid_force_vel_damping_));
        get_array("compliance_hybrid_force_pos_stiffness", hybrid_force_pos_stiffness_);
        // 设 realize_tol=0 可关闭响应守卫。stall_time 下限 0.05 s 防止误配成瞬时触发。
        hybrid_force_realize_tol_ = std::max(0.0,
            get_double("compliance_hybrid_force_realize_tol", hybrid_force_realize_tol_));
        hybrid_force_stall_time_ = std::max(0.05,
            get_double("compliance_hybrid_force_stall_time", hybrid_force_stall_time_));
        hybrid_force_stall_release_ = std::max(0.0,
            get_double("compliance_hybrid_force_stall_release", hybrid_force_stall_release_));
        AlignmentMethod align_method = align_method_;
        {
            std::string method_str =
                align_method_ == AlignmentMethod::kTorqueAdmittance
                    ? "torque_admittance" : "force_normal";
            get_string("compliance_align_method", method_str);
            const std::string lower = lowerAscii(trimAscii(method_str));
            if (lower.empty() || lower == "force_normal" || lower == "force" ||
                lower == "normal" || lower == "contact_force")
                align_method = AlignmentMethod::kForceNormal;
            else if (lower == "torque_admittance" || lower == "torque" ||
                     lower == "torque_integration" || lower == "admittance")
                align_method = AlignmentMethod::kTorqueAdmittance;
            else if (node_)
            {
                static rclcpp::Clock kAlignMethodClock(RCL_STEADY_TIME);
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), kAlignMethodClock, 5000,
                    "COMPLIANCE: invalid compliance_align_method '%s'; keeping %s",
                    method_str.c_str(),
                    align_method_ == AlignmentMethod::kTorqueAdmittance
                        ? "torque_admittance" : "force_normal");
            }
        }
        const bool align_enabled = get_bool("compliance_align_enable", align_enabled_);
        const bool surface_orientation_align = get_bool(
            "compliance_surface_orientation_align", surface_orientation_align_);
        if (align_enabled != align_enabled_ ||
            surface_orientation_align != surface_orientation_align_ ||
            align_method != align_method_)
        {
            for (auto& a : arms_) a.resetSurfaceAlignmentState();
        }
        align_method_ = align_method;
        align_enabled_ = align_enabled;
        surface_orientation_align_ = surface_orientation_align;
        surface_orientation_align_freeze_ = get_bool(
            "compliance_surface_orientation_align_freeze",
            surface_orientation_align_freeze_);
        surface_orientation_align_during_path_ = get_bool(
            "compliance_surface_orientation_align_during_path",
            surface_orientation_align_during_path_);
        surface_seed_from_task_quat_ = get_bool(
            "compliance_surface_seed_from_task_quat",
            surface_seed_from_task_quat_);
        surface_normal_filter_tau_ = std::clamp(
            get_double("compliance_surface_normal_filter_tau",
                       surface_normal_filter_tau_), 0.01, 5.0);
        surface_normal_max_rate_ = std::clamp(
            get_double("compliance_surface_normal_max_rate",
                       surface_normal_max_rate_), 0.01, 5.0);
        surface_axes_fixed_ = get_bool(
            "compliance_surface_axes_fixed", surface_axes_fixed_);
        align_max_       = std::max(0.0, get_double("compliance_align_max", align_max_));
        align_release_   = std::max(0.0, get_double("compliance_align_release", align_release_));
        align_torque_deadband_ = get_double("compliance_align_torque_deadband", align_torque_deadband_);
        align_rotational_damping_ = get_double("compliance_align_rotational_damping", align_rotational_damping_);
        // 旧力矩贴合环的积分增益：保留声明以兼容旧脚本/配置，纯力法向环不使用。
        (void)get_double("compliance_align_integral_gain", 0.0);
        surface_orientation_align_max_rate_ = std::clamp(
            get_double("compliance_surface_orientation_align_max_rate",
                       surface_orientation_align_max_rate_), 0.0, 5.0);
        surface_orientation_align_deadband_ = std::clamp(
            get_double("compliance_surface_orientation_align_deadband",
                       surface_orientation_align_deadband_), 0.0, 0.5);
        surface_orientation_align_max_ = std::clamp(
            get_double("compliance_surface_orientation_align_max",
                       surface_orientation_align_max_), 0.0, kPi);
        surface_orientation_align_tangential_force_tol_ = std::clamp(
            get_double("compliance_surface_orientation_align_tangential_force_tol",
                       surface_orientation_align_tangential_force_tol_), 0.0, 20.0);
        surface_orientation_align_min_force_ = std::clamp(
            get_double("compliance_surface_orientation_align_min_force",
                       surface_orientation_align_min_force_), 0.01, 20.0);
        surface_orientation_align_travel_limit_ = std::clamp(
            get_double("compliance_surface_orientation_align_travel_limit",
                       surface_orientation_align_travel_limit_), 0.0, 1.0);
        surface_orientation_align_hold_time_ = std::clamp(
            get_double("compliance_surface_orientation_align_hold_time",
                       surface_orientation_align_hold_time_), 0.0, 10.0);
        surface_orientation_align_settle_time_ = std::clamp(
            get_double("compliance_surface_orientation_align_settle_time",
                       surface_orientation_align_settle_time_), 0.0, 2.0);
        surface_orientation_align_approach_gain_ = std::clamp(
            get_double("compliance_surface_orientation_align_approach_gain",
                       surface_orientation_align_approach_gain_), 0.05, 10.0);
        surface_orientation_align_pivot_ = get_bool(
            "compliance_surface_orientation_align_pivot_compensation",
            surface_orientation_align_pivot_);
        {
            std::vector<double> curvature{0.0, 0.0, 0.0};
            get_array("compliance_align_curvature_direction", curvature);
            align_curvature_direction_ << curvature[0], curvature[1], curvature[2];
        }
        {
            std::vector<double> offset{0.0, 0.0, 0.0};
            get_array("compliance_surface_orientation_align_contact_offset", offset);
            if (offset.size() >= 3 && std::isfinite(offset[0]) &&
                std::isfinite(offset[1]) && std::isfinite(offset[2]))
            {
                align_contact_offset_ << std::clamp(offset[0], -0.3, 0.3),
                    std::clamp(offset[1], -0.3, 0.3),
                    std::clamp(offset[2], -0.3, 0.3);
            }
        }
        {
            std::vector<double> tool_axis{0.0, 0.0, 0.0};
            get_array("compliance_align_tool_axis", tool_axis);
            if (tool_axis.size() >= 3 && std::isfinite(tool_axis[0]) &&
                std::isfinite(tool_axis[1]) && std::isfinite(tool_axis[2]))
            {
                const Eigen::Vector3d axis(tool_axis[0], tool_axis[1], tool_axis[2]);
                const double norm = axis.norm();
                if (norm > 1e-6)
                    align_tool_axis_ = axis / norm;
                else
                    align_tool_axis_.setZero();
            }
        }
        {
            // 任务轴系（力控/位控轴）：base / ee / quat / 静态 TF；左右臂独立。
            get_string("compliance_teleop_base_frame", teleop_base_frame_);
            const std::string base_frame =
                teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_;
            const char* frame_params[2] = {
                "compliance_task_frame_left", "compliance_task_frame_right"};
            const char* quat_params[2] = {
                "compliance_task_quat_left", "compliance_task_quat_right"};
            const std::vector<double> default_quat{0.0, 0.0, 0.0, 1.0};
            for (int s = 0; s < 2; ++s)
            {
                const size_t index = static_cast<size_t>(s);
                std::string requested = task_frame_[index];
                get_string(frame_params[s], requested);
                requested = trimAscii(requested);
                const std::string lower = lowerAscii(requested);
                if (requested.empty() || lower == "base" || requested == base_frame)
                    requested = "base";
                else if (lower == "quat" || lower == "ee" || lower == "surface")
                    requested = lower;

                std::vector<double> quat = task_quat_[index];
                get_array_default(quat_params[s], quat, default_quat);
                const double norm = std::sqrt(
                    quat[0] * quat[0] + quat[1] * quat[1] +
                    quat[2] * quat[2] + quat[3] * quat[3]);
                if (std::isfinite(norm) && norm > 1e-9)
                    for (double& value : quat) value /= norm;
                else
                    quat = default_quat;
                if (requested != task_frame_[index])
                {
                    task_frame_changed_[index] = true;
                    surface_frame_ready_[index] = false;
                }
                task_frame_[index] = requested;
                task_quat_[index] = quat;
            }
        }
        {
            // 贴合初始 RPY 可由话题覆盖。
            std::vector<double> cmd{0.0, 0.0, 0.0};
            get_array("compliance_align_cmd_rpy", cmd);
            for (int i = 0; i < 3; ++i)
                align_cmd_(i) = std::isfinite(cmd[static_cast<size_t>(i)])
                                    ? cmd[static_cast<size_t>(i)] : 0.0;
        }
        if (!std::isfinite(align_torque_deadband_) || align_torque_deadband_ < 0.0 ||
            !std::isfinite(align_rotational_damping_) || align_rotational_damping_ <= 0.0)
            throw std::invalid_argument("Invalid curve-alignment deadband or rotational damping");
        hybrid_force_ki_       = get_double("compliance_hybrid_force_ki", hybrid_force_ki_);
        hybrid_force_ki_max_   = get_double("compliance_hybrid_force_ki_max", hybrid_force_ki_max_);
        hybrid_force_ki_leak_  = std::max(0.0, get_double("compliance_hybrid_force_ki_leak", hybrid_force_ki_leak_));
        hybrid_force_deadband_ = get_double("compliance_hybrid_force_deadband", hybrid_force_deadband_);
        // 接触门控/软着陆：≤0 关闭（保持旧行为），>0 时未接触阶段不积分、低速接近。
        hybrid_force_contact_eps_ = std::max(0.0, get_double(
            "compliance_hybrid_force_contact_eps", hybrid_force_contact_eps_));
        hybrid_force_approach_vel_ = std::max(0.0, get_double(
            "compliance_hybrid_force_approach_vel", hybrid_force_approach_vel_));
        {
            // 左右臂独立目标力；旧版全局参数作为初值兜底，并在被运行时修改时同步两侧。
            const std::vector<double> default_setpoint{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            std::vector<double> legacy_sp = legacy_force_setpoint_;
            get_array_default("compliance_force_setpoint", legacy_sp, default_setpoint);
            for (int s = 0; s < 2; ++s)
            {
                std::vector<double> setpoint = legacy_sp;
                get_array_default(s == 0 ? "compliance_force_setpoint_left"
                                         : "compliance_force_setpoint_right",
                                  setpoint, legacy_sp);
                force_setpoint_[s] = setpoint;
            }
            if (legacy_force_setpoint_valid_ && legacy_sp != legacy_force_setpoint_prev_)
            {
                for (int s = 0; s < 2; ++s)
                {
                    force_setpoint_[s] = legacy_sp;
                    const char* name = s == 0 ? "compliance_force_setpoint_left"
                                              : "compliance_force_setpoint_right";
                    try { (void)node_->set_parameter(rclcpp::Parameter(name, legacy_sp)); }
                    catch (...) {}
                }
            }
            legacy_force_setpoint_ = legacy_sp;
            legacy_force_setpoint_prev_ = legacy_sp;
            legacy_force_setpoint_valid_ = true;
        }
        force_feedback_sign_ = get_double("compliance_force_feedback_sign", force_feedback_sign_);
        force_vel_lpf_alpha_ = std::clamp(
            get_double("compliance_force_vel_lpf_alpha", force_vel_lpf_alpha_), 0.02, 1.0);

        get_array("compliance_hybrid_cart_vmax", hybrid_cart_vmax_);
        hybrid_force_xmax_lin_ = get_double("compliance_hybrid_force_xmax_lin", hybrid_force_xmax_lin_);
        hybrid_force_xmax_ang_ = get_double("compliance_hybrid_force_xmax_ang", hybrid_force_xmax_ang_);
        hybrid_force_xmax_margin_ratio_ = std::clamp(
            get_double("compliance_hybrid_force_xmax_margin_ratio", hybrid_force_xmax_margin_ratio_), 0.0, 0.9);
        free_drag_unlimited_ = get_bool("compliance_free_drag_unlimited", free_drag_unlimited_);

        hybrid_joint_vmax_         = get_double("compliance_hybrid_joint_vmax", hybrid_joint_vmax_);
        hybrid_joint_limit_margin_ = get_double("compliance_hybrid_joint_limit_margin", hybrid_joint_limit_margin_);
        hybrid_joint_limit_avoidance_gain_ = std::max(
            0.0, get_double("compliance_hybrid_joint_limit_avoidance_gain",
                            hybrid_joint_limit_avoidance_gain_));
        wrist_coupling_max_       = get_double("compliance_wrist_coupling_max", wrist_coupling_max_);
        hybrid_dls_lambda_         = get_double("compliance_hybrid_dls_lambda", hybrid_dls_lambda_);
        hybrid_qp_lambda_          = std::max(1e-3, get_double("compliance_hybrid_qp_lambda", hybrid_qp_lambda_));
        hybrid_lin_task_weight_    = std::max(1.0, get_double("compliance_hybrid_lin_task_weight", hybrid_lin_task_weight_));
        get_string("compliance_hybrid_inverse_method", inverse_method_config_);
        if (inverse_method_config_ != "QP") inverse_method_config_ = "DLS";
        hybrid_inverse_method_ = inverse_method_config_;

        wrench_lpf_alpha_ = std::clamp(
            get_double("compliance_wrench_lpf_alpha", wrench_lpf_alpha_), 0.01, 1.0);

        zero_cal_duration_  = get_double("compliance_zero_cal_duration", zero_cal_duration_);
        zero_cal_settle_    = get_double("compliance_zero_cal_settle", zero_cal_settle_);
        zero_cal_still_vel_ = get_double("compliance_zero_cal_still_vel", zero_cal_still_vel_);
        diag_log_ = get_bool("compliance_diag_log", diag_log_);
        diag_log_period_ = std::max(0.1, get_double("compliance_diag_log_period", diag_log_period_));

        get_array_any("left_dyn_param", arms_[0].dyn_param);
        get_array_any("right_dyn_param", arms_[1].dyn_param);
        gravity_accel_ = get_double("compliance_gravity_accel", gravity_accel_);

        teleop_enable_ = get_bool("compliance_teleop_enable", teleop_enable_);
        // 力/位姿参考系由机型 .info 的 baseFrame 提供（见 Ocs2ArmController）。
        get_string("compliance_teleop_base_frame", teleop_base_frame_);
        {
            double path_vmax = 0.0;
            if (!hybrid_cart_vmax_.empty())
            {
                path_vmax = std::abs(hybrid_cart_vmax_.front());
                for (int i = 1; i < 3 && i < static_cast<int>(hybrid_cart_vmax_.size()); ++i)
                    path_vmax = std::min(path_vmax, std::abs(hybrid_cart_vmax_[i]));
            }
            const std::string base =
                teleop_base_frame_.empty() ? std::string("base_link") : teleop_base_frame_;
            std::lock_guard<std::mutex> lk(path_config_mutex_);
            path_vmax_cached_ = path_vmax;
            path_base_frame_cached_ = base;
        }
        ft_timeout_sec_ = get_double("compliance_ft_timeout_sec", ft_timeout_sec_);
        get_string("compliance_gravity_frame", gravity_frame_);

        // ── 腰部（同一控制器的关节，直接写 joint command）──
        waist_enabled_ = get_bool("compliance_waist_enable", waist_enabled_) && !waist_indices_.empty();
        get_string("compliance_waist_joint", waist_joint_);
        get_string("compliance_waist_target_topic", waist_target_topic_);
        waist_soft_limit_ = std::abs(get_double("compliance_waist_soft_limit", waist_soft_limit_));
        waist_rate_ = std::abs(get_double("compliance_waist_rate", waist_rate_));
        waist_gain_ = get_double("compliance_waist_gain", waist_gain_);
        waist_deadband_ = std::abs(get_double("compliance_waist_deadband", waist_deadband_));
        get_string("compliance_waist_mode", waist_mode_);
        if (waist_mode_ == "qp") waist_mode_ = "qp_always";   // 旧参数名兼容
        if (waist_mode_ != "follow_target" && waist_mode_ != "qp_gated" &&
            waist_mode_ != "qp_always" && waist_mode_ != "off")
        {
            waist_mode_ = "manual";
        }
        waist_qp_requested_ = (waist_mode_ == "qp_gated" || waist_mode_ == "qp_always");
        if (!waist_qp_requested_)
        {
            waist_qp_active_ = false;
        }
        else if (waist_mode_ == "qp_always")
        {
            waist_qp_active_ = true;
        }
        // 联合求解选臂，非法值回退到 both。
        {
            std::string arms_mode;
            get_string("compliance_joint_solve_arms", arms_mode);
            if (arms_mode != "both" && arms_mode != "left" && arms_mode != "right")
            {
                arms_mode = "both";
            }
            if (arms_mode != joint_solve_arms_ && node_)
            {
                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE joint QP: arms=%s（%s）", arms_mode.c_str(),
                            arms_mode == "both" ? "腰部+双臂一次求解"
                                                : "只优化该侧，另一侧关节冻结");
            }
            joint_solve_arms_ = arms_mode;
        }
        // 腰部实测速度前馈（A2）：手臂按腰“实际”造成的末端速度补偿。
        // 默认关闭，路侧试验开关；可在线上用 ros2 param set 打开/关掉。
        waist_ff_enabled_ = get_bool("compliance_waist_ff_enable", waist_ff_enabled_);
        // 腰速指令平滑（插补）：0 表示不过滤（原行为），0.2~0.5 s 让腰只吃低频。
        waist_alloc_tau_ = std::clamp(
            get_double("compliance_waist_alloc_tau", waist_alloc_tau_), 0.0, 2.0);
        // 实测腰速低通：驱动上报速度是 int16(rpm)，量化台阶 ≈0.0018 rad/s，
        // 直接拿去前馈会在手臂上注入 ≈0.3 mm 抖动。0 = 不过滤。
        waist_ff_tau_ = std::clamp(
            get_double("compliance_waist_ff_tau", waist_ff_tau_), 0.0, 1.0);
        waist_ff_vel_scale_ = get_double(
            "compliance_waist_ff_vel_scale", waist_ff_vel_scale_);
        if (!std::isfinite(waist_ff_vel_scale_) ||
            std::abs(waist_ff_vel_scale_) < 1e-9)
            waist_ff_vel_scale_ = 1.0;
        waist_ff_max_ = std::abs(get_double("compliance_waist_ff_max", waist_ff_max_));
        qp_waist_weight_ = std::max(0.01, get_double("compliance_qp_waist_weight", qp_waist_weight_));
        qp_waist_lift_weight_ = std::max(
            0.01, get_double("compliance_qp_waist_lift_weight", qp_waist_lift_weight_));
        waist_lift_rate_ = std::abs(get_double("compliance_waist_lift_rate", waist_lift_rate_));
        waist_lift_limit_margin_ = std::max(
            0.0, get_double("compliance_waist_lift_limit_margin", waist_lift_limit_margin_));
        waist_gate_joint_margin_ = std::max(
            0.0, get_double("compliance_waist_gate_joint_margin", waist_gate_joint_margin_));
        waist_gate_reach_ratio_ = std::clamp(
            get_double("compliance_waist_gate_reach_ratio", waist_gate_reach_ratio_), 0.0, 1.5);
        arm_max_reach_ = std::max(
            0.1, get_double("compliance_arm_max_reach", arm_max_reach_));
        waist_comfort_ = std::abs(get_double("compliance_waist_comfort", waist_comfort_));
        waist_cond_max_ = get_double("compliance_waist_cond_max", waist_cond_max_);
        waist_filter_tau_ = std::max(0.0, get_double("compliance_waist_filter_tau", waist_filter_tau_));

        // 腰部参与联合求解时固定使用 QP。
        if (waistQpRequested()) hybrid_inverse_method_ = "QP";

        // 力控→位置控边沿检测（面板取消勾选柔顺轴）：置 pending_retarget_[s]，
        // 由 run() 用当前实测位姿重捕获该侧 target，避免位置轴全速拉回旧目标。
        for (int s = 0; s < 2; ++s)
        {
            const auto& selection = task_selection_[s];
            const auto& previous = task_selection_prev_[s];
            if (previous.size() == selection.size())
            {
                for (size_t i = 0; i < selection.size(); ++i)
                {
                    if (previous[i] > 0.5 && selection[i] <= 0.5)
                    {
                        pending_retarget_[s] = true;
                        break;
                    }
                }
            }
            if (previous != selection)
            {
                // 贴合法向轴/力控轴改变：旧方向的偏置不再适用。
                arms_[s].resetSurfaceAlignmentState();
                if (task_frame_[static_cast<size_t>(s)] == "surface")
                    surface_frame_ready_[static_cast<size_t>(s)] = false;
            }
            task_selection_prev_[s] = selection;
        }
    }

    bool StateCompliance::taskFrameIsBase(int side) const
    {
        const auto index = static_cast<size_t>(side == 0 ? 0 : 1);
        const std::string frame = trimAscii(task_frame_[index]);
        const std::string lower = lowerAscii(frame);
        if (frame.empty() || lower == "base") return true;
        const std::string base =
            teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_;
        return frame == base;
    }

    Eigen::Matrix3d StateCompliance::taskFrameRotation(int side) const
    {
        const auto index = static_cast<size_t>(side == 0 ? 0 : 1);
        return task_frame_rotation_[index];
    }

    std::string StateCompliance::effectiveTaskFrame(int side) const
    {
        const auto index = static_cast<size_t>(side == 0 ? 0 : 1);
        if (taskFrameIsBase(side))
            return teleop_base_frame_.empty() ? std::string("base_link")
                                              : teleop_base_frame_;
        const std::string frame = trimAscii(task_frame_[index]);
        const std::string lower = lowerAscii(frame);
        if (lower == "quat" || lower == "ee" || lower == "surface") return lower;
        return frame;
    }

    void StateCompliance::refreshTaskFrame()
    {
        const std::string base =
            teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_;
        for (int s = 0; s < 2; ++s)
        {
            const auto index = static_cast<size_t>(s);
            const std::string requested = trimAscii(task_frame_[index]);
            const std::string lower = lowerAscii(requested);
            const bool surface_mode = lower == "surface";
            if (surface_mode && surface_frame_ready_[index]) continue;
            const bool surface_seed_quat =
                surface_mode && surface_seed_from_task_quat_;
            const bool dynamic_ee = (lower == "ee") ||
                (surface_mode && !surface_seed_quat);
            Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
            bool resolved = true;
            if (taskFrameIsBase(s))
            {
                rotation = Eigen::Matrix3d::Identity();
            }
            else if (lower == "quat" || surface_seed_quat)
            {
                const auto& q = task_quat_[index];
                const Eigen::Quaterniond quat(q[3], q[0], q[1], q[2]);
                if (quat.coeffs().allFinite() && quat.norm() > 1e-9)
                    rotation = quat.normalized().toRotationMatrix();
                else
                    resolved = false;
            }
            else if (dynamic_ee)
            {
                if (kinematicsAvailable() && arms_[s].joint_count > 0)
                {
                    try
                    {
                        const RobotState state = makeRobotState(/*measured=*/true);
                        const EndEffectorPose pose =
                            kinematics_->computeSingleEndEffectorPose(state, kArmName[s]);
                        if (pose.rotationMatrix.allFinite())
                            rotation = pose.rotationMatrix;
                        else
                            resolved = false;
                    }
                    catch (const std::exception&)
                    {
                        resolved = false;
                    }
                }
                else
                {
                    resolved = false;
                }
            }
            else if (tf_buffer_)
            {
                try
                {
                    const auto tf = tf_buffer_->lookupTransform(
                        base, requested, tf2::TimePointZero);
                    const auto& q = tf.transform.rotation;
                    const Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
                    if (quat.coeffs().allFinite() && quat.norm() > 1e-9)
                        rotation = quat.normalized().toRotationMatrix();
                    else
                        resolved = false;
                }
                catch (const tf2::TransformException& error)
                {
                    resolved = false;
                    if (node_)
                    {
                        static rclcpp::Clock kTaskFrameClock(RCL_STEADY_TIME);
                        RCLCPP_WARN_THROTTLE(
                            node_->get_logger(), kTaskFrameClock, 5000,
                            "COMPLIANCE: %s task axis frame TF %s <- %s unavailable (%s); "
                            "keeping last valid rotation",
                            kArmName[s], base.c_str(), requested.c_str(), error.what());
                    }
                }
            }
            else
            {
                resolved = false;
                if (node_)
                {
                    static rclcpp::Clock kTaskFrameClock(RCL_STEADY_TIME);
                    RCLCPP_WARN_THROTTLE(
                        node_->get_logger(), kTaskFrameClock, 5000,
                        "COMPLIANCE: task axis frame '%s' (%s) requires TF, "
                        "but TF buffer is unavailable; keeping last valid rotation",
                        requested.c_str(), kArmName[s]);
                }
            }
            if (resolved && !rotation.isApprox(task_frame_rotation_[index], 1e-9))
            {
                // ee/surface 以及会随机器人运动的 TF frame 都按动态轴系处理：
                // 只旋转已保存的向量状态，不重置会话/目标；固定 base/quat 变化才重置。
                const bool dynamic_frame =
                    dynamic_ee || (!taskFrameIsBase(s) && lower != "quat");
                if (dynamic_frame)
                {
                    rotateTaskFrameState(
                        s, rotation.transpose() * task_frame_rotation_[index]);
                }
                task_frame_rotation_[index] = rotation;
                if (!dynamic_frame) task_frame_changed_[index] = true;
            }
            if (surface_mode && surface_axes_fixed_ &&
                align_method_ == AlignmentMethod::kForceNormal)
            {
                // 力法向模式的固定任务轴系版本：surface 的法向估计从种子姿态开始，
                // 后续只更新 surface_normal_rotation_，不再转动受控轴系。
                // 力矩积分模式保持旧行为：surface 任务系随法向旋转。
                surface_normal_rotation_[index] = task_frame_rotation_[index];
            }
        }
    }

    void StateCompliance::rotateTaskFrameState(int side,
                                               const Eigen::Matrix3d& old_to_new)
    {
        const auto rotate6 = [&old_to_new](Eigen::Matrix<double, 6, 1>& value)
        {
            value.head<3>() = old_to_new * value.head<3>();
            value.tail<3>() = old_to_new * value.tail<3>();
        };
        auto& a = arms_[static_cast<size_t>(side == 0 ? 0 : 1)];
        a.alignment.bias = old_to_new * a.alignment.bias;
        a.alignment.integral = old_to_new * a.alignment.integral;
        rotate6(a.pos_integral);
        rotate6(a.force_integral);
        rotate6(a.force_disp);
        rotate6(a.force_vdisp);
        rotate6(a.v_des_filt);
        rotate6(a.v_pos_prev);
        rotate6(a.v_pos_filt);
        // workspace_position_reference 存 base 系参考点，不随任务系旋转。
        a.workspace_rot_travel = old_to_new * a.workspace_rot_travel;
    }

    void StateCompliance::updateSurfaceTaskFrame(
        int side, int normal_axis, const EndEffectorPose& cur, double dt)
    {
        const auto index = static_cast<size_t>(side);
        auto& a = arms_[index];
        const bool fixed_surface_axes =
            surface_axes_fixed_ && align_method_ == AlignmentMethod::kForceNormal;
        auto reset_surface_meas_filters = [&a]() {
            a.surface_normal_force_prev_valid = false;
            a.surface_normal_force_rate = 0.0;
            a.surface_normal_meas_filt_valid = false;
            a.surface_normal_pos_prev.setZero();
            a.surface_normal_pos_front.setZero();
            a.surface_normal_pos_back.setZero();
            a.surface_normal_force_filt.setZero();
        };
        if (normal_axis < 0 || !a.force_feedback_valid)
        {
            reset_surface_meas_filters();
            return;
        }
        const Eigen::Vector3d f_eff = force_feedback_sign_ * a.wrench_filt.head<3>();
        if (!f_eff.allFinite() || f_eff.norm() < kAlignMinForce)
        {
            reset_surface_meas_filters();
            return;
        }

        const Eigen::Matrix3d old_R = fixed_surface_axes
            ? surface_normal_rotation_[index]
            : task_frame_rotation_[index];
        const double fn = std::abs(old_R.col(normal_axis).dot(f_eff));
        if (fn < kAlignMinForce)
        {
            reset_surface_meas_filters();
            return;
        }
        surface_frame_ready_[index] = true;

        // 实际接触点位姿与速度：p_c = p_tcp + R·r_local，v_c = v_tcp + ω × (R·r_local)。
        Eigen::Vector3d p_contact = cur.position;
        Eigen::Vector3d v_contact = a.measured_velocity.head<3>();
        if (surface_orientation_align_pivot_ && cur.rotationMatrix.allFinite())
        {
            const bool contact_offset_manual =
                align_contact_offset_.squaredNorm() > 1e-12;
            if (contact_offset_manual || a.surface_orientation_pivot_valid)
            {
                const Eigen::Vector3d& r_local = contact_offset_manual
                    ? align_contact_offset_ : a.surface_orientation_pivot_offset;
                const Eigen::Vector3d r_base = cur.rotationMatrix * r_local;
                p_contact += r_base;
                if (a.measured_velocity.allFinite())
                    v_contact += a.measured_velocity.tail<3>().cross(r_base);
            }
        }

        // 按弧长更新的双极空间弦切向滤波（L1=5 mm, L2=18 mm）：
        // 在 10 mm/s 慢速滑动下，短时间速度微分只跨 1~2 mm，会把 ±0.4 mm 的粘滑/力环
        // 微抖放大成 ±10° 假坡度导致工具前后摇摆；空间弦跨度 ~13 mm，既把亚毫米
        // 微抖压低 6~8 倍，又能与速度无关地在进入斜坡 15 mm 内快速跟踪真实坡度。
        constexpr double kChordFrontLen = 0.005;  // m
        constexpr double kChordBackLen  = 0.018;  // m
        constexpr double kChordMinSpan  = 0.0045; // m (~0.35*(L2-L1))
        if (!a.surface_normal_meas_filt_valid || !p_contact.allFinite())
        {
            a.surface_normal_pos_prev = p_contact;
            a.surface_normal_pos_front = p_contact;
            a.surface_normal_pos_back = p_contact;
            a.surface_normal_force_filt = f_eff;
            a.surface_normal_meas_filt_valid = p_contact.allFinite();
            return;
        }

        const double ds = (p_contact - a.surface_normal_pos_prev).norm();
        a.surface_normal_pos_prev = p_contact;
        if (std::isfinite(ds) && ds > 1e-7 && ds < 0.05)
        {
            const double alpha_f = -std::expm1(-ds / kChordFrontLen);
            const double alpha_b = -std::expm1(-ds / kChordBackLen);
            a.surface_normal_pos_front += alpha_f * (p_contact - a.surface_normal_pos_front);
            a.surface_normal_pos_back  += alpha_b * (p_contact - a.surface_normal_pos_back);
            a.surface_normal_force_filt += alpha_f * (f_eff - a.surface_normal_force_filt);
        }

        // 1) 加速度/角加速度门控：起停、变向、姿态快速调整时的载体惯性力
        //    (-m·a_com) 会直接混入 FT 读数，瞬态加减速期间冻结法向更新。
        constexpr double kMaxLinAccel = 0.08;  // m/s²
        constexpr double kMaxAngAccel = 0.40;  // rad/s²
        if (a.measured_acceleration.allFinite() &&
            (a.measured_acceleration.head<3>().norm() > kMaxLinAccel ||
             a.measured_acceleration.tail<3>().norm() > kMaxAngAccel))
            return;

        // 2) 冲击导数门控：过滤碰撞/脱离瞬态。
        if (a.surface_normal_force_prev_valid && dt > 1e-6)
        {
            const double alpha_df = -std::expm1(-dt / 0.15);
            const double df_dt = (fn - a.surface_normal_force_prev) / dt;
            a.surface_normal_force_rate +=
                alpha_df * (df_dt - a.surface_normal_force_rate);
        }
        a.surface_normal_force_prev = fn;
        a.surface_normal_force_prev_valid = true;
        if (std::abs(a.surface_normal_force_rate) > std::max(15.0, 3.0 * fn))
            return;

        // 3) 力环稳态门控：当法向力大幅偏离设定值（失接触下砸或过压弹起）时，
        //    法向导纳速度属于力恢复瞬态而非斜面坡度，冻结法向更新阻断正反馈。
        const auto& sp = force_setpoint_[index];
        const double f_des_mag = normal_axis < static_cast<int>(sp.size())
            ? std::abs(sp[static_cast<size_t>(normal_axis)]) : 0.0;
        if (f_des_mag > 1e-3)
        {
            const double fn_task = std::abs(
                task_frame_rotation_[index].col(normal_axis).dot(f_eff));
            const double ferr_tol = std::max(2.0, 0.45 * f_des_mag);
            if (std::abs(fn_task - f_des_mag) > ferr_tol) return;
        }

        // 空间弦长度足够且当前确在滑动时，用空间弦方向构造平滑切向速度送入 surfaceCorrection。
        const Eigen::Vector3d chord =
            a.surface_normal_pos_front - a.surface_normal_pos_back;
        const double chord_len = chord.norm();
        const double v_speed = v_contact.allFinite() ? v_contact.norm() : 0.0;
        if (chord_len < kChordMinSpan || v_speed < 0.003) return;
        const Eigen::Vector3d v_chord = (chord / chord_len) * v_speed;

        // 0.012 rad (≈0.7°) 死区进一步抑制平面滑行的亚度微摆，同时保持斜坡跟踪精度。
        const Eigen::Matrix3d correction = compliance_detail::surfaceCorrection(
            old_R.col(normal_axis), a.surface_normal_force_filt, v_chord,
            kAlignMinForce, dt, surface_normal_filter_tau_,
            surface_normal_max_rate_, 0.012);
        if (correction.isIdentity(1e-12)) return;
        const Eigen::Matrix3d new_R = correction * old_R;
        if (fixed_surface_axes)
        {
            // 只更新姿态法向估计，保持力/位控任务轴系冻结。
            surface_normal_rotation_[index] = new_R;
            return;
        }
        rotateTaskFrameState(side, new_R.transpose() * old_R);
        task_frame_rotation_[index] = new_R;
    }

    void StateCompliance::resetTaskFrameState(int side)
    {
        const auto index = static_cast<size_t>(side == 0 ? 0 : 1);
        auto& a = arms_[index];
        a.pos_integral.setZero();
        a.force_integral.setZero();
        a.force_disp.setZero();
        a.force_vdisp.setZero();
        a.v_des_filt.setZero();
        a.v_pos_prev.setZero();
        a.v_pos_filt.setZero();
        a.force_stall_time.fill(0.0);
        a.force_axis_stalled.fill(false);
        a.force_in_contact.fill(false);
        a.force_disp_pinned.fill(false);
        a.force_lead_scale.fill(1.0);
        a.workspace_axis_active.fill(false);
        a.workspace_rot_travel.setZero();
        a.workspace_rot_prev_valid = false;
        a.resetSurfaceAlignmentState();
        pending_retarget_[index] = true;
        if (node_)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE: %s task axis frame changed to '%s'; "
                        "force/position state reset",
                        kArmName[side], effectiveTaskFrame(side).c_str());
        }
    }

    void StateCompliance::setupWrenchSubscriptions()
    {
        if (!node_) return;

        auto qos = rclcpp::SensorDataQoS();
        for (int s = 0; s < 2; ++s)
        {
            auto& a = arms_[s];
            a.wrench_sub.reset();
            a.filtered_wrench_pub.reset();
            if (a.wrench_topic.empty()) continue;
            a.wrench_sub = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
                a.wrench_topic, qos,
                [this, s](const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
                {
                    std::lock_guard<std::mutex> lk(wrench_mutex_);
                    auto& arr = arms_[s].wrench;
                    arr[0] = msg->wrench.force.x;
                    arr[1] = msg->wrench.force.y;
                    arr[2] = msg->wrench.force.z;
                    arr[3] = msg->wrench.torque.x;
                    arr[4] = msg->wrench.torque.y;
                    arr[5] = msg->wrench.torque.z;
                    arms_[s].ft_active = true;
                    arms_[s].ft_stamp  = msg->header.stamp;
                    arms_[s].wrench_frame_id = msg->header.frame_id;
                });
            a.filtered_wrench_pub = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
                kFilteredWrenchTopic[s], rclcpp::SensorDataQoS());
        }
    }

    StateCompliance::WrenchSnapshot
    StateCompliance::sampleAndPublishWrenches(const rclcpp::Time& time)
    {
        WrenchSnapshot snapshot;
        if (!node_) return snapshot;

        std::array<std::array<double, 6>, 2> raw{};
        std::array<rclcpp::Time, 2> ft_stamp{
            rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Time(0, 0, RCL_ROS_TIME)};
        {
            const rclcpp::Time now = node_->now();
            std::lock_guard<std::mutex> lk(wrench_mutex_);
            for (int s = 0; s < 2; ++s)
            {
                auto& a = arms_[s];
                if (a.ft_active)
                {
                    try
                    {
                        if ((now - a.ft_stamp).seconds() > ft_timeout_sec_)
                        {
                            a.ft_active = false;
                            RCLCPP_WARN_THROTTLE(
                                node_->get_logger(), *node_->get_clock(), 2000,
                                "FT stale (>%.0f ms)", ft_timeout_sec_ * 1000.0);
                        }
                    }
                    catch (...) { a.ft_active = false; }
                }

                raw[s] = a.wrench;
                snapshot.active[s] = a.ft_active;
                ft_stamp[s] = a.ft_stamp;
                snapshot.frame_id[s] = a.wrench_frame_id;
            }
        }

        for (int s = 0; s < 2; ++s)
        {
            snapshot.net[s] = raw[s];
            if (!snapshot.active[s]) continue;

            const std::string sensor_frame = snapshot.frame_id[s].empty()
                                                 ? kFtFrame[s] : snapshot.frame_id[s];
            Eigen::Matrix<double, 6, 1> gravity_wrench =
                Eigen::Matrix<double, 6, 1>::Zero();
            geometry_msgs::msg::TransformStamped gravity_tf;
            std::string gravity_status;
            const bool gravity_ok = computeToolGravityWrenchInSensorFrame(
                s, sensor_frame, gravity_wrench, gravity_tf, gravity_status);
            if (gravity_ok)
            {
                for (int i = 0; i < 6; ++i)
                    snapshot.net[s][i] -= gravity_wrench(i);
            }

            if (!arms_[s].filtered_wrench_pub) continue;
            std::array<double, 6> tared = snapshot.net[s];
            for (int i = 0; i < 6; ++i) tared[i] -= arms_[s].wrench_bias[i];

            auto& a = arms_[s];
            double force_step = 0.0, force_peak = 0.0;
            double raw_step = 0.0, gravity_step = 0.0, bias_step = 0.0;
            for (int i = 0; i < 3; ++i)
            {
                force_peak = std::max(force_peak, std::abs(tared[i]));
                if (a.wrench_diag_valid)
                {
                    force_step = std::max(force_step, std::abs(tared[i] - a.wrench_diag_output[i]));
                    raw_step = std::max(raw_step, std::abs(raw[s][i] - a.wrench_diag_raw[i]));
                    gravity_step = std::max(gravity_step,
                        std::abs(gravity_wrench[i] - a.wrench_diag_gravity[i]));
                    bias_step = std::max(bias_step, std::abs(a.wrench_bias[i] - a.wrench_diag_bias[i]));
                }
            }
            const bool gravity_changed = a.wrench_diag_valid &&
                (gravity_ok != a.wrench_diag_gravity_ok ||
                 gravity_tf.header.frame_id != a.wrench_diag_reference);
            const bool payload_enabled = a.dyn_param.size() >= 4 && a.dyn_param[0] >= 1e-6;
            const bool tf_lookup_failed = gravity_status.find("TF ") != std::string::npos;
            const auto now = std::chrono::steady_clock::now();
            const bool force_event = force_step >= 10.0 || force_peak >= 50.0;
            const bool log_force = force_event &&
                now - a.wrench_diag_last_force_log >= std::chrono::seconds(1);
            const bool force_recovered = a.wrench_diag_force_alarm && !force_event;
            const bool log_tf = ((!gravity_ok && (payload_enabled || !a.wrench_diag_valid)) ||
                tf_lookup_failed || gravity_changed) &&
                now - a.wrench_diag_last_log >= std::chrono::seconds(1);
            if (log_force || force_recovered || log_tf)
            {
                if (log_tf) a.wrench_diag_last_log = now;
                if (log_force)
                {
                    a.wrench_diag_last_force_log = now;
                    a.wrench_diag_force_alarm = true;
                }
                if (force_recovered) a.wrench_diag_force_alarm = false;
                auto format = [](const auto& wrench) {
                    std::ostringstream out;
                    out << '[';
                    for (int i = 0; i < 6; ++i) out << (i ? "," : "") << wrench[i];
                    out << ']';
                    return out.str();
                };
                const auto& q = gravity_tf.transform.rotation;
                RCLCPP_WARN(node_->get_logger(),
                    "COMPLIANCE wrench diagnostic %s: event=%s stamp=%.9f sensor=%s "
                    "gravity_ok=%d previous_ok=%d previous_valid=%d status={%s} "
                    "reference=%s previous_reference=%s tf_stamp=%.9f q_xyzw=[%.6f %.6f %.6f %.6f] "
                    "mass=%.6f g=%.6f force_step=%.6f steps_raw_gravity_bias=[%.6f %.6f %.6f] "
                    "raw=%s gravity=%s bias=%s output=%s "
                    "previous_raw=%s previous_gravity=%s previous_bias=%s previous_output=%s "
                    "zero_cal=[pending=%d running=%d done=%d samples=%ld]",
                    kArmName[s], log_force ? "force-spike" : (force_recovered ? "force-recovered" : "tf"),
                    ft_stamp[s].seconds(), sensor_frame.c_str(),
                    gravity_ok, a.wrench_diag_gravity_ok, a.wrench_diag_valid, gravity_status.c_str(),
                    gravity_tf.header.frame_id.c_str(), a.wrench_diag_reference.c_str(),
                    rclcpp::Time(gravity_tf.header.stamp).seconds(), q.x, q.y, q.z, q.w,
                    a.dyn_param.empty() ? 0.0 : a.dyn_param[0], gravity_accel_, force_step,
                    raw_step, gravity_step, bias_step,
                    format(raw[s]).c_str(), format(gravity_wrench).c_str(),
                    format(a.wrench_bias).c_str(), format(tared).c_str(),
                    format(a.wrench_diag_raw).c_str(), format(a.wrench_diag_gravity).c_str(),
                    format(a.wrench_diag_bias).c_str(), format(a.wrench_diag_output).c_str(),
                    zero_cal_pending_, zero_cal_running_,
                    static_cast<int>(zero_cal_done_[static_cast<size_t>(s)]),
                    a.zero_cal_samples);
            }
            a.wrench_diag_valid = true;
            a.wrench_diag_gravity_ok = gravity_ok;
            a.wrench_diag_reference = gravity_tf.header.frame_id;
            a.wrench_diag_raw = raw[s];
            a.wrench_diag_bias = a.wrench_bias;
            a.wrench_diag_output = tared;
            for (int i = 0; i < 6; ++i) a.wrench_diag_gravity[i] = gravity_wrench[i];

            geometry_msgs::msg::WrenchStamped msg;
            msg.header.stamp = ft_stamp[s].nanoseconds() == 0 ? time : ft_stamp[s];
            msg.header.frame_id = sensor_frame;
            msg.wrench.force.x = tared[0];
            msg.wrench.force.y = tared[1];
            msg.wrench.force.z = tared[2];
            msg.wrench.torque.x = tared[3];
            msg.wrench.torque.y = tared[4];
            msg.wrench.torque.z = tared[5];
            arms_[s].filtered_wrench_pub->publish(msg);
        }

        return snapshot;
    }

    void StateCompliance::publishWrenchTelemetry(
        const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        updateParam();
        const WrenchSnapshot snapshot = sampleAndPublishWrenches(time);
        updateZeroCalibration(snapshot, time, period);
    }

    void StateCompliance::setupSurfaceTrackingService()
    {
        if (!node_) return;
        surface_tracking_service_ = node_->create_service<arms_ros2_control_msgs::srv::SetSurfaceTracking>(
            "set_surface_tracking",
            [this](const std::shared_ptr<arms_ros2_control_msgs::srv::SetSurfaceTracking::Request> request,
                   std::shared_ptr<arms_ros2_control_msgs::srv::SetSurfaceTracking::Response> response)
            {
                if (!std::isfinite(request->max_bias_angle) || request->max_bias_angle < 0.0)
                {
                    response->success = false;
                    response->message = "max_bias_angle must be finite and nonnegative (radians)";
                    return;
                }
                try
                {
                    const auto result = node_->set_parameters_atomically({
                        rclcpp::Parameter("compliance_align_enable", request->enable),
                        rclcpp::Parameter("compliance_align_max", request->max_bias_angle)});
                    response->success = result.successful;
                    response->message = result.successful
                        ? "Surface tracking configured; effective in COMPLIANCE with valid calibrated FT and position-controlled rotation axes"
                        : result.reason;
                }
                catch (const std::exception& exception)
                {
                    response->success = false;
                    response->message = exception.what();
                }
            });
    }

    void StateCompliance::setupTaskAxisFrameService()
    {
        if (!node_) return;
        task_axis_frame_service_ =
            node_->create_service<arms_ros2_control_msgs::srv::SetTaskAxisFrame>(
            "set_task_axis_frame",
            [this](const std::shared_ptr<arms_ros2_control_msgs::srv::SetTaskAxisFrame::Request> request,
                   std::shared_ptr<arms_ros2_control_msgs::srv::SetTaskAxisFrame::Response> response)
            {
                const auto normalize_quat = [](const std::array<double, 4>& q,
                                               std::vector<double>& out)
                {
                    if (!std::all_of(q.begin(), q.end(),
                                     [](double v) { return std::isfinite(v); }))
                        return false;
                    const double norm = std::sqrt(
                        q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
                    if (!(norm > 1e-9)) return false;
                    out = {q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm};
                    return true;
                };
                const std::string left = trimAscii(request->left_frame);
                const std::string right = trimAscii(request->right_frame);
                std::vector<rclcpp::Parameter> params;
                const auto append_arm = [&](const std::string& side,
                                            const std::string& frame,
                                            const std::array<double, 4>& q,
                                            std::string& error)
                {
                    if (frame.empty()) return true;
                    const std::string lower = lowerAscii(frame);
                    if (lower == "quat")
                    {
                        std::vector<double> quat;
                        if (!normalize_quat(q, quat))
                        {
                            error = side + "_quat must be finite with norm > 0 (x,y,z,w)";
                            return false;
                        }
                        params.emplace_back(
                            "compliance_task_frame_" + side, std::string("quat"));
                        params.emplace_back("compliance_task_quat_" + side, quat);
                        return true;
                    }
                    params.emplace_back("compliance_task_frame_" + side,
                                        lower == "base" ? std::string("base") : frame);
                    return true;
                };
                std::string error;
                if (!append_arm("left", left, request->left_quat, error) ||
                    !append_arm("right", right, request->right_quat, error))
                {
                    response->success = false;
                    response->message = error;
                    return;
                }
                if (params.empty())
                {
                    response->success = false;
                    response->message = "left_frame and right_frame are both empty";
                    return;
                }
                try
                {
                    const auto result = node_->set_parameters_atomically(params);
                    response->success = result.successful;
                    response->message = result.successful
                        ? "Task axis frame configured (L='" + left + "', R='" + right +
                              "'); does not change FSM state"
                        : result.reason;
                }
                catch (const std::exception& exception)
                {
                    response->success = false;
                    response->message = exception.what();
                }
            });
    }

    void StateCompliance::setupZeroWrenchService()
    {
        if (!node_) return;

        zero_wrench_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "compliance_zero_wrench",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /* request */,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response)
            {
                zero_cal_requested_.store(true, std::memory_order_release);
                response->success = true;
                response->message =
                    "Wrench zero calibration requested; keep the arms still and unloaded";
            });
    }

    void StateCompliance::setupTeleopSubscriptions()
    {
        if (!node_) return;

        auto qos = rclcpp::SensorDataQoS();
        for (int s = 0; s < 2; ++s)
        {
            auto& a = arms_[s];
            a.target_sub.reset();
            a.target_stamped_sub.reset();
            a.path_sub.reset();
            a.pose_pub.reset();
            a.target_pub.reset();

            a.target_sub = node_->create_subscription<geometry_msgs::msg::Pose>(
                kTargetTopic[s], qos,
                [this, s](const geometry_msgs::msg::Pose::SharedPtr msg) {
                    std::lock_guard<std::mutex> lk(teleop_mutex_);
                    arms_[s].pending_pose = *msg;
                    arms_[s].pending_pose_valid = true;
                });

            a.target_stamped_sub = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                kTargetStampedTopic[s], qos,
                [this, s](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                    geometry_msgs::msg::Pose pose_base;
                    if (stampedPoseToBase(*msg, pose_base))
                    {
                        std::lock_guard<std::mutex> lk(teleop_mutex_);
                        arms_[s].pending_pose = pose_base;
                        arms_[s].pending_pose_valid = true;
                    }
                });

            a.pose_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
                kCurrentPoseTopic[s], 10);
            a.target_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
                kCurrentTargetTopic[s], 10);

            // 连续路径：一条消息带全部角点，控制器本地规划（圆角 + 时间参数化）
            // 并按时间回放，同时把解析目标速度作为位控轴前馈。
            align_cmd_subs_[s].reset();
            align_cmd_subs_[s] =
                node_->create_subscription<std_msgs::msg::Float64MultiArray>(
                    kAlignCmdTopic[s], qos,
                    [this, s](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                        if (msg->data.size() < 3) return;
                        Eigen::Vector3d cmd;
                        for (int i = 0; i < 3; ++i)
                        {
                            if (!std::isfinite(msg->data[static_cast<size_t>(i)])) return;
                            cmd(i) = msg->data[static_cast<size_t>(i)];
                        }
                        std::lock_guard<std::mutex> lk(align_cmd_mutex_);
                        align_cmd_stream_[static_cast<size_t>(s)] = cmd;
                        align_cmd_stream_valid_[static_cast<size_t>(s)] = true;
                    });

            a.path_sub = node_->create_subscription<arms_ros2_control_msgs::msg::CompliancePath>(
                kPathTopic[s], rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
                [this, s](const arms_ros2_control_msgs::msg::CompliancePath::SharedPtr msg) {
                    // 话题没有返回通道，接受/拒绝结果由 recordPathEvent 上报面板。
                    (void)onPathMessage(s == 0, *msg);
                });
        }

        // ── 轨迹服务（与话题同生命周期：enter() 建、exit() 拆）──
        // 「设置」把 CompliancePath 里 0 / 空 的字段存成默认值，只写内存、不规划；
        // 「下发」走与话题完全相同的规划路径，但同步回 accepted/rejected ——
        // 这样调用方不用靠“等确认”猜，也不会因为话题没订阅者被静默丢弃。
        set_path_settings_service_ =
            node_->create_service<arms_ros2_control_msgs::srv::SetCompliancePathSettings>(
                kPathSettingsSrv,
                [this](
                    const std::shared_ptr<
                        arms_ros2_control_msgs::srv::SetCompliancePathSettings::Request> req,
                    std::shared_ptr<
                        arms_ros2_control_msgs::srv::SetCompliancePathSettings::Response> res) {
                    if (!res) return;
                    res->success = false;

                    // arm: "left" / "right" / "both"（空 = both，按面板习惯）
                    std::string who = req->arm;
                    std::transform(who.begin(), who.end(), who.begin(),
                                   [](unsigned char c) { return std::tolower(c); });
                    int first = 0, last = 1;
                    if (who == "left") last = 0;
                    else if (who == "right") first = 1;
                    else if (!who.empty() && who != "both" && who != "all")
                    {
                        res->message = "arm 只能是 left / right / both，收到 \"" + req->arm + "\"";
                        return;
                    }
                    if (!std::isfinite(req->speed) || req->speed < 0.0 ||
                        !std::isfinite(req->accel) || req->accel < 0.0 ||
                        !std::isfinite(req->lat_accel) || req->lat_accel < 0.0 ||
                        !std::isfinite(req->duration) || req->duration < 0.0)
                    {
                        res->message = "speed / accel / lat_accel / duration 必须是非负有限值";
                        return;
                    }

                    std::string detail;
                    {
                        std::lock_guard<std::mutex> lk(path_config_mutex_);
                        for (int s = first; s <= last; ++s)
                        {
                            PathSettings& st = path_settings_[static_cast<size_t>(s)];
                            if (!req->frame_id.empty()) st.frame_id = req->frame_id;
                            st.speed = req->speed;
                            st.accel = req->accel;
                            st.lat_accel = req->lat_accel;
                            st.duration = req->duration;
                            st.loops = std::max(1, static_cast<int>(req->loops));
                            if (!detail.empty()) detail += "；";
                            detail += std::string(kArmName[s]) + " frame=" +
                                      (st.frame_id.empty() ? std::string("<未设置>") : st.frame_id) +
                                      " speed=" + std::to_string(st.speed) +
                                      " accel=" + std::to_string(st.accel) +
                                      " lat_accel=" + std::to_string(st.lat_accel) +
                                      " duration=" + std::to_string(st.duration) +
                                      " loops=" + std::to_string(st.loops);
                        }
                    }
                    res->success = true;
                    res->message = "轨迹设置已更新：" + detail;
                    if (node_)
                        RCLCPP_INFO(node_->get_logger(), "COMPLIANCE path settings: %s",
                                    res->message.c_str());
                });

        // 轨迹下发用 Action（见 ExecuteCompliancePath.action 顶部说明）。
        setupPathAction();

        force_status_pub_ = node_->create_publisher<
            arms_ros2_control_msgs::msg::ComplianceForceStatus>(
            "compliance_force_status", 10);

        // 路径自动预览：与 RViz 面板共用 /compliance_path_markers（绝对名），
        // 这样不用改任何 RViz 配置就能看到控制器实际要跑的轨迹（含圆弧）。
        path_viz_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/compliance_path_markers", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    }

    // ─────────────────────── 轨迹下发 Action ───────────────────────

    void StateCompliance::setupPathAction()
    {
        if (!node_) return;

        path_action_server_ = rclcpp_action::create_server<PathAction>(
            node_, kSendPathAction,
            [this](const rclcpp_action::GoalUUID& uuid,
                   std::shared_ptr<const PathAction::Goal> goal) {
                return handlePathGoal(uuid, std::move(goal));
            },
            [this](const PathGoalHandle& gh) { return handlePathCancel(gh); },
            [this](const PathGoalHandle& gh) { handlePathAccepted(gh); });

        // 10 Hz：把控制线程写的 path_progress_ 翻成 feedback，并检测终态。
        path_feedback_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(100), [this]() { publishPathFeedback(); });
    }

    rclcpp_action::GoalResponse StateCompliance::handlePathGoal(
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const PathAction::Goal> goal)
    {
        (void)uuid;
        if (!goal) return rclcpp_action::GoalResponse::REJECT;
        std::string who = goal->arm;
        std::transform(who.begin(), who.end(), who.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        if (who != "left" && who != "right")
        {
            if (node_)
                RCLCPP_WARN(node_->get_logger(),
                            "COMPLIANCE path action: arm 必须是 left / right，收到 \"%s\"",
                            goal->arm.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        // 真正的校验（points/kinds/via/TF/规划）在 handlePathAccepted 里做 ——
        // 那时才能把拒绝原因写进 result message 回给调用方。
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse StateCompliance::handlePathCancel(
        const PathGoalHandle& goal_handle)
    {
        if (!goal_handle) return rclcpp_action::CancelResponse::REJECT;

        // 这里只置标志：真正停路径是控制线程的事（cancelPath 会写 path_active），
        // executor 线程直接改会和 update() 抢同一个 bool。
        PathGoalSlot slot;
        bool found = false;
        {
            std::lock_guard<std::mutex> lk(path_goal_mutex_);
            for (auto& s : path_goal_slots_)
            {
                if (s.handle && s.handle.get() == goal_handle.get())
                {
                    s.cancel_requested = true;
                    found = true;
                    break;
                }
            }
        }
        if (!found) return rclcpp_action::CancelResponse::REJECT;

        // arm 用 goal 里的原始值反查，避免再存一份
        std::string who = goal_handle->get_goal()->arm;
        std::transform(who.begin(), who.end(), who.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        path_cancel_requested_[who == "right" ? 1 : 0].store(true);
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void StateCompliance::handlePathAccepted(const PathGoalHandle& goal_handle)
    {
        if (!goal_handle || !node_) return;

        const auto goal = goal_handle->get_goal();
        std::string who = goal->arm;
        std::transform(who.begin(), who.end(), who.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        const bool is_left = (who != "right");
        const size_t idx = is_left ? 0 : 1;

        // 先占位：同一臂只允许一个在飞的 goal，新 goal 抢占旧的。
        // （同一臂本来也只有一条路径在回放，旧 goal 直接以 aborted 收尾。）
        {
            std::lock_guard<std::mutex> lk(path_goal_mutex_);
            auto& slot = path_goal_slots_[idx];
            if (slot.handle && slot.handle->is_active())
            {
                auto stale = std::make_shared<PathAction::Result>();
                stale->success = false;
                stale->state = "aborted";
                stale->message = "被同一手臂的新 goal 抢占";
                stale->elapsed = 0.0;
                slot.handle->abort(stale);
            }
            slot.handle = goal_handle;
            slot.base_sequence = 0;
            slot.cancel_requested = false;
            slot.t_accept = std::chrono::steady_clock::now();
        }

        std::string summary, reason;
        if (!onPathMessage(is_left, goal->path, &summary, &reason))
        {
            auto result = std::make_shared<PathAction::Result>();
            result->success = false;
            result->state = "rejected";
            result->message = reason.empty() ? std::string("被拒绝") : reason;
            result->elapsed = 0.0;
            goal_handle->abort(result);
            std::lock_guard<std::mutex> lk(path_goal_mutex_);
            path_goal_slots_[idx].handle.reset();
            return;
        }

        // onPathMessage 成功后 path_event_sequence 已经 +1（"queued"），
        // 用它当基线：之后只有 seq >= 基线的状态变化才属于本 goal。
        uint32_t base = 0;
        {
            std::lock_guard<std::mutex> lk(path_event_mutex_);
            base = arm(is_left).path_event_sequence;
        }
        {
            std::lock_guard<std::mutex> lk(path_goal_mutex_);
            path_goal_slots_[idx].base_sequence = base;
        }

        // 立刻回一帧 feedback，调用方不用等 100 ms 才看到 "已受理"
        auto fb = std::make_shared<PathAction::Feedback>();
        fb->state = "queued";
        fb->elapsed = 0.0;
        fb->total = 0.0;
        fb->progress = 0.0;
        goal_handle->publish_feedback(fb);

        RCLCPP_INFO(node_->get_logger(), "COMPLIANCE path action: %s accepted — %s",
                    kArmName[idx], summary.c_str());
    }

    void StateCompliance::publishPathFeedback()
    {
        for (size_t idx = 0; idx < 2; ++idx)
        {
            PathGoalHandle handle;
            uint32_t base = 0;
            bool cancel_requested = false;
            std::chrono::steady_clock::time_point t_accept;
            {
                std::lock_guard<std::mutex> lk(path_goal_mutex_);
                auto& slot = path_goal_slots_[idx];
                if (!slot.handle) continue;
                if (!slot.handle->is_active())
                {
                    slot.handle.reset();
                    continue;
                }
                handle = slot.handle;
                base = slot.base_sequence;
                cancel_requested = slot.cancel_requested;
                t_accept = slot.t_accept;
            }

            const bool is_left = (idx == 0);
            std::string ev_state, ev_msg;
            uint32_t ev_seq = 0;
            {
                std::lock_guard<std::mutex> lk(path_event_mutex_);
                const ArmSide& a = arm(is_left);
                ev_state = a.path_event_state;
                ev_msg = a.path_event_message;
                ev_seq = a.path_event_sequence;
            }

            const PathProgress& prog = path_progress_[idx];
            const bool active = prog.active.load(std::memory_order_relaxed);
            const double prologue = prog.prologue.load(std::memory_order_relaxed);
            const double total = prog.total.load(std::memory_order_relaxed);
            const double done_t = prog.time.load(std::memory_order_relaxed);

            const double wall =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t_accept)
                    .count();

            // ── 收尾判定 ──
            if (ev_seq >= base && ev_state == "done")
            {
                auto result = std::make_shared<PathAction::Result>();
                result->success = true;
                result->state = "done";
                result->message = ev_msg.empty() ? std::string("已完成") : ev_msg;
                result->elapsed = wall;
                handle->succeed(result);
                std::lock_guard<std::mutex> lk(path_goal_mutex_);
                path_goal_slots_[idx].handle.reset();
                continue;
            }
            if (ev_seq >= base && ev_state == "cancelled")
            {
                auto result = std::make_shared<PathAction::Result>();
                result->success = false;
                result->state = cancel_requested ? "cancelled" : "aborted";
                result->message = ev_msg.empty()
                                      ? std::string(cancel_requested ? "已取消" : "被抢占/中止")
                                      : ev_msg;
                result->elapsed = wall;
                if (cancel_requested) handle->canceled(result);
                else handle->abort(result);
                std::lock_guard<std::mutex> lk(path_goal_mutex_);
                path_goal_slots_[idx].handle.reset();
                continue;
            }
            // 客户端发了取消但路径已经结束（cancelPath 里 !path_active 直接返回，
            // 不会产生 cancelled 事件）—— 这里兜住，避免 goal 永远挂着。
            if (cancel_requested && !active)
            {
                auto result = std::make_shared<PathAction::Result>();
                result->success = false;
                result->state = "cancelled";
                result->message = "已取消（路径已停止）";
                result->elapsed = wall;
                handle->canceled(result);
                std::lock_guard<std::mutex> lk(path_goal_mutex_);
                path_goal_slots_[idx].handle.reset();
                continue;
            }

            // ── 常规 feedback ──
            auto fb = std::make_shared<PathAction::Feedback>();
            fb->state = active ? "playing" : "queued";
            fb->elapsed = active ? (prologue + done_t) : 0.0;
            fb->total = active ? (prologue + total) : 0.0;
            fb->progress = (active && fb->total > 1e-6)
                               ? std::clamp(fb->elapsed / fb->total, 0.0, 1.0)
                               : 0.0;
            handle->publish_feedback(fb);
        }
    }

    void StateCompliance::publishPathPreview(
        bool is_left, const compliance_detail::PathPlan& plan,
        const std::string& frame_id)
    {
        if (!path_viz_pub_ || !node_ || !plan.valid()) return;

        const std::string arm_name = kArmName[is_left ? 0 : 1];
        const std::string ns = "compliance_plan_" + arm_name;
        const std::string frame = frame_id.empty() ? "base_link" : frame_id;
        const auto stamp = node_->now();

        visualization_msgs::msg::MarkerArray array;

        // 先清掉上一条（换路径后旧弧不会残留）
        visualization_msgs::msg::Marker clear;
        clear.header.frame_id = frame;
        clear.header.stamp = stamp;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        array.markers.push_back(clear);

        // 沿路径按时间采样：弧形与直线共用同一套 sample()，所以画出来的
        // 是控制器真正会走的几何（圆弧不会被压成脚点之间的弦）。
        const double duration = plan.duration();
        std::vector<Eigen::Vector3d> pts;
        if (duration > 1e-6)
        {
            const int n = std::clamp(
                static_cast<int>(duration / 0.02) + 1, 50, 3000);
            compliance_detail::PathSample sample;
            pts.reserve(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i)
            {
                plan.sample(duration * static_cast<double>(i) /
                                static_cast<double>(n - 1),
                            sample);
                // 角点停车会采到很多重合点，去掉（否则 RViz 会画花）
                if (!pts.empty() && (sample.position - pts.back()).norm() < 5e-4)
                    continue;
                pts.push_back(sample.position);
            }
        }
        if (pts.size() < 2) return;

        // 曲率由相邻三点外接圆反算：κ = 2·|a×b| / (|a||b||a+b|)
        const auto curvature_at = [&pts](std::size_t i) {
            if (i == 0 || i + 1 >= pts.size()) return 0.0;
            const Eigen::Vector3d a = pts[i] - pts[i - 1];
            const Eigen::Vector3d b = pts[i + 1] - pts[i];
            const double denom = a.norm() * b.norm() * (pts[i + 1] - pts[i - 1]).norm();
            if (denom < 1e-12) return 0.0;
            return 2.0 * a.cross(b).norm() / denom;
        };

        visualization_msgs::msg::Marker line;
        line.header.frame_id = frame;
        line.header.stamp = stamp;
        line.ns = ns;
        line.id = 1;
        line.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.pose.orientation.w = 1.0;
        line.scale.x = 0.004;
        line.points.reserve(pts.size());
        line.colors.reserve(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i)
        {
            geometry_msgs::msg::Point p;
            p.x = pts[i].x();
            p.y = pts[i].y();
            p.z = pts[i].z();
            line.points.push_back(p);

            // 曲率配色：直线蓝 → R=50 mm 满格红（与面板一致）
            const double t = std::clamp(curvature_at(i) / 20.0, 0.0, 1.0);
            std_msgs::msg::ColorRGBA c;
            c.r = static_cast<float>(0.13 + 0.87 * t);
            c.g = static_cast<float>(0.59 * (1.0 - 0.65 * t));
            c.b = static_cast<float>(0.95 * (1.0 - t));
            c.a = 0.85f;
            line.colors.push_back(c);
        }
        array.markers.push_back(line);

        // 圆弧半径标注（MoveC）
        const std::vector<compliance_detail::PathArcInfo> arc_list = plan.arcs();
        int label_id = 200;
        for (const auto& arc : arc_list)
        {
            visualization_msgs::msg::Marker label;
            label.header.frame_id = frame;
            label.header.stamp = stamp;
            label.ns = ns;
            label.id = label_id++;
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            label.action = visualization_msgs::msg::Marker::ADD;
            label.pose.position.x = arc.mid.x();
            label.pose.position.y = arc.mid.y();
            label.pose.position.z = arc.mid.z() + 0.035;
            label.pose.orientation.w = 1.0;
            label.scale.z = 0.022;
            label.color.r = 1.0f;
            label.color.g = 0.72f;
            label.color.b = 0.18f;
            label.color.a = 0.95f;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "R %.1f mm / %.0f deg",
                          arc.radius * 1000.0, arc.sweep * 180.0 / kPi);
            label.text = buf;
            array.markers.push_back(label);
        }

        // 起点绿 / 终点红
        const auto mark_end = [&](int id, const Eigen::Vector3d& p, float r,
                                  float g, float b) {
            visualization_msgs::msg::Marker dot;
            dot.header.frame_id = frame;
            dot.header.stamp = stamp;
            dot.ns = ns;
            dot.id = id;
            dot.type = visualization_msgs::msg::Marker::SPHERE;
            dot.action = visualization_msgs::msg::Marker::ADD;
            dot.pose.position.x = p.x();
            dot.pose.position.y = p.y();
            dot.pose.position.z = p.z();
            dot.pose.orientation.w = 1.0;
            dot.scale.x = dot.scale.y = dot.scale.z = 0.026;
            dot.color.r = r;
            dot.color.g = g;
            dot.color.b = b;
            dot.color.a = 0.9f;
            array.markers.push_back(dot);
        };
        mark_end(2, plan.start_position(), 0.2f, 0.85f, 0.3f);
        mark_end(3, plan.end_position(), 0.9f, 0.25f, 0.2f);

        path_viz_pub_->publish(array);

        RCLCPP_INFO(node_->get_logger(),
                    "COMPLIANCE path: %s preview published (%zu pts, %zu arcs)",
                    arm_name.c_str(), pts.size(), arc_list.size());
    }

    void StateCompliance::setupWaistChannel()
    {
        if (!node_) return;

        waist_target_sub_.reset();
        {
            std::lock_guard<std::mutex> lk(waist_mutex_);
            waist_position_valid_ = false;
            waist_target_valid_ = false;
            waist_command_valid_ = false;
        }
        waist_follow_engaged_ = false;
        arm_cond_badness_ = 0.0;
        cond_update_counter_ = 0;
        waist_azimuth_filt_ = 0.0;
        waist_azimuth_filt_valid_ = false;

        if (!waist_enabled_) return;

        // manual 模式的操作者设定值（绝对角）。follow_target 模式不使用它。
        waist_target_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
            waist_target_topic_, 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg)
            {
                if (!std::isfinite(msg->data))
                {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                         "COMPLIANCE waist: ignoring non-finite target %.3f",
                                         msg->data);
                    return;
                }
                std::lock_guard<std::mutex> lk(waist_mutex_);
                waist_target_ = msg->data;
                waist_target_valid_ = true;
            });

        RCLCPP_INFO(node_->get_logger(),
                    "COMPLIANCE waist: joint='%s' (index %d, in this controller) mode=%s "
                    "soft_limit=±%.3f rad rate=%.3f rad/s",
                    waist_joint_.c_str(), waist_index_, waist_mode_.c_str(),
                    waist_soft_limit_, waist_rate_);
    }

    double StateCompliance::waistYawMeasured() const
    {
        if (!waist_enabled_ || waist_index_ < 0) return 0.0;
        const auto& pos_if = ctrl_interfaces_.joint_position_state_interface_;
        if (static_cast<size_t>(waist_index_) >= pos_if.size()) return 0.0;
        const auto value = pos_if[static_cast<size_t>(waist_index_)].get().get_optional();
        return value.value_or(0.0);
    }

    void StateCompliance::setJointLayout(const std::vector<std::string>& controller_joint_names,
                                         size_t arm_offset, int waist_index)
    {
        controller_joint_names_ = controller_joint_names;
        arm_offset_ = arm_offset;
        waist_index_ = waist_index;
        waist_indices_.clear();
        if (waist_index >= 0 &&
            static_cast<size_t>(waist_index) < controller_joint_names_.size())
        {
            waist_indices_.push_back(waist_index);
        }
        if (node_)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE joint layout: arm_offset=%zu, waist_index=%d",
                        arm_offset_, waist_index_);
        }
    }

    void StateCompliance::setWaistJointLayout(const std::vector<int>& waist_indices,
                                              int yaw_index)
    {
        // 全身模式把 body_joint1..4 一起登记；setJointLayout() 的单关节登记
        // 只是兼容分体/旧调用，最终以这里的完整列表为准。
        waist_indices_.clear();
        for (const int index : waist_indices)
        {
            if (index < 0 ||
                static_cast<size_t>(index) >= controller_joint_names_.size())
            {
                continue;
            }
            if (std::find(waist_indices_.begin(), waist_indices_.end(), index) ==
                waist_indices_.end())
            {
                waist_indices_.push_back(index);
            }
        }
        std::sort(waist_indices_.begin(), waist_indices_.end());
        waist_index_ = yaw_index;
        if (waist_index_ < 0 && !waist_indices_.empty())
        {
            waist_index_ = waist_indices_.back();
        }

        if (node_)
        {
            std::string names;
            for (const int index : waist_indices_)
            {
                if (!names.empty()) names += ", ";
                names += controller_joint_names_[static_cast<size_t>(index)];
            }
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE waist layout: yaw_index=%d, QP joints=[%s]",
                        waist_index_, names.c_str());
        }
    }

    void StateCompliance::syncAuxJointPositions()
    {
        // 全身模型（WBC）里腰部/头部关节在手臂之前，FK/Jacobian 必须带上它们的
        // 实际值，否则手末端位姿会算错。分体模式（无腰部关节）这里是空操作。
        if (!kinematics_ || waist_indices_.empty()) return;
        std::vector<std::pair<std::string, double>> aux;
        aux.reserve(hold_positions_.size());
        for (size_t i = 0; i < hold_positions_.size(); ++i)
        {
            const bool is_arm = i >= arm_offset_ &&
                                i < arm_offset_ + arms_[0].joint_count + arms_[1].joint_count;
            if (is_arm) continue;
            if (i < controller_joint_names_.size() && std::isfinite(hold_positions_[i]))
            {
                aux.emplace_back(controller_joint_names_[i], hold_positions_[i]);
            }
        }
        kinematics_->setAuxJointPositions(aux);
    }

    double StateCompliance::waistTargetResidualAzimuth() const
    {
        // 目标在模型系里的方位角 = 世界方位角 − 腰角，正是“腰还要转多少”的残差。
        double sx = 0.0;
        double sy = 0.0;
        int count = 0;
        for (const auto& a : arms_)
        {
            if (!a.target_valid) continue;
            const double x = a.target.position.x();
            const double y = a.target.position.y();
            const double radius = std::hypot(x, y);
            if (radius < 1e-3) continue;  // 目标在腰轴上，方位角无意义
            sx += x / radius;
            sy += y / radius;
            ++count;
        }
        if (count == 0) return 0.0;
        return std::atan2(sy, sx);
    }

    void StateCompliance::updateArmConditioning()
    {
        // 用雅可比条件数监测奇异性。
        arm_cond_badness_ = 0.0;
        if (!kinematicsAvailable() || !waist_enabled_) return;

        const RobotState state = makeRobotState(/*measured=*/true);

        // 关节限位余量：两臂所有关节到最近限位的最小值 [rad]。
        // 门控用它判断“手臂已经快顶到限位，需要腰来分担”。
        arm_min_limit_margin_ = 1e9;
        for (int s = 0; s < 2; ++s)
        {
            const auto& q = (s == 0) ? state.leftArmJoints : state.rightArmJoints;
            const auto& lo = arms_[s].joint_lower;
            const auto& hi = arms_[s].joint_upper;
            const Eigen::Index n = std::min<Eigen::Index>(
                q.size(), std::min<Eigen::Index>(lo.size(), hi.size()));
            for (Eigen::Index i = 0; i < n; ++i)
            {
                if (!std::isfinite(lo(i)) || !std::isfinite(hi(i))) continue;
                const double margin = std::min(q(i) - lo(i), hi(i) - q(i));
                arm_min_limit_margin_ = std::min(arm_min_limit_margin_, margin);
            }
        }

        // 伸展比：肩（joint2 原点）→ 腕（joint6 原点）距离 / 最大伸展。
        // 两个 frame 都在 URDF 里；找不到时保持 0，不影响条件数主判据。
        arm_reach_ratio_ = 0.0;
        if (arm_max_reach_ > 1e-6)
        {
            const char* shoulder_frames[2] = {"left_link2", "right_link2"};
            const char* wrist_frames[2] = {"left_link6", "right_link6"};
            for (int s = 0; s < 2; ++s)
            {
                try
                {
                    const EndEffectorPose shoulder =
                        kinematics_->computeFramePose(state, shoulder_frames[s]);
                    const EndEffectorPose wrist =
                        kinematics_->computeFramePose(state, wrist_frames[s]);
                    const double reach =
                        (wrist.position - shoulder.position).norm();
                    arm_reach_ratio_ = std::max(arm_reach_ratio_, reach / arm_max_reach_);
                }
                catch (const std::exception&)
                {
                    // frame 不存在时忽略；条件数仍可独立工作。
                }
            }
        }

        double worst = 0.0;
        for (int s = 0; s < 2; ++s)
        {
            if (arms_[s].joint_count == 0) continue;
            Eigen::MatrixXd jacobian;
            try
            {
                jacobian = kinematics_->computeJacobian(state, kArmName[s]);
            }
            catch (const std::exception&)
            {
                continue;
            }
            if (jacobian.rows() != 6 || jacobian.cols() < 2 || !jacobian.allFinite()) continue;

            const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
            const auto& sigma = svd.singularValues();
            if (sigma.size() == 0) continue;
            const double sigma_max = sigma(0);
            if (!(sigma_max > 1e-9)) continue;
            const double sigma_min = std::max(sigma(sigma.size() - 1), 1e-6);
            worst = std::max(worst, sigma_max / sigma_min);
        }
        arm_cond_badness_ = worst;
    }

    void StateCompliance::updateWaistQpGate()
    {
        if (node_ && waist_qp_requested_)
        {
            // 1 Hz 诊断（DEBUG 级别）：门控到底有没有开、三个判据离阈值多远。
            // 默认 INFO 级别不输出，调参时用 --ros-args --log-level DEBUG 打开。
            static rclcpp::Clock kGateClock(RCL_STEADY_TIME);
            RCLCPP_DEBUG_THROTTLE(
                node_->get_logger(), kGateClock, 1000,
                "COMPLIANCE waist gate: mode=%s enabled=%d active=%d "
                "cond=%.1f/%.1f margin=%.3f/%.3f reach=%.3f/%.3f",
                waist_mode_.c_str(), static_cast<int>(waist_enabled_),
                static_cast<int>(waist_qp_active_), arm_cond_badness_,
                waist_cond_max_, arm_min_limit_margin_,
                waist_gate_joint_margin_, arm_reach_ratio_,
                waist_gate_reach_ratio_);
        }
        if (!waist_enabled_ || !waist_qp_requested_)
        {
            waist_qp_active_ = false;
            return;
        }
        if (waist_mode_ == "qp_always")
        {
            waist_qp_active_ = true;
            return;
        }

        const bool cond_bad =
            waist_cond_max_ > 0.0 && arm_cond_badness_ > waist_cond_max_;
        const bool limit_near = waist_gate_joint_margin_ > 0.0 &&
            arm_min_limit_margin_ < waist_gate_joint_margin_;
        const bool reach_near = waist_gate_reach_ratio_ > 0.0 &&
            arm_reach_ratio_ > waist_gate_reach_ratio_;
        const bool need_help = cond_bad || limit_near || reach_near;

        if (!waist_qp_active_)
        {
            if (need_help)
            {
                waist_qp_active_ = true;
                waist_qp_gate_cond_ = cond_bad;
                waist_qp_gate_limit_ = limit_near;
                waist_qp_gate_reach_ = reach_near;
                if (node_)
                {
                    RCLCPP_INFO(node_->get_logger(),
                                "COMPLIANCE waist QP gate: ENGAGE (cond=%.1f/%.1f, "
                                "joint_margin=%.3f rad/%.3f, reach=%.2f/%.2f); "
                                "body_joint1-3 join the joint QP",
                                arm_cond_badness_, waist_cond_max_,
                                arm_min_limit_margin_, waist_gate_joint_margin_,
                                arm_reach_ratio_, waist_gate_reach_ratio_);
                }
            }
            return;
        }

        // 滞回释放：条件数回落到 80%、限位余量回到 1.5 倍、伸展比回到 95%。
        const bool release_cond = waist_cond_max_ <= 0.0 ||
            arm_cond_badness_ < 0.8 * waist_cond_max_;
        const bool release_limit = waist_gate_joint_margin_ <= 0.0 ||
            arm_min_limit_margin_ > 1.5 * waist_gate_joint_margin_;
        const bool release_reach = waist_gate_reach_ratio_ <= 0.0 ||
            arm_reach_ratio_ < 0.95 * waist_gate_reach_ratio_;
        if (release_cond && release_limit && release_reach)
        {
            waist_qp_active_ = false;
            waist_qp_gate_cond_ = false;
            waist_qp_gate_limit_ = false;
            waist_qp_gate_reach_ = false;
            if (node_)
            {
                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE waist QP gate: RELEASE (cond=%.1f, "
                            "joint_margin=%.3f rad, reach=%.2f); hold waist joints",
                            arm_cond_badness_, arm_min_limit_margin_, arm_reach_ratio_);
            }
        }
        else
        {
            waist_qp_gate_cond_ = cond_bad;
            waist_qp_gate_limit_ = limit_near;
            waist_qp_gate_reach_ = reach_near;
        }
    }

    void StateCompliance::updateWaistFeedforward(double dt)
    {
        waist_ff_valid_ = false;
        waist_ff_[0].setZero();
        waist_ff_[1].setZero();
        if (!waist_ff_enabled_ || !kinematics_ || waist_indices_.empty()) return;

        // 控制器没声明 velocity 状态接口时，前馈永远算不出来 —— 必须打日志，
        // 否则“打开了但静默无效”，会把普通实验差异误当成前馈效果。
        const auto& vel_if_probe = ctrl_interfaces_.joint_velocity_state_interface_;
        if (vel_if_probe.empty())
        {
            static rclcpp::Clock kFfClock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(
                node_ ? node_->get_logger() : rclcpp::get_logger("compliance"),
                kFfClock, 5000,
                "COMPLIANCE waist ff: 控制器未声明 velocity 状态接口，前馈不生效"
                "（在该控制器 YAML 的 state_interfaces 里加上 velocity）");
            return;
        }

        // 实测腰速：速度状态接口缺失时不补（宁可不补，不能补错）。
        const auto n = static_cast<Eigen::Index>(waist_indices_.size());
        Eigen::VectorXd qdot_w(n);
        const auto& vel_if = ctrl_interfaces_.joint_velocity_state_interface_;
        for (Eigen::Index k = 0; k < n; ++k)
        {
            const int index = waist_indices_[static_cast<size_t>(k)];
            if (index < 0 || static_cast<size_t>(index) >= vel_if.size()) return;
            const double v = vel_if[static_cast<size_t>(index)].get().get_value();
            qdot_w(k) = std::isfinite(v) ? v : 0.0;
        }

        // 量化台阶平滑：速度反馈是 int16(rmp)，关节侧 LSB ≈0.0018 rad/s。
        // 0.7 m 力臂下就是 1.3 mm/s 的末端速度噪声 → 残差 ≈0.3 mm，必须先滤。
        if (waist_ff_tau_ > 1e-4 && dt > 1e-6)
        {
            if (waist_ff_vel_filt_.size() != qdot_w.size())
                waist_ff_vel_filt_ = qdot_w;
            else
                waist_ff_vel_filt_ += (dt / (waist_ff_tau_ + dt)) *
                                      (qdot_w - waist_ff_vel_filt_);
            qdot_w = waist_ff_vel_filt_;
        }
        else
        {
            waist_ff_vel_filt_.resize(0);
        }

        // 量纲自检：腰自己的速度盒是 waist_lift_rate_，换算到关节侧后
        // 实测值不可能远超它（真机上曾出现过 57 倍的 deg/s 被当成 rad/s →
        // 指令指数发散）。注意接口原始值是电机侧 rad/s（含 int16 量化台阶），
        // 必须先乘 waist_ff_vel_scale_ 再与关节侧门限比较，否则量化噪声
        // (约 0.15~0.7 电机 rad/s) 会被误判超限，导致前馈每个周期都被丢弃。
        {
            const double plausible =
                5.0 * std::max(0.02, std::abs(waist_lift_rate_));
            const double raw_peak = qdot_w.cwiseAbs().maxCoeff();
            const double joint_peak =
                raw_peak * std::abs(waist_ff_vel_scale_);
            if (!std::isfinite(raw_peak) || joint_peak > plausible)
            {
                static rclcpp::Clock kScaleClock(RCL_STEADY_TIME);
                RCLCPP_ERROR_THROTTLE(
                    node_ ? node_->get_logger() : rclcpp::get_logger("compliance"),
                    kScaleClock, 2000,
                    "COMPLIANCE waist ff: 腰速接口值 %.4f（换算后 %.4f）"
                    "超出合理范围（上限 %.4f rad/s）—— 量纲/标度不对，"
                    "本周期不补偿。用 compliance_waist_ff_vel_scale 修正"
                    "（当前 %.6f）",
                    raw_peak, joint_peak, plausible, waist_ff_vel_scale_);
                return;
            }
        }

        // 标度换算：接口是电机侧 rad/s，÷减速比 161 才是关节 rad/s
        // （实测等效 150~162，均值 157）。
        qdot_w *= waist_ff_vel_scale_;

        std::vector<std::string> waist_names;
        waist_names.reserve(waist_indices_.size());        for (const int index : waist_indices_)
        {
            if (index < 0 || static_cast<size_t>(index) >= controller_joint_names_.size())
                return;
            waist_names.push_back(controller_joint_names_[static_cast<size_t>(index)]);
        }

        const RobotState state = makeRobotState(/*measured=*/true);
        bool any = false;
        for (int s = 0; s < 2; ++s)
        {
            if (arms_[s].joint_count == 0) continue;
            try
            {
                const Eigen::MatrixXd jac =
                    kinematics_->computeAuxJacobian(state, kArmName[s], waist_names);
                if (jac.rows() == 6 && jac.cols() == qdot_w.size())
                {
                    Eigen::Matrix<double, 6, 1> ff = jac * qdot_w;
                    // 硬幅值上限：腰贡献的末端速度远小于这个量级，超了就是
                    // 算错了。夹住并告警，总比让手臂跟着发散安全。
                    const double magnitude = ff.head<3>().norm();
                    if (waist_ff_max_ > 0.0 && magnitude > waist_ff_max_)
                    {
                        ff *= waist_ff_max_ / magnitude;
                        static rclcpp::Clock kClampClock(RCL_STEADY_TIME);
                        RCLCPP_WARN_THROTTLE(
                            node_ ? node_->get_logger() : rclcpp::get_logger("compliance"),
                            kClampClock, 2000,
                            "COMPLIANCE waist ff: 补偿量 %.1f mm/s 超过上限 %.1f mm/s，"
                            "已夹幅（检查速度接口标度）",
                            magnitude * 1000.0, waist_ff_max_ * 1000.0);
                    }
                    waist_ff_[s] = ff;
                    any = true;
                }
            }
            catch (const std::exception&)
            {
                waist_ff_[s].setZero();
            }
        }
        waist_ff_valid_ = any;
    }

    void StateCompliance::runWaistChannel(const rclcpp::Time& /*time*/, double dt)
    {
        // 腰部是同一个控制器自己的关节：直接写 hold_positions_，由统一的
        // 指令下发路径输出，不需要任何跨控制器话题。
        if (!waist_enabled_ || waist_index_ < 0 ||
            static_cast<size_t>(waist_index_) >= hold_positions_.size())
        {
            return;
        }

        const double measured = waistYawMeasured();
        {
            std::lock_guard<std::mutex> lk(waist_mutex_);
            waist_position_ = measured;
            waist_position_valid_ = true;
        }

        if (!waist_command_valid_)
        {
            waist_command_ = measured;   // 从当前位置起步，不跳变
            waist_command_valid_ = true;
        }

        // 两种 yaw 指令共用速率上限。
        const bool yaw_follow = (waist_mode_ == "follow_target") ||
                                (waist_mode_ == "qp_gated" && !waist_qp_active_);
        double rate_cmd = 0.0;
        if (yaw_follow)
        {
            double azimuth = waistTargetResidualAzimuth();
            if (waist_filter_tau_ > 0.0 && dt > 1e-6)
            {
                const double alpha = dt / (waist_filter_tau_ + dt);
                if (!waist_azimuth_filt_valid_)
                {
                    waist_azimuth_filt_ = azimuth;
                    waist_azimuth_filt_valid_ = true;
                }
                else
                {
                    waist_azimuth_filt_ += alpha * (azimuth - waist_azimuth_filt_);
                }
                azimuth = waist_azimuth_filt_;
            }
            const bool conditioning_bad =
                waist_cond_max_ > 0.0 && arm_cond_badness_ > waist_cond_max_;
            // 病态时门限收紧一半 → 更早让腰分担方位量。
            const double comfort = conditioning_bad ? 0.5 * waist_comfort_ : waist_comfort_;
            constexpr double kRadToDeg = 57.29577951308232;

            if (!waist_follow_engaged_)
            {
                if (std::abs(azimuth) > comfort)
                {
                    waist_follow_engaged_ = true;
                    if (node_)
                    {
                        RCLCPP_INFO(node_->get_logger(),
                                    "COMPLIANCE waist: engage (az=%.1f deg, comfort=%.1f deg, "
                                    "arm cond=%.1f / limit %.1f)",
                                    azimuth * kRadToDeg, comfort * kRadToDeg,
                                    arm_cond_badness_, waist_cond_max_);
                    }
                }
            }
            else
            {
                const bool still_bad_cond =
                    waist_cond_max_ > 0.0 && arm_cond_badness_ > 0.8 * waist_cond_max_;
                if (std::abs(azimuth) < 0.5 * comfort && !still_bad_cond)
                {
                    waist_follow_engaged_ = false;
                    if (node_)
                    {
                        RCLCPP_INFO(node_->get_logger(),
                                    "COMPLIANCE waist: release (az=%.1f deg, arm cond=%.1f)",
                                    azimuth * kRadToDeg, arm_cond_badness_);
                    }
                }
            }

            if (waist_follow_engaged_ && std::abs(azimuth) > waist_deadband_)
            {
                rate_cmd = waist_gain_ * azimuth;   // [1/s] × rad = rad/s
            }
            else if (waist_follow_engaged_ && conditioning_bad && node_)
            {
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                                     "COMPLIANCE waist: arm ill-conditioned (cond=%.1f) but the "
                                     "target azimuth is centered (%.1f deg) — waist yaw cannot help; "
                                     "move the target instead",
                                     arm_cond_badness_, azimuth * kRadToDeg);
            }
        }
        else if (waist_mode_ == "manual")
        {
            double target = measured;
            {
                std::lock_guard<std::mutex> lk(waist_mutex_);
                if (waist_target_valid_) target = waist_target_;
            }
            if (waist_soft_limit_ > 0.0)
            {
                target = std::clamp(target, -waist_soft_limit_, waist_soft_limit_);
            }
            rate_cmd = waist_gain_ * (target - measured);
        }
        else
        {
            return;   // off / qp_always：yaw 不在这里动
        }

        // 速率限幅 + 软限位，然后写入本控制器的关节指令缓冲。
        rate_cmd = std::clamp(rate_cmd, -waist_rate_, waist_rate_);
        double next = waist_command_ + rate_cmd * std::clamp(dt, 0.0, 0.1);
        if (waist_soft_limit_ > 0.0)
        {
            next = std::clamp(next, -waist_soft_limit_, waist_soft_limit_);
        }
        if (!std::isfinite(next)) return;

        waist_command_ = next;
        hold_positions_[static_cast<size_t>(waist_index_)] = next;
    }

    void StateCompliance::enter()
    {
        updateParam();
        safety_fault_ = false;
        // 新会话重新采样碰撞距离/梯度（旧会话的约束不许带进来）。
        collision_distance_valid_ = false;
        collision_constraints_.clear();
        collision_eval_positions_.clear();
        collision_eval_distances_.clear();
        collision_active_rows_ = 0;

        // 先重置，再保存新目标，避免目标被清空。
        surface_frame_ready_.fill(false);
        for (auto& a : arms_)
        {
            a.resetControlState();
            a.workspace_axis_active.fill(false);
            // 行程/参考必须随会话一起清空：否则重新进入 COMPLIANCE 时会沿用
            // 上一次的行程，力控轴可能"一进来就已顶到软限位"而无法调整。
            a.workspace_rot_travel.setZero();
            a.workspace_rot_prev_valid = false;
            a.force_disp_pinned.fill(false);
        }
        {
            // 清掉订阅线程可能刚写入的待回放路径（会话边界不留任何残留动作）。
            std::lock_guard<std::mutex> lk(path_mutex_);
            for (auto& a : arms_) a.pending_path_valid = false;
        }

        const size_t nj = ctrl_interfaces_.joint_position_state_interface_.size();
        hold_positions_.resize(nj);
        for (size_t i = 0; i < nj; ++i)
        {
            const double measured = ctrl_interfaces_.joint_position_state_interface_[i]
                                        .get().get_optional().value_or(0.0);
            hold_positions_[i] = ctrl_interfaces_.last_sent_joint_positions_.size() > i
                ? ctrl_interfaces_.last_sent_joint_positions_[i] : measured;
        }

        // 把腰部/头部等非手臂关节的当前指令值喂给模型（全身模型必须），
        // 否则入口 FK 会把手臂位姿算错。
        syncAuxJointPositions();

        // 用上次关节指令的 FK 初始化目标。
        if (kinematicsAvailable())
        {
            const RobotState state = makeRobotState(/*measured=*/false);
            for (int s = 0; s < 2; ++s)
            {
                if (arms_[s].joint_count > 0)
                {
                    const EndEffectorPose initial_pose =
                        kinematics_->computeSingleEndEffectorPose(state, kArmName[s]);
                    arms_[s].cmd_pose = initial_pose;
                    arms_[s].target = initial_pose;
                    arms_[s].target_valid = true;
                }
            }
        }

        // Calibration belongs to the FT pipeline. Preserve a completed tare or
        // an in-flight request when entering COMPLIANCE from another mode.
        zero_cal_enabled_ = true;

        if (kinematics_)
        {
            kinematics_->getJointLimits("left",  arms_[0].joint_lower, arms_[0].joint_upper);
            kinematics_->getJointLimits("right", arms_[1].joint_lower, arms_[1].joint_upper);
        }

        {
            std::lock_guard<std::mutex> lk(align_cmd_mutex_);
            align_cmd_stream_ = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
            align_cmd_stream_valid_ = {{false, false}};
        }
        setupTeleopSubscriptions();
        setupWaistChannel();

        if (node_ && !waistQpRequested())
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE: per-arm %s solve (waist QP not requested: mode=%s, "
                        "arm_offset=%zu, waist_index=%d). Whole-body controllers with waist "
                        "joints use the joint QP.",
                        hybrid_inverse_method_.c_str(), waist_mode_.c_str(),
                        arm_offset_, waist_index_);
        }

        // DLS 只在求解后限制关节速度和位置。
        if (node_ && hybrid_inverse_method_ != "QP")
        {
            RCLCPP_WARN(node_->get_logger(),
                        "COMPLIANCE: inverse method %s solves WITHOUT the velocity box — "
                        "joint-limit soft deceleration and wrist coupling "
                        "(compliance_wrist_coupling_max=%.4f rad) are not enforced in the solve; "
                        "only the post-hoc clamp/L1 projection apply, which distorts the Cartesian "
                        "direction near limits. Use QP unless you are comparing solvers.",
                        hybrid_inverse_method_.c_str(), wrist_coupling_max_);
        }

        if (node_ && hybrid_force_contact_eps_ > 0.0)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE: force contact gate ON — eps=%.3f (release %.3f), "
                        "approach_vel=%.4f m/s. The force-axis integral is held at 0 and the "
                        "axis approaches at approach_vel until |F| exceeds eps.",
                        hybrid_force_contact_eps_, 0.6 * hybrid_force_contact_eps_,
                        hybrid_force_approach_vel_);
        }

        if (waistQpRequested() && node_)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE: waist joint QP enabled — mode=%s, %zu joint(s) join both arms.",
                        waist_mode_.c_str(), waist_indices_.size());
            for (const int index : waist_indices_)
            {
                const std::string& waist_name =
                    controller_joint_names_[static_cast<size_t>(index)];
                const bool is_yaw = (index == waist_index_);
                double lo = -1e9, hi = 1e9, urdf_vmax = 0.0;
                kinematics_->getJointLimits(waist_name, lo, hi);
                if (is_yaw && waist_soft_limit_ > 0.0)
                {
                    lo = std::max(lo, -waist_soft_limit_);
                    hi = std::min(hi, waist_soft_limit_);
                }
                else if (!is_yaw && waist_lift_limit_margin_ > 0.0)
                {
                    lo += waist_lift_limit_margin_;
                    hi -= waist_lift_limit_margin_;
                }
                double rate = std::abs(is_yaw ? waist_rate_ : waist_lift_rate_);
                if (kinematics_->getJointVelocityLimit(waist_name, urdf_vmax))
                    rate = std::min(rate, urdf_vmax);

                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE:   waist '%s'%s box [%.3f, %.3f] rad, "
                            "rate <= %.3f rad/s, weight=%.2f",
                            waist_name.c_str(), is_yaw ? " (yaw)" : "",
                            lo, hi, rate,
                            is_yaw ? qp_waist_weight_ : qp_waist_lift_weight_);
            }
            if (inverse_method_config_ != "QP")
            {
                RCLCPP_WARN(node_->get_logger(),
                            "compliance_hybrid_inverse_method=%s ignored: with waist joints in "
                            "the joint QP the solve is always QP (per-axis limits are enforced "
                            "in the box).",
                            inverse_method_config_.c_str());
            }
        }

        if (node_)
        {
            // build 时间戳随每次编译自动更新：入口一眼核对机器人上跑的是
            // 否为最新二进制（此前多次误测旧 .so，结论全部作废）。
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE (first-order hybrid): entered. "
                        "build=%s %s. "
                        "sel L=[%.0f %.0f %.0f %.0f %.0f %.0f] "
                        "R=[%.0f %.0f %.0f %.0f %.0f %.0f], "
                        "Fd L=[%.1f %.1f %.1f] R=[%.1f %.1f %.1f] N, zero_cal=%.1f s, "
                        "kin=%s (L=%zu R=%zu), ik=%s dls_lambda=%.3f qp_lambda=%.3f "
                        "joint_vmax=%.3f margin=%.3f joint_avoid=%.3f wrist_limit=%.4f "
                        "lin_weight=%.2f "
                        "pos_ramp=%.3f jerk_tau=%.3f vel_damping=%.3f "
                        "force_vel_damping=%.3f",
                        __DATE__, __TIME__,
                        task_selection_[0][0], task_selection_[0][1], task_selection_[0][2],
                        task_selection_[0][3], task_selection_[0][4], task_selection_[0][5],
                        task_selection_[1][0], task_selection_[1][1], task_selection_[1][2],
                        task_selection_[1][3], task_selection_[1][4], task_selection_[1][5],
                        force_setpoint_[0][0], force_setpoint_[0][1], force_setpoint_[0][2],
                        force_setpoint_[1][0], force_setpoint_[1][1], force_setpoint_[1][2],
                        zero_cal_duration_,
                        kinematicsAvailable() ? "ok" : "MISSING",
                        arms_[0].joint_count, arms_[1].joint_count,
                        hybrid_inverse_method_.c_str(), hybrid_dls_lambda_, hybrid_qp_lambda_,
                        hybrid_joint_vmax_, hybrid_joint_limit_margin_,
                        hybrid_joint_limit_avoidance_gain_, wrist_coupling_max_,
                        hybrid_lin_task_weight_,
                        hybrid_pos_accel_ramp_, hybrid_pos_jerk_tau_, hybrid_pos_vel_damping_,
                        hybrid_force_vel_damping_);

            for (int s = 0; s < 2; ++s)
            {
                if (arms_[s].dyn_param.size() < 4 || arms_[s].dyn_param[0] < 1e-6)
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "COMPLIANCE: %s tool gravity compensation NOT configured "
                                "(left_dyn_param/right_dyn_param). Zero-cal absorbs gravity at the "
                                "current pose only — expect force errors when the arm moves.",
                                kArmName[s]);
                }
            }

            if (collision_.ready())
            {
                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE: self-collision %s — %zu pairs, safe=%.3f m, "
                            "activate=%.3f m, approach<=%.3f m/s, check=%.0f Hz; "
                            "below %.4f m latches the session to HOLD.",
                            collision_avoid_enabled_ ? "avoidance ON" : "avoidance OFF",
                            collision_.pairCount(), collision_safe_distance_,
                            collision_activate_distance_, collision_approach_vel_,
                            collision_check_period_ > 0.0 ? 1.0 / collision_check_period_ : 0.0,
                            collision_threshold_);
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(),
                            "COMPLIANCE: no self-collision model injected — collision "
                            "avoidance and the %.4f m stop guard are INACTIVE.",
                            collision_threshold_);
            }
        }
    }

    void StateCompliance::exit()
    {
        for (auto& a : arms_) a.resetComplianceIo();
        force_status_pub_.reset();
        // 轨迹服务与 Action 与话题同生命周期：退出 COMPLIANCE 后调用方应当看到
        // “服务/action 不存在”，而不是把请求发进一个没人规划的空壳。
        set_path_settings_service_.reset();
        if (path_feedback_timer_)
        {
            path_feedback_timer_->cancel();
            path_feedback_timer_.reset();
        }
        path_action_server_.reset();
        {
            std::lock_guard<std::mutex> lk(path_goal_mutex_);
            for (auto& s : path_goal_slots_)
            {
                if (s.handle && s.handle->is_active())
                {
                    auto result = std::make_shared<PathAction::Result>();
                    result->success = false;
                    result->state = "aborted";
                    result->message = "退出 COMPLIANCE 状态";
                    result->elapsed = 0.0;
                    s.handle->abort(result);
                }
                s.handle.reset();
            }
        }
        for (auto& p : path_progress_) p.active.store(false, std::memory_order_relaxed);
        for (auto& c : path_cancel_requested_) c.store(false, std::memory_order_relaxed);

        // 腰部：直接写的是本控制器的关节指令，退出后由 HOLD 状态接管（保持当前角），
        // 不需要额外“停车”报文；这里只把会话状态清空。
        if (waist_enabled_ && node_)
        {
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE waist: released at %.4f rad (HOLD holds it)", waist_command_);
        }
        waist_target_sub_.reset();
        {
            std::lock_guard<std::mutex> lk(waist_mutex_);
            waist_position_valid_ = false;
            waist_target_valid_ = false;
        }
        waist_command_valid_ = false;
        waist_follow_engaged_ = false;
        waist_azimuth_filt_valid_ = false;
    }

    void StateCompliance::updateZeroCalibration(
        const WrenchSnapshot& snapshot, const rclcpp::Time& time,
        const rclcpp::Duration& period)
    {
        if (!node_) return;
        const double dt = period.seconds();
        const auto& net = snapshot.net;
        const auto& ft_active = snapshot.active;

        if (zero_cal_requested_.exchange(false, std::memory_order_acq_rel))
        {
            for (auto& a : arms_)
            {
                a.zero_cal_sum.fill(0.0);
                a.zero_cal_samples = 0;
                a.force_integral.setZero();
                a.resetSurfaceAlignmentState();
                a.wrench_filt.setZero();
                a.v_des_filt.setZero();
            }
            zero_cal_enabled_ = true;
            zero_cal_pending_ = true;
            zero_cal_running_ = false;
            zero_cal_done_.fill(false);
            zero_cal_start_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
            measured_joint_vel_max_ = 0.0;
            q_meas_prev_all_.resize(0);
            if (node_)
            {
                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE wrench zero requested; keep arms still and unloaded");
            }
        }

        // ── Measured joint velocity (for zero-cal stillness) ──
        {
            const auto& pos_if = ctrl_interfaces_.joint_position_state_interface_;
            const size_t npos = pos_if.size();
            if (npos > 0 && q_meas_prev_all_.size() == static_cast<Eigen::Index>(npos) && dt > 1e-6)
            {
                double vmax = 0.0;
                for (size_t i = 0; i < npos; ++i)
                {
                    const double q = pos_if[i].get().get_optional().value_or(0.0);
                    vmax = std::max(vmax, std::abs(
                        q - q_meas_prev_all_(static_cast<Eigen::Index>(i))) / dt);
                    q_meas_prev_all_(static_cast<Eigen::Index>(i)) = q;
                }
                measured_joint_vel_max_ = 0.5 * vmax + 0.5 * measured_joint_vel_max_;
            }
            else if (npos > 0)
            {
                q_meas_prev_all_.resize(static_cast<Eigen::Index>(npos));
                for (size_t i = 0; i < npos; ++i)
                    q_meas_prev_all_(static_cast<Eigen::Index>(i)) =
                        pos_if[i].get().get_optional().value_or(0.0);
                measured_joint_vel_max_ = 0.0;
            }
        }

        // 零力校准期间仍允许位控遥操作；按侧判断是否还有未标定的在线 FT。
        const auto uncalibrated_active = [&]() {
            return (ft_active[0] && !zero_cal_done_[0]) ||
                   (ft_active[1] && !zero_cal_done_[1]);
        };
        if (zero_cal_enabled_ && !zero_cal_pending_ && !zero_cal_running_ &&
            uncalibrated_active())
        {
            for (int s = 0; s < 2; ++s)
            {
                if (!ft_active[s] || zero_cal_done_[s]) continue;
                arms_[s].zero_cal_sum.fill(0.0);
                arms_[s].zero_cal_samples = 0;
            }
            zero_cal_pending_ = true;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "COMPLIANCE: FT available but zero-cal not completed — "
                                 "restarting zero-cal, keep arm still");
        }
        if (zero_cal_pending_ && uncalibrated_active())
        {
            zero_cal_pending_ = false;
            zero_cal_running_ = true;
            zero_cal_start_   = time;
            RCLCPP_INFO(node_->get_logger(),
                        "COMPLIANCE zero_cal started (%.2f s). Keep arm still.", zero_cal_duration_);
        }
        if (zero_cal_pending_ && !uncalibrated_active())
        {
            if (zero_cal_start_.nanoseconds() == 0)
                zero_cal_start_ = time;
            else if ((time - zero_cal_start_).seconds() > 2.0)
            {
                zero_cal_pending_ = false;
                // NOT zero_cal_done_: no calibration was performed; it will be
                // re-armed automatically above once FT becomes available.
                RCLCPP_WARN(node_->get_logger(),
                            "COMPLIANCE: no uncalibrated FT within 2 s — calibration waiting; "
                            "zero-cal starts automatically once FT is available.");
            }
        }
        if (zero_cal_running_)
        {
            const double elapsed = (time - zero_cal_start_).seconds();
            if (elapsed >= zero_cal_settle_ &&
                measured_joint_vel_max_ < zero_cal_still_vel_)
            {
                for (int s = 0; s < 2; ++s)
                {
                    if (!ft_active[s] || zero_cal_done_[s]) continue;
                    for (int i = 0; i < 6; ++i)
                        arms_[s].zero_cal_sum[i] += net[s][i];
                    ++arms_[s].zero_cal_samples;
                }
            }
            if (elapsed >= zero_cal_duration_)
            {
                bool active_side_needs_samples = false;
                for (int s = 0; s < 2; ++s)
                    active_side_needs_samples |=
                        ft_active[s] && !zero_cal_done_[s] &&
                        arms_[s].zero_cal_samples < 10;
                if (active_side_needs_samples && elapsed < 3.0 * zero_cal_duration_)
                {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                         "COMPLIANCE zero_cal: too few still samples (L=%ld R=%ld) — extending...",
                                         arms_[0].zero_cal_samples, arms_[1].zero_cal_samples);
                }
                else
                {
                    bool any_failed = false;
                    bool any_calibrated = false;
                    for (int s = 0; s < 2; ++s)
                    {
                        if (zero_cal_done_[s]) continue;
                        if (arms_[s].zero_cal_samples <= 0)
                        {
                            // Sensor present but no still samples: calibration
                            // failed — keep force axes OFF (no untared data in control).
                            if (ft_active[s])
                            {
                                any_failed = true;
                                RCLCPP_ERROR(node_->get_logger(),
                                             "COMPLIANCE zero_cal FAILED on %s: no still samples "
                                             "(arm moving or too noisy) — force axes stay inactive; retrying",
                                             kArmName[s]);
                            }
                            continue;
                        }
                        const auto old_bias = arms_[s].wrench_bias;
                        for (int i = 0; i < 6; ++i)
                            arms_[s].wrench_bias[i] = arms_[s].zero_cal_sum[i] /
                                static_cast<double>(arms_[s].zero_cal_samples);
                        const auto& bias = arms_[s].wrench_bias;
                        RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE tare updated %s: time=%.9f samples=%ld "
                            "old_bias=[%.6f %.6f %.6f %.6f %.6f %.6f] "
                            "new_bias=[%.6f %.6f %.6f %.6f %.6f %.6f]",
                            kArmName[s], time.seconds(), arms_[s].zero_cal_samples,
                            old_bias[0], old_bias[1], old_bias[2], old_bias[3], old_bias[4], old_bias[5],
                            bias[0], bias[1], bias[2], bias[3], bias[4], bias[5]);
                        zero_cal_done_[s] = true;
                        any_calibrated = true;
                    }
                    zero_cal_running_ = false;
                    if (any_failed)
                    {
                        RCLCPP_WARN(node_->get_logger(),
                                    "COMPLIANCE zero_cal incomplete — will retry automatically");
                    }
                    else if (any_calibrated)
                    {
                        RCLCPP_INFO(node_->get_logger(),
                                    "COMPLIANCE zero_cal done (%ld samples). "
                                    "Bias L=[%.3f %.3f %.3f] R=[%.3f %.3f %.3f] N.",
                                    arms_[0].zero_cal_samples,
                                    arms_[0].wrench_bias[0], arms_[0].wrench_bias[1], arms_[0].wrench_bias[2],
                                    arms_[1].wrench_bias[0], arms_[1].wrench_bias[1], arms_[1].wrench_bias[2]);
                    }
                }
            }
        }
    }

    bool StateCompliance::stopForWorkspaceViolation(const std::string& reason)
    {
        return stopForSafetyViolation("COMPLIANCE workspace protection", reason);
    }

    bool StateCompliance::stopForSafetyViolation(const std::string& category,
                                                 const std::string& reason)
    {
        safety_fault_ = true;
        // HOLD inherits last_sent_joint_positions_. Capture measured positions now,
        // before either arm can emit another hybrid-control command.
        const size_t count = std::min({hold_positions_.size(),
            ctrl_interfaces_.joint_position_state_interface_.size(),
            ctrl_interfaces_.joint_position_command_interface_.size(),
            ctrl_interfaces_.last_sent_joint_positions_.size()});
        for (size_t i = 0; i < count; ++i)
        {
            const auto measured = ctrl_interfaces_.joint_position_state_interface_[i].get().get_optional();
            const double q = measured.value_or(ctrl_interfaces_.last_sent_joint_positions_[i]);
            if (!std::isfinite(q)) continue;  // Keep the last command when feedback is invalid.
            hold_positions_[i] = q;
            ctrl_interfaces_.setJointPositionCommand(i, q);
        }
        for (auto& velocity : ctrl_interfaces_.joint_velocity_command_interface_)
            std::ignore = velocity.get().set_value(0.0);
        for (auto& a : arms_)
        {
            a.pos_integral.setZero();
            a.force_integral.setZero();
            a.v_des_filt.setZero();
            a.qdot_prev.setZero();
        }
        if (node_) RCLCPP_ERROR(node_->get_logger(),
            "%s -> HOLD: %s. Holding measured joint positions; manual re-entry required.",
            category.c_str(), reason.c_str());
        return false;
    }

    bool StateCompliance::checkAndHandleSelfCollision()
    {
        if (!collision_guard_enabled_ && !collision_avoid_enabled_) return false;
        if (!collision_.ready())
        {
            stopForWorkspaceViolation(
                "collision protection enabled but collision model unavailable");
            return true;
        }
        if (!collision_guard_enabled_) return false;

        // 用本状态自己算的距离（同一套 collisionLinkPairs、指令构型、50 Hz 刷新）。
        if (!collision_distance_valid_ ||
            collision_min_distance_ > collision_threshold_)
        {
            return false;
        }

        std::ostringstream reason;
        reason << "self-collision within the minimum distance (threshold="
               << collision_threshold_ << " m, measured=" << collision_min_distance_
               << " m) while commanding a compliance move";
        stopForSafetyViolation("COMPLIANCE self-collision protection", reason.str());
        return true;
    }

    bool StateCompliance::isFreeDragMode(int side) const
    {
        if (!free_drag_unlimited_) return false;
        const auto index = static_cast<size_t>(side == 0 ? 0 : 1);
        const auto& selection = task_selection_[index];
        const auto& setpoint = force_setpoint_[index];
        if (selection.size() < 6) return false;
        for (size_t i = 0; i < 6; ++i)
        {
            if (selection[i] < 0.5) return false;
            if (i < setpoint.size() && std::abs(setpoint[i]) > 1e-6) return false;
        }
        return true;
    }

    bool StateCompliance::checkMeasuredWorkspace()
    {
        bool needed = false;
        for (int s = 0; s < 2; ++s)
        {
            const auto& a = arms_[s];
            const auto& selection = task_selection_[s];
            for (size_t i = 0; i < 6; ++i)
                needed = needed ||
                    (i < selection.size() && selection[i] >= 0.5) ||
                    a.workspace_axis_active[i];
        }
        if (!needed) return true;
        if (!kinematicsAvailable())
            return stopForWorkspaceViolation("kinematics unavailable; cannot check measured workspace");
        if (ctrl_interfaces_.joint_position_state_interface_.size() <
            arms_[0].joint_count + arms_[1].joint_count)
            return stopForWorkspaceViolation("missing measured joint position interfaces");
        for (const auto& joint : ctrl_interfaces_.joint_position_state_interface_)
        {
            const auto q = joint.get().get_optional();
            if (!q || !std::isfinite(*q))
                return stopForWorkspaceViolation("invalid measured joint position");
        }
        const RobotState measured = makeRobotState(/*measured=*/true);
        for (int s = 0; s < 2; ++s)
        {
            auto& a = arms_[s];
            if (a.joint_count == 0) continue;
            EndEffectorPose pose;
            try { pose = kinematics_->computeSingleEndEffectorPose(measured, kArmName[s]); }
            catch (const std::exception& error)
            {
                return stopForWorkspaceViolation(std::string(kArmName[s]) + ": FK failed: " + error.what());
            }
            if (!pose.position.allFinite() || !pose.rotationMatrix.allFinite())
                return stopForWorkspaceViolation(std::string(kArmName[s]) + ": invalid measured TCP pose");

            // 力控/位控轴在固定任务轴系中解释；旋转增量也累计到任务轴系。
            const Eigen::Matrix3d R_b_t = taskFrameRotation(s);
            const Eigen::Matrix3d R_t_b = R_b_t.transpose();

            // 6 轴零力自由拖动（示教模式）：持续随当前位置重锚，不施加 ±xmax 笼子，
            // 退出自由拖动切回单轴力控时自动以当前位姿作为新参考点。
            if (isFreeDragMode(s))
            {
                a.workspace_position_reference = pose.position;
                a.workspace_rot_prev = pose.rotationMatrix;
                a.workspace_rot_prev_valid = true;
                a.workspace_rot_travel.setZero();
                a.force_disp.setZero();
                a.workspace_axis_active.fill(false);
                continue;
            }

            // 累加实测旋转增量，避免跨 ±π 时行程折返。
            if (a.workspace_rot_prev_valid)
            {
                Eigen::Quaterniond dq(pose.rotationMatrix * a.workspace_rot_prev.transpose());
                if (dq.coeffs().w() < 0.0) dq.coeffs() *= -1.0;
                const Eigen::AngleAxisd delta(dq);
                if (delta.angle() > 1e-12)
                    a.workspace_rot_travel +=
                        R_t_b * (delta.angle() * delta.axis());
            }
            a.workspace_rot_prev = pose.rotationMatrix;
            a.workspace_rot_prev_valid = true;

            const auto& selection = task_selection_[s];
            for (size_t i = 0; i < 6; ++i)
            {
                const bool enabled = i < selection.size() && selection[i] >= 0.5;
                if (!enabled && !a.workspace_axis_active[i]) continue;
                const double limit = i < 3 ? hybrid_force_xmax_lin_ : hybrid_force_xmax_ang_;
                if (!std::isfinite(limit) || limit <= 0.0)
                    return stopForWorkspaceViolation("force workspace limits must be finite and positive");
                if (!a.workspace_axis_active[i])
                {
                    // 启用沿：平移轴记录 base 系参考点（使该轴当前位移为 0；
                    // 若别的平移轴已激活，只沿本轴移动参考点，不影响已激活轴）；
                    // 旋转轴把自己的行程清零。
                    if (i < 3)
                    {
                        const Eigen::Vector3d axis_base =
                            R_b_t.col(static_cast<Eigen::Index>(i));
                        bool other_pos_active = false;
                        for (size_t k = 0; k < 3; ++k)
                        {
                            if (k != i && a.workspace_axis_active[k])
                                other_pos_active = true;
                        }
                        if (!other_pos_active)
                        {
                            a.workspace_position_reference = pose.position;
                        }
                        else
                        {
                            const double cur = axis_base.dot(
                                pose.position - a.workspace_position_reference);
                            a.workspace_position_reference += axis_base * cur;
                        }
                    }
                    else a.workspace_rot_travel(i - 3) = 0.0;
                }
                double displacement;
                if (i < 3)
                {
                    const Eigen::Vector3d axis_base =
                        R_b_t.col(static_cast<Eigen::Index>(i));
                    displacement = axis_base.dot(
                        pose.position - a.workspace_position_reference);
                }
                else displacement = a.workspace_rot_travel(i - 3);
                // Check previously active axes before accepting a disable/retarget request.
                if (!std::isfinite(displacement) || std::abs(displacement) > limit + 1e-9)
                {
                    const char* axes[] = {"x", "y", "z", "rx", "ry", "rz"};
                    std::ostringstream reason;
                    reason << kArmName[s] << " " << axes[i] << " measured displacement="
                           << displacement << " exceeds +/-" << limit << (i < 3 ? " m" : " rad");
                    return stopForWorkspaceViolation(reason.str());
                }
                a.force_disp(i) = enabled ? displacement : 0.0;
                a.workspace_axis_active[i] = enabled;
            }
        }
        return true;
    }

    void StateCompliance::run(const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        if (safety_fault_) return;
        updateParam();
        refreshTaskFrame();
        if (task_frame_changed_[0] || task_frame_changed_[1])
        {
            for (int s = 0; s < 2; ++s)
            {
                if (!task_frame_changed_[static_cast<size_t>(s)]) continue;
                task_frame_changed_[static_cast<size_t>(s)] = false;
                resetTaskFrameState(s);
            }
        }
        if (!checkMeasuredWorkspace()) return;
        const double dt = period.seconds();
        if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1)
        {
            stopForWorkspaceViolation("invalid control period or deadline missed (>100 ms)");
            return;
        }
        // Include manual/follow-target waist movement in the final shared guard.
        const std::vector<double> command_previous = hold_positions_;

        // 腰部通道：只在 COMPLIANCE 内运行（慢速、限幅）。
        // 手臂病态程度（雅可比条件数）10 Hz 更新即可，供腰部介入判断。
        if (++cond_update_counter_ >= 10)
        {
            cond_update_counter_ = 0;
            updateArmConditioning();
            updateWaistQpGate();
        }
        if (!jointWaistSolveActive()) runWaistChannel(time, dt);
        // 腰/头等非手臂关节的本周期指令值喂给运动学模型，FK/Jacobian 才与实际一致。
        syncAuxJointPositions();
        // 自碰撞距离 + 距离梯度（50 Hz 刷新，其余周期复用上一拍的结果）。
        updateCollisionConstraints(dt);
        // 50 Hz 之间，用 g·Δq 把距离推进到**当前**构型（一阶、无额外 FCL）。
        updatePredictedCollisionDistances();
        if (checkAndHandleSelfCollision()) return;

        const WrenchSnapshot wrench_snapshot = sampleAndPublishWrenches(time);
        const auto& net = wrench_snapshot.net;
        const auto& ft_active = wrench_snapshot.active;
        const auto& wrench_frame_id = wrench_snapshot.frame_id;
        updateZeroCalibration(wrench_snapshot, time, period);

        // ── Tare → contact wrench in base ──
        Eigen::Matrix<double, 6, 1> contact_wrench[2];
        for (int s = 0; s < 2; ++s)
        {
            const auto& selection = task_selection_[s];
            if (arms_[s].joint_count > 0 && arms_[s].force_feedback_valid && !ft_active[s] &&
                std::any_of(selection.begin(), selection.end(), [](double value) { return value >= 0.5; }))
            {
                // 切到实测位置 HOLD，撤销尚未执行的推进指令。
                stopForWorkspaceViolation(std::string(kArmName[s]) + ": force feedback lost during force control");
                return;
            }
            std::array<double, 6> tared = net[s];
            for (int i = 0; i < 6; ++i) tared[i] -= arms_[s].wrench_bias[i];

            contact_wrench[s].setZero();
            if (ft_active[s])
            {
                try
                {
                    contact_wrench[s] = wrenchToBase(s,
                        wrench_frame_id[s].empty() ? kFtFrame[s] : wrench_frame_id[s], tared);
                    if (!contact_wrench[s].allFinite())
                        throw std::runtime_error("non-finite transformed wrench");
                }
                catch (const std::exception& error)
                {
                    stopForWorkspaceViolation(std::string("wrench transform failed: ") + error.what());
                    return;
                }

            }
        }

        // ── Teleop targets ──
        if (teleop_enable_)
        {
            geometry_msgs::msg::Pose pending[2];
            bool have[2] = {false, false};
            {
                std::lock_guard<std::mutex> lk(teleop_mutex_);
                for (int s = 0; s < 2; ++s)
                {
                    if (!arms_[s].pending_pose_valid) continue;
                    pending[s] = arms_[s].pending_pose;
                    arms_[s].pending_pose_valid = false;
                    have[s] = true;
                }
            }
            for (int s = 0; s < 2; ++s)
            {
                if (!have[s]) continue;
                if (!updateTargetFromPose(s == 0, pending[s]))
                {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                         "COMPLIANCE teleop: %s target REJECTED (kin=%s)",
                                         kArmName[s],
                                         kinematicsAvailable() ? "ok" : "MISSING");
                    continue;
                }
                // 单点目标抢占路径：先停回放，否则本节拍末尾的 updatePathTarget()
                // 会把刚收到的目标覆盖掉，操作者会觉得"目标没人收"。
                cancelPath(s == 0, "单点目标抢占");
            }
        }

        // 退出力控时就地重设目标（逐侧处理，避免一侧改动拖累另一侧）。
        if (pending_retarget_[0] || pending_retarget_[1])
        {
            if (kinematicsAvailable())
            {
                const RobotState state_actual = makeRobotState(/*measured=*/true);
                for (int s = 0; s < 2; ++s)
                {
                    if (!pending_retarget_[s]) continue;
                    pending_retarget_[s] = false;
                    if (arms_[s].joint_count == 0) continue;
                    arms_[s].target =
                        kinematics_->computeSingleEndEffectorPose(state_actual, kArmName[s]);
                    arms_[s].target_valid = true;
                    arms_[s].pos_integral.setZero();
                    arms_[s].resetSurfaceAlignmentState();
                    // 轴属性变了：路径回放会继续覆盖 target，必须一起停。
                    cancelPath(s == 0, "柔顺轴切换");
                }
                if (node_)
                {
                    RCLCPP_INFO(node_->get_logger(),
                                "COMPLIANCE: force axis disabled; target re-captured to current pose (no pull-back)");
                }
            }
            pending_retarget_.fill(false);
        }

        // ── Hybrid control ──
        if (kinematicsAvailable())
        {
            solve_[0].valid = false;
            solve_[1].valid = false;
            // 腰部实测速度前馈：两条路径（联合 QP / 单臂）都要用。
            updateWaistFeedforward(dt);
            stepHybridControl(true,  time, dt, contact_wrench[0], ft_active[0]);
            stepHybridControl(false, time, dt, contact_wrench[1], ft_active[1]);
            // qp 模式：两臂的控制律算完后，腰部与双臂在同一组变量里一次求解
            // （stepHybridControl 只填 solve_ 不下发）。
            if (jointWaistSolveActive()) solveJointAndFinalize(dt);
            if (servo_guard_enabled_ && !guardPositionCommands(command_previous, dt)) return;
        }
        else
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "COMPLIANCE: kinematics unavailable (L=%zu R=%zu) — not moving",
                arms_[0].joint_count, arms_[1].joint_count);
        }

        // ── Emit position commands ──
        const size_t N = std::min(
            ctrl_interfaces_.joint_position_command_interface_.size(),
            hold_positions_.size());
        for (size_t i = 0; i < N; ++i)
        {
            double cmd = hold_positions_[i];
            const bool in_arm_block =
                i >= arm_offset_ && i < arm_offset_ + arms_[0].joint_count + arms_[1].joint_count;
            const bool la = in_arm_block && i < arm_offset_ + arms_[0].joint_count;
            const Eigen::Index ai = static_cast<Eigen::Index>(
                la ? i - arm_offset_ : i - arm_offset_ - arms_[0].joint_count);
            const auto& lo = la ? arms_[0].joint_lower : arms_[1].joint_lower;
            const auto& hi = la ? arms_[0].joint_upper : arms_[1].joint_upper;
            if (in_arm_block && ai >= 0 && ai < lo.size() && ai < hi.size() && lo(ai) < hi(ai))
            {
                cmd = std::clamp(cmd,
                    lo(ai) + hybrid_joint_limit_margin_,
                    hi(ai) - hybrid_joint_limit_margin_);
            }
            if (!std::isfinite(cmd))
            {
                cmd = i < ctrl_interfaces_.last_sent_joint_positions_.size()
                          ? ctrl_interfaces_.last_sent_joint_positions_[i] : cmd;
            }
            ctrl_interfaces_.setJointPositionCommand(i, cmd);
        }

        // ── MIX gravity feed-forward ──
        if (ctrl_interfaces_.control_mode_ == ControlMode::MIX && gravity_compensation_)
        {
            std::vector<double> current_positions;
            current_positions.reserve(
                ctrl_interfaces_.joint_position_state_interface_.size());
            for (const auto& si : ctrl_interfaces_.joint_position_state_interface_)
                current_positions.push_back(si.get().get_optional().value_or(0.0));

            const std::vector<double> static_torques =
                gravity_compensation_->calculateStaticTorques(current_positions);

            for (size_t i = 0;
                 i < ctrl_interfaces_.joint_force_command_interface_.size() &&
                 i < static_torques.size();
                 ++i)
            {
                std::ignore = ctrl_interfaces_.joint_force_command_interface_[i]
                                  .get().set_value(static_torques[i]);
            }

            if (ctrl_interfaces_.default_gains_.size() >= 2)
            {
                const double kp = ctrl_interfaces_.default_gains_[0];
                const double kd = ctrl_interfaces_.default_gains_[1];
                for (auto& kp_if : ctrl_interfaces_.joint_kp_command_interface_)
                    std::ignore = kp_if.get().set_value(kp);
                for (auto& kd_if : ctrl_interfaces_.joint_kd_command_interface_)
                    std::ignore = kd_if.get().set_value(kd);
            }
        }

        // ── Publish TCP / teleop target for RViz ──
        if (node_)
        {
            auto pub_pose = [this](const EndEffectorPose& pose,
                                   const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr& pub)
            {
                if (!pub) return;
                geometry_msgs::msg::PoseStamped msg;
                msg.header.stamp = node_->now();
                msg.header.frame_id = teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_;
                msg.pose.position.x = pose.position.x();
                msg.pose.position.y = pose.position.y();
                msg.pose.position.z = pose.position.z();
                Eigen::Quaterniond q(pose.rotationMatrix);
                msg.pose.orientation.x = q.x();
                msg.pose.orientation.y = q.y();
                msg.pose.orientation.z = q.z();
                msg.pose.orientation.w = q.w();
                pub->publish(msg);
            };
            for (int s = 0; s < 2; ++s)
            {
                // 发布实测关节正运动学位姿（而非指令位姿 cmd_pose）：
                // 拖动示教采样、到位判据与轨迹分析必须以真实世界坐标为准，
                // 避免指令领先量（servo_max_lead）引入数毫米的示教/终点误差。
                const EndEffectorPose& actual_pose =
                    arms_[s].measured_prev_valid ? arms_[s].measured_prev : arms_[s].cmd_pose;
                pub_pose(actual_pose, arms_[s].pose_pub);
                pub_pose(arms_[s].target_valid ? arms_[s].target : actual_pose,
                         arms_[s].target_pub);
            }
        }

        // ── Force status (~20 Hz) ──
        if (force_status_pub_)
        {
            const bool first = last_force_status_pub_.nanoseconds() == 0;
            if (first || (time - last_force_status_pub_).seconds() >= 0.05)
            {
                arms_ros2_control_msgs::msg::ComplianceForceStatus msg;
                msg.header.stamp = time;
                msg.header.frame_id =
                    teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_;
                const Eigen::Matrix3d R_t_b_left = taskFrameRotation(0).transpose();
                const Eigen::Matrix3d R_t_b_right = taskFrameRotation(1).transpose();
                const Eigen::Matrix<double, 6, 1> measured_left_task =
                    (Eigen::Matrix<double, 6, 1>() <<
                        R_t_b_left * arms_[0].wrench_filt.head<3>(),
                        R_t_b_left * arms_[0].wrench_filt.tail<3>()).finished();
                const Eigen::Matrix<double, 6, 1> measured_right_task =
                    (Eigen::Matrix<double, 6, 1>() <<
                        R_t_b_right * arms_[1].wrench_filt.head<3>(),
                        R_t_b_right * arms_[1].wrench_filt.tail<3>()).finished();
                for (int i = 0; i < 6; ++i)
                {
                    const double left_selection =
                        i < static_cast<int>(task_selection_[0].size())
                            ? task_selection_[0][i] : 0.0;
                    const double right_selection =
                        i < static_cast<int>(task_selection_[1].size())
                            ? task_selection_[1][i] : 0.0;
                    const double left_setpoint =
                        i < static_cast<int>(force_setpoint_[0].size())
                            ? force_setpoint_[0][i] : 0.0;
                    const double right_setpoint =
                        i < static_cast<int>(force_setpoint_[1].size())
                            ? force_setpoint_[1][i] : 0.0;
                    msg.task_selection_left[i] = left_selection;
                    msg.task_selection_right[i] = right_selection;
                    msg.force_setpoint_left[i] = left_setpoint;
                    msg.force_setpoint_right[i] = right_setpoint;
                    // 旧字段兼容：task_selection 取两侧并集，force_setpoint 取左侧。
                    msg.task_selection[i] = std::max(left_selection, right_selection);
                    msg.force_setpoint[i] = left_setpoint;
                    msg.force_measured_left[i] =
                        force_feedback_sign_ * measured_left_task(i);
                    msg.force_measured_right[i] =
                        force_feedback_sign_ * measured_right_task(i);
                }
                for (int s = 0; s < 2; ++s)
                    msg.task_frame[static_cast<size_t>(s)] = effectiveTaskFrame(s);
                for (int k = 0; k < 4; ++k)
                {
                    msg.task_quat_left[k] = task_quat_[0][static_cast<size_t>(k)];
                    msg.task_quat_right[k] = task_quat_[1][static_cast<size_t>(k)];
                }
                msg.left_ft_active = ft_active[0];
                msg.right_ft_active = ft_active[1];
                msg.left_zero_cal_done = zero_cal_done_[0];
                msg.right_zero_cal_done = zero_cal_done_[1];
                msg.zero_cal_done = zero_cal_done_[0] || zero_cal_done_[1];
                msg.force_feedback_sign = force_feedback_sign_;
                msg.force_setpoint_limit = kForceSetpointLimit;
                msg.torque_setpoint_limit = kTorqueSetpointLimit;
                // 曲面贴合遥测：让面板能在不额外读写参数的情况下显示当前让位角。
                msg.control_frame = msg.task_frame;  // 兼容旧版状态订阅者
                msg.align_enabled = align_enabled_ ||
                    (align_method_ == AlignmentMethod::kForceNormal &&
                     surface_orientation_align_);
                msg.align_method = align_method_ == AlignmentMethod::kTorqueAdmittance
                    ? "torque_admittance" : "force_normal";
                if (align_method_ == AlignmentMethod::kTorqueAdmittance)
                {
                    msg.align_max = align_max_;
                }
                else
                {
                    msg.align_max =
                        align_enabled_ && surface_orientation_align_
                            ? std::min(align_max_, surface_orientation_align_max_)
                            : (align_enabled_ ? align_max_ : surface_orientation_align_max_);
                }
                msg.align_release = align_release_;
                msg.left_force_align_done =
                    align_method_ == AlignmentMethod::kForceNormal &&
                    arms_[0].surface_orientation_aligned;
                msg.right_force_align_done =
                    align_method_ == AlignmentMethod::kForceNormal &&
                    arms_[1].surface_orientation_aligned;
                for (int s = 0; s < 2; ++s)
                {
                    // 遥测轴角向量：两种模式都输出任务轴系下的轴角偏置。
                    const Eigen::Vector3d bias_task =
                        align_method_ == AlignmentMethod::kTorqueAdmittance
                            ? arms_[static_cast<size_t>(s)].alignment.bias
                            : taskFrameRotation(s).transpose() *
                                compliance_detail::rotationVector(
                                    arms_[static_cast<size_t>(s)].surface_orientation_bias);
                    auto& dst = s == 0 ? msg.align_bias_left : msg.align_bias_right;
                    for (int k = 0; k < 3; ++k) dst[k] = bias_task(k);
                }
                if (kinematics_)
                {
                    msg.left_joint_names = kinematics_->getLeftArmJointNames();
                    msg.right_joint_names = kinematics_->getRightArmJointNames();
                    msg.left_joint_count = msg.left_joint_names.size();
                    msg.right_joint_count = msg.right_joint_names.size();
                }
                // 路径回放状态：让面板显示控制器侧的真实结果（排队/入段/回放/
                // 完成/取消/拒绝），而不是只显示"已发送"。
                {
                    std::lock_guard<std::mutex> lk(path_event_mutex_);
                    for (int s = 0; s < 2; ++s)
                    {
                        msg.path_state[s] = arms_[s].path_event_state;
                        msg.path_message[s] = arms_[s].path_event_message;
                        msg.path_sequence[s] = arms_[s].path_event_sequence;
                    }
                }
                force_status_pub_->publish(msg);
                last_force_status_pub_ = time;
            }
        }
    }

    void StateCompliance::stepHybridControl(
        bool is_left, const rclcpp::Time& time, double dt,
        const Eigen::Matrix<double, 6, 1>& contact_wrench,
        bool ft_active)
    {
        if (dt <= 1e-6 || !kinematicsAvailable()) return;

        ArmSide& a = arm(is_left);
        const size_t offset = arm_offset_ + (is_left ? 0 : arms_[0].joint_count);
        const size_t nq = a.joint_count;
        if (nq == 0 || offset + nq > hold_positions_.size()) return;

        // 诊断快照：err/v/f/qdot/限位事件在各自作用域内填，函数尾统一输出。
        const bool diag_due = diag_log_ && std::chrono::steady_clock::now() - last_diag_log_[is_left ? 0 : 1]
            >= std::chrono::duration<double>(diag_log_period_);
        std::array<double, 6> diag_err{};   // [x y z rx ry rz]，力控轴无位置追踪语义
        std::string diag_jlim;
        std::string diag_bounds;
        std::string diag_saturated;
        std::array<double, 6> diag_f_err{}, diag_f_eff{};
        std::array<double, 6> diag_f_damping{}, diag_f_integral{};
        std::array<bool, 6> diag_f_realized{}, diag_f_contact{};

        const auto& selection = taskSelectionFor(is_left);
        auto S = [&](int i) -> double {
            return i < static_cast<int>(selection.size()) ? selection[i] : 0.0;
        };

        // Actual FK/Jacobian (closes loop around real robot)
        RobotState state_actual = makeRobotState(/*measured=*/true);

        const EndEffectorPose cur =
            kinematics_->computeSingleEndEffectorPose(state_actual, kArmName[is_left ? 0 : 1]);
        // 路径回放：本周期先把 target / target_twist 推到时间参数化后的位置与速度
        // （在 tgt 取值之前，单点目标在 run() 里已抢占并取消路径）。
        updatePathTarget(is_left, cur, time, dt);
        EndEffectorPose tgt = a.target_valid ? a.target : cur;

        // Low-pass actual pose increments over the servo response horizon. This
        // is realization feedback for anti-windup, not a noisy velocity damping loop.
        if (a.measured_prev_valid)
        {
            Eigen::Matrix<double, 6, 1> delta;
            delta.head<3>() = cur.position - a.measured_prev.position;
            const Eigen::AngleAxisd rotation(cur.rotationMatrix * a.measured_prev.rotationMatrix.transpose());
            delta.tail<3>() = rotation.angle() * rotation.axis();
            constexpr double two_pi = 6.2831853071795864769;
            const double horizon = servo_delay_ + 1.0 / (two_pi * servo_bandwidth_hz_);
            const double alpha = -std::expm1(-dt / horizon);
            const Eigen::Matrix<double, 6, 1> prev_vel = a.measured_velocity;
            a.measured_velocity += alpha * (delta / dt - a.measured_velocity);
            const double alpha_acc = -std::expm1(-dt / 0.08);
            a.measured_acceleration += alpha_acc *
                ((a.measured_velocity - prev_vel) / dt - a.measured_acceleration);
        }
        else
        {
            a.measured_acceleration.setZero();
        }
        a.measured_prev = cur;
        a.measured_prev_valid = true;

        // wrench EMA 仍保存在 base 系；各轴控制量再转到当前任务轴系。
        const double alpha_wrench = compliance_detail::servoLpfAlpha(wrench_lpf_alpha_, dt);
        a.wrench_filt = alpha_wrench * contact_wrench +
                        (1.0 - alpha_wrench) * a.wrench_filt;

        const int task_side = is_left ? 0 : 1;
        const bool ft_ok = zero_cal_done_[task_side] && ft_active;
        a.force_feedback_valid = ft_ok;
        const int normal_axis = compliance_detail::alignmentNormalAxis(
            Eigen::Vector3d(S(0), S(1), S(2)));
        if (task_frame_[task_side] == "surface")
        {
            // 起点原地贴合：surface 法向由 task_quat 种子给出；此时枢轴补偿
            // 会让 TCP 产生切向平移，若 updateSurfaceTaskFrame 也工作就会把
            // 种子法向带偏。非路径段且处于 seed 模式时冻结 surface 法向，
            // 等路径回放（during_path=true）再开始随运动更新。
            const bool hold_seeded_normal =
                align_method_ == AlignmentMethod::kForceNormal &&
                surface_seed_from_task_quat_ && !a.path_active &&
                (align_enabled_ || surface_orientation_align_);
            if (hold_seeded_normal)
                surface_frame_ready_[static_cast<size_t>(task_side)] = true;
            else
                updateSurfaceTaskFrame(task_side, normal_axis, cur, dt);
        }

        // 力控/位控轴在该侧任务轴系中解释；IK/雅可比/碰撞仍在 base 系。
        const Eigen::Matrix3d R_b_t = taskFrameRotation(task_side);
        const Eigen::Matrix3d R_t_b = R_b_t.transpose();
        const auto to_task_frame = [&R_t_b](const Eigen::Matrix<double, 6, 1>& v)
        {
            Eigen::Matrix<double, 6, 1> out;
            out.head<3>() = R_t_b * v.head<3>();
            out.tail<3>() = R_t_b * v.tail<3>();
            return out;
        };
        const auto to_base_frame = [&R_b_t](const Eigen::Matrix<double, 6, 1>& v)
        {
            Eigen::Matrix<double, 6, 1> out;
            out.head<3>() = R_b_t * v.head<3>();
            out.tail<3>() = R_b_t * v.tail<3>();
            return out;
        };
        const Eigen::Matrix<double, 6, 1> wrench_task =
            to_task_frame(a.wrench_filt);
        const Eigen::Matrix<double, 6, 1> measured_velocity_task =
            to_task_frame(a.measured_velocity);
        const Eigen::Matrix<double, 6, 1> target_twist_task =
            to_task_frame(a.target_twist);

        // 贴合外环只偏置目标姿态，由旋转位控轴跟踪。
        Eigen::Vector3d align_cmd = align_cmd_;
        {
            const size_t side = is_left ? 0 : 1;
            std::lock_guard<std::mutex> lk(align_cmd_mutex_);
            if (align_cmd_stream_valid_[side]) align_cmd = align_cmd_stream_[side];
        }
        Eigen::Matrix3d R_pose_target = tgt.rotationMatrix;
        if (align_cmd.squaredNorm() > 1e-12)
        {
            // 任务轴系 RPY [rad]：R = Rz·Ry·Rx，换算到 base 轴后左乘到
            // 目标姿态；ee 系下等价于被控模型 EE frame 的 RPY。
            const Eigen::Matrix3d R_cmd_align =
                (Eigen::AngleAxisd(align_cmd(2), Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(align_cmd(1), Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(align_cmd(0), Eigen::Vector3d::UnitX()))
                    .toRotationMatrix();
            R_pose_target = (R_b_t * R_cmd_align * R_t_b) * R_pose_target;
        }
        // 记录未叠加贴合偏置的目标姿态（含 align_cmd）。
        const Eigen::Matrix3d R_pose_target_base = R_pose_target;
        // 本周期用于位置补偿的接触点偏移（TCP/局部系）；接触无效时保持上次值。
        Eigen::Vector3d align_contact_r_local = Eigen::Vector3d::Zero();
        bool align_contact_r_valid = false;
        const bool force_align_active = align_enabled_ ||
            (align_method_ == AlignmentMethod::kForceNormal && surface_orientation_align_);
        if (node_ && (force_align_active || align_cmd.squaredNorm() > 1e-12) &&
            (S(3) > 0.5 || S(4) > 0.5 || S(5) > 0.5))
        {
            static rclcpp::Clock kAlignWarnClock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), kAlignWarnClock, 5000,
                "COMPLIANCE %s: curve alignment (compliance_align_enable / "
                "compliance_align_cmd_rpy) biases the TARGET pose, which only a position "
                "axis tracks, but rx/ry/rz are not S=0. Set compliance_task_selection_%s[3..5]=0.",
                kArmName[is_left ? 0 : 1], is_left ? "left" : "right");
        }
        if (force_align_active)
        {
            if (align_method_ == AlignmentMethod::kTorqueAdmittance)
            {
                // 力矩积分模式（旧版行为）：腕部力矩误差 -> 导纳积分 -> 任务轴系
                // 轴角偏置。该模式保留旋转柔顺性，失接触按 align_release 回中；
                // 不做力法向捕获和枢轴位置补偿。
                a.surface_orientation_aligned = false;
                a.surface_orientation_stable_time = 0.0;
                a.surface_orientation_refine_time = 0.0;
                a.surface_orientation_refine_avg.setZero();
                a.surface_orientation_refine_count = 0;
                a.surface_orientation_refine_done = false;
                a.surface_orientation_refine_total = 0.0;
                a.surface_orientation_position_bias.setZero();
                align_contact_r_local.setZero();
                align_contact_r_valid = false;

                compliance_detail::constrainAlignment(a.alignment.bias, normal_axis);
                compliance_detail::constrainAlignment(a.alignment.integral, normal_axis);
                const double normal_force = normal_axis >= 0
                    ? std::abs(wrench_task(normal_axis)) : 0.0;
                if (!ft_ok || normal_force < kAlignMinForce)
                {
                    // 未标定/无接触：偏置按回中速率衰减（弹簧卸力后自然回位）。
                    a.alignment.release(align_release_, dt);
                }
                else
                {
                    Eigen::Vector3d w_align = Eigen::Vector3d::Zero();
                    const double leak = std::max(0.0, 1.0 - hybrid_force_ki_leak_ * dt);
                    a.alignment.integral *= leak;
                    const Eigen::Vector3d previous_integral = a.alignment.integral;
                    const auto& setpoint = forceSetpointFor(is_left);
                    for (int k = 0; k < 3; ++k)
                    {
                        const int i = k + 3;
                        const double M_des = i < static_cast<int>(setpoint.size())
                                                 ? setpoint[i] : 0.0;
                        if (k == normal_axis) continue;
                        const double t_err = M_des - force_feedback_sign_ * wrench_task(i);
                        const double db = align_torque_deadband_;
                        const double t_eff = std::abs(t_err) > db
                            ? t_err - std::copysign(db, t_err) : 0.0;
                        const double D = align_rotational_damping_;
                        if (std::abs(t_err) >= db)
                            a.alignment.integral(k) += hybrid_force_ki_ * dt * t_eff;
                        a.alignment.integral(k) = std::clamp(
                            a.alignment.integral(k), -hybrid_force_ki_max_, hybrid_force_ki_max_);
                        w_align(k) = (t_eff + a.alignment.integral(k)) / D;
                    }
                    constexpr double max_rate = 0.08;  // rad/s, bound large torque transients
                    const double speed = w_align.norm();
                    if (speed > max_rate) w_align *= max_rate / speed;
                    a.alignment.bias += w_align * dt;
                    const double n = a.alignment.bias.norm();
                    if (n > align_max_) a.alignment.bias *= align_max_ / n;
                    if (speed > max_rate || n > align_max_)
                        a.alignment.integral = previous_integral;
                }
                const double bias_norm = a.alignment.bias.norm();
                if (bias_norm > 1e-9)
                {
                    const Eigen::Matrix3d R_bias_align =
                        Eigen::AngleAxisd(bias_norm, a.alignment.bias / bias_norm)
                            .toRotationMatrix();
                    R_pose_target = (R_b_t * R_bias_align * R_t_b) * R_pose_target;
                }
            }
            else
            {
            // 路径回放期间默认冻结贴合外环：路径要求姿态/位置严格按显式轨迹走，
            // 若回放中继续步进/复测参考法向，姿态偏置会把直线拉弯并把接触点带走。
            // 需要沿曲面保持切线姿态时，可设置
            // compliance_surface_orientation_align_during_path=true（配合
            // task_frame=surface 连续估计法向）；脚本也可用
            // compliance_surface_orientation_align_freeze 在起点对完成后永久冻结。
            const bool align_during_path =
                a.path_active && surface_orientation_align_during_path_ &&
                !surface_orientation_align_freeze_;
            if (((!a.path_active && !surface_orientation_align_freeze_) ||
                 align_during_path))
            {
            // 纯力法向姿态跟踪：不积分腕部力矩。接触点不在 TCP 时 M ≈ d×F，
            // 其方向与真正的倾角方向无关，积分会绕错误轴转到脱离接触。
            // 这里改用法向估计（surface 任务系用估计法向，其他任务系用滤波后的
            // 接触合力方向）作为参考法向，按实测工具轴与参考法向的偏差积分
            // 目标姿态偏置（全 3D 最短轴，不再限单轴）：限速、有界、运动中
            // 冻结参考，既不会绕错轴，也不会因实时力方向反馈而过冲/来回震荡。
            const bool is_surface_task =
                lowerAscii(trimAscii(task_frame_[static_cast<size_t>(task_side)])) == "surface";
            const double normal_force = normal_axis >= 0
                ? std::abs(wrench_task(normal_axis)) : 0.0;
            const bool contact_ok =
                normal_axis >= 0 &&
                (!is_surface_task ||
                 surface_frame_ready_[static_cast<size_t>(task_side)]) &&
                zero_cal_done_[static_cast<size_t>(task_side)] && ft_active &&
                normal_force >= surface_orientation_align_min_force_;
            if (!contact_ok)
            {
                // 失接触：偏置保留；持续失接触才重新捕获参考法向，避免单拍
                // 扰动把已冻结的基准法向清掉又反复重捕（来回震荡）。短时
                // 接触跌落不重置 refine 次数上限，避免绕过上限反复“动一下”。
                a.surface_orientation_contact_time = 0.0;
                a.surface_orientation_refine_time = 0.0;
                a.surface_orientation_refine_avg.setZero();
                a.surface_orientation_contact_lost_time += dt;
                if (a.surface_orientation_contact_lost_time >= 0.2)
                {
                    a.surface_orientation_normal_valid = false;
                    a.surface_orientation_refine_count = 0;
                    a.surface_orientation_refine_done = false;
                    a.surface_orientation_refine_total = 0.0;
                    a.surface_orientation_contact_H.setZero();
                    a.surface_orientation_contact_g.setZero();
                    a.surface_orientation_contact_point.setZero();
                    a.surface_orientation_contact_point_valid = false;
                    a.surface_orientation_capture_axis.setZero();
                    a.surface_orientation_pivot_offset.setZero();
                    a.surface_orientation_pivot_valid = false;
                    a.surface_orientation_pivot_bias_anchor = a.surface_orientation_bias;
                    a.surface_orientation_position_bias_anchor =
                        a.surface_orientation_position_bias;
                    a.surface_orientation_pivot_anchor_valid = false;
                }
            }
            else
            {
                a.surface_orientation_contact_lost_time = 0.0;
            }

            // 参考法向的首次捕获只要求力已进入设定值附近（避免在接近冲击段
            // 采样），不再要求严格的末端静止门限：力控稳态微动/测量噪声会让
            // motion_settled 长期不成立，导致永远不捕获/不复测（表现为不收敛）。
            // 到位后的复测靠“目标已停 + 时间窗口平均”来保证稳定。
            const auto& align_setpoint = forceSetpointFor(is_left);
            const double force_des_axis =
                normal_axis >= 0 &&
                        normal_axis < static_cast<int>(align_setpoint.size())
                    ? align_setpoint[static_cast<size_t>(normal_axis)] : 0.0;
            const double force_err_axis = normal_axis >= 0
                ? force_des_axis - force_feedback_sign_ * wrench_task(normal_axis) : 0.0;
            const bool force_ready = normal_axis >= 0 &&
                std::abs(force_err_axis) <=
                    std::max(1.5, 0.3 * std::abs(force_des_axis));

            bool angle_ok = false;
            bool tangential_ok = false;
            bool live_converged = false;
            double angle_meas = 0.0;
            double f_tan_meas = 0.0;

            if (contact_ok)
            {
                // 工具自身法向轴（EE 局部系）：显式配置 compliance_align_tool_axis
                // 时使用配置向量，否则默认取与任务系力控轴同编号的基向量。
                Eigen::Vector3d tool_axis_local = Eigen::Vector3d::Zero();
                if (align_tool_axis_.squaredNorm() > 1e-6)
                    tool_axis_local = align_tool_axis_.normalized();
                else
                    tool_axis_local(static_cast<Eigen::Index>(normal_axis)) = 1.0;

                // 目标工具轴（base 系，含当前偏置）：步进用目标误差，目标转到
                // 参考法向就停，不会因实测滞后/不可达而目标积分发散。
                const Eigen::Vector3d target_tool_axis =
                    ((a.surface_orientation_bias * R_pose_target_base) * tool_axis_local)
                        .normalized();
                // 实测工具轴（base 系）：用于完成判定和复测窗口（确保实测已
                // 真正跟上、静止后再测力方向，避免追着瞬态/滞后跑）。
                const Eigen::Vector3d actual_tool_axis =
                    (cur.rotationMatrix * tool_axis_local).normalized();

                // 接触点（TCP 系）估计：外部接触力矩 M = r × F，写成
                // -[F]× R_actual · r_local = M。按时间累积法方程（带遗忘与岭正则）：
                // 沿 F 的分量在单一姿态不可观，先取最小范数；工具转动后 F 在 TCP 系
                // 方向变化，该分量逐渐可解。估计用于姿态旋转时让工具绕接触点而非
                // TCP 转：否则大角度贴合会把接触点沿面扫出追踪区域/直接脱离接触。
                {
                    const Eigen::Vector3d f_base = a.wrench_filt.head<3>();
                    const Eigen::Vector3d m_base = a.wrench_filt.tail<3>();
                    const double f_norm = f_base.norm();
                    if (f_base.allFinite() && m_base.allFinite() &&
                        f_norm >= surface_orientation_align_min_force_)
                    {
                        Eigen::Matrix3d skew_f;
                        skew_f << 0.0, -f_base.z(), f_base.y(),
                                  f_base.z(), 0.0, -f_base.x(),
                                  -f_base.y(), f_base.x(), 0.0;
                        const Eigen::Matrix3d A = -skew_f * cur.rotationMatrix;
                        const double decay =
                            std::exp(-dt / kAlignContactPointTau);
                        a.surface_orientation_contact_H =
                            decay * a.surface_orientation_contact_H +
                            A.transpose() * A +
                            (kAlignContactPointRidge * f_norm * f_norm) *
                                Eigen::Matrix3d::Identity();
                        a.surface_orientation_contact_g =
                            decay * a.surface_orientation_contact_g +
                            A.transpose() * m_base;
                        Eigen::LDLT<Eigen::Matrix3d> ldlt(
                            a.surface_orientation_contact_H);
                        const Eigen::Vector3d r_est =
                            ldlt.solve(a.surface_orientation_contact_g);
                        if (ldlt.info() == Eigen::Success && r_est.allFinite() &&
                            r_est.norm() <= kAlignContactPointMaxNorm)
                        {
                            if (!a.surface_orientation_contact_point_valid)
                                a.surface_orientation_contact_point = r_est;
                            else
                            {
                                const double a_r = std::min(1.0, dt / 0.2);
                                a.surface_orientation_contact_point =
                                    (1.0 - a_r) * a.surface_orientation_contact_point +
                                    a_r * r_est;
                            }
                            a.surface_orientation_contact_point_valid = true;
                        }
                    }
                }
                if (is_surface_task && a.surface_orientation_contact_point_valid &&
                    !a.surface_orientation_pivot_valid)
                {
                    // surface 任务系：首次有效接触时快照枢轴，之后冻结。
                    // 不要实时跟踪 RLS 估计：沿 F 分量在转动 10° 量级时仍严重病态，
                    // 估计会在 100 mm 量级来回跳，经 (I-R)r 放大成切向位置指令抖动。
                    a.surface_orientation_pivot_offset =
                        a.surface_orientation_contact_point;
                    a.surface_orientation_pivot_valid = true;
                }
                const bool contact_offset_manual =
                    align_contact_offset_.squaredNorm() > 1e-12;
                const Eigen::Vector3d contact_r_local =
                    contact_offset_manual ? align_contact_offset_
                                          : a.surface_orientation_pivot_offset;
                const bool contact_r_valid =
                    surface_orientation_align_pivot_ &&
                    (contact_offset_manual || a.surface_orientation_pivot_valid);
                align_contact_r_local = contact_r_local;
                align_contact_r_valid = contact_r_valid;
                if (is_surface_task &&
                    !a.surface_orientation_pivot_anchor_valid)
                {
                    // surface 任务：从首次有效接触起记录锚点（当前贴合偏置 + 位置偏置）。
                    // 位置补偿按贴合偏置增量平滑计算，路径段与静止段统一且连续。
                    a.surface_orientation_pivot_bias_anchor =
                        a.surface_orientation_bias;
                    a.surface_orientation_position_bias_anchor =
                        a.surface_orientation_position_bias;
                    a.surface_orientation_pivot_anchor_valid = true;
                    // 非路径段：力控接近后存储目标仍停在接触前位置（力轴上可差
                    // 几十~上百 mm）。动态任务轴系转动时，这段力轴偏移会投影
                    // 到位置轴，被位置环当成切向误差 → 转动越大 TCP 越被甩
                    // 出去。静止对齐锚点建立时把目标沿力轴重定位到当前 TCP。
                    if (!a.path_active && normal_axis >= 0)
                    {
                        const Eigen::Vector3d force_axis_base =
                            R_b_t.col(static_cast<Eigen::Index>(normal_axis)).normalized();
                        const double rebase = (cur.position -
                            (tgt.position + a.surface_orientation_position_bias))
                                .dot(force_axis_base);
                        a.target.position += rebase * force_axis_base;
                        tgt.position += rebase * force_axis_base;
                        a.target_valid = true;
                    }
                }

                // 实时法向估计（仅用于停止窗口内捕获/复测参考法向，不直接驱动每拍目标）。
                // 法向是“轴”而不是带符号的向量：取与当前工具轴同向的符号，
                // 避免 180° 翻转导致轴角奇异。
                Eigen::Vector3d live_normal = Eigen::Vector3d::Zero();
                bool live_valid = false;
                if (is_surface_task)
                {
                    const Eigen::Matrix3d& R_surface = surface_axes_fixed_
                        ? surface_normal_rotation_[static_cast<size_t>(task_side)]
                        : task_frame_rotation_[static_cast<size_t>(task_side)];
                    live_normal = R_surface
                                      .col(static_cast<Eigen::Index>(normal_axis)).normalized();
                    live_valid = live_normal.allFinite() && live_normal.norm() > 0.5;
                }
                else
                {
                    const Eigen::Vector3d f_base = a.wrench_filt.head<3>();
                    if (f_base.allFinite() &&
                        f_base.norm() >= surface_orientation_align_min_force_)
                    {
                        live_normal = f_base.normalized();
                        live_valid = true;
                    }
                }
                if (live_valid && live_normal.dot(actual_tool_axis) < 0.0)
                    live_normal = -live_normal;

                Eigen::Vector3d n_hat = live_normal;
                bool n_valid = live_valid;

                if (!is_surface_task)
                {
                    // 非 surface 任务系：接触 + 力 + 运动都稳定后捕获参考法向；
                    // 转动过程中冻结参考法向（不让实时力方向拖着走，避免过冲/震荡）。
                    if (!a.surface_orientation_normal_valid)
                    {
                        if (live_valid && force_ready)
                        {
                            const double blend = std::min(1.0, dt / 0.1);
                            // 捕获窗口内要求工具姿态基本不动（避免边转边捕导致
                            // 参考/接触点偏、启动乱动）；姿态漂移超阈值则重开窗口。
                            bool capture_ok = true;
                            if (a.surface_orientation_contact_time <= 0.0)
                            {
                                a.surface_orientation_normal_base = live_normal;
                                a.surface_orientation_capture_axis = actual_tool_axis;
                                a.surface_orientation_contact_time = dt;
                            }
                            else
                            {
                                const double drift = std::atan2(
                                    a.surface_orientation_capture_axis
                                        .cross(actual_tool_axis).norm(),
                                    std::clamp(a.surface_orientation_capture_axis
                                                   .dot(actual_tool_axis),
                                               -1.0, 1.0));
                                if (drift > 0.02)
                                {
                                    a.surface_orientation_normal_base = live_normal;
                                    a.surface_orientation_capture_axis = actual_tool_axis;
                                    a.surface_orientation_contact_time = dt;
                                    capture_ok = false;
                                }
                                else
                                {
                                    a.surface_orientation_normal_base =
                                        (1.0 - blend) * a.surface_orientation_normal_base +
                                        blend * live_normal;
                                    a.surface_orientation_contact_time += dt;
                                }
                            }
                            if (capture_ok &&
                                a.surface_orientation_contact_time >=
                                    surface_orientation_align_settle_time_)
                            {
                                const double norm =
                                    a.surface_orientation_normal_base.norm();
                                if (norm > 1e-6)
                                {
                                    a.surface_orientation_normal_base /= norm;
                                    a.surface_orientation_normal_valid = true;
                                    a.surface_orientation_refine_count = 0;
                                    a.surface_orientation_refine_time = 0.0;
                                    a.surface_orientation_refine_done = false;
                                    a.surface_orientation_refine_total = 0.0;
                                    // 捕获时快照接触点偏移作为枢轴，贴合全程冻结；
                                    // 锚点记录当前贴合偏置，位置补偿由平滑的偏置增量计算。
                                    a.surface_orientation_pivot_offset =
                                        a.surface_orientation_contact_point;
                                    a.surface_orientation_pivot_valid =
                                        a.surface_orientation_contact_point_valid;
                                    a.surface_orientation_pivot_bias_anchor =
                                        a.surface_orientation_bias;
                                    a.surface_orientation_position_bias_anchor =
                                        a.surface_orientation_position_bias;
                                    a.surface_orientation_pivot_anchor_valid = true;
                                    // 同 surface 分支：静止贴合时消掉力控接近积累的力轴目标偏移。
                                    if (!a.path_active && normal_axis >= 0)
                                    {
                                        const Eigen::Vector3d force_axis_base =
                                            R_b_t.col(static_cast<Eigen::Index>(normal_axis)).normalized();
                                        const double rebase = (cur.position -
                                            (tgt.position + a.surface_orientation_position_bias))
                                                .dot(force_axis_base);
                                        a.target.position += rebase * force_axis_base;
                                        tgt.position += rebase * force_axis_base;
                                        a.target_valid = true;
                                    }
                                    const double captured_angle = std::atan2(
                                        actual_tool_axis.cross(a.surface_orientation_normal_base).norm(),
                                        std::clamp(
                                            actual_tool_axis.dot(a.surface_orientation_normal_base),
                                            -1.0, 1.0));
                                    if (node_)
                                    {
                                        const Eigen::Vector3d contact_dbg =
                                            contact_offset_manual
                                                ? align_contact_offset_
                                                : (a.surface_orientation_pivot_valid
                                                       ? a.surface_orientation_pivot_offset
                                                       : Eigen::Vector3d::Zero());
                                        RCLCPP_INFO(
                                            node_->get_logger(),
                                            "COMPLIANCE %s: force-normal reference captured "
                                            "(angle=%.2f deg from tool axis, |F|=%.2f N, "
                                            "contact=[%.0f %.0f %.0f] mm%s)",
                                            kArmName[is_left ? 0 : 1],
                                            captured_angle * 180.0 / kPi,
                                            std::abs(wrench_task(normal_axis)),
                                            contact_dbg.x() * 1000.0,
                                            contact_dbg.y() * 1000.0,
                                            contact_dbg.z() * 1000.0,
                                            contact_offset_manual ? " manual" : "");
                                    }
                                }
                                else
                                {
                                    a.surface_orientation_contact_time = 0.0;
                                }
                            }
                        }
                        else
                        {
                            a.surface_orientation_contact_time = 0.0;
                            a.surface_orientation_normal_base.setZero();
                        }
                    }
                    if (a.surface_orientation_normal_valid)
                    {
                        n_hat = a.surface_orientation_normal_base;
                        if (n_hat.dot(actual_tool_axis) < 0.0) n_hat = -n_hat;
                        n_valid = true;
                    }
                    else
                    {
                        n_valid = false;
                    }
                }

                if (n_valid)
                {
                    // 全 3D 最短轴对齐（e × n），不再限制单轴。
                    // 目标误差：驱动目标姿态步进（单调收敛到参考，无积分 windup）。
                    const Eigen::Vector3d target_err_axis =
                        target_tool_axis.cross(n_hat);
                    const double target_sin = target_err_axis.norm();
                    const double target_angle = target_sin > 1e-9
                        ? std::atan2(target_sin,
                                     std::clamp(target_tool_axis.dot(n_hat), -1.0, 1.0))
                        : 0.0;
                    // 实测误差：用于完成判定和复测窗口（确认实测跟上再测力方向）。
                    const Eigen::Vector3d actual_err_axis =
                        actual_tool_axis.cross(n_hat);
                    const double actual_sin = actual_err_axis.norm();
                    const double actual_angle = actual_sin > 1e-9
                        ? std::atan2(actual_sin,
                                     std::clamp(actual_tool_axis.dot(n_hat), -1.0, 1.0))
                        : 0.0;
                    angle_meas = actual_angle;

                    // 切向力：任务轴系里垂直于力控轴的分量模长（与坐标系无关）。
                    double f_tan_sq = 0.0;
                    for (int k = 0; k < 3; ++k)
                    {
                        if (k == normal_axis) continue;
                        const double fk = wrench_task(k);
                        f_tan_sq += fk * fk;
                    }
                    f_tan_meas = std::sqrt(std::max(0.0, f_tan_sq));

                    // 已经在稳定/已贴合阶段时给阈值 1.5x 滞回，避免测量噪声
                    // 在边界抖动导致稳定计时反复清零（表现为 done/lost 交替）。
                    const bool holding_good =
                        a.surface_orientation_stable_time > 0.0 ||
                        a.surface_orientation_aligned ||
                        a.surface_orientation_refine_done;
                    const double angle_tol = surface_orientation_align_deadband_ *
                        (holding_good ? 1.5 : 1.0);
                    const double tan_tol =
                        surface_orientation_align_tangential_force_tol_ *
                        (holding_good ? 1.5 : 1.0);
                    angle_ok = target_angle <= angle_tol && actual_angle <= angle_tol;
                    tangential_ok = f_tan_meas <= tan_tol;

                    if (target_angle > angle_tol && target_sin > 1e-9)
                    {
                        // 按目标误差比例接近：目标转到参考就停，步长小、无冲过。
                        const double rate = std::min(
                            surface_orientation_align_max_rate_,
                            surface_orientation_align_approach_gain_ * target_angle);
                        const double step = std::min(target_angle, rate * dt);
                        const Eigen::Vector3d step_axis = target_err_axis / target_sin;
                        const double bias_limit =
                            align_enabled_ && surface_orientation_align_
                                ? std::min(align_max_, surface_orientation_align_max_)
                                : (align_enabled_ ? align_max_
                                                  : surface_orientation_align_max_);
                        const Eigen::Matrix3d R_step =
                            Eigen::AngleAxisd(step, step_axis).toRotationMatrix();
                        const Eigen::Matrix3d old_bias =
                            a.surface_orientation_bias;
                        Eigen::Matrix3d new_bias = R_step * old_bias;
                        const Eigen::AngleAxisd aa(new_bias);
                        if (aa.angle() > bias_limit)
                            new_bias = Eigen::AngleAxisd(
                                bias_limit, aa.axis()).toRotationMatrix();
                        a.surface_orientation_bias = new_bias;
                    }

                    // 到位后复测实时法向：切向力仍超阈值时，把参考法向向窗口
                    // 平均后的力方向做阻尼更新（每轮只改残差 25%，单轮 ≤1.15°，
                    // 累计 ≤3.4°，最多 4 轮），小步多轮更流畅；收敛或到上限后
                    // 锁存冻结参考，不再反复追。
                    // 复测的到位/静止条件：目标已到达参考；实测不要求进入死区
                    // （否则姿态被接触力矩顶住时会一直等，表现为“补偿一点、停一段”），
                    // 只要大致跟上（≤4×deadband）且角速度已很小即可开始平均。
                    const bool refine_pose_ready =
                        target_angle <= angle_tol &&
                        actual_angle <=
                            surface_orientation_align_deadband_ * 4.0 &&
                        a.measured_velocity.head<3>().norm() < 0.005 &&
                        a.measured_velocity.tail<3>().norm() < 0.02;
                    if (!is_surface_task)
                    {
                        if (a.surface_orientation_refine_done)
                        {
                            live_converged = true;
                        }
                        else if (refine_pose_ready && live_valid)
                        {
                            const double blend = std::min(1.0, dt / 0.1);
                            if (a.surface_orientation_refine_time <= 0.0)
                                a.surface_orientation_refine_avg = live_normal;
                            else
                                a.surface_orientation_refine_avg =
                                    (1.0 - blend) * a.surface_orientation_refine_avg +
                                    blend * live_normal;
                            a.surface_orientation_refine_time += dt;
                            if (a.surface_orientation_refine_time >=
                                surface_orientation_align_settle_time_)
                            {
                                Eigen::Vector3d live_avg =
                                    a.surface_orientation_refine_avg;
                                if (live_avg.allFinite() && live_avg.norm() > 1e-6)
                                {
                                    live_avg.normalize();
                                    if (live_avg.dot(actual_tool_axis) < 0.0)
                                        live_avg = -live_avg;
                                    const double live_sin =
                                        actual_tool_axis.cross(live_avg).norm();
                                    const double live_angle = live_sin > 1e-9
                                        ? std::atan2(live_sin,
                                                     std::clamp(actual_tool_axis.dot(live_avg),
                                                                -1.0, 1.0))
                                        : 0.0;
                                    const double residual_tol =
                                        surface_orientation_align_deadband_ * 1.5;
                                    const bool need_refine =
                                        f_tan_meas > tan_tol &&
                                        live_angle > residual_tol;
                                    const bool can_refine =
                                        need_refine &&
                                        a.surface_orientation_refine_count < kAlignMaxRefines &&
                                        a.surface_orientation_refine_total <
                                            kAlignRefineTotalCap;
                                    if (can_refine)
                                    {
                                        const double ref_angle = std::atan2(
                                            n_hat.cross(live_avg).norm(),
                                            std::clamp(n_hat.dot(live_avg), -1.0, 1.0));
                                        double blend_eff = kAlignRefineBlend;
                                        if (blend_eff * ref_angle > kAlignRefineMaxStep)
                                            blend_eff = kAlignRefineMaxStep /
                                                std::max(ref_angle, 1e-9);
                                        Eigen::Vector3d ref_new =
                                            (1.0 - blend_eff) * n_hat +
                                            blend_eff * live_avg;
                                        if (ref_new.norm() > 1e-6)
                                        {
                                            ref_new.normalize();
                                            const double applied = std::atan2(
                                                n_hat.cross(ref_new).norm(),
                                                std::clamp(n_hat.dot(ref_new), -1.0, 1.0));
                                            ++a.surface_orientation_refine_count;
                                            a.surface_orientation_refine_total += applied;
                                            a.surface_orientation_normal_base = ref_new;
                                            a.surface_orientation_refine_time = 0.0;
                                            a.surface_orientation_stable_time = 0.0;
                                            a.surface_orientation_aligned = false;
                                            angle_ok = false;
                                            if (node_)
                                            {
                                                RCLCPP_INFO(
                                                    node_->get_logger(),
                                                    "COMPLIANCE %s: force-normal refine #%d "
                                                    "(residual=%.2f deg, apply=%.2f deg, "
                                                    "total=%.2f deg, |Ftan|=%.2f N)",
                                                    kArmName[is_left ? 0 : 1],
                                                    a.surface_orientation_refine_count,
                                                    live_angle * 180.0 / kPi,
                                                    applied * 180.0 / kPi,
                                                    a.surface_orientation_refine_total *
                                                        180.0 / kPi,
                                                    f_tan_meas);
                                            }
                                        }
                                        else
                                        {
                                            a.surface_orientation_refine_time = 0.0;
                                        }
                                    }
                                    else
                                    {
                                        a.surface_orientation_refine_done = true;
                                        live_converged = true;
                                        if (need_refine && node_)
                                        {
                                            RCLCPP_WARN(
                                                node_->get_logger(),
                                                "COMPLIANCE %s: force-normal refine stopped "
                                                "(rounds=%d, total=%.2f deg, residual=%.2f deg, "
                                                "|Ftan|=%.2f N); freezing reference",
                                                kArmName[is_left ? 0 : 1],
                                                a.surface_orientation_refine_count,
                                                a.surface_orientation_refine_total *
                                                    180.0 / kPi,
                                                live_angle * 180.0 / kPi, f_tan_meas);
                                        }
                                    }
                                }
                                else
                                {
                                    a.surface_orientation_refine_time = 0.0;
                                }
                            }
                        }
                        else
                        {
                            a.surface_orientation_refine_time = 0.0;
                        }
                    }
                    else
                    {
                        live_converged = true;
                    }
                }
            }

            // 判定贴合完成：实测角度 <= deadband + 接触连续稳定 hold_time。
            // surface 任务系仍要求切向力 <= 阈值；非 surface 任务系的切向力只用于
            // 触发 refine 复测（真实接触的摩擦/剪切会让总切向力长期超过 0.15 N，
            // 若作为硬条件，refine 锁存后永远不报 done，脚本只能超时）。refine
            // 收敛或锁存后，以“目标法向对齐 + 实测跟到位 + 稳定时间”判定完成。
            const bool aligned_now = contact_ok && angle_ok &&
                (is_surface_task ? tangential_ok : live_converged);
            if (aligned_now)
            {
                a.surface_orientation_stable_time += dt;
                if (!a.surface_orientation_aligned &&
                    a.surface_orientation_stable_time >=
                        surface_orientation_align_hold_time_)
                {
                    a.surface_orientation_aligned = true;
                    if (node_)
                    {
                        RCLCPP_INFO(
                            node_->get_logger(),
                            "COMPLIANCE %s: force-normal alignment done "
                            "(angle=%.2f deg, deadband=%.2f deg, |Ftan|=%.2f N, "
                            "tol=%.2f N, stable>=%.1f s)",
                            kArmName[is_left ? 0 : 1],
                            angle_meas * 180.0 / kPi,
                            surface_orientation_align_deadband_ * 180.0 / kPi,
                            f_tan_meas,
                            surface_orientation_align_tangential_force_tol_,
                            surface_orientation_align_hold_time_);
                    }
                }
            }
            else
            {
                a.surface_orientation_stable_time = 0.0;
                if (a.surface_orientation_aligned)
                {
                    a.surface_orientation_aligned = false;
                    if (node_)
                    {
                        RCLCPP_INFO(
                            node_->get_logger(),
                            "COMPLIANCE %s: force-normal alignment lost "
                            "(contact=%d angle=%.2f deg |Ftan|=%.2f N)",
                            kArmName[is_left ? 0 : 1], contact_ok ? 1 : 0,
                            angle_meas * 180.0 / kPi, f_tan_meas);
                    }
                }
            }

            // 绕接触点旋转的位置补偿（base 系目标位置偏置）：
            // 以捕获锚点为基准、按**贴合偏置增量**计算（平滑且兼容变姿态路径）：
            //   bias_pos = bias_anchor + (R_bias_anchor - R_bias) * R_target_base * r_local
            // 静止/常姿态路径时等价于 (R_anchor_target - R_target_now) * r_local；
            // 路径回放期间若 align_during_path=true，姿态转动同样绕接触点进行，
            // 不会把接触点扫偏或压入斜面；路径启动时清零并重锚，路径结束时无跳变。
            if (contact_ok && align_contact_r_valid &&
                a.surface_orientation_pivot_anchor_valid)
            {
                Eigen::Vector3d bias_pos =
                    a.surface_orientation_position_bias_anchor +
                    (a.surface_orientation_pivot_bias_anchor -
                     a.surface_orientation_bias) *
                        (R_pose_target_base * align_contact_r_local);
                const double pb_norm = bias_pos.norm();
                if (pb_norm > kAlignPositionBiasMax)
                    bias_pos *= kAlignPositionBiasMax / pb_norm;
                a.surface_orientation_position_bias = bias_pos;
            }
            } // !a.path_active || align_during_path
            // 接触丢失时保留当前姿态/位置偏置，不回弹；切换任务系/重进会话/开关贴合时清零。
            R_pose_target = a.surface_orientation_bias * R_pose_target;
            // 统一叠加枢轴位置补偿（路径启动时已清零并重锚：!align_during_path 时恒为 0，
            // align_during_path 时绕接触点补偿，且路径结束瞬间连续无跳变）。
            tgt.position += a.surface_orientation_position_bias;
            }  // force-normal branch
        }
        else
        {
            a.surface_orientation_aligned = false;
            a.surface_orientation_stable_time = 0.0;
            a.surface_orientation_refine_time = 0.0;
            a.surface_orientation_refine_avg.setZero();
            a.surface_orientation_refine_count = 0;
            a.surface_orientation_refine_done = false;
            a.surface_orientation_refine_total = 0.0;
        }
        // 偏置目标姿态，并在贴合时叠加绕接触点的目标位置补偿；
        // 控制器只按任务轴系与选中的力控轴决定旋转轴/方向。
        tgt.setRotation(R_pose_target);

        // 姿态误差使用实测姿态闭环。
        const Eigen::Matrix3d R_cur_for_rot = cur.rotationMatrix;

        const Eigen::MatrixXd J = kinematics_->computeJacobian(
            state_actual, kArmName[is_left ? 0 : 1]);
        if (J.rows() < 6 || J.cols() != static_cast<Eigen::Index>(nq) || !J.allFinite())
            return;

        // 用上一拍关节指令速度估计末端速度（base 系；控制轴再转任务轴系）。
        Eigen::Matrix<double, 6, 1> v_ee_fb = Eigen::Matrix<double, 6, 1>::Zero();
        if (a.qdot_prev.size() == static_cast<Eigen::Index>(nq) &&
            a.qdot_prev.allFinite())
        {
            v_ee_fb = J * a.qdot_prev;
        }
        const Eigen::Matrix<double, 6, 1> v_ee_fb_task =
            to_task_frame(v_ee_fb);


        Eigen::Matrix<double, 6, 1> v_des = Eigen::Matrix<double, 6, 1>::Zero();

        // Position axes: v = K/(1+D)·Δx + I（全部在固定任务轴系中）
        {
            const double ki_dt = hybrid_pos_ki_ * dt;
            const Eigen::Vector3d dp = R_t_b * (tgt.position - cur.position);
            if (diag_due) { diag_err[0]=dp(0); diag_err[1]=dp(1); diag_err[2]=dp(2); }
            for (int i = 0; i < 3; ++i) {
                if (S(i) > 0.5) continue;
                const double K = i < static_cast<int>(hybrid_pos_stiffness_.size())
                                     ? hybrid_pos_stiffness_[i] : 20.0;
                const double D = i < static_cast<int>(hybrid_pos_damping_.size())
                                     ? std::max(0.0, hybrid_pos_damping_[i]) : 0.0;
                if (!servo_guard_enabled_ || !a.servo_limited) a.pos_integral(i) += ki_dt * dp(i);
                a.pos_integral(i) = std::clamp(
                    a.pos_integral(i), -hybrid_pos_ki_max_, hybrid_pos_ki_max_);
                // 阻尼只作用于相对目标前馈的速度误差（v_ee - v_ff），
                // 避免巡航段把路径速度前馈 target_twist_task 抵消掉而引入额外滞后。
                const double vmax_i = i < static_cast<int>(hybrid_cart_vmax_.size())
                                          ? hybrid_cart_vmax_[i] : 0.05;
                const double v_fb_err = v_ee_fb_task(i) - target_twist_task(i);
                const double fade = std::clamp(
                    std::abs(v_fb_err) / std::max(vmax_i / 3.0, 1e-3), 0.0, 1.0);
                const double gain = servo_guard_enabled_
                    ? std::min(K / (1.0 + D), servoPositionOuterRate())
                    : K / (1.0 + D);
                // 目标速度前馈：路径回放时由 PathPlan 解析给出（切向 × 弧长速度）。
                // 开环项，不改变闭环极点；恒速段把 v/K 的跟随滞后直接消掉。
                const double v_fb_ctrl = gain * dp(i) + a.pos_integral(i);
                const double damp = hybrid_pos_vel_damping_ * fade * v_fb_err;
                const double v_fb_damped = (v_fb_ctrl * damp > 0.0)
                    ? v_fb_ctrl - std::clamp(damp, -std::abs(v_fb_ctrl), std::abs(v_fb_ctrl))
                    : v_fb_ctrl;
                v_des(i) = target_twist_task(i) + v_fb_damped;
            }

            // 用 AngleAxis 计算姿态误差，并转到固定任务轴系。
            Eigen::Quaterniond q_err(tgt.rotationMatrix * R_cur_for_rot.transpose());
            if (q_err.coeffs().w() < 0.0) q_err.coeffs() *= -1.0;
            const Eigen::AngleAxisd aa_err(q_err);
            Eigen::Vector3d rotvec = Eigen::Vector3d::Zero();
            if (aa_err.angle() > 1e-9) rotvec = aa_err.angle() * aa_err.axis();
            rotvec = R_t_b * rotvec;
            if (diag_due) { diag_err[3]=rotvec(0); diag_err[4]=rotvec(1); diag_err[5]=rotvec(2); }
            for (int i = 0; i < 3; ++i) {
                if (S(i+3) > 0.5) continue;
                const double K = i+3 < static_cast<int>(hybrid_pos_stiffness_.size())
                                     ? hybrid_pos_stiffness_[i+3] : 10.0;
                const double D = i+3 < static_cast<int>(hybrid_pos_damping_.size())
                                     ? std::max(0.0, hybrid_pos_damping_[i+3]) : 0.0;
                if (!servo_guard_enabled_ || !a.servo_limited) a.pos_integral(i+3) += ki_dt * rotvec(i);
                a.pos_integral(i+3) = std::clamp(
                    a.pos_integral(i+3), -hybrid_pos_ki_max_, hybrid_pos_ki_max_);
                // 旋转轴同样只对相对目标角速度前馈的误差施加速度阻尼。
                const double vmax_i = i+3 < static_cast<int>(hybrid_cart_vmax_.size())
                                          ? hybrid_cart_vmax_[i+3] : 0.3;
                const double v_fb_err = v_ee_fb_task(i + 3) - target_twist_task(i + 3);
                const double fade = std::clamp(
                    std::abs(v_fb_err) / std::max(vmax_i / 6.0, 1e-3), 0.0, 1.0);
                const double gain = servo_guard_enabled_
                    ? std::min(K / (1.0 + D), servoPositionOuterRate())
                    : K / (1.0 + D);
                const double v_fb_ctrl = gain * rotvec(i) + a.pos_integral(i + 3);
                const double damp = hybrid_pos_vel_damping_ * fade * v_fb_err;
                const double v_fb_damped = (v_fb_ctrl * damp > 0.0)
                    ? v_fb_ctrl - std::clamp(damp, -std::abs(v_fb_ctrl), std::abs(v_fb_ctrl))
                    : v_fb_ctrl;
                v_des(i + 3) = target_twist_task(i + 3) + v_fb_damped;
            }
        }

        // Force axes: v = (F_err + I) / D
        const bool free_drag = isFreeDragMode(task_side);
        {
            for (int i = 0; i < 6; ++i) {
                if (S(i) < 0.5) {
                    a.force_integral(i) = 0.0;
                    a.force_in_contact[i] = false;
                    continue;
                }
                if (!ft_ok) {
                    v_des(i) = 0.0;
                    a.v_des_filt(i) = 0.0;
                    a.force_integral(i) = 0.0;
                    a.force_in_contact[i] = false;
                    continue;
                }

                const auto& setpoint = forceSetpointFor(is_left);
                const double F_des = i < static_cast<int>(setpoint.size())
                                         ? setpoint[i] : 0.0;
                const double f_err = F_des - force_feedback_sign_ * wrench_task(i);
                const double configured_D = i < static_cast<int>(hybrid_force_damping_.size())
                                     ? hybrid_force_damping_[i] : (i < 3 ? 2000.0 : 100.0);
                const double D = servo_guard_enabled_
                    ? compliance_detail::servoForceDamping(configured_D, servo_stiffness_bound_[i], servoOuterRate())
                    : configured_D;
                if (diag_due) { diag_f_damping[i] = D; }

                // 连续死区只扣除误差中的死区宽度。
                const double db = hybrid_force_deadband_;
                const double f_eff = std::abs(f_err) > db
                    ? f_err - std::copysign(db, f_err) : 0.0;
                if (diag_due) { diag_f_err[i] = f_err; diag_f_eff[i] = f_eff; }

                // 接触迟滞，退出阈值为进入阈值的 60%。
                bool in_contact = true;
                if (hybrid_force_contact_eps_ > 0.0)
                {
                    const double f_mag = std::abs(wrench_task(i));
                    in_contact = a.force_in_contact[i]
                                     ? f_mag > 0.6 * hybrid_force_contact_eps_
                                     : f_mag > hybrid_force_contact_eps_;
                    a.force_in_contact[i] = in_contact;
                }
                if (diag_due) { diag_f_contact[i] = in_contact; }

                // 用累积行程比判断停滞，避免伺服延迟误触发。
                // 6 轴零力自由拖动时不做停滞锁死（人手停顿或遇限位换向很常见）。
                const double xmax_i = i < 3 ? hybrid_force_xmax_lin_ : hybrid_force_xmax_ang_;
                const double cmd_travel = std::abs(a.force_vdisp(i));
                const double ach_travel = std::abs(a.force_disp(i));
                if (free_drag)
                {
                    a.force_stall_time[i] = 0.0;
                    a.force_axis_stalled[i] = false;
                }
                else
                {
                    a.force_stall_time[i] =
                        cmd_travel > 5e-3 * xmax_i &&
                        ach_travel < hybrid_force_realize_tol_ * cmd_travel
                            ? a.force_stall_time[i] + dt : 0.0;
                    a.force_axis_stalled[i] = a.force_stall_time[i] >= hybrid_force_stall_time_;
                    if (a.force_axis_stalled[i])
                    {
                        if (node_)
                        {
                            static rclcpp::Clock kStallWarnClock(RCL_STEADY_TIME);
                            RCLCPP_WARN_THROTTLE(node_->get_logger(), kStallWarnClock, 2000,
                                "COMPLIANCE %s: force axis %ld no response (cmd %.4f %s, meas %.4f) "
                                "— holding; check contact/TCP or use S=0.",
                                kArmName[is_left ? 0 : 1], static_cast<long>(i),
                                cmd_travel, i < 3 ? "m" : "rad", ach_travel);
                        }
                        // 虚拟位移缓慢回退 → 行程比恢复 → 自动重试。
                        a.force_vdisp(i) *= std::max(0.0, 1.0 - hybrid_force_stall_release_ * dt);
                    }
                }

                if (free_drag)
                {
                    // 零力自由拖动：纯阻尼导纳，清零积分避免松手后惯性滑行/回弹。
                    a.force_integral(i) = 0.0;
                    if (diag_due) { diag_f_realized[i] = true; diag_f_integral[i] = 0.0; }
                    v_des(i) = f_eff / std::max(D, 1e-3);
                }
                else if (!in_contact)
                {
                    // 自由段：积分一律清零，绝不允许带着偏置接触。
                    a.force_integral(i) = 0.0;
                    // 接近速度：配了 approach_vel 就用它（恒定低速、可预期），
                    // 否则退回纯比例导纳 f_eff/D（更慢但无需额外参数）。
                    if (hybrid_force_approach_vel_ > 0.0 && std::abs(F_des) > db)
                        v_des(i) = std::copysign(hybrid_force_approach_vel_, F_des);
                    else
                        v_des(i) = f_eff / std::max(D, 1e-3);
                    if (servo_guard_enabled_)
                    {
                        const double approach_limit = compliance_detail::servoApproachVelocity(
                            force_vmax_[i], servoResponseHorizon(), servo_max_lead_[i]);
                        v_des(i) = std::clamp(v_des(i), -approach_limit, approach_limit);
                    }
                }
                else
                {
                    // 死区内也衰减积分。
                    a.force_integral(i) *= std::max(0.0, 1.0 - hybrid_force_ki_leak_ * dt);
                    // 接触可能阻止瞬时运动，允许累积行程证明响应。
                    const double req = a.v_des_filt(i);
                    const double achieved = servo_guard_enabled_
                        ? measured_velocity_task(i) : v_ee_fb_task(i);
                    const bool velocity_realized = std::abs(req) < 1e-6 ||
                        (req * achieved > 0.0 && std::abs(achieved) > 0.3 * std::abs(req));
                    const bool travel_realized =
                        cmd_travel > 5e-3 * xmax_i &&
                        ach_travel > hybrid_force_realize_tol_ * cmd_travel;
                    const bool realized = velocity_realized || travel_realized;
                    if (diag_due) { diag_f_realized[i] = realized; }
                    if (!realized || a.force_axis_stalled[i] || (servo_guard_enabled_ && a.servo_limited))
                    {
                        a.force_integral(i) *= std::max(
                            0.0, 1.0 - 2.0 * hybrid_force_ki_leak_ * dt);
                    }
                    else if (std::abs(f_err) >= db &&
                             (!servo_guard_enabled_ ||
                              std::abs(req) < force_vmax_[i] * 0.99))
                    {
                        a.force_integral(i) += hybrid_force_ki_ * dt * f_eff;
                    }
                    a.force_integral(i) = std::clamp(
                        a.force_integral(i), -hybrid_force_ki_max_, hybrid_force_ki_max_);
                    if (diag_due) { diag_f_integral[i] = a.force_integral(i); }
                    v_des(i) = (f_eff + a.force_integral(i)) / std::max(D, 1e-3);
                    // 死区外若积分抵消纠偏方向，清除积分。
                    if (servo_guard_enabled_ && std::abs(f_err) > db && v_des(i) * f_eff <= 0.0)
                    {
                        a.force_integral(i) = 0.0;
                        v_des(i) = f_eff / std::max(D, 1e-3);
                    }

                    // 可选回弹按实测行程计算。
                    const double K_pos = i < static_cast<int>(hybrid_force_pos_stiffness_.size())
                                             ? std::max(0.0, hybrid_force_pos_stiffness_[i]) : 0.0;
                    if (K_pos > 0.0) v_des(i) -= K_pos * a.force_disp(i);
                }

                // 速度阻尼只减速，低速渐弱且不反向。
                if (hybrid_force_vel_damping_ > 0.0)
                {
                    const double vmax_i = i < static_cast<int>(force_vmax_.size())
                                              ? force_vmax_[i] : 0.03;
                    const double fade = std::clamp(
                        std::abs(v_ee_fb_task(i)) / std::max(vmax_i / 3.0, 1e-3), 0.0, 1.0);
                    const double damp = hybrid_force_vel_damping_ * fade * v_ee_fb_task(i);
                    if (v_des(i) * damp > 0.0)
                        v_des(i) -= std::copysign(
                            std::min(std::abs(damp), std::abs(v_des(i))), v_des(i));
                }

                // 响应守卫确认停滞：保持当前位形，不再通过加大指令去"顶"。
                if (a.force_axis_stalled[i]) v_des(i) = 0.0;
            }

        }

        // Smooth force-axis acceleration. An EMA adds delay, so guarded braking
        // bypasses its stale velocity. Preserve the filter pole at varying dt.
        for (int i = 0; i < 6; ++i)
        {
            if (S(i) < 0.5) { a.v_des_filt(i) = 0.0; continue; }
            const double alpha_eff = compliance_detail::servoLpfAlpha(force_vel_lpf_alpha_, dt);
            if (servo_guard_enabled_)
            {
                v_des(i) = std::clamp(v_des(i), -force_vmax_[i], force_vmax_[i]);
                a.v_des_filt(i) = compliance_detail::brakingVelocityFilter(
                    a.v_des_filt(i), v_des(i), alpha_eff);
            }
            else a.v_des_filt(i) = alpha_eff * v_des(i) + (1.0 - alpha_eff) * a.v_des_filt(i);
            v_des(i) = a.v_des_filt(i);
        }

        // 位控平移轴、旋转轴分别共享同一个速度缩放量。相比逐轴 clamp，
        // 这会保持同组各分量比例，因此固定目标下不会因限速改变直线方向。
        auto limit_position_group = [&](int first, int last)
        {
            double normalized_norm_sq = 0.0;
            for (int i = first; i < last; ++i)
            {
                if (S(i) >= 0.5) continue;
                const double vmax = i < static_cast<int>(hybrid_cart_vmax_.size())
                    ? std::max(std::abs(hybrid_cart_vmax_[i]), 1e-6)
                    : (i < 3 ? 0.05 : 0.3);
                normalized_norm_sq += std::pow(v_des(i) / vmax, 2);
            }
            const double scale = std::max(1.0, std::sqrt(normalized_norm_sq));
            for (int i = first; i < last; ++i)
                if (S(i) < 0.5) v_des(i) /= scale;
        };
        limit_position_group(0, 3);
        limit_position_group(3, 6);

        // 力控轴仍按各自的导纳速度上限约束，不参与直线方向缩放。
        for (int i = 0; i < 6; ++i)
        {
            if (S(i) < 0.5) continue;
            const double vmax = i < static_cast<int>(hybrid_cart_vmax_.size())
                ? hybrid_cart_vmax_[i] : (i < 3 ? 0.05 : 0.3);
            v_des(i) = std::clamp(v_des(i), -vmax, vmax);
        }

        // 平移与旋转分别同步整形。
        if (hybrid_pos_accel_ramp_ > 0.0)
        {
            const double lpf_tau = hybrid_pos_jerk_tau_ > 0.0
                ? hybrid_pos_jerk_tau_
                : hybrid_pos_accel_ramp_ / 3.0;
            const double alpha = std::clamp(dt / (lpf_tau + dt), 0.0, 1.0);
            auto ramp_position_group = [&](int first, int last)
            {
                Eigen::Vector3d u_prev = Eigen::Vector3d::Zero();
                Eigen::Vector3d u_des = Eigen::Vector3d::Zero();
                bool have_position_axis = false;
                for (int i = first; i < last; ++i)
                {
                    const int k = i - first;
                    if (S(i) >= 0.5)
                    {
                        a.v_pos_prev(i) = 0.0;
                        a.v_pos_filt(i) = 0.0;
                        continue;
                    }
                    const double vmax = i < static_cast<int>(hybrid_cart_vmax_.size())
                        ? std::max(std::abs(hybrid_cart_vmax_[i]), 1e-6)
                        : (i < 3 ? 0.05 : 0.3);
                    u_prev(k) = a.v_pos_prev(i) / vmax;
                    u_des(k) = v_des(i) / vmax;
                    have_position_axis = true;
                }
                if (!have_position_axis) return;

                Eigen::Vector3d du = u_des - u_prev;
                const bool accelerating = u_prev.dot(du) >= 0.0;
                const double du_max = (accelerating ? 1.0 : 2.0) *
                    dt / hybrid_pos_accel_ramp_;
                const double du_norm = du.norm();
                if (du_norm > du_max && du_norm > 1e-12)
                    du *= du_max / du_norm;
                const Eigen::Vector3d u_slew = u_prev + du;

                for (int i = first; i < last; ++i)
                {
                    if (S(i) >= 0.5) continue;
                    const int k = i - first;
                    const double vmax = i < static_cast<int>(hybrid_cart_vmax_.size())
                        ? std::max(std::abs(hybrid_cart_vmax_[i]), 1e-6)
                        : (i < 3 ? 0.05 : 0.3);
                    const double v_slew = u_slew(k) * vmax;
                    a.v_pos_prev(i) = v_slew;
                    a.v_pos_filt(i) += alpha * (v_slew - a.v_pos_filt(i));
                    v_des(i) = a.v_pos_filt(i);
                }
            };
            ramp_position_group(0, 3);
            ramp_position_group(3, 6);
        }

        // 绕接触点旋转的力控轴运动学前馈（关键解耦项）：
        // 位置轴通过 tgt.position += bias_pos 补偿枢轴平移，但力控轴（S=1）
        // 忽略 tgt.position；若工具存在切向杠杆 r_local（如 10 cm 胶棒），
        // 仅绕 TCP 旋转会直接把尖端按 ω×(R·r_local) 扎进表面或抬离表面，
        // 引发力环↔法向环 0.5 Hz 震荡。这里把与最终角速度指令严格同步的
        // TCP 枢轴补偿速度直接叠加到平移力控轴，保证姿态旋转不影响接触力。
        if (force_align_active && align_contact_r_valid && !free_drag)
        {
            const Eigen::Vector3d omega_des_base = R_b_t * v_des.tail<3>();
            const Eigen::Vector3d r_base = cur.rotationMatrix * align_contact_r_local;
            const Eigen::Vector3d v_pivot_task = R_t_b * (-omega_des_base.cross(r_base));
            for (int i = 0; i < 3; ++i)
            {
                if (S(i) < 0.5) continue;
                const double vmax = i < static_cast<int>(hybrid_cart_vmax_.size())
                    ? std::max(std::abs(hybrid_cart_vmax_[i]), 1e-6) : 0.05;
                v_des(i) = std::clamp(v_des(i) + v_pivot_task(i), -vmax, vmax);
            }
        }

        // 按虚拟行程限制向外运动，实测越界另行检查。
        for (int i = 0; i < 6; ++i) {
            if (S(i) < 0.5 || free_drag)
            {
                a.force_disp(i) = 0.0; a.force_vdisp(i) = 0.0;
                a.force_disp_pinned[i] = false;
                a.force_axis_stalled[i] = false; a.force_stall_time[i] = 0.0;
                continue;
            }
            double xmax = i < 3 ? hybrid_force_xmax_lin_ : hybrid_force_xmax_ang_;
            // 贴合准备/对准阶段可额外收紧力控虚拟行程（不影响实测位移安全限位）。
            if (i < 3 && surface_orientation_align_travel_limit_ > 0.0)
            {
                xmax = std::min(xmax, surface_orientation_align_travel_limit_);
            }
            const double margin = hybrid_force_xmax_margin_ratio_ * xmax;
            const double proposed = a.force_vdisp(i) + v_des(i) * dt;
            a.force_disp_pinned[i] = false;
            if (std::abs(proposed) > xmax)
            {
                const double requested = v_des(i);
                v_des(i) = (std::copysign(xmax, proposed) - a.force_vdisp(i)) / dt;
                // 已到边界且仍在往外推：本周期输出被强制归零，轴已无调整能力。
                // 以前这里是静默的，看起来就像"力矩轴不响应偏差"。
                a.force_disp_pinned[i] =
                    std::abs(a.force_vdisp(i)) >= xmax - 1e-6 &&
                    requested * a.force_vdisp(i) > 0.0;
                if (a.force_disp_pinned[i] && node_)
                {
                    static rclcpp::Clock kTravelWarnClock(RCL_STEADY_TIME);
                    RCLCPP_WARN_THROTTLE(
                        node_->get_logger(), kTravelWarnClock, 2000,
                        "COMPLIANCE %s: force axis %ld travel saturated at %+.4f %s "
                        "(limit %s=%.4f) — admittance velocity forced to 0, the axis can "
                        "no longer adjust. Set compliance_hybrid_force_pos_stiffness or "
                        "increase compliance_hybrid_force_xmax_%s.",
                        kArmName[is_left ? 0 : 1], static_cast<long>(i),
                        a.force_vdisp(i), i < 3 ? "m" : "rad",
                        i < 3 ? "compliance_hybrid_force_xmax_lin"
                              : "compliance_hybrid_force_xmax_ang",
                        xmax, i < 3 ? "lin" : "ang");
                }
            }
            else if (std::abs(proposed) > xmax - margin)
                v_des(i) *= std::clamp((xmax - std::abs(proposed)) / margin, 0.0, 1.0);
            // 启用守卫时按最终指令的 FK 增量累计行程。
            if (!servo_guard_enabled_) a.force_vdisp(i) = std::clamp(
                a.force_vdisp(i) + v_des(i) * dt, -xmax, xmax);
        }

        // 逆解前逐轴限制力控领先量，减少对位控轴的影响。
        if (servo_guard_enabled_)
        {
            const Eigen::Matrix<double, 6, 1> command_lead_task =
                a.command_lead.allFinite()
                    ? to_task_frame(a.command_lead)
                    : Eigen::Matrix<double, 6, 1>::Zero();
            for (int i = 0; i < 6; ++i)
            {
                if (S(i) < 0.5) { a.force_lead_scale[i] = 1.0; continue; }

                const double limit = servo_max_lead_[i];
                const double lead = command_lead_task(i);
                const double step = v_des(i) * dt;
                const double predicted = lead + step;

                // 只在「本周期会把已越界的领先量推得更远」时压速度；
                // 任何向 0 收、或本来就在带宽内的动作一律放行。
                double scale = 1.0;
                if (std::abs(predicted) > limit && std::abs(predicted) > std::abs(lead))
                {
                    const double allowed = std::copysign(limit, predicted) - lead;
                    scale = std::abs(step) > 1e-12
                        ? std::clamp(allowed / step, 0.0, 1.0) : 1.0;
                }
                a.force_lead_scale[i] = scale;
                if (scale < 1.0 - 1e-9)
                {
                    v_des(i) *= scale;
                    // 让下一周期的 realized / 积分闸按同比例看到缩减，同时不把枢轴前馈混进 v_des_filt。
                    a.v_des_filt(i) *= scale;
                }
            }
        }

        // 用阻尼连续衰减奇异方向。

        // 速度盒同时约束下一拍位置。
        const Eigen::Index n = static_cast<Eigen::Index>(nq);
        const double joint_vmax = std::max(std::abs(hybrid_joint_vmax_), 1e-6);
        constexpr double kApproachRate = 8.0;  // 限位/耦合边界软减速率 [1/s]
        Eigen::VectorXd vmax_up = Eigen::VectorXd::Constant(n, joint_vmax);
        Eigen::VectorXd vmax_dn = vmax_up;
        if (dt > 1e-6)
        {
            for (Eigen::Index i = 0; i < n && i < a.joint_lower.size() && i < a.joint_upper.size(); ++i)
            {
                if (a.joint_lower(i) >= a.joint_upper(i)) continue;
                const double q = hold_positions_[offset + static_cast<size_t>(i)];
                const double lo = a.joint_lower(i) + hybrid_joint_limit_margin_;
                const double hi = a.joint_upper(i) - hybrid_joint_limit_margin_;
                vmax_up(i) = std::min(joint_vmax, std::min(
                    std::max(0.0, (hi - q) / dt),
                    kApproachRate * std::max(0.0, hi - q)));
                vmax_dn(i) = std::min(joint_vmax, std::min(
                    std::max(0.0, (q - lo) / dt),
                    kApproachRate * std::max(0.0, q - lo)));
                if (diag_due && (vmax_up(i) < joint_vmax - 1e-6 ||
                                 vmax_dn(i) < joint_vmax - 1e-6))
                {
                    char item[48];
                    std::snprintf(item, sizeof(item), "j%ld(-%.3f,+%.3f)",
                                  static_cast<long>(i + 1), vmax_dn(i), vmax_up(i));
                    diag_bounds += (diag_bounds.empty() ? "" : " ") + std::string(item);
                }
            }

            // 将腕部耦合边界纳入速度盒。
            if (n >= 2 && wrist_coupling_max_ > hybrid_joint_limit_margin_)
            {
                const Eigen::Index i6 = n - 2, i7 = n - 1;
                if (i6 < a.joint_lower.size() && i7 < a.joint_upper.size())
                {
                    const double q6 = hold_positions_[offset + static_cast<size_t>(i6)];
                    const double q7 = hold_positions_[offset + static_cast<size_t>(i7)];
                    const double s = std::abs(q6) + std::abs(q7);
                    const double lim = wrist_coupling_max_ - hybrid_joint_limit_margin_;
                    if (s > lim - joint_vmax / kApproachRate)
                    {
                        const double c = std::max(0.0, kApproachRate * (lim - s));
                        for (const Eigen::Index i : {i6, i7})
                        {
                            const double q = hold_positions_[offset + static_cast<size_t>(i)];
                            if (q > 0.0) vmax_up(i) = std::min(vmax_up(i), c);
                            else if (q < 0.0) vmax_dn(i) = std::min(vmax_dn(i), c);
                        }
                    }
                }
            }
        }

        // 以上控制律全部在固定任务轴系中完成；送 IK 前旋回 base 系。
        v_des = to_base_frame(v_des);

        // 保存本臂的解算输入：jointWaistSolveActive() 时由 solveJointAndFinalize()
        // 统一求解（腰部与双臂在同一组变量里），否则在这里就地求解。
        {
            ArmSolve& s = solve_[is_left ? 0 : 1];
            s = ArmSolve{};
            s.valid = true;
            s.J = J;
            s.v_des = v_des;
            s.vmax_up = vmax_up;
            s.vmax_dn = vmax_dn;
            s.cur = cur;
            s.tgt = tgt;
            s.nq = nq;
            s.offset = offset;
            s.diag_due = diag_due;
            s.diag_err = diag_err;
            s.diag_f_err = diag_f_err;
            s.diag_f_eff = diag_f_eff;
            s.diag_f_damping = diag_f_damping;
            s.diag_f_integral = diag_f_integral;
            s.diag_f_realized = diag_f_realized;
            s.diag_f_contact = diag_f_contact;
            s.diag_jlim = diag_jlim;
            s.diag_bounds = diag_bounds;
            s.diag_saturated = diag_saturated;
        }

        if (jointWaistSolveActive()) return;

        // 单臂求解时保持另一臂关节指令。
        if (!jointSolveIncludesArm(is_left)) return;

        // 腰部实测速度前馈：手臂目标扣掉腰已经造成的末端速度（A2）。
        ArmSolve& p = solve_[is_left ? 0 : 1];
        if (waist_ff_valid_) p.v_des -= waist_ff_[is_left ? 0 : 1];
        Eigen::VectorXd qdot = solveArmVelocity(p);
        if (!qdot.allFinite()) return;

        finalizeArmSolve(is_left, qdot, dt);
    }

    Eigen::VectorXd StateCompliance::solveArmVelocity(const ArmSolve& p)
    {
        const size_t nq = p.nq;
        if (nq == 0) return Eigen::VectorXd();

        // 碰撞约束用到的列：本臂关节 → 模型速度索引。
        std::vector<Eigen::Index> collision_map(nq, -1);
        fillVelocityMap(collision_map, 0, p.offset, nq);
        const bool use_qp = hybrid_inverse_method_ == "QP";
        const Eigen::VectorXd lambda_diag = Eigen::VectorXd::Constant(
            static_cast<Eigen::Index>(nq), use_qp ? hybrid_qp_lambda_ : hybrid_dls_lambda_);
        if (!use_qp)
        {
            // DLS 通过 KKT 处理碰撞约束，关节限幅留到求解后。
            return solveVelocityWithCollision(
                p.J, p.v_des, lambda_diag, nullptr, nullptr, collision_map);
        }
        // 平移与旋转任务加权求解。
        Eigen::MatrixXd Jw = p.J;
        Eigen::VectorXd vw = p.v_des;
        for (int r = 0; r < 3; ++r)
        {
            Jw.row(r) *= hybrid_lin_task_weight_;
            vw(r) *= hybrid_lin_task_weight_;
        }
        return solveVelocityWithCollision(
            Jw, vw, lambda_diag, &p.vmax_up, &p.vmax_dn, collision_map);
    }

    void StateCompliance::finalizeArmSolve(
        bool is_left, const Eigen::VectorXd& qdot_in, double dt)
    {
        const ArmSolve& p = solve_[is_left ? 0 : 1];
        ArmSide& a = arm(is_left);
        const size_t nq = p.nq;
        const Eigen::Index n = static_cast<Eigen::Index>(nq);
        const size_t offset = p.offset;
        const Eigen::MatrixXd& J = p.J;
        const Eigen::Matrix<double, 6, 1>& v_des = p.v_des;
        const Eigen::VectorXd& vmax_up = p.vmax_up;
        const Eigen::VectorXd& vmax_dn = p.vmax_dn;
        const EndEffectorPose& cur = p.cur;
        const EndEffectorPose& tgt = p.tgt;
        const bool diag_due = p.diag_due;
        std::array<double, 6> diag_err = p.diag_err;
        std::array<double, 6> diag_f_err = p.diag_f_err;
        std::array<double, 6> diag_f_eff = p.diag_f_eff;
        std::array<double, 6> diag_f_damping = p.diag_f_damping;
        std::array<double, 6> diag_f_integral = p.diag_f_integral;
        std::array<bool, 6> diag_f_realized = p.diag_f_realized;
        std::array<bool, 6> diag_f_contact = p.diag_f_contact;
        std::string diag_jlim = p.diag_jlim;
        std::string diag_bounds = p.diag_bounds;
        std::string diag_saturated = p.diag_saturated;
        auto S = [this, is_left](int i) -> double {
            const auto& selection = taskSelectionFor(is_left);
            return i < static_cast<int>(selection.size()) ? selection[i] : 0.0;
        };
        const Eigen::Matrix3d R_t_b = taskFrameRotation(is_left ? 0 : 1).transpose();
        const auto to_task6 = [&R_t_b](const Eigen::Matrix<double, 6, 1>& v)
        {
            Eigen::Matrix<double, 6, 1> out;
            out.head<3>() = R_t_b * v.head<3>();
            out.tail<3>() = R_t_b * v.tail<3>();
            return out;
        };
        // 收尾会就地修正 qdot（限位逃逸、盒钳制），所以用副本。
        Eigen::VectorXd qdot = qdot_in;

        // 利用冗余自由度避开关节限位、肘部伸直奇异与 6/7 轴腕部耦合边界。
        // 仅在自碰撞约束未激活时执行，避免与碰撞退让冲突。
        double diag_limit_escape = 0.0;
        double diag_limit_escape_scale = 0.0;
        if (hybrid_inverse_method_ == "QP" &&
            hybrid_joint_limit_avoidance_gain_ > 0.0 &&
            collision_active_rows_ == 0)
        {
            // 0.6 起步：例如 M6 CCS 肘关节 j4∈[-2.48,-0.02] 在 q4>-0.51 rad(-29°)
            // 即开始在 6D 精确零空间内轻柔弯曲防伸直奇异，同时保持末端 6D 速度不变。
            constexpr double kActivation = 0.6;
            Eigen::VectorXd center_velocity = Eigen::VectorXd::Zero(n);
            for (Eigen::Index i = 0;
                 i < n && i < a.joint_lower.size() && i < a.joint_upper.size(); ++i)
            {
                const double lo = a.joint_lower(i) + hybrid_joint_limit_margin_;
                const double hi = a.joint_upper(i) - hybrid_joint_limit_margin_;
                const double half_range = 0.5 * (hi - lo);
                if (half_range <= 1e-6) continue;
                const double q = hold_positions_[offset + static_cast<size_t>(i)];
                const double normalized = (q - 0.5 * (lo + hi)) / half_range;
                const double activation = std::clamp(
                    (std::abs(normalized) - kActivation) / (1.0 - kActivation),
                    0.0, 1.0);
                if (activation > 0.0)
                    center_velocity(i) = -std::copysign(
                        hybrid_joint_limit_avoidance_gain_ * activation, normalized);
            }

            // 6/7 轴耦合限位 |q6|+|q7| <= lim：进入 75% 边界时同步在零空间向内回退。
            if (n >= 2 && wrist_coupling_max_ > hybrid_joint_limit_margin_)
            {
                const Eigen::Index i6 = n - 2;
                const Eigen::Index i7 = n - 1;
                const double q6 = hold_positions_[offset + static_cast<size_t>(i6)];
                const double q7 = hold_positions_[offset + static_cast<size_t>(i7)];
                const double lim = wrist_coupling_max_ - hybrid_joint_limit_margin_;
                const double s = std::abs(q6) + std::abs(q7);
                constexpr double kCouplingAct = 0.75;
                if (lim > 1e-6 && s > kCouplingAct * lim)
                {
                    const double act = std::clamp(
                        (s / lim - kCouplingAct) / (1.0 - kCouplingAct), 0.0, 1.0);
                    const double pull = hybrid_joint_limit_avoidance_gain_ * act;
                    if (std::abs(q6) > 1e-6) center_velocity(i6) -= std::copysign(pull, q6);
                    if (std::abs(q7) > 1e-6) center_velocity(i7) -= std::copysign(pull, q7);
                }
            }

            if (center_velocity.squaredNorm() > 1e-12)
            {
                Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinV);
                Eigen::MatrixXd nullspace = Eigen::MatrixXd::Identity(n, n);
                const double rank_eps = 1e-6 * std::max(
                    1e-12, svd.singularValues().maxCoeff());
                for (Eigen::Index k = 0; k < svd.singularValues().size(); ++k)
                {
                    if (svd.singularValues()(k) <= rank_eps) break;
                    nullspace.noalias() -=
                        svd.matrixV().col(k) * svd.matrixV().col(k).transpose();
                }

                const Eigen::VectorXd qdot_escape = nullspace * center_velocity;
                if (qdot_escape.allFinite() && qdot_escape.squaredNorm() > 1e-12)
                {
                    double scale = 1.0;
                    for (Eigen::Index i = 0; i < n; ++i)
                    {
                        if (qdot_escape(i) > 1e-12)
                            scale = std::min(scale, std::max(
                                0.0, (vmax_up(i) - qdot(i)) / qdot_escape(i)));
                        else if (qdot_escape(i) < -1e-12)
                            scale = std::min(scale, std::max(
                                0.0, (qdot(i) + vmax_dn(i)) / -qdot_escape(i)));
                    }
                    scale = std::clamp(scale, 0.0, 1.0);
                    qdot.noalias() += scale * qdot_escape;
                    diag_limit_escape = (scale * qdot_escape).norm();
                    diag_limit_escape_scale = scale;
                }
            }
        }

        // KKT/饱和诊断在 escape 合并之后对最终输出计算（此前在 escape 之前，
        // 字段不代表实际发出的 qdot）。
        double diag_kkt = -1.0;
        if (diag_due)
        {
            for (Eigen::Index i = 0; i < n; ++i)
            {
                if (std::abs(qdot(i) + vmax_dn(i)) < 1e-5 ||
                    std::abs(qdot(i) - vmax_up(i)) < 1e-5)
                {
                    diag_saturated += (diag_saturated.empty() ? "" : " ") +
                        std::string("j") + std::to_string(static_cast<long>(i + 1));
                }
            }
            if (hybrid_inverse_method_ == "QP")
            {
                // 加权单层问题的 KKT 站点性残差（验证盒约束 QP 收敛正常）。
                Eigen::MatrixXd Jw = J;
                Eigen::VectorXd vw = v_des;
                for (int r = 0; r < 3; ++r)
                {
                    Jw.row(r) *= hybrid_lin_task_weight_;
                    vw(r) *= hybrid_lin_task_weight_;
                }
                const Eigen::VectorXd gradient =
                    Jw.transpose() * (Jw * qdot - vw) +
                    hybrid_qp_lambda_ * hybrid_qp_lambda_ * qdot;
                diag_kkt = 0.0;
                for (Eigen::Index i = 0; i < n; ++i)
                {
                    double violation = std::abs(gradient(i));
                    const double lower = -vmax_dn(i);
                    const double upper = vmax_up(i);
                    if (upper - lower < 1e-9) violation = 0.0;
                    else if (qdot(i) <= lower + 1e-5) violation = std::max(0.0, -gradient(i));
                    else if (qdot(i) >= upper - 1e-5) violation = std::max(0.0, gradient(i));
                    diag_kkt = std::max(diag_kkt, violation);
                }
            }
        }

        const Eigen::VectorXd qdot_solved = qdot;

        // 不可达时只记录诊断，保留关节指令。
        {
            const Eigen::Matrix<double, 6, 1> v_des_task = to_task6(v_des);
            const Eigen::Matrix<double, 6, 1> v_res_task =
                to_task6(v_des - J * qdot);
            double num = 0.0, den = 0.0;
            for (int i = 0; i < 6; ++i)
            {
                if (S(i) >= 0.5) continue;
                num += v_res_task(i) * v_res_task(i);
                den += v_des_task(i) * v_des_task(i);
            }
            const bool stalled = den > 1e-4 && std::sqrt(num / den) > 0.9;
            if (stalled && node_)
            {
                static rclcpp::Clock kStallWarnClock(RCL_STEADY_TIME);
                RCLCPP_WARN_THROTTLE(node_->get_logger(), kStallWarnClock, 5000,
                    "COMPLIANCE %s: target unreachable from current posture — holding "
                    "nearest reachable pose (unrealizable velocity %.3f); "
                    "see stall snapshot below", kArmName[is_left ? 0 : 1], std::sqrt(num));

                // 快照（与上面同节流 5s）：单条多行日志，便于拷贝离线分析。
                char joints[512] = {0};
                char boxes[512] = {0};
                size_t off_j = 0, off_b = 0;
                const auto& pos_if = ctrl_interfaces_.joint_position_state_interface_;
                for (Eigen::Index i = 0; i < n; ++i)
                {
                    const double q_meas = offset + i < pos_if.size()
                        ? pos_if[offset + i].get().get_optional().value_or(
                              hold_positions_[offset + static_cast<size_t>(i)])
                        : hold_positions_[offset + static_cast<size_t>(i)];
                    const double lo = i < a.joint_lower.size() ? a.joint_lower(i) : 0.0;
                    const double hi = i < a.joint_upper.size() ? a.joint_upper(i) : 0.0;
                    off_j += std::snprintf(joints + off_j, sizeof(joints) - off_j,
                        "%s%.4f/%.4f", i ? " " : "", q_meas,
                        hold_positions_[offset + static_cast<size_t>(i)]);
                    off_b += std::snprintf(boxes + off_b, sizeof(boxes) - off_b,
                        "%sj%ld[%.3f,%.3f]qdot<%.3f,%.3f>", i ? " " : "",
                        static_cast<long>(i + 1), lo, hi, -vmax_dn(i), vmax_up(i));
                }
                char sig[512] = {0};
                char proj[512] = {0};
                size_t off_s = 0, off_p = 0;
                {
                    Eigen::MatrixXd Jw = J;
                    Eigen::VectorXd vw = v_des;
                    for (int r = 0; r < 3; ++r)
                    {
                        Jw.row(r) *= hybrid_lin_task_weight_;
                        vw(r) *= hybrid_lin_task_weight_;
                    }
                    Eigen::JacobiSVD<Eigen::MatrixXd> svd_w(
                        Jw, Eigen::ComputeThinU | Eigen::ComputeThinV);
                    for (int k = 0; k < svd_w.singularValues().size(); ++k)
                        off_s += std::snprintf(sig + off_s, sizeof(sig) - off_s,
                            "%s%.4f", k ? " " : "", svd_w.singularValues()(k));
                    const Eigen::VectorXd uv = svd_w.matrixU().transpose() * vw;
                    for (int k = 0; k < uv.size(); ++k)
                        off_p += std::snprintf(proj + off_p, sizeof(proj) - off_p,
                            "%s%.3f", k ? " " : "", uv(k));
                }
                const Eigen::Matrix<double, 6, 1> v_ach = J * qdot;
                static rclcpp::Clock kStallSnapshotClock(RCL_STEADY_TIME);
                RCLCPP_WARN_THROTTLE(node_->get_logger(), kStallSnapshotClock, 5000,
                    "COMPLIANCE stall snapshot %s:\n"
                    "  q_meas/q_cmd=[%s]\n"
                    "  bounds: %s\n"
                    "  v_des=[%.3f %.3f %.3f %.3f %.3f %.3f] "
                    "vach=[%.3f %.3f %.3f %.3f %.3f %.3f]\n"
                    "  W=%s(1,1,1) lambda=%.3f sigma(Jw)=[%s] U^T*W*v=[%s] "
                    "escape=%.3f/%.2f dt=%.4f",
                    kArmName[is_left ? 0 : 1], joints, boxes,
                    v_des(0), v_des(1), v_des(2), v_des(3), v_des(4), v_des(5),
                    v_ach(0), v_ach(1), v_ach(2), v_ach(3), v_ach(4), v_ach(5),
                    std::to_string(hybrid_lin_task_weight_).c_str(),
                    hybrid_qp_lambda_, sig, proj,
                    diag_limit_escape, diag_limit_escape_scale, dt);
            }
        }

        for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(nq); ++i)
            qdot(i) = std::clamp(qdot(i), -vmax_dn(i), vmax_up(i));

        for (size_t i = 0; i < nq; ++i) {
            const Eigen::Index ai = static_cast<Eigen::Index>(i);
            const double old = hold_positions_[offset + i];
            double new_pos = old + qdot(ai) * dt;
            // 求解器已考虑限位；这里保留数值保护和诊断。
            if (ai < a.joint_lower.size() && ai < a.joint_upper.size() &&
                a.joint_lower(ai) < a.joint_upper(ai))
            {
                const double lo = a.joint_lower(ai) + hybrid_joint_limit_margin_;
                const double hi = a.joint_upper(ai) - hybrid_joint_limit_margin_;
                const double clamped = std::clamp(new_pos, lo, hi);
                if (clamped != new_pos)
                {
                    qdot(ai) = (clamped - old) / dt;
                    if (diag_due)
                        diag_jlim += (diag_jlim.empty() ? "" : " ") +
                            std::to_string(static_cast<int>(ai)) +
                            (new_pos > hi ? "@hi" : "@lo");
                }
                new_pos = clamped;
            }
            hold_positions_[offset + i] = new_pos;
        }

        // 腕部耦合限位按 L1 范数投影。
        if (nq >= 2 && wrist_coupling_max_ > 0.0)
        {
            const Eigen::Index i6 = static_cast<Eigen::Index>(nq) - 2;
            const Eigen::Index i7 = static_cast<Eigen::Index>(nq) - 1;
            const double q6 = hold_positions_[offset + i6];
            const double q7 = hold_positions_[offset + i7];
            const double s = std::abs(q6) + std::abs(q7);
            const double lim = wrist_coupling_max_ - hybrid_joint_limit_margin_;
            if (s > lim)
            {
                const double k = lim / s;
                hold_positions_[offset + i6] = q6 * k;
                hold_positions_[offset + i7] = q7 * k;
                if (diag_due) diag_jlim += " coupling";
                if (node_)
                {
                    static rclcpp::Clock kCouplingWarnClock(RCL_STEADY_TIME);
                    RCLCPP_WARN_THROTTLE(
                        node_->get_logger(), kCouplingWarnClock, 1000,
                        "COMPLIANCE %s wrist projection: q6=%.4f q7=%.4f sum=%.4f > %.4f, "
                        "command jump=[%.4f %.4f] rad",
                        kArmName[is_left ? 0 : 1], q6, q7, s, lim,
                        q6 * k - q6, q7 * k - q7);
                }
            }
        }

        // 诊断字段见 COMPLIANCE.md。
        if (diag_due && node_)
        {
            last_diag_log_[is_left ? 0 : 1] = std::chrono::steady_clock::now();
            double sigma_min = -1.0;
            {
                Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
                sigma_min = svd.singularValues().minCoeff();
            }
            const double track_gap = (cur.position - a.cmd_pose.position).norm();
            Eigen::Quaterniond q_track(a.cmd_pose.rotationMatrix * cur.rotationMatrix.transpose());
            if (q_track.w() < 0.0) q_track.coeffs() *= -1.0;
            const double track_rot_gap = Eigen::AngleAxisd(q_track).angle();

            double q_gap = 0.0;
            Eigen::Index q_gap_joint = -1;
            const auto& pos_if = ctrl_interfaces_.joint_position_state_interface_;
            for (Eigen::Index i = 0; i < n; ++i)
            {
                const size_t index = offset + static_cast<size_t>(i);
                if (index >= pos_if.size()) break;
                const double measured = pos_if[index].get().get_optional()
                    .value_or(hold_positions_[index]);
                const double gap = hold_positions_[index] - measured;
                if (std::abs(gap) > std::abs(q_gap))
                {
                    q_gap = gap;
                    q_gap_joint = i;
                }
            }

            const size_t target_updates = a.target_updates - a.diag_target_updates;
            double target_shift = 0.0;
            double target_rot_shift = 0.0;
            if (a.diag_target_valid)
            {
                target_shift = (tgt.position - a.diag_target.position).norm();
                Eigen::Quaterniond q_target(
                    tgt.rotationMatrix * a.diag_target.rotationMatrix.transpose());
                if (q_target.w() < 0.0) q_target.coeffs() *= -1.0;
                target_rot_shift = Eigen::AngleAxisd(q_target).angle();
            }
            a.diag_target = tgt;
            a.diag_target_valid = true;
            a.diag_target_updates = a.target_updates;

            // 误差/达成速度只对位控轴有意义：力控轴不追踪位置，显示 --。
            const Eigen::Matrix<double, 6, 1> v_ach = J * qdot;
            const Eigen::Matrix<double, 6, 1> v_ach_solved = J * qdot_solved;
            const Eigen::Matrix<double, 6, 1> v_des_task = to_task6(v_des);
            const Eigen::Matrix<double, 6, 1> v_ach_task = to_task6(v_ach);
            const Eigen::Matrix<double, 6, 1> v_ach_solved_task =
                to_task6(v_ach_solved);
            const double align_solved = v_des_task.dot(v_ach_solved_task);
            const double align_final = v_des_task.dot(v_ach_task);
            double position_align = 0.0;
            for (int i = 0; i < 6; ++i)
                if (S(i) < 0.5) position_align += v_des_task(i) * v_ach_task(i);
            const double post_clip = (qdot - qdot_solved).lpNorm<Eigen::Infinity>();
            // 不可达残差（位控轴）：v_des 与可达成速度的差，持续大 = 顶在
            // 可达边界、停在最近可达点。
            double diag_res = 0.0;
            for (int i = 0; i < 6; ++i)
                if (S(i) < 0.5)
                    diag_res += (v_des_task(i) - v_ach_task(i)) *
                                (v_des_task(i) - v_ach_task(i));
            diag_res = std::sqrt(diag_res);
            char e[6][12], va[6][12], fd[6][26];
            for (int i = 0; i < 6; ++i)
            {
                // vach 包含力控轴的逆解结果（任务轴系）。
                std::snprintf(va[i], sizeof(va[i]), "%+.3f", v_ach_task(i));
                if (S(i) >= 0.5)
                {
                    std::snprintf(e[i], sizeof(e[i]), "--");
                    // 对比力控指令行程与实测行程。
                    std::snprintf(fd[i], sizeof(fd[i]), "%+.4f/%+.4f%s%s",
                                  a.force_vdisp(i), a.force_disp(i),
                                  a.force_disp_pinned[i] ? "!" : "",
                                  a.force_axis_stalled[i] ? "?" : "");
                }
                else
                {
                    std::snprintf(e[i], sizeof(e[i]), "%+.3f", diag_err[i]);
                    std::snprintf(fd[i], sizeof(fd[i]), "--");
                }
            }
            double diag_flead = 1.0;
            for (int i = 0; i < 6; ++i)
            {
                if (S(i) >= 0.5) diag_flead = std::min(diag_flead, a.force_lead_scale[i]);
            }
            // 同时记录阻尼配置值、守卫下限和实际值。
            char fdbg[208];
            {
                int fi = -1;
                for (int i = 0; i < 6; ++i) { if (S(i) >= 0.5) { fi = i; break; } }
                if (fi >= 0)
                {
                    const double dbg_rate = servoOuterRate();
                    const double dbg_cfg = fi < static_cast<int>(hybrid_force_damping_.size())
                                               ? hybrid_force_damping_[fi] : -1.0;
                    const double dbg_bnd = fi < static_cast<int>(servo_stiffness_bound_.size())
                                               ? servo_stiffness_bound_[fi] : -1.0;
                    std::snprintf(fdbg, sizeof(fdbg),
                        "fdbg=[ax%d D=%.1f(Dc=%.0f bd=%.0f r=%.2f) int=%+.3f real=%d lim=%d ctc=%d stl=%d vd=%+.5f/%+.5f] ",
                        fi, diag_f_damping[fi], dbg_cfg, dbg_bnd, dbg_rate,
                        diag_f_integral[fi],
                        diag_f_realized[fi] ? 1 : 0, a.servo_limited ? 1 : 0,
                        diag_f_contact[fi] ? 1 : 0,
                        a.force_axis_stalled[fi] ? 1 : 0,
                        a.force_vdisp(fi), a.force_disp(fi));
                }
                else fdbg[0] = '\0';
            }
            const Eigen::Vector3d align_bias_diag =
                align_method_ == AlignmentMethod::kTorqueAdmittance
                    ? a.alignment.bias
                    : R_t_b * compliance_detail::rotationVector(
                        a.surface_orientation_bias);
            char buf[1280];
            std::snprintf(buf, sizeof(buf),
                "[COMPLIANCE diag] %s err=[%s %s %s %s %s %s] | "
                "v=[%.3f %.3f %.3f %.2f %.2f %.2f] vach=[%s %s %s %s %s %s] res=%.3f flead=%.2f %s| "
                "|qdot|=%.4f escape=%.4f/%.2f smin=%.3f kkt=%.2e "
                "col=[%.3f m rows=%d] "
                "align=[%.3e %.3e pos=%.3e] clip=%.3e "
                "bounds=[%s] sat=[%s] jlim=[%s] | "
                "qgap=[j%ld %+.4f] tcp_gap=[%.3f m %.3f rad] target=[%zu %.3f m %.3f rad] | "
                "f_err=[%.2f %.2f %.2f %.2f %.2f %.2f] f_eff=[%.2f %.2f %.2f %.2f %.2f %.2f] "
                "fdisp=[%s %s %s %s %s %s] align=[%.4f %.4f %.4f]",
                kArmName[is_left ? 0 : 1],
                e[0], e[1], e[2], e[3], e[4], e[5],
                v_des_task(0), v_des_task(1), v_des_task(2),
                v_des_task(3), v_des_task(4), v_des_task(5),
                va[0], va[1], va[2], va[3], va[4], va[5], diag_res, diag_flead, fdbg,
                qdot.norm(), diag_limit_escape, diag_limit_escape_scale,
                sigma_min, diag_kkt,
                collision_min_distance_, collision_active_rows_,
                align_solved, align_final, position_align, post_clip,
                diag_bounds.c_str(), diag_saturated.c_str(), diag_jlim.c_str(),
                static_cast<long>(q_gap_joint + 1), q_gap,
                track_gap, track_rot_gap,
                target_updates, target_shift, target_rot_shift,
                diag_f_err[0], diag_f_err[1], diag_f_err[2], diag_f_err[3], diag_f_err[4], diag_f_err[5],
                diag_f_eff[0], diag_f_eff[1], diag_f_eff[2], diag_f_eff[3], diag_f_eff[4], diag_f_eff[5],
                fd[0], fd[1], fd[2], fd[3], fd[4], fd[5],
                align_bias_diag(0), align_bias_diag(1), align_bias_diag(2));
            RCLCPP_INFO(node_->get_logger(), "%s", buf);
        }

        // 存下本周期的最终关节速度（含限位/耦合钳制修正），供下一周期
        // 速度阻尼反馈使用。
        a.qdot_prev = qdot;

        a.cmd_pose = kinematics_->computeSingleEndEffectorPose(
            makeRobotState(/*measured=*/false), kArmName[is_left ? 0 : 1]);
    }

    bool StateCompliance::waistQpRequested() const
    {
        return waist_enabled_ && !waist_indices_.empty() &&
               (waist_mode_ == "qp_gated" || waist_mode_ == "qp_always");
    }

    bool StateCompliance::jointWaistSolveActive() const
    {
        return waistQpRequested() && waist_qp_active_ && kinematics_ != nullptr;
    }

    void StateCompliance::solveJointAndFinalize(double dt)
    {
        // 变量顺序为腰、左臂、右臂。
        Eigen::Index nvars = 0;
        Eigen::Index waist_start = -1;
        Eigen::Index waist_n = 0;
        Eigen::Index col_start[2] = {-1, -1};

        std::vector<std::string> waist_names;
        if (jointWaistSolveActive())
        {
            for (const int index : waist_indices_)
            {
                if (index >= 0 &&
                    static_cast<size_t>(index) < controller_joint_names_.size())
                {
                    waist_names.push_back(
                        controller_joint_names_[static_cast<size_t>(index)]);
                }
            }
            waist_n = static_cast<Eigen::Index>(waist_names.size());
            if (waist_n > 0)
            {
                waist_start = nvars;
                nvars += waist_n;
            }
        }

        for (int s = 0; s < 2; ++s)
        {
            // 单臂模式：另一侧不进联合 QP，它的 hold_positions_ 保持不变。
            if (!jointSolveIncludesArm(s == 0)) continue;
            if (!solve_[s].valid || solve_[s].nq == 0) continue;
            col_start[s] = nvars;
            nvars += static_cast<Eigen::Index>(solve_[s].nq);
        }
        if (nvars == 0) return;

        // 被排除的手臂不再求解：清掉上一周期的解算速度，避免速度阻尼项
        // （v_ee_fb = J·qdot_prev）拿着冻结前的陈旧值继续生效。
        for (int s = 0; s < 2; ++s)
        {
            if (jointSolveIncludesArm(s == 0)) continue;
            if (arms_[s].qdot_prev.size() == static_cast<Eigen::Index>(solve_[s].nq))
            {
                arms_[s].qdot_prev.setZero();
            }
        }

        const RobotState state_actual = makeRobotState(/*measured=*/true);

        // 腰部对其它关节是"已知量"（不在手臂雅可比里），但它们自己的速度对
        // 末端有贡献，所以单独取列。
        std::array<Eigen::MatrixXd, 2> jac_waist;
        for (int s = 0; s < 2; ++s)
        {
            jac_waist[s] =
                Eigen::MatrixXd::Zero(6, std::max<Eigen::Index>(waist_n, 0));
        }
        if (waist_start >= 0)
        {
            for (int s = 0; s < 2; ++s)
            {
                if (col_start[s] < 0) continue;
                try
                {
                    const Eigen::MatrixXd jac = kinematics_->computeAuxJacobian(
                        state_actual, kArmName[s], waist_names);
                    if (jac.rows() == 6 &&
                        jac.cols() == static_cast<Eigen::Index>(waist_names.size()))
                    {
                        jac_waist[s] = jac;
                    }
                }
                catch (const std::exception&)
                {
                    // 模型里找不到某个腰关节时保持零列：QP 会把这些变量压到
                    // 零速，等价于本周期锁住腰部，不会给出错误方向。
                }
            }
        }

        Eigen::Index rows = 0;
        for (int s = 0; s < 2; ++s)
            if (col_start[s] >= 0) rows += 6;
        if (rows == 0) return;

        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(rows, nvars);
        Eigen::VectorXd v(rows);
        Eigen::VectorXd vmax_up(nvars), vmax_dn(nvars), lambda(nvars);

        Eigen::Index row = 0;
        for (int s = 0; s < 2; ++s)
        {
            const ArmSolve& p = solve_[s];
            if (col_start[s] < 0) continue;
            const Eigen::Index nq = static_cast<Eigen::Index>(p.nq);

            J.block(row, col_start[s], 6, nq) = p.J;
            v.segment<6>(row) = p.v_des;
            for (int r = 0; r < 3; ++r)   // 平移软优先级，与单臂 QP 一致
            {
                J.row(row + r).segment(col_start[s], nq) *= hybrid_lin_task_weight_;
                v(row + r) *= hybrid_lin_task_weight_;
            }
            if (waist_start >= 0 && waist_n > 0)
            {
                J.block(row, waist_start, 3, waist_n) =
                    hybrid_lin_task_weight_ * jac_waist[s].topRows(3);
                J.block(row + 3, waist_start, 3, waist_n) =
                    jac_waist[s].bottomRows(3);
            }

            vmax_up.segment(col_start[s], nq) = p.vmax_up;
            vmax_dn.segment(col_start[s], nq) = p.vmax_dn;
            lambda.segment(col_start[s], nq).setConstant(hybrid_qp_lambda_);
            row += 6;
        }

        // 腰部列先填安全默认值：即使某个关节在 hold_positions_ 里缺失，也不会
        // 留下未初始化的盒/正则。
        if (waist_start >= 0)
        {
            vmax_up.segment(waist_start, waist_n).setZero();
            vmax_dn.segment(waist_start, waist_n).setZero();
            lambda.segment(waist_start, waist_n).setConstant(
                hybrid_qp_lambda_ * std::max(0.01, qp_waist_lift_weight_));
        }

        // 分别设置腰部 yaw 与升降关节的约束和权重。
        std::vector<double> waist_lower(static_cast<size_t>(waist_n), -1e9);
        std::vector<double> waist_upper(static_cast<size_t>(waist_n), 1e9);
        if (waist_start >= 0)
        {
            for (Eigen::Index k = 0; k < waist_n; ++k)
            {
                const int index = waist_indices_[static_cast<size_t>(k)];
                const size_t idx = static_cast<size_t>(index);
                if (idx >= hold_positions_.size()) continue;
                const double q_w = hold_positions_[idx];
                const std::string& waist_name = waist_names[static_cast<size_t>(k)];
                const bool is_yaw = (index == waist_index_);

                double lo = -1e9, hi = 1e9;
                const bool has_urdf_pos =
                    kinematics_->getJointLimits(waist_name, lo, hi);
                if (is_yaw)
                {
                    if (waist_soft_limit_ > 0.0)
                    {
                        lo = std::max(lo, -waist_soft_limit_);
                        hi = std::min(hi, waist_soft_limit_);
                    }
                }
                else if (waist_lift_limit_margin_ > 0.0)
                {
                    lo += waist_lift_limit_margin_;
                    hi -= waist_lift_limit_margin_;
                    if (lo > hi) { lo = q_w; hi = q_w; }
                }
                waist_lower[static_cast<size_t>(k)] = lo;
                waist_upper[static_cast<size_t>(k)] = hi;

                // 速度盒：配置速率与 URDF 速度限位取小。
                double wmax = std::max(
                    std::abs(is_yaw ? waist_rate_ : waist_lift_rate_), 1e-6);
                double urdf_vmax = 0.0;
                if (kinematics_->getJointVelocityLimit(waist_name, urdf_vmax))
                    wmax = std::min(wmax, urdf_vmax);

                double up = wmax, dn = wmax;
                if ((has_urdf_pos || is_yaw) && dt > 1e-6)
                {
                    // 与手臂一致地叠加比例减速（k=8 1/s），避免贴限位硬停顿。
                    constexpr double kApproach = 8.0;
                    const double to_hi = std::max(0.0, hi - q_w);
                    const double to_lo = std::max(0.0, q_w - lo);
                    up = std::min(wmax, std::min(to_hi / dt, kApproach * to_hi));
                    dn = std::min(wmax, std::min(to_lo / dt, kApproach * to_lo));
                }
                vmax_up(waist_start + k) = up;
                vmax_dn(waist_start + k) = dn;
                const double weight =
                    is_yaw ? qp_waist_weight_ : qp_waist_lift_weight_;
                lambda(waist_start + k) =
                    hybrid_qp_lambda_ * std::max(0.01, weight);
            }
        }

        // 碰撞约束的列映射：[腰部 N 列 | 左臂 | 右臂] → 模型速度索引。
        std::vector<Eigen::Index> collision_map(static_cast<size_t>(nvars), -1);
        if (waist_start >= 0)
        {
            for (Eigen::Index k = 0; k < waist_n; ++k)
            {
                fillVelocityMap(
                    collision_map, static_cast<size_t>(waist_start + k),
                    static_cast<size_t>(waist_indices_[static_cast<size_t>(k)]), 1);
            }
        }
        for (int s = 0; s < 2; ++s)
        {
            if (col_start[s] < 0) continue;
            fillVelocityMap(collision_map, static_cast<size_t>(col_start[s]),
                            solve_[s].offset, solve_[s].nq);
        }

        Eigen::VectorXd x = solveVelocityWithCollision(
            J, v, lambda, &vmax_up, &vmax_dn, collision_map);
        if (!x.allFinite()) return;

        // 先平滑腰速，再分配手臂补偿。
        Eigen::VectorXd waist_cmd;
        const bool waist_active = (waist_start >= 0 && waist_n > 0);
        const bool waist_alloc_filt_on = waist_active && waist_alloc_tau_ > 1e-3;
        if (waist_active)
        {
            waist_cmd = x.segment(waist_start, waist_n);
            if (waist_alloc_filt_on && dt > 1e-6)
            {
                if (!waist_alloc_filt_valid_ ||
                    waist_alloc_filt_.size() != waist_n)
                {
                    waist_alloc_filt_ = Eigen::VectorXd::Zero(waist_n);
                    waist_alloc_filt_valid_ = true;
                }
                const double a = dt / (waist_alloc_tau_ + dt);
                waist_alloc_filt_ += a * (waist_cmd - waist_alloc_filt_);
                waist_cmd = waist_alloc_filt_;
            }
            else
            {
                waist_alloc_filt_valid_ = false;
            }
        }

        if (waist_start >= 0 && node_)
        {
            static rclcpp::Clock kJointQpClock(RCL_STEADY_TIME);
            for (Eigen::Index k = 0; k < waist_n; ++k)
            {
                const int index = waist_indices_[static_cast<size_t>(k)];
                const double w = x(waist_start + k);
                const double up = vmax_up(waist_start + k);
                const double dn = vmax_dn(waist_start + k);
                const bool saturated = up > 1e-6 &&
                    std::abs(w) > 0.99 * (w > 0.0 ? up : dn);
                if (saturated)
                {
                    RCLCPP_INFO_THROTTLE(
                        node_->get_logger(), kJointQpClock, 5000,
                        "COMPLIANCE joint QP: waist '%s' q=%+.3f rad, "
                        "qdot=%+.3f rad/s (box +%.3f/-%.3f) at rate limit",
                        controller_joint_names_[static_cast<size_t>(index)].c_str(),
                        hold_positions_[static_cast<size_t>(index)], w, up, dn);
                }
            }
        }

        for (int s = 0; s < 2; ++s)
        {
            if (col_start[s] < 0) continue;
            const Eigen::Index nq = static_cast<Eigen::Index>(solve_[s].nq);
            Eigen::VectorXd qdot_arm;
            if (waist_ff_valid_)
            {
                // ② 前馈打开：按腰**实际**造成的末端速度重解本臂。补偿只进
                // 手臂的独立逆解，不进联合 QP 的 RHS，因此不可能反馈回腰。
                solve_[s].v_des -= waist_ff_[s];
                qdot_arm = solveArmVelocity(solve_[s]);
            }
            else if (waist_alloc_filt_on)
            {
                // ③ 腰速平滑路径：腰只吃低频（waist_cmd），手臂补剩下的。
                // 两边加起来仍然等于 v_des，末端不会被拉偏。
                solve_[s].v_des -= jac_waist[s] * waist_cmd;
                qdot_arm = solveArmVelocity(solve_[s]);
            }
            else
            {
                // 关闭前馈时直接使用联合解，避免重复分配腰部贡献。
                qdot_arm = x.segment(col_start[s], nq);
            }
            if (!qdot_arm.allFinite()) continue;
            finalizeArmSolve(s == 0, qdot_arm, dt);
        }
        if (waist_active)
        {
            applyWaistQdots(waist_cmd, dt, waist_lower, waist_upper);
        }
    }

    void StateCompliance::applyWaistQdots(
        const Eigen::VectorXd& qdot_w, double dt,
        const std::vector<double>& lower, const std::vector<double>& upper)
    {
        if (qdot_w.size() != static_cast<Eigen::Index>(waist_indices_.size()))
            return;
        for (size_t k = 0; k < waist_indices_.size(); ++k)
        {
            const int index = waist_indices_[k];
            if (index < 0 ||
                static_cast<size_t>(index) >= hold_positions_.size())
                continue;
            const double w = qdot_w(static_cast<Eigen::Index>(k));
            if (!std::isfinite(w)) continue;

            const size_t idx = static_cast<size_t>(index);
            double next = hold_positions_[idx] + w * dt;
            if (k < lower.size() && k < upper.size() && lower[k] < upper[k])
                next = std::clamp(next, lower[k], upper[k]);
            if (!std::isfinite(next)) continue;

            hold_positions_[idx] = next;
            if (index == waist_index_)
            {
                waist_command_ = next;
                waist_command_valid_ = true;
                std::lock_guard<std::mutex> lk(waist_mutex_);
                waist_position_ = waistYawMeasured();
                waist_position_valid_ = true;
            }
        }
    }

    // 采用单层加权逆解。

    bool StateCompliance::kinematicsAvailable() const
    {
        return kinematics_ != nullptr &&
               (arms_[0].joint_count > 0 || arms_[1].joint_count > 0);
    }

    double StateCompliance::servoPositionOuterRate() const
    {
        // 位控轴不经过力传感器/导纳输出低通滤波器，不应叠加它们的延迟。
        return compliance_detail::servoOuterRate(
            servo_delay_, servo_bandwidth_hz_, servo_bandwidth_ratio_, 0.0);
    }

    double StateCompliance::servoOuterRate() const
    {
        auto filter_delay = [](double alpha) {
            return alpha >= 1.0 ? 0.0 : -0.002 / std::log1p(-alpha);
        };
        return compliance_detail::servoOuterRate(servo_delay_, servo_bandwidth_hz_,
            servo_bandwidth_ratio_, filter_delay(wrench_lpf_alpha_) + filter_delay(force_vel_lpf_alpha_));
    }

    double StateCompliance::servoResponseHorizon() const
    {
        constexpr double two_pi = 6.2831853071795864769;
        auto filter_delay = [](double alpha) {
            return alpha >= 1.0 ? 0.0 : -0.002 / std::log1p(-alpha);
        };
        return servo_delay_ + 1.0 / (two_pi * servo_bandwidth_hz_) +
            filter_delay(wrench_lpf_alpha_) + filter_delay(force_vel_lpf_alpha_);
    }

    RobotState StateCompliance::commandRobotState(const std::vector<double>& positions) const
    {
        RobotState state(arms_[0].joint_count, arms_[1].joint_count);
        size_t offset = arm_offset_;
        for (size_t s = 0; s < 2; ++s)
        {
            auto& joints = s == 0 ? state.leftArmJoints : state.rightArmJoints;
            for (Eigen::Index i = 0; i < joints.size(); ++i)
                joints(i) = offset + static_cast<size_t>(i) < positions.size()
                    ? positions[offset + static_cast<size_t>(i)] : 0.0;
            offset += arms_[s].joint_count;
        }
        for (size_t j = 0; j < positions.size() && j < controller_joint_names_.size(); ++j)
        {
            const bool is_arm = j >= arm_offset_ &&
                j < arm_offset_ + arms_[0].joint_count + arms_[1].joint_count;
            if (!is_arm) state.auxiliaryJoints.emplace_back(controller_joint_names_[j], positions[j]);
        }
        return state;
    }

    bool StateCompliance::guardPositionCommands(const std::vector<double>& previous, double dt)
    {
        using Vec6 = Eigen::Matrix<double, 6, 1>;
        // 关节空间仅兜底处理过大领先量。
        constexpr double kFallbackLeadFactor = 3.0;
        auto difference = [](const EndEffectorPose& to, const EndEffectorPose& from) -> Vec6 {
            Vec6 result;
            result.head<3>() = to.position - from.position;
            const Eigen::AngleAxisd rotation(to.rotationMatrix * from.rotationMatrix.transpose());
            result.tail<3>() = rotation.angle() * rotation.axis();
            return result;
        };
        const auto proposed = hold_positions_;
        const RobotState measured_state = makeRobotState(true);
        const RobotState before_state = commandRobotState(previous);
        EndEffectorPose measured[2], before[2], after[2];
        Vec6 lead[2], increment[2], lead_task[2];
        const auto to_task_frame = [](const Eigen::Matrix3d& R_t_b, const Vec6& v)
        {
            Vec6 out;
            out.head<3>() = R_t_b * v.head<3>();
            out.tail<3>() = R_t_b * v.tail<3>();
            return out;
        };
        double scale = 1.0;
        try
        {
            for (int s = 0; s < 2; ++s)
            {
                if (arms_[s].joint_count == 0) continue;
                measured[s] = kinematics_->computeSingleEndEffectorPose(measured_state, kArmName[s]);
                before[s] = kinematics_->computeSingleEndEffectorPose(before_state, kArmName[s]);
                lead[s] = difference(before[s], measured[s]);
                if (!lead[s].allFinite())
                    return stopForWorkspaceViolation("invalid servo tracking error");
                lead_task[s] = to_task_frame(taskFrameRotation(s).transpose(), lead[s]);
            }
            // 腰与手臂共用缩放比例。
            for (int attempt = 0; attempt < 10; ++attempt)
            {
                for (size_t j = 0; j < hold_positions_.size(); ++j)
                    hold_positions_[j] = previous[j] + scale * (proposed[j] - previous[j]);
                const RobotState candidate = makeRobotState(false);
                double reduction = 1.0;
                for (int s = 0; s < 2; ++s)
                {
                    if (arms_[s].joint_count == 0) continue;
                    after[s] = kinematics_->computeSingleEndEffectorPose(candidate, kArmName[s]);
                    const Vec6 next_lead = difference(after[s], measured[s]);
                    increment[s] = difference(after[s], before[s]);
                    if (!next_lead.allFinite() || !increment[s].allFinite())
                        return stopForWorkspaceViolation("invalid guarded command FK");
                    const Eigen::Matrix3d R_t_b = taskFrameRotation(s).transpose();
                    const Vec6 next_lead_task = to_task_frame(R_t_b, next_lead);
                    const Vec6 increment_task = to_task_frame(R_t_b, increment[s]);
                    const auto& selection = task_selection_[s];
                    const bool free_drag = isFreeDragMode(s);
                    for (int i = 0; i < 6; ++i)
                    {
                        if (i >= static_cast<int>(selection.size()) ||
                            selection[i] < 0.5) continue;
                        // 跳过无反馈轴，避免共享缩放冻结另一臂。
                        if (!arms_[s].force_feedback_valid) continue;
                        const double delta = next_lead_task(i) - lead_task[s](i);
                        const double guard_lead = servo_max_lead_[i] * kFallbackLeadFactor;
                        const double lo = std::min(-guard_lead, lead_task[s](i));
                        const double hi = std::max(guard_lead, lead_task[s](i));
                        if (next_lead_task(i) < lo - 1e-10 || next_lead_task(i) > hi + 1e-10)
                            reduction = std::min(reduction, compliance_detail::commandLeadScale(
                                lead_task[s](i), delta, guard_lead));
                        if (!free_drag)
                        {
                            const double travel_limit = i < 3 ? hybrid_force_xmax_lin_ : hybrid_force_xmax_ang_;
                            reduction = std::min(reduction, compliance_detail::commandLeadScale(
                                arms_[s].force_vdisp(i), increment_task(i), travel_limit));
                        }
                    }
                }
                if (reduction >= 1.0 - 1e-9) break;
                // A small margin absorbs curvature between the two FK samples.
                scale *= std::max(0.0, reduction * 0.99);
                if (attempt == 8) scale = 0.0;  // final pass verifies a continuous hold
            }
        }
        catch (const std::exception& error)
        {
            return stopForWorkspaceViolation(std::string("servo guard FK failed: ") + error.what());
        }
        for (int s = 0; s < 2; ++s)
        {
            auto& a = arms_[s];
            if (a.joint_count == 0) continue;
            a.servo_limited = scale < 1.0 - 1e-6;
            a.command_lead = difference(after[s], measured[s]);
            a.cmd_pose = after[s];
            const size_t offset = arm_offset_ + (s == 0 ? 0 : arms_[0].joint_count);
            a.qdot_prev.resize(static_cast<Eigen::Index>(a.joint_count));
            for (size_t j = 0; j < a.joint_count; ++j)
                a.qdot_prev(static_cast<Eigen::Index>(j)) = (hold_positions_[offset+j] - previous[offset+j]) / dt;
            const Vec6 increment_task = to_task_frame(
                taskFrameRotation(s).transpose(), increment[s]);
            const auto& selection = task_selection_[s];
            const bool free_drag = isFreeDragMode(s);
            for (int i = 0; i < 6; ++i)
            {
                if (i >= static_cast<int>(selection.size()) ||
                    selection[i] < 0.5) continue;
                if (free_drag) a.force_vdisp(i) = 0.0;
                else a.force_vdisp(i) += increment_task(i);
                if (a.servo_limited)
                {
                    a.v_des_filt(i) = increment_task(i) / dt;
                    a.force_integral(i) *= std::max(0.0, 1.0 - hybrid_force_ki_leak_ * dt);
                }
            }
        }
        if (waist_index_ >= 0 && static_cast<size_t>(waist_index_) < hold_positions_.size())
            waist_command_ = hold_positions_[static_cast<size_t>(waist_index_)];
        if (scale < 1.0 - 1e-6 && node_)
        {
            static rclcpp::Clock guard_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(node_->get_logger(), guard_clock, 1000,
                "COMPLIANCE servo guard: path scale=%.3f lead L=[%.6f %.6f %.6f %.4f %.4f %.4f] "
                "R=[%.6f %.6f %.6f %.4f %.4f %.4f] (m/rad), outer rate<=%.3f/s",
                scale, arms_[0].command_lead(0), arms_[0].command_lead(1), arms_[0].command_lead(2),
                arms_[0].command_lead(3), arms_[0].command_lead(4), arms_[0].command_lead(5),
                arms_[1].command_lead(0), arms_[1].command_lead(1), arms_[1].command_lead(2),
                arms_[1].command_lead(3), arms_[1].command_lead(4), arms_[1].command_lead(5), servoOuterRate());
        }
        return true;
    }

    RobotState StateCompliance::makeRobotState(bool measured) const
    {
        RobotState state = commandRobotState(hold_positions_);
        const size_t total = arms_[0].joint_count + arms_[1].joint_count;
        Eigen::VectorXd q_all(static_cast<Eigen::Index>(total));
        const auto& pos_if = ctrl_interfaces_.joint_position_state_interface_;
        for (size_t i = 0; i < total; ++i)
        {
            // arm_offset_：全身控制器里腰/头关节排在手之前（WBC 为 4）。
            const size_t j = arm_offset_ + i;
            const double fallback = j < hold_positions_.size() ? hold_positions_[j] : 0.0;
            if (measured && j < pos_if.size())
                q_all(static_cast<Eigen::Index>(i)) =
                    pos_if[j].get().get_optional().value_or(fallback);
            else
                q_all(static_cast<Eigen::Index>(i)) = fallback;
        }
        if (arms_[0].joint_count > 0)
            state.leftArmJoints = q_all.head(static_cast<Eigen::Index>(arms_[0].joint_count));
        if (arms_[1].joint_count > 0)
            state.rightArmJoints = q_all.tail(static_cast<Eigen::Index>(arms_[1].joint_count));
        if (measured)
        {
            state.auxiliaryJoints.clear();
            const size_t n_aux = std::min(pos_if.size(), controller_joint_names_.size());
            const size_t arm_end = arm_offset_ + arms_[0].joint_count + arms_[1].joint_count;
            state.auxiliaryJoints.reserve(n_aux);
            for (size_t j = 0; j < n_aux; ++j)
            {
                if (j >= arm_offset_ && j < arm_end) continue;
                const double fallback = j < hold_positions_.size() ? hold_positions_[j] : 0.0;
                state.auxiliaryJoints.emplace_back(
                    controller_joint_names_[j],
                    pos_if[j].get().get_optional().value_or(fallback));
            }
        }
        return state;
    }

    bool StateCompliance::computeToolGravityWrenchInSensorFrame(
        int side_index, const std::string& sensor_frame,
        Eigen::Matrix<double, 6, 1>& wrench_sensor,
        geometry_msgs::msg::TransformStamped& gravity_tf, std::string& status) const
    {
        wrench_sensor.setZero();
        if (!tf_buffer_ || sensor_frame.empty() || side_index < 0 || side_index > 1)
        {
            status = "TF buffer or sensor frame unavailable";
            return false;
        }

        const auto& dyn = arms_[side_index].dyn_param;
        if (dyn.size() < 4 || dyn[0] < 1e-6)
        {
            status = "payload missing/disabled: dyn_param needs mass and CoM";
            return false;
        }

        const double mass = dyn[0];
        const Eigen::Vector3d com_tcp(dyn[1] * 1e-3, dyn[2] * 1e-3, dyn[3] * 1e-3);

        geometry_msgs::msg::TransformStamped tf_sensor_from_tcp;
        geometry_msgs::msg::TransformStamped tf_world_from_sensor;
        Eigen::Matrix3d R_ws = Eigen::Matrix3d::Identity();
        bool have_r_ws = false;
        try
        {
            // Tool CoM is normally expressed in the TCP frame.  Some models
            // expose only *_eef; use it as a compatible fallback.
            const std::array<const char*, 2> tool_frames = {
                kTcpFrame[side_index], side_index == 0 ? "left_eef" : "right_eef"};
            bool have_tool_tf = false;
            for (const char* tool_frame : tool_frames)
            {
                try
                {
                    tf_sensor_from_tcp = tf_buffer_->lookupTransform(
                        sensor_frame, tool_frame, tf2::TimePointZero);
                    have_tool_tf = true;
                    break;
                }
                catch (const tf2::TransformException& error)
                {
                    status += "tool TF " + sensor_frame + " <- " + tool_frame + ": " + error.what() + "; ";
                }
            }
            if (!have_tool_tf) return false;

            // 优先用实时 Pinocchio FK 计算 base <- sensor（与关节采样同拍，
            // 消除手臂快速旋转时的 TF 滞后假重力），再叠加 world <- base 的外参 TF。
            if (kinematicsAvailable())
            {
                try
                {
                    const RobotState state = makeRobotState(/*measured=*/true);
                    const auto sensor_pose = kinematics_->computeFramePose(state, sensor_frame);
                    if (sensor_pose.rotationMatrix.allFinite())
                    {
                        const std::string base_frame =
                            teleop_base_frame_.empty() ? std::string("base_link") : teleop_base_frame_;
                        Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
                        std::string ref_frame = base_frame;
                        if (gravity_frame_ != base_frame && !gravity_frame_.empty())
                        {
                            try
                            {
                                const auto tf_wb = tf_buffer_->lookupTransform(
                                    gravity_frame_, base_frame, tf2::TimePointZero);
                                const auto& q_wb = tf_wb.transform.rotation;
                                R_wb = Eigen::Quaterniond(q_wb.w, q_wb.x, q_wb.y, q_wb.z)
                                           .normalized().toRotationMatrix();
                                ref_frame = tf_wb.header.frame_id;
                                tf_world_from_sensor.header.stamp = tf_wb.header.stamp;
                            }
                            catch (const tf2::TransformException&)
                            {
                                // world <- base 不可用时回退到 base_frame（水平地面假设）
                            }
                        }
                        R_ws = R_wb * sensor_pose.rotationMatrix;
                        const Eigen::Quaterniond q_ws(R_ws);
                        tf_world_from_sensor.header.frame_id = ref_frame + "(FK)";
                        tf_world_from_sensor.child_frame_id = sensor_frame;
                        tf_world_from_sensor.transform.rotation.x = q_ws.x();
                        tf_world_from_sensor.transform.rotation.y = q_ws.y();
                        tf_world_from_sensor.transform.rotation.z = q_ws.z();
                        tf_world_from_sensor.transform.rotation.w = q_ws.w();
                        have_r_ws = true;
                    }
                }
                catch (const std::exception&)
                {
                    // sensor_frame 不在 Pinocchio 模型里时回退到完整 TF 查询
                }
            }

            if (!have_r_ws)
            {
                try
                {
                    tf_world_from_sensor =
                        tf_buffer_->lookupTransform(gravity_frame_, sensor_frame,
                                                    tf2::TimePointZero);
                }
                catch (const tf2::TransformException& error)
                {
                    status += "reference TF " + gravity_frame_ + " <- " + sensor_frame +
                        ": " + error.what() + "; trying base_link; ";
                    tf_world_from_sensor =
                        tf_buffer_->lookupTransform("base_link", sensor_frame,
                                                    tf2::TimePointZero);
                }
                const auto& q_ws = tf_world_from_sensor.transform.rotation;
                R_ws = Eigen::Quaterniond(q_ws.w, q_ws.x, q_ws.y, q_ws.z).toRotationMatrix();
                have_r_ws = true;
            }
        }
        catch (const tf2::TransformException& error)
        {
            status += "reference TF base_link <- " + sensor_frame + ": " + error.what();
            return false;
        }
        gravity_tf = tf_world_from_sensor;
        status += "using tool=" + tf_sensor_from_tcp.child_frame_id +
            " reference=" + tf_world_from_sensor.header.frame_id;

        const auto& q_st = tf_sensor_from_tcp.transform.rotation;
        Eigen::Matrix3d R_st =
            Eigen::Quaterniond(q_st.w, q_st.x, q_st.y, q_st.z).toRotationMatrix();
        Eigen::Vector3d t_st(tf_sensor_from_tcp.transform.translation.x,
                             tf_sensor_from_tcp.transform.translation.y,
                             tf_sensor_from_tcp.transform.translation.z);
        const Eigen::Vector3d com_s = R_st * com_tcp + t_st;

        const Eigen::Vector3d F_world(0.0, 0.0, -mass * gravity_accel_);
        const Eigen::Vector3d F_s = R_ws.transpose() * F_world;
        const Eigen::Vector3d tau_s = com_s.cross(F_s);

        wrench_sensor << F_s, tau_s;
        return true;
    }

    Eigen::Matrix<double, 6, 1>
    StateCompliance::wrenchToBase(int side_index,
                                   const std::string& sensor_frame,
                                   const std::array<double, 6>& wrench_ee) const
    {
        // 转换到基座系并平移力矩参考点：
        // 优先用同一份实时关节快照的 Pinocchio FK 计算 sensor 与 tcp，
        // 避免异步 TF(TimePointZero) 与实时 FK 混用导致运动中 (p_sensor-p_tcp)×F 假力矩。
        if (side_index < 0 || side_index > 1 || !kinematics_)
            throw std::runtime_error("COMPLIANCE wrench transform requires arm kinematics");
        const RobotState state = makeRobotState(/*measured=*/true);
        const auto tcp = kinematics_->computeSingleEndEffectorPose(state, kArmName[side_index]);
        Eigen::Matrix<double, 6, 1> wrench;
        for (int i = 0; i < 6; ++i) wrench(i) = wrench_ee[i];
        try
        {
            const auto sensor = kinematics_->computeFramePose(state, sensor_frame);
            const Eigen::Vector3d force = sensor.rotationMatrix * wrench.head<3>();
            Eigen::Matrix<double, 6, 1> result;
            result << force, sensor.rotationMatrix * wrench.tail<3>() +
                (sensor.position - tcp.position).cross(force);
            return result;
        }
        catch (const std::exception&)
        {
            if (!tf_buffer_) throw;
        }
        return compliance_detail::transformWrench(
            *tf_buffer_, teleop_base_frame_.empty() ? "base_link" : teleop_base_frame_,
            sensor_frame, tcp.position, wrench);
    }

    bool StateCompliance::stampedPoseToBase(
        const geometry_msgs::msg::PoseStamped& msg,
        geometry_msgs::msg::Pose& pose_base) const
    {
        if (!tf_buffer_) return false;

        std::string target_frame;
        {
            std::lock_guard<std::mutex> lk(path_config_mutex_);
            target_frame = path_base_frame_cached_;
        }
        if (target_frame.empty()) target_frame = "base_link";
        if (msg.header.frame_id == target_frame)
        {
            pose_base = msg.pose;
            return true;
        }

        geometry_msgs::msg::TransformStamped tf;
        try
        {
            tf = tf_buffer_->lookupTransform(
                target_frame, msg.header.frame_id, msg.header.stamp,
                rclcpp::Duration::from_seconds(0.1));
        }
        catch (const tf2::TransformException&)
        {
            return false;
        }

        tf2::doTransform(msg.pose, pose_base, tf);
        return true;
    }

    bool StateCompliance::updateTargetFromPose(
        bool is_left, const geometry_msgs::msg::Pose& pose_base)
    {
        if (!kinematicsAvailable()) return false;

        EndEffectorPose tgt;
        tgt.position << pose_base.position.x, pose_base.position.y, pose_base.position.z;
        tgt.setQuaternion(Eigen::Quaterniond(pose_base.orientation.w,
                                              pose_base.orientation.x,
                                              pose_base.orientation.y,
                                              pose_base.orientation.z).normalized());


        ArmSide& a = arm(is_left);
        a.target = tgt;
        a.target_valid = true;
        ++a.target_updates;
        return true;
    }

    // ─────────────────── 连续路径：规划 / 回放 / 抢占 ───────────────────

    bool StateCompliance::onPathMessage(
        bool is_left, const arms_ros2_control_msgs::msg::CompliancePath& msg,
        std::string* summary_out, std::string* reason_out)
    {
        if (!node_ || !kinematicsAvailable())
        {
            if (reason_out) *reason_out = "kinematics 未就绪";
            return false;
        }

        // 日志和面板上报必须说同一句话，所以统一走这里。
        // 拒绝时同时回填 reason_out，让服务调用能同步拿到原因。
        const auto reject = [&](const std::string& why)
        {
            RCLCPP_ERROR(node_->get_logger(), "COMPLIANCE path: %s rejected (%s)",
                         kArmName[is_left ? 0 : 1], why.c_str());
            recordPathEvent(is_left, "rejected", why);
            if (reason_out) *reason_out = why;
            return false;
        };

        if (!teleop_enable_)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "COMPLIANCE path: %s ignored (compliance_teleop_enable=false)",
                                 kArmName[is_left ? 0 : 1]);
            recordPathEvent(is_left, "rejected", "compliance_teleop_enable=false");
            if (reason_out) *reason_out = "compliance_teleop_enable=false";
            return false;
        }
        if (msg.points.empty() || msg.points.size() % 7 != 0)
        {
            return reject("points 必须是 7 的整数倍，收到 " + std::to_string(msg.points.size()));
        }

        // ── 轨迹设置回退：消息里「空 / 0」的字段用 /<arm>_compliance_path_settings
        //    存的值补上（消息永远优先，所以不设设置 = 旧行为）。
        // 在锁下快照跨线程共享的配置，避免与控制线程 updateParam() / 服务回调竞争。
        PathSettings st;
        double path_vmax = 0.0;
        std::string base_frame;
        {
            std::lock_guard<std::mutex> lk(path_config_mutex_);
            st = path_settings_[is_left ? 0 : 1];
            path_vmax = path_vmax_cached_;
            base_frame = path_base_frame_cached_;
        }
        const std::string frame =
            msg.header.frame_id.empty() ? st.frame_id : msg.header.frame_id;

        const size_t count = msg.points.size() / 7;
        if (count > compliance_detail::PathPlan::kMaxWaypoints)
        {
            return reject("角点 " + std::to_string(count) + " 超过上限 " +
                          std::to_string(compliance_detail::PathPlan::kMaxWaypoints));
        }

        // 角点逐点转到控制系（与 stamped 目标同一套 TF 语义）
        std::vector<compliance_detail::PathWaypoint> waypoints;
        waypoints.reserve(count);
        for (size_t k = 0; k < count; ++k)
        {
            geometry_msgs::msg::PoseStamped stamped;
            // 只取 frame_id：路径是规划量不是测量量，TF 用最新可用值（stamp=0），
            // 免得消息本身过旧（>TF 缓存时长）导致整条路径被拒。
            stamped.header.frame_id = frame;
            stamped.pose.position.x = msg.points[7 * k + 0];
            stamped.pose.position.y = msg.points[7 * k + 1];
            stamped.pose.position.z = msg.points[7 * k + 2];
            stamped.pose.orientation.x = msg.points[7 * k + 3];
            stamped.pose.orientation.y = msg.points[7 * k + 4];
            stamped.pose.orientation.z = msg.points[7 * k + 5];
            stamped.pose.orientation.w = msg.points[7 * k + 6];

            geometry_msgs::msg::Pose pose_base;
            if (!stampedPoseToBase(stamped, pose_base))
            {
                return reject("第 " + std::to_string(k + 1) + " 个角点 TF " + frame +
                              " → base 失败");
            }
            compliance_detail::PathWaypoint wp;
            wp.position << pose_base.position.x, pose_base.position.y, pose_base.position.z;
            wp.orientation = Eigen::Quaterniond(pose_base.orientation.w, pose_base.orientation.x,
                                                pose_base.orientation.y, pose_base.orientation.z);
            waypoints.push_back(wp);
        }

        // 圆弧段（MoveC）：kinds 与端点一一对应，via 按圆弧出现顺序排列。
        // 开链路径的第 0 个端点是起点，它的 kind 不参与建段。
        if (!msg.kinds.empty() && msg.kinds.size() != count)
        {
            return reject("kinds 长度 " + std::to_string(msg.kinds.size()) + " 与角点数 " +
                          std::to_string(count) + " 不一致");
        }
        if (msg.via.size() % 3 != 0)
        {
            return reject("via 必须是 3 的整数倍，收到 " + std::to_string(msg.via.size()));
        }
        const size_t via_count = msg.via.size() / 3;
        size_t via_slot = 0;
        for (size_t k = 0; k < count; ++k)
        {
            if (k == 0 && !msg.closed) continue;
            if (k >= msg.kinds.size() || msg.kinds[k] != 1) continue;
            if (via_slot >= via_count)
            {
                return reject("第 " + std::to_string(k + 1) + " 个角点是圆弧，但缺少 via 点");
            }
            geometry_msgs::msg::PoseStamped via_stamped;
            via_stamped.header.frame_id = frame;
            via_stamped.pose.position.x = msg.via[3 * via_slot + 0];
            via_stamped.pose.position.y = msg.via[3 * via_slot + 1];
            via_stamped.pose.position.z = msg.via[3 * via_slot + 2];
            via_stamped.pose.orientation.w = 1.0;
            geometry_msgs::msg::Pose via_base;
            if (!stampedPoseToBase(via_stamped, via_base))
            {
                return reject("第 " + std::to_string(via_slot + 1) + " 个 via 点 TF " +
                              frame + " → base 失败");
            }
            waypoints[k].kind = 1;
            waypoints[k].via << via_base.position.x, via_base.position.y,
                via_base.position.z;
            ++via_slot;
        }
        if (via_slot != via_count)
        {
            return reject("via 点个数（" + std::to_string(via_count) + "）多于圆弧段（" +
                          std::to_string(via_slot) + "）");
        }

        compliance_detail::PathPlanLimits limits;
        limits.blend_radius = msg.blend_radius;
        // speed / accel / lat_accel / duration / loops：「0 = 用设置里的默认值」
        limits.speed = msg.speed > 0.0 ? msg.speed : st.speed;
        limits.accel = msg.accel > 0.0 ? msg.accel : st.accel;
        limits.lat_accel = msg.lat_accel > 0.0 ? msg.lat_accel : st.lat_accel;
        limits.duration = msg.duration > 0.0 ? msg.duration : st.duration;
        limits.loops = std::max(1, msg.loops > 0 ? static_cast<int>(msg.loops) : st.loops);
        limits.closed = msg.closed;
        limits.dwell = path_corner_dwell_;
        limits.jerk = path_jerk_;
        // 轨迹速度不得超过控制器自己的平移速度上限（否则 QP 会整组缩放，
        // 前馈与实际速度不一致 —— 前馈是开环量，必须与规划速度严格一致）。
        if (path_vmax > 0.0)
        {
            // 硬上限：duration 反解之后 PathPlan 还会再检查一次（超了就拒绝）
            limits.max_speed = path_vmax;
            if (limits.speed > 0.0) limits.speed = std::min(limits.speed, path_vmax);
        }

        compliance_detail::PathPlan plan;
        const std::string reason = plan.build(waypoints, limits);
        if (!reason.empty()) return reject(reason);

        // 路径已接受：先把「将要跑的轨迹」画到 RViz（圆弧按真实几何采样）。
        // plan 内的全部角点已转到控制参考系 base_frame，预览 marker 必须用 base_frame，
        // 不能用输入消息的原始 frame_id（否则跨坐标系下发时预览会画偏）。
        publishPathPreview(is_left, plan, base_frame);

        {
            std::lock_guard<std::mutex> lk(path_mutex_);
            arm(is_left).pending_path = plan;   // 控制线程下一周期拷入 path
            arm(is_left).pending_path_valid = true;
        }

        const std::string summary = describePlan(plan);
        recordPathEvent(is_left, "queued", summary);
        RCLCPP_INFO(node_->get_logger(), "COMPLIANCE path: %s queued — %s",
                    kArmName[is_left ? 0 : 1], summary.c_str());
        if (summary_out) *summary_out = summary;
        return true;
    }

    void StateCompliance::recordPathEvent(bool is_left, const char* state,
                                          const std::string& message)
    {
        std::lock_guard<std::mutex> lk(path_event_mutex_);
        ArmSide& a = arm(is_left);
        a.path_event_state = state;
        a.path_event_message = message;
        ++a.path_event_sequence;
    }

    void StateCompliance::cancelPath(bool is_left, const char* reason)
    {
        ArmSide& a = arm(is_left);
        a.target_twist.setZero();
        // 只清标志、不清规划：PathPlan 是 61 KB，留给下一次下发覆盖，
        // 抢占路径上不做无谓的大块内存写。
        if (!a.path_active) return;
        a.path_active = false;
        path_progress_[is_left ? 0 : 1].active.store(false, std::memory_order_relaxed);
        a.path_prologue_duration = 0.0;
        a.path_track_error_time = 0.0;
        recordPathEvent(is_left, "cancelled", reason);
        if (node_)
            RCLCPP_INFO(node_->get_logger(), "COMPLIANCE path: %s cancelled (%s)",
                        kArmName[is_left ? 0 : 1], reason);
    }

    void StateCompliance::updatePathTarget(bool is_left, const EndEffectorPose& current,
                                           const rclcpp::Time& time, double dt)
    {
        ArmSide& a = arm(is_left);
        PathProgress& prog = path_progress_[is_left ? 0 : 1];

        // Action 取消：executor 线程只置标志，停路径在这里做 ——
        // cancelPath 会写 path_active，不能让两个线程同时碰。
        if (path_cancel_requested_[is_left ? 0 : 1].exchange(false))
        {
            if (a.path_active) cancelPath(is_left, "action cancel");
        }

        // 关闭遥操作 = 不接受任何外部目标：排队/正在回放的路径一起作废，
        // 避免"重新打开后突然自己动起来"。
        if (!teleop_enable_)
        {
            {
                std::lock_guard<std::mutex> lk(path_mutex_);
                a.pending_path_valid = false;
            }
            if (a.path_active) cancelPath(is_left, "compliance_teleop_enable=false");
            a.target_twist.setZero();
            return;
        }

        // ① 换入新规划（订阅线程已规划好，这里只做一次值拷贝）
        bool start_requested = false;
        {
            std::lock_guard<std::mutex> lk(path_mutex_);
            if (a.pending_path_valid)
            {
                a.path = a.pending_path;
                a.pending_path_valid = false;
                start_requested = true;
            }
        }

        if (start_requested)
        {
            a.path_active = a.path.valid();
            a.path_done_logged = false;
            a.path_track_error_time = 0.0;
            a.target_twist.setZero();
            if (!a.path_active) return;

            a.path_t0 = time.seconds();
            a.path_t_last = 0.0;

            // 从当前目标衔接路径起点；但存在平移力控轴时 a.target 的力轴
            // 分量不被位置环跟踪（力控接近后可与实测相差几十 mm），若仍从
            // a.target 起步，入段会先跑一大段无效的“力轴目标”；用当前实测
            // 位置作为入段起点，路径从机器人实际所在处直接开始。
            const auto& sel_for_prologue = taskSelectionFor(is_left);
            bool has_force_translation_axis = false;
            for (int i = 0; i < 3; ++i)
            {
                if (i < static_cast<int>(sel_for_prologue.size()) &&
                    sel_for_prologue[static_cast<size_t>(i)] > 0.5)
                    has_force_translation_axis = true;
            }
            const Eigen::Vector3d goal = a.path.start_position();
            const Eigen::Vector3d from = has_force_translation_axis
                ? current.position
                : (a.target_valid
                       ? (a.target.position + a.surface_orientation_position_bias)
                       : current.position);
            // 路径启动时把起点贴合残留的枢轴位置偏置交接给入段起点并清零重锚：
            // 路径段若开启 align_during_path 则从 0 起按偏置增量绕接触点补偿，
            // 未开启时全程为 0，路径结束瞬间与终点目标完全连续无跳变。
            a.surface_orientation_position_bias.setZero();
            a.surface_orientation_position_bias_anchor.setZero();
            a.surface_orientation_pivot_bias_anchor = a.surface_orientation_bias;
            a.surface_orientation_pivot_anchor_valid = false;
            const Eigen::Quaterniond from_q =
                a.target_valid ? a.target.quaternion : current.quaternion;
            a.path_prologue_distance = (goal - from).norm();
            if (a.path_prologue_distance < 1e-3)
            {
                a.path_prologue_distance = 0.0;
                a.path_prologue_duration = 0.0;
            }
            else
            {
                a.path_prologue_from = from;
                a.path_prologue_from_q = from_q;
                a.path_prologue_dir = (goal - from) / a.path_prologue_distance;
                a.path_prologue_duration = compliance_detail::PathPlan::trapezoid_duration(
                    a.path_prologue_distance, a.path.speed(), a.path.accel());
                // 入段的姿态变化率（slerp 均分在整段直线上）
                Eigen::Quaterniond rel = a.path.start_orientation() *
                                         a.path_prologue_from_q.conjugate();
                if (rel.w() < 0.0) rel.coeffs() *= -1.0;
                const double vec_norm = rel.vec().norm();
                const double angle = 2.0 * std::atan2(vec_norm, rel.w());
                a.path_prologue_omega_per_m.setZero();
                if (vec_norm > 1e-12 && angle > 1e-9)
                    a.path_prologue_omega_per_m =
                        rel.vec() / vec_norm * (angle / a.path_prologue_distance);
            }
            // 入段和回放合并成一个 "playing" 状态：入段只是回放的前缀，
            // 面板不需要区分两个阶段，文案里说清楚就够了。
            char summary[192];
            if (a.path_prologue_duration > 0.0)
            {
                std::snprintf(summary, sizeof(summary),
                              "入段 %.1f mm / %.2f s，然后回放 %.2f s × %d 趟",
                              a.path_prologue_distance * 1000.0, a.path_prologue_duration,
                              a.path.duration(), a.path.loops());
            }
            else
            {
                std::snprintf(summary, sizeof(summary), "回放中：%.2f s × %d 趟（已在起点）",
                              a.path.duration(), a.path.loops());
            }
            recordPathEvent(is_left, "playing", summary);
            // Action feedback 用的进度基准（入段时长 + 回放总时长）
            prog.prologue.store(a.path_prologue_duration, std::memory_order_relaxed);
            prog.total.store(a.path.duration(), std::memory_order_relaxed);
            prog.time.store(0.0, std::memory_order_relaxed);
            prog.active.store(true, std::memory_order_relaxed);
            if (node_)
                RCLCPP_INFO(node_->get_logger(), "COMPLIANCE path: %s start — %s",
                            kArmName[is_left ? 0 : 1], summary);
        }

        if (!a.path_active)
        {
            prog.active.store(false, std::memory_order_relaxed);
            a.target_twist.setZero();
            return;
        }

        const double raw_t = time.seconds() - a.path_t0;
        if (!std::isfinite(raw_t))
        {
            cancelPath(is_left, "时钟无效");
            a.target_twist.setZero();
            return;
        }
        // 时钟回跳（sim time 重置 / NTP 校时）绝不能被钳成 0 —— 那等于让目标
        // 瞬移回路径起点、把手臂往回拽。直接判失效停掉回放。
        if (raw_t < a.path_t_last - 2.0 * std::max(dt, 1e-6))
        {
            cancelPath(is_left, "时钟回跳（路径时间倒退）");
            a.target_twist.setZero();
            a.target = current;
            a.target_valid = true;
            a.pos_integral.setZero();
            return;
        }
        a.path_t_last = raw_t;
        const double t = std::max(raw_t, 0.0);

        // 持续落后且实测速度不足时终止回放。
        const double eff_rate = std::max(servoPositionOuterRate(), 0.1);
        const double ramp_lag = a.path.speed() / eff_rate;
        const double track_limit = std::max({kPathTrackErrorLimit,
                                             kPathTrackLeadTime * a.path.accel(),
                                             1.5 * ramp_lag});
        auto commitTarget = [&](bool guard) -> void {
            ++a.target_updates;
            const Eigen::Matrix3d R_t_b = taskFrameRotation(is_left ? 0 : 1).transpose();
            // 只统计位控轴的跟踪误差（固定任务轴系）。路径期间若开启贴合枢轴
            // 补偿，实际跟踪目标为 a.target.position + surface_orientation_position_bias，
            // 必须按实际目标比较，避免姿态调整被误判为“跟不上”。
            Eigen::Vector3d delta = R_t_b * (
                a.target.position + a.surface_orientation_position_bias - current.position);
            int counted = 0;
            const auto& selection = taskSelectionFor(is_left);
            for (int i = 0; i < 3; ++i)
            {
                const bool force_axis =
                    i < static_cast<int>(selection.size()) && selection[i] > 0.5;
                if (force_axis) delta(i) = 0.0;
                else ++counted;
            }
            if (counted == 0)
            {
                // 三个平移轴全是力控：没有位置跟踪可言，不做判据。
                a.path_track_error_time = 0.0;
                return;
            }
            // 入段暂不检查跟踪滞后。
            if (!guard)
            {
                a.path_track_error_time = 0.0;
                return;
            }
            const double error = delta.norm();
            if (error <= track_limit)
            {
                a.path_track_error_time = std::max(0.0, a.path_track_error_time - dt);
                return;
            }
            // 手臂**在动**就不算跟不上：超前量不随时间发散，闭环迟早收敛。
            // 这一条专门消掉"我本来就有误差"被误判成"走不到"的情况。
            {
                const double v_cmd = (R_t_b * a.target_twist.head<3>()).norm();
                double v_act = 0.0;
                if (a.measured_prev_valid && a.measured_velocity.allFinite())
                {
                    Eigen::Vector3d va = R_t_b * a.measured_velocity.head<3>();
                    const auto& selection = taskSelectionFor(is_left);
                    for (int i = 0; i < 3; ++i)
                        if (i < static_cast<int>(selection.size()) &&
                            selection[i] > 0.5)
                            va(i) = 0.0;
                    v_act = va.norm();
                }
                if (v_cmd <= kPathTrackMinSpeed ||
                    v_act >= kPathTrackProgressRatio * v_cmd)
                {
                    a.path_track_error_time = std::max(0.0, a.path_track_error_time - dt);
                    return;
                }
            }
            a.path_track_error_time += dt;
            if (a.path_track_error_time <= kPathTrackErrorTime) return;
            if (node_)
                RCLCPP_ERROR(node_->get_logger(),
                             "COMPLIANCE path: %s aborted — 位控轴(共 %d 个)目标超前 %.1f mm"
                             "（上限 %.1f mm = max(%.0f mm 下限, %.0f mm 加速余量, "
                             "1.5×v/K=%.1f mm)，v=%.0f mm/s a=%.3f m/s²）持续 %.2f s 且实测"
                             "末端速度只有指令的 %.0f%%（<%.0f%% 即判为没在跟），停在当前实测位姿",
                             kArmName[is_left ? 0 : 1], counted, error * 1000.0,
                             track_limit * 1000.0, kPathTrackErrorLimit * 1000.0,
                             kPathTrackLeadTime * a.path.accel() * 1000.0,
                             1.5 * ramp_lag * 1000.0,
                             a.path.speed() * 1000.0, a.path.accel(),
                             a.path_track_error_time,
                             100.0 * (a.measured_prev_valid
                                          ? a.measured_velocity.head<3>().norm() /
                                                std::max(a.target_twist.head<3>().norm(), 1e-6)
                                          : 0.0),
                             100.0 * kPathTrackProgressRatio);
            cancelPath(is_left, "跟不上（目标在跑但手臂不动）");
            a.target = current;
            a.target_valid = true;
            a.target_twist.setZero();
            a.pos_integral.setZero();
            a.path_track_error_time = 0.0;
        };

        // ② 入段直线（同一条梯形速度曲线，前馈同样有效）
        if (a.path_prologue_duration > 0.0 && t < a.path_prologue_duration)
        {
            const double v = a.path.speed();
            const double acc = a.path.accel();
            const double travelled = compliance_detail::PathPlan::trapezoid_distance(
                t, a.path_prologue_distance, v, acc);
            const double frac = std::clamp(travelled / a.path_prologue_distance, 0.0, 1.0);
            const double speed_now = compliance_detail::PathPlan::trapezoid_speed(
                t, a.path_prologue_distance, v, acc);
            a.target.position = a.path_prologue_from +
                                (a.path.start_position() - a.path_prologue_from) * frac;
            a.target.setQuaternion(
                a.path_prologue_from_q.slerp(frac, a.path.start_orientation()).normalized());
            a.target_valid = true;
            a.target_twist.setZero();
            a.target_twist.head<3>() = a.path_prologue_dir * speed_now;
            a.target_twist.tail<3>() = a.path_prologue_omega_per_m * speed_now;
            commitTarget(/*guard=*/false);   // 入段不判"跟不上"，理由见 commitTarget
            return;
        }

        // ③ 路径回放
        const double path_time = t - a.path_prologue_duration;
        prog.time.store(std::max(0.0, path_time), std::memory_order_relaxed);
        compliance_detail::PathSample sample;
        a.path.sample(path_time, sample);
        a.target.position = sample.position;
        a.target.setQuaternion(sample.orientation.normalized());
        a.target_valid = true;
        a.target_twist = sample.target_twist;

        if (path_time >= a.path.duration())
        {
            a.path_active = false;
            prog.active.store(false, std::memory_order_relaxed);
            prog.time.store(a.path.duration(), std::memory_order_relaxed);
            a.target_twist.setZero();
            if (!a.path_done_logged)
            {
                a.path_done_logged = true;
                recordPathEvent(is_left, "done", "已完成，目标保持在终点");
                if (node_)
                    RCLCPP_INFO(node_->get_logger(),
                                "COMPLIANCE path: %s done (%.2f s × %d 趟)，目标保持在终点",
                                kArmName[is_left ? 0 : 1], a.path.duration(), a.path.loops());
            }
        }
        else
        {
            commitTarget(/*guard=*/true);
        }
    }

    void StateCompliance::setCollisionModel(const pinocchio::Model& model,
                                            const pinocchio::GeometryModel& geometry,
                                            const std::vector<std::string>& joint_names,
                                            double minimum_distance)
    {
        collision_threshold_ =
            std::isfinite(minimum_distance) && minimum_distance > 0.0 ? minimum_distance : 0.0;
        const std::vector<std::string>& names =
            joint_names.empty() ? controller_joint_names_ : joint_names;
        const bool ok = collision_.configure(model, geometry, names);
        if (node_)
        {
            if (ok)
            {
                RCLCPP_INFO(node_->get_logger(),
                            "COMPLIANCE: collision avoidance model ready (%zu pairs, %zu joints)",
                            collision_.pairCount(), names.size());
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(),
                            "COMPLIANCE: collision model NOT available "
                            "(no collision pairs / joint-name mismatch); "
                            "avoidance and the stop guard stay inactive.");
            }
        }
    }

    void StateCompliance::fillVelocityMap(std::vector<Eigen::Index>& dst, size_t dst_offset,
                                          size_t offset, size_t nq) const
    {
        const auto& velocity_map = collision_.velocityMap();
        for (size_t i = 0; i < nq && dst_offset + i < dst.size(); ++i)
        {
            const size_t controller_index = offset + i;
            dst[dst_offset + i] =
                controller_index < velocity_map.size() ? velocity_map[controller_index] : -1;
        }
    }

    void StateCompliance::updateCollisionConstraints(double dt)
    {
        if (!collision_.ready()) return;
        collision_eval_elapsed_ += dt;
        if (collision_distance_valid_ && collision_eval_elapsed_ < collision_check_period_) return;
        collision_eval_elapsed_ = 0.0;

        collision_.setJointPositions(hold_positions_);
        // 约束条数上限：同一时刻真正贴得很近的对很少，超过 4 条也不该同时压进来。
        collision_min_distance_ = collision_.evaluate(
            collision_activate_distance_, 4, collision_constraints_,
            static_cast<std::size_t>(collision_max_pairs_), collision_budget_us_);
        // 缓存评估构型和原始距离，供周期内预测。
        collision_eval_positions_ = hold_positions_;
        collision_eval_distances_.resize(collision_constraints_.size());
        for (std::size_t k = 0; k < collision_constraints_.size(); ++k)
            collision_eval_distances_[k] = collision_constraints_[k].distance;
        collision_distance_valid_ = true;
    }

    void StateCompliance::updatePredictedCollisionDistances()
    {
        if (!collision_.ready() || !collision_distance_valid_ ||
            collision_constraints_.empty() ||
            collision_eval_positions_.size() != hold_positions_.size())
        {
            return;
        }
        for (std::size_t k = 0; k < collision_constraints_.size(); ++k)
        {
            auto& constraint = collision_constraints_[k];
            // 始终从**本次刷新时的原始距离**推进，避免逐周期累加。
            const double base = k < collision_eval_distances_.size()
                ? collision_eval_distances_[k] : constraint.distance;
            const double predicted = collision_.predictDistance(
                constraint.gradient, base, collision_eval_positions_, hold_positions_);
            if (std::isfinite(predicted)) constraint.distance = predicted;
        }
    }

    Eigen::VectorXd StateCompliance::solveVelocityWithCollision(
        const Eigen::MatrixXd& J, const Eigen::VectorXd& v_des,
        const Eigen::VectorXd& lambda,
        const Eigen::VectorXd* vmax_up, const Eigen::VectorXd* vmax_dn,
        const std::vector<Eigen::Index>& qp_to_model_v)
    {
        const bool box = vmax_up && vmax_dn;
        static const std::vector<CollisionAvoidance::Constraint> kNoConstraints;
        const auto& constraints =
            collision_avoid_enabled_ ? collision_constraints_ : kNoConstraints;

        // 约束为空时 solveWithCollisionConstraints 返回的就是基线解（有盒 = 盒约束
        // QP，无盒 = DLS），所以这里只有一条路径，不需要单独的"未接入"分支。
        const Eigen::VectorXd x = compliance_detail::solveWithCollisionConstraints(
            J, v_des, lambda, vmax_up, vmax_dn, qp_to_model_v, constraints,
            collision_safe_distance_, collision_activate_distance_,
            collision_approach_vel_, collision_active_rows_, collision_soft_band_);

        if (node_ && collision_active_rows_ > 0 &&
            constraints.front().distance < collision_safe_distance_)
        {
            static rclcpp::Clock kCollisionClock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), kCollisionClock, 2000,
                "COMPLIANCE collision avoidance (%s): nearest pair %.3f m < safe %.3f m "
                "(%s | %s); approach capped at %.3f m/s",
                box ? "QP" : "DLS",
                constraints.front().distance, collision_safe_distance_,
                constraints.front().first_object.c_str(),
                constraints.front().second_object.c_str(),
                collision_approach_vel_);
        }
        return x;
    }
} // namespace arms_controller_common
