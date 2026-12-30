#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace base_pose_sim
{

struct Pose2D
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct Twist2D
{
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};

    [[nodiscard]] double linearNorm() const
    {
        return std::hypot(vx, vy);
    }

    [[nodiscard]] bool isZero(double eps = 1e-9) const
    {
        return std::abs(vx) <= eps && std::abs(vy) <= eps && std::abs(wz) <= eps;
    }
};

struct NormalizedOdom
{
    Pose2D pose{};
    Twist2D twist{};
    double stamp_sec{0.0};
    double recv_sec{0.0};
};

inline double wrapAnglePi(double angle)
{
    double wrapped = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (wrapped < 0.0)
    {
        wrapped += 2.0 * M_PI;
    }
    return wrapped - M_PI;
}

inline std::string toLowerCopy(std::string_view input)
{
    std::string out;
    out.reserve(input.size());
    for (char c : input)
    {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

class OdomNormalizer
{
public:
    struct Params
    {
        bool zero_origin{true};
        double max_stamp_skew{0.25};
        double distance_scale{1.0};
        double yaw_scale{1.0};
    };

    OdomNormalizer() = default;
    explicit OdomNormalizer(const Params& params) : params_(params) {}

    void configure(const Params& params)
    {
        params_ = params;
    }

    void reset()
    {
        initialized_ = false;
        origin_ = {};
    }

    [[nodiscard]] bool initialized() const
    {
        return initialized_;
    }

    std::optional<NormalizedOdom> update(
        double x,
        double y,
        double yaw,
        double vx,
        double vy,
        double wz,
        double stamp_sec,
        double recv_sec)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
            !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz) ||
            !std::isfinite(stamp_sec) || !std::isfinite(recv_sec))
        {
            return std::nullopt;
        }
        if (params_.max_stamp_skew > 0.0 && stamp_sec > 0.0 &&
            std::abs(recv_sec - stamp_sec) > params_.max_stamp_skew)
        {
            return std::nullopt;
        }

        if (!initialized_)
        {
            origin_ = params_.zero_origin ? Pose2D{x, y, yaw} : Pose2D{0.0, 0.0, 0.0};
            initialized_ = true;
        }

        const double dx = x - origin_.x;
        const double dy = y - origin_.y;
        const double c = std::cos(origin_.yaw);
        const double s = std::sin(origin_.yaw);

        NormalizedOdom out;
        out.pose.x = (c * dx + s * dy) * params_.distance_scale;
        out.pose.y = (-s * dx + c * dy) * params_.distance_scale;
        out.pose.yaw = wrapAnglePi(wrapAnglePi(yaw - origin_.yaw) * params_.yaw_scale);
        out.twist.vx = vx * params_.distance_scale;
        out.twist.vy = vy * params_.distance_scale;
        out.twist.wz = wz * params_.yaw_scale;
        out.stamp_sec = stamp_sec > 0.0 ? stamp_sec : recv_sec;
        out.recv_sec = recv_sec;
        return out;
    }

private:
    Params params_{};
    bool initialized_{false};
    Pose2D origin_{};
};

// Continuous deadzone (play operator) + complementary twist-predicted low-pass filter for TF pose.
// - While stationary: deadzone holds TF rock-still under +/-7..8 mm 10 Hz LiDAR SLAM jumps.
// - While moving: integrates smooth wheel-encoder twist for zero-lag physical motion and
//   applies slow complementary pose correction (move_tau_sec ~ 0.35 s) to reject 10 Hz
//   SLAM step jumps by >20x while eliminating long-term wheel odometry drift.
class PoseStabilizer
{
public:
    struct Params
    {
        bool enabled{true};
        bool use_twist_prediction{true};
        double idle_deadband_xy{0.010};    // [m] covers W2-019 +/-7.1 mm peak-to-peak jitter
        double idle_deadband_yaw{0.015};   // [rad] (~0.86 deg)
        double deadband_blend_sec{0.25};   // [s] smooth idle <-> moving deadband ramp
        double idle_tau_sec{0.35};         // [s] slow pull on excess beyond idle deadband
        double move_tau_sec{0.35};         // [s] complementary SLAM correction tau while moving
        double twist_lpf_tau_sec{0.038};   // [s] light LPF on odom twist (rejects 10.5 Hz W2-019 wz ripple)
        double large_error_xy{0.20};       // [m] fast-pull threshold for SLAM relocalization
        double large_error_yaw{0.35};      // [rad] fast-pull yaw threshold
        double large_error_tau_sec{0.05};  // [s] catch-up tau when error exceeds threshold
    };

    PoseStabilizer() = default;
    explicit PoseStabilizer(const Params& params) : params_(params) {}

    void configure(const Params& params)
    {
        params_ = params;
    }

    void reset()
    {
        initialized_ = false;
        pub_ = {};
        filtered_twist_ = {};
        blend_ = 1.0;
        last_time_sec_ = 0.0;
    }

    [[nodiscard]] double deadbandBlend() const
    {
        return blend_;
    }

    Pose2D update(const Pose2D& raw, bool stationary, double now_sec)
    {
        return update(raw, Twist2D{}, stationary, now_sec);
    }

    Pose2D update(const Pose2D& raw, const Twist2D& twist, bool stationary, double now_sec)
    {
        if (!initialized_)
        {
            pub_ = raw;
            filtered_twist_ = stationary ? Twist2D{} : twist;
            blend_ = stationary ? 1.0 : 0.0;
            last_time_sec_ = now_sec;
            initialized_ = true;
            return pub_;
        }

        const double dt = (now_sec > last_time_sec_) ? std::min(now_sec - last_time_sec_, 0.2) : 0.0;
        last_time_sec_ = now_sec;

        if (!params_.enabled)
        {
            pub_ = raw;
            return pub_;
        }

        const double target_blend = stationary ? 1.0 : 0.0;
        if (params_.deadband_blend_sec > 1e-6 && dt > 0.0)
        {
            const double max_step = dt / params_.deadband_blend_sec;
            blend_ += std::clamp(target_blend - blend_, -max_step, max_step);
        }
        else if (params_.deadband_blend_sec <= 1e-6)
        {
            blend_ = target_blend;
        }

        // Light low-pass filter on wheel-encoder twist suppresses W2-019's 10.5 Hz low-speed
        // wz oscillation (~3.5 rad/s^2 arm buzz) while preserving smooth physical motion tracking.
        if (stationary)
        {
            filtered_twist_ = {};
        }
        else if (params_.twist_lpf_tau_sec > 1e-6 && dt > 0.0)
        {
            const double alpha_tw = 1.0 - std::exp(-dt / params_.twist_lpf_tau_sec);
            filtered_twist_.vx += alpha_tw * (twist.vx - filtered_twist_.vx);
            filtered_twist_.vy += alpha_tw * (twist.vy - filtered_twist_.vy);
            filtered_twist_.wz += alpha_tw * (twist.wz - filtered_twist_.wz);
        }
        else if (dt > 0.0)
        {
            filtered_twist_ = twist;
        }

        // High-frequency physical motion prediction from filtered wheel-encoder twist.
        if (!stationary && params_.use_twist_prediction && dt > 0.0)
        {
            const double dyaw = filtered_twist_.wz * dt;
            const double mid_yaw = pub_.yaw + 0.5 * dyaw;
            const double c = std::cos(mid_yaw);
            const double s = std::sin(mid_yaw);
            pub_.x += (filtered_twist_.vx * c - filtered_twist_.vy * s) * dt;
            pub_.y += (filtered_twist_.vx * s + filtered_twist_.vy * c) * dt;
            pub_.yaw = wrapAnglePi(pub_.yaw + dyaw);
        }

        const double r_xy = std::max(0.0, params_.idle_deadband_xy) * blend_;
        const double r_yaw = std::max(0.0, params_.idle_deadband_yaw) * blend_;
        const double base_tau =
            std::max(0.0, params_.move_tau_sec + (params_.idle_tau_sec - params_.move_tau_sec) * blend_);

        const double ex = raw.x - pub_.x;
        const double ey = raw.y - pub_.y;
        const double dist = std::hypot(ex, ey);
        const double xy_tau =
            (params_.large_error_xy > 0.0 && dist > params_.large_error_xy)
                ? std::min(base_tau, std::max(0.0, params_.large_error_tau_sec))
                : base_tau;
        const double alpha_xy =
            (xy_tau > 1e-6 && dt > 0.0) ? (1.0 - std::exp(-dt / xy_tau)) : (dt > 0.0 ? 1.0 : 0.0);
        if (dist > r_xy && dist > 1e-12)
        {
            const double excess_ratio = (dist - r_xy) / dist;
            pub_.x += alpha_xy * excess_ratio * ex;
            pub_.y += alpha_xy * excess_ratio * ey;
        }

        const double eyaw = wrapAnglePi(raw.yaw - pub_.yaw);
        const double abs_yaw = std::abs(eyaw);
        const double yaw_tau =
            (params_.large_error_yaw > 0.0 && abs_yaw > params_.large_error_yaw)
                ? std::min(base_tau, std::max(0.0, params_.large_error_tau_sec))
                : base_tau;
        const double alpha_yaw =
            (yaw_tau > 1e-6 && dt > 0.0) ? (1.0 - std::exp(-dt / yaw_tau)) : (dt > 0.0 ? 1.0 : 0.0);
        if (abs_yaw > r_yaw)
        {
            const double excess_yaw = std::copysign(abs_yaw - r_yaw, eyaw);
            pub_.yaw = wrapAnglePi(pub_.yaw + alpha_yaw * excess_yaw);
        }

        return pub_;
    }

private:
    Params params_{};
    bool initialized_{false};
    Pose2D pub_{};
    Twist2D filtered_twist_{};
    double blend_{1.0};
    double last_time_sec_{0.0};
};

inline std::string extractJsonStringField(std::string_view json, std::string_view key)
{
    const std::string needle = "\"" + std::string(key) + "\"";
    const size_t key_pos = json.find(needle);
    if (key_pos == std::string_view::npos)
    {
        return {};
    }
    const size_t colon = json.find(':', key_pos + needle.size());
    if (colon == std::string_view::npos)
    {
        return {};
    }
    size_t pos = colon + 1;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos])))
    {
        ++pos;
    }
    if (pos >= json.size() || json[pos] != '"')
    {
        return {};
    }
    ++pos;
    const size_t end = json.find('"', pos);
    if (end == std::string_view::npos)
    {
        return {};
    }
    return std::string(json.substr(pos, end - pos));
}

inline std::optional<std::string> classifyFaultReport(std::string_view payload)
{
    if (payload.empty())
    {
        return std::nullopt;
    }
    const std::string lower = toLowerCopy(payload);
    const std::string state = toLowerCopy(extractJsonStringField(payload, "state"));
    const std::string severity = toLowerCopy(extractJsonStringField(payload, "severity"));
    const std::string detail = toLowerCopy(extractJsonStringField(payload, "detail"));

    if (!state.empty() || !severity.empty() || !detail.empty())
    {
        if (state == "cleared" || state == "ok" || state == "resolved" ||
            state == "normal" || state == "inactive" || state == "none")
        {
            return std::nullopt;
        }
        if (severity == "warn" || severity == "warning" || severity == "info" ||
            severity == "debug")
        {
            return std::nullopt;
        }
        const bool severe =
            severity == "fault" || severity == "fatal" || severity == "error" ||
            severity == "critical";
        const bool active = state == "active" || state == "fault" || state == "triggered";
        const bool estop_detail =
            detail.find("emergency") != std::string::npos ||
            detail.find("estop") != std::string::npos ||
            detail.find("fault") != std::string::npos ||
            detail.find("fatal") != std::string::npos;
        if (severe || (active && detail != "idle") || estop_detail)
        {
            return "fault_report(" + (detail.empty() ? severity : detail) + ")";
        }
        return std::nullopt;
    }

    if (lower.find("cleared") != std::string::npos || lower.find("idle") != std::string::npos)
    {
        return std::nullopt;
    }
    if (lower.find("emergency") != std::string::npos ||
        lower.find("fatal") != std::string::npos ||
        lower.find("fault") != std::string::npos)
    {
        return "fault_report(" + std::string(payload.substr(0, 64)) + ")";
    }
    return std::nullopt;
}

inline std::optional<std::string> classifyRuntimeLog(std::string_view text)
{
    if (text.empty())
    {
        return std::nullopt;
    }
    const std::string lower = toLowerCopy(text);
    if (lower.find("cleared") != std::string::npos ||
        lower.find("wbc_cmd_vel") != std::string::npos ||
        lower.find("full_drive") != std::string::npos)
    {
        return std::nullopt;
    }
    if (lower.find("emergency") != std::string::npos ||
        lower.find("estop") != std::string::npos ||
        lower.find("fatal") != std::string::npos ||
        lower.find("overcurrent") != std::string::npos ||
        lower.find("motor error") != std::string::npos ||
        lower.find("0x6207") != std::string::npos ||
        lower.find("fault") != std::string::npos)
    {
        return "runtime_log(" + std::string(text.substr(0, 64)) + ")";
    }
    return std::nullopt;
}

class VelocityConditioner
{
public:
    struct Params
    {
        double max_speed{0.25};
        double max_yaw_rate{0.20};
        double max_accel{0.50};
        double max_decel{1.20};
        double max_yaw_accel{0.40};
        double max_yaw_decel{1.20};
        // Anti-windup velocity-lead clamp above measured speed (suppresses +54%..+70% step overshoot
        // without choking steady yaw during mid-motion floor friction dips).
        double max_linear_lead{0.09};
        double max_yaw_lead{0.18};
        // Orthogonal minor-axis clamp (prevents reverse -vx +/-pi atan2 steering hunting).
        double minor_linear_deadband{0.012};
        double minor_yaw_deadband{0.025};
        // Drop sub-breakaway tail commands (measured static breakaway ~0.045 m/s).
        double stop_linear_deadband{0.028};
        double stop_yaw_deadband{0.045};
        // Suppress small XY drift pulses during in-place rotation so 4 swerve wheels stay
        // smoothly aligned on the tangent circle instead of chattering 0 <-> 0.08 m/s.
        double spin_linear_enter_deadband{0.085};
        double spin_linear_exit_deadband{0.045};
        // Standstill alignment latch (keeps direction steady for linkhou START_ALIGN 0.003 rad gate).
        double stationary_linear_threshold{0.015};
        double stationary_angular_threshold{0.025};
        double align_linear_hysteresis{0.018};
        double align_yaw_hysteresis{0.030};
        // Publish zero Twist briefly after motion stops, then silence to release WBC_CMD_VEL.
        double zero_burst_duration{0.60};
    };

    struct Output
    {
        Twist2D cmd{};
        bool should_publish{false};
        bool align_latched{false};
        bool fault_latched{false};
    };

    VelocityConditioner() = default;
    explicit VelocityConditioner(const Params& params) : params_(params) {}

    void configure(const Params& params)
    {
        params_ = params;
    }

    void reset()
    {
        last_cmd_ = {};
        align_latched_ = false;
        align_cmd_ = {};
        spin_linear_active_ = false;
        has_last_time_ = false;
        last_time_sec_ = 0.0;
        has_nonzero_time_ = false;
        last_nonzero_sec_ = 0.0;
    }

    void latchFault(const std::string& reason)
    {
        fault_latched_ = true;
        fault_reason_ = reason;
        align_latched_ = false;
        spin_linear_active_ = false;
    }

    void clearFault()
    {
        fault_latched_ = false;
        fault_reason_.clear();
        align_latched_ = false;
        spin_linear_active_ = false;
    }

    [[nodiscard]] bool faultLatched() const
    {
        return fault_latched_;
    }

    [[nodiscard]] const std::string& faultReason() const
    {
        return fault_reason_;
    }

    Output step(
        const Twist2D& raw_cmd,
        bool cmd_fresh,
        const Twist2D& meas_vel,
        bool odom_fresh,
        double now_sec)
    {
        double dt = 0.02;
        if (has_last_time_ && now_sec > last_time_sec_)
        {
            dt = std::min(now_sec - last_time_sec_, 0.2);
        }
        has_last_time_ = true;
        last_time_sec_ = now_sec;

        if (fault_latched_ || !odom_fresh)
        {
            align_latched_ = false;
            spin_linear_active_ = false;
            last_cmd_ = {};
            const bool publish_zero =
                has_nonzero_time_ && (now_sec - last_nonzero_sec_ <= params_.zero_burst_duration);
            return Output{{}, publish_zero, false, fault_latched_};
        }

        Twist2D target = cmd_fresh ? raw_cmd : Twist2D{};
        if (!std::isfinite(target.vx) || !std::isfinite(target.vy) || !std::isfinite(target.wz))
        {
            target = {};
        }

        // 1. Hard speed clamp (preserve linear direction).
        const double raw_lin = target.linearNorm();
        if (params_.max_speed > 0.0 && raw_lin > params_.max_speed)
        {
            const double scale = params_.max_speed / raw_lin;
            target.vx *= scale;
            target.vy *= scale;
        }
        if (params_.max_yaw_rate > 0.0)
        {
            target.wz = std::clamp(target.wz, -params_.max_yaw_rate, params_.max_yaw_rate);
        }

        // 2. Drop sub-breakaway tail commands completely.
        if (target.linearNorm() < params_.stop_linear_deadband &&
            std::abs(target.wz) < params_.stop_yaw_deadband)
        {
            target = {};
        }
        else
        {
            // 3. Snap minor orthogonal noise to zero to avoid reverse +/-pi steering jumps.
            if (std::abs(target.vy) < params_.minor_linear_deadband &&
                std::abs(target.vx) >= 2.0 * params_.minor_linear_deadband)
            {
                target.vy = 0.0;
            }
            else if (std::abs(target.vx) < params_.minor_linear_deadband &&
                     std::abs(target.vy) >= 2.0 * params_.minor_linear_deadband)
            {
                target.vx = 0.0;
            }
            if (std::abs(target.wz) < params_.minor_yaw_deadband &&
                target.linearNorm() >= params_.stop_linear_deadband)
            {
                target.wz = 0.0;
            }
            if (target.linearNorm() < params_.stop_linear_deadband)
            {
                target.vx = 0.0;
                target.vy = 0.0;
            }
            if (std::abs(target.wz) < params_.stop_yaw_deadband && target.linearNorm() <= 1e-9)
            {
                target.wz = 0.0;
            }
        }

        // 3b. Hysteresis gate on small linear drift while actively rotating in place so
        // 4 swerve modules do not repeatedly steer 20-40 deg off tangent and cause yaw surges.
        {
            const bool spin_dominant = std::abs(target.wz) >= params_.stop_yaw_deadband;
            const double cur_lin = target.linearNorm();
            if (!spin_dominant)
            {
                spin_linear_active_ = (cur_lin >= params_.stop_linear_deadband);
            }
            else
            {
                const double enter_th =
                    std::max(params_.stop_linear_deadband, params_.spin_linear_enter_deadband);
                const double exit_th =
                    std::clamp(params_.spin_linear_exit_deadband, params_.stop_linear_deadband, enter_th);
                if (!spin_linear_active_)
                {
                    if (cur_lin >= enter_th)
                    {
                        spin_linear_active_ = true;
                    }
                    else
                    {
                        target.vx = 0.0;
                        target.vy = 0.0;
                    }
                }
                else if (cur_lin < exit_th)
                {
                    spin_linear_active_ = false;
                    target.vx = 0.0;
                    target.vy = 0.0;
                }
            }
        }

        // 4. Standstill alignment latch for linkhou START_ALIGN (0.003 rad gate).
        const bool stationary =
            meas_vel.linearNorm() < params_.stationary_linear_threshold &&
            std::abs(meas_vel.wz) < params_.stationary_angular_threshold;
        if (stationary && !target.isZero())
        {
            if (!align_latched_)
            {
                align_latched_ = true;
                align_cmd_ = target;
            }
            else
            {
                const double latch_lin = align_cmd_.linearNorm();
                const double tgt_lin = target.linearNorm();
                bool keep_latch = false;
                if (latch_lin > 1e-6 && tgt_lin > 1e-6)
                {
                    // Hold latched steering azimuth through full 90 deg START_ALIGN even if
                    // minor orthogonal drift (e.g. vx creeping during lateral align) appears.
                    // Only re-latch if commanded heading changes by > 60 deg or strong yaw emerges.
                    const double cos_heading =
                        (target.vx * align_cmd_.vx + target.vy * align_cmd_.vy) / (tgt_lin * latch_lin);
                    const double d_yaw = std::abs(target.wz - align_cmd_.wz);
                    keep_latch = (cos_heading >= 0.5) && (d_yaw <= std::max(params_.align_yaw_hysteresis, 0.12));
                }
                else if (latch_lin <= 1e-6 && tgt_lin <= 1e-6)
                {
                    keep_latch = (target.wz * align_cmd_.wz > 0.0);
                }

                if (keep_latch)
                {
                    // Preserve exact latched ICR / 4-corner wheel azimuths (uniform scaling keeps
                    // atan2(wy, wx) invariant), while allowing magnitude to grow with target so a
                    // small initial sub-breakaway command (e.g. 0.031 < 0.042 m/s) can never deadlock.
                    if (latch_lin > 1e-6 && tgt_lin > 1e-6)
                    {
                        const double scale = tgt_lin / latch_lin;
                        target.vx = align_cmd_.vx * scale;
                        target.vy = align_cmd_.vy * scale;
                        target.wz = align_cmd_.wz * scale;
                        if (params_.max_yaw_rate > 0.0 && std::abs(target.wz) > params_.max_yaw_rate)
                        {
                            const double yaw_cap_scale = params_.max_yaw_rate / std::abs(target.wz);
                            target.vx *= yaw_cap_scale;
                            target.vy *= yaw_cap_scale;
                            target.wz *= yaw_cap_scale;
                        }
                    }
                    else if (latch_lin <= 1e-6 && std::abs(align_cmd_.wz) > 1e-6 && std::abs(target.wz) > 1e-6)
                    {
                        target.vx = 0.0;
                        target.vy = 0.0;
                        target.wz = std::copysign(std::abs(target.wz), align_cmd_.wz);
                    }
                    else
                    {
                        target = align_cmd_;
                    }
                }
                else
                {
                    align_cmd_ = target;
                }
            }
        }
        else
        {
            align_latched_ = false;
        }

        // 5. Anti-windup velocity-lead clamp (bounds step above measured speed without slowing brake).
        if (params_.max_linear_lead > 0.0 && target.linearNorm() > 1e-9)
        {
            const double meas_lin = meas_vel.linearNorm();
            const double target_lin = target.linearNorm();
            if (align_latched_)
            {
                // Preserve exact latched steering direction while bounding startup magnitude.
                const double cap = meas_lin + params_.max_linear_lead;
                if (target_lin > cap)
                {
                    const double scale = cap / target_lin;
                    target.vx *= scale;
                    target.vy *= scale;
                }
            }
            else
            {
                // Only bound acceleration/lead when pushing further away from measured velocity.
                const double dvx = target.vx - meas_vel.vx;
                const double dvy = target.vy - meas_vel.vy;
                const double lead = std::hypot(dvx, dvy);
                const bool braking = target_lin < meas_lin;
                if (!braking && lead > params_.max_linear_lead)
                {
                    const double scale = params_.max_linear_lead / lead;
                    target.vx = meas_vel.vx + dvx * scale;
                    target.vy = meas_vel.vy + dvy * scale;
                }
            }
        }
        if (params_.max_yaw_lead > 0.0 && std::abs(target.wz) > 1e-9)
        {
            // Ignore opposite-sign floor-scrubbing kicks during tangential START_ALIGN so a
            // brief reverse kick (+0.08 rad/s while commanding -0.20 rad/s) never chokes ch_wz
            // in half and then step-explodes once the wheels finish aligning.
            const double eff_meas_wz =
                (target.wz * meas_vel.wz > 0.0) ? meas_vel.wz : 0.0;
            const bool braking = std::abs(target.wz) < std::abs(eff_meas_wz);
            const double dw = target.wz - eff_meas_wz;
            if (!braking && std::abs(dw) > params_.max_yaw_lead)
            {
                target.wz = eff_meas_wz + std::copysign(params_.max_yaw_lead, dw);
            }
        }

        // 6. Accel/decel rate limiting from last_cmd_.
        Twist2D out = last_cmd_;
        {
            const double dvx = target.vx - last_cmd_.vx;
            const double dvy = target.vy - last_cmd_.vy;
            const double dv = std::hypot(dvx, dvy);
            const bool braking = target.linearNorm() < last_cmd_.linearNorm();
            const double rate = braking ? params_.max_decel : params_.max_accel;
            const double max_step = rate > 0.0 ? rate * dt : dv;
            if (align_latched_ && target.linearNorm() > 1e-9)
            {
                // Ramp strictly along latched heading so steering azimuth never drifts.
                const double cur_mag = last_cmd_.linearNorm();
                const double tgt_mag = target.linearNorm();
                const double next_mag =
                    cur_mag + std::clamp(tgt_mag - cur_mag, -max_step, max_step);
                const double scale = next_mag / tgt_mag;
                out.vx = target.vx * scale;
                out.vy = target.vy * scale;
            }
            else if (dv > max_step && dv > 1e-9)
            {
                const double scale = max_step / dv;
                out.vx = last_cmd_.vx + dvx * scale;
                out.vy = last_cmd_.vy + dvy * scale;
            }
            else
            {
                out.vx = target.vx;
                out.vy = target.vy;
            }
        }
        {
            const double dw = target.wz - last_cmd_.wz;
            const bool braking =
                std::abs(target.wz) < std::abs(last_cmd_.wz) || target.wz * last_cmd_.wz < 0.0;
            const double rate = braking ? params_.max_yaw_decel : params_.max_yaw_accel;
            const double max_step = rate > 0.0 ? rate * dt : std::abs(dw);
            out.wz = last_cmd_.wz + std::clamp(dw, -max_step, max_step);
        }

        if (target.isZero() && out.linearNorm() < 1e-4 && std::abs(out.wz) < 1e-4)
        {
            out = {};
        }

        last_cmd_ = out;

        bool should_publish = false;
        if (!out.isZero())
        {
            has_nonzero_time_ = true;
            last_nonzero_sec_ = now_sec;
            should_publish = true;
        }
        else if (has_nonzero_time_ && (now_sec - last_nonzero_sec_ <= params_.zero_burst_duration))
        {
            should_publish = true;
        }

        return Output{out, should_publish, align_latched_, fault_latched_};
    }

private:
    Params params_{};
    Twist2D last_cmd_{};
    bool align_latched_{false};
    Twist2D align_cmd_{};
    bool spin_linear_active_{false};
    bool has_last_time_{false};
    double last_time_sec_{0.0};
    bool has_nonzero_time_{false};
    double last_nonzero_sec_{0.0};
    bool fault_latched_{false};
    std::string fault_reason_{};
};

}  // namespace base_pose_sim
