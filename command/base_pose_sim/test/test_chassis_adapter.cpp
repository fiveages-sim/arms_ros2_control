#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "base_pose_sim/ChassisAdapter.h"

namespace base_pose_sim
{
namespace
{

TEST(OdomNormalizerTest, ZeroesInitialPoseAndRotatesIntoLocalFrame)
{
    OdomNormalizer norm;
    const double yaw0 = M_PI / 2.0;
    const auto p0 = norm.update(10.0, 20.0, yaw0, 0.0, 0.0, 0.0, 100.0, 100.01);
    ASSERT_TRUE(p0.has_value());
    EXPECT_NEAR(p0->pose.x, 0.0, 1e-9);
    EXPECT_NEAR(p0->pose.y, 0.0, 1e-9);
    EXPECT_NEAR(p0->pose.yaw, 0.0, 1e-9);

    // Move +1.0 m in map +Y, which is forward (+X) in local frame rotated by +90 deg.
    const auto p1 = norm.update(10.0, 21.0, yaw0 + 0.1, 0.2, 0.0, 0.05, 101.0, 101.01);
    ASSERT_TRUE(p1.has_value());
    EXPECT_NEAR(p1->pose.x, 1.0, 1e-9);
    EXPECT_NEAR(p1->pose.y, 0.0, 1e-9);
    EXPECT_NEAR(p1->pose.yaw, 0.1, 1e-9);
    EXPECT_NEAR(p1->twist.vx, 0.2, 1e-9);
}

TEST(OdomNormalizerTest, RejectsExcessiveStampSkew)
{
    OdomNormalizer::Params p;
    p.max_stamp_skew = 0.25;
    OdomNormalizer norm(p);

    EXPECT_FALSE(norm.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 10.5).has_value());
    EXPECT_TRUE(norm.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.4, 10.5).has_value());
}

TEST(FaultClassifierTest, DistinguishesActiveFaultFromClearedAndWarn)
{
    EXPECT_FALSE(classifyFaultReport(
        R"({"state":"cleared","severity":"FAULT","detail":"EMERGENCY_STOP"})").has_value());
    EXPECT_FALSE(classifyFaultReport(
        R"({"state":"active","severity":"WARN","detail":"IDLE"})").has_value());
    EXPECT_TRUE(classifyFaultReport(
        R"({"state":"active","severity":"FAULT","detail":"EMERGENCY_STOP"})").has_value());
    EXPECT_TRUE(classifyFaultReport(
        R"({"state":"active","severity":"FATAL","detail":"MOTOR_0x6207"})").has_value());

    EXPECT_FALSE(classifyRuntimeLog("Mode handover FULL_DRIVE -> WBC_CMD_VEL").has_value());
    EXPECT_TRUE(classifyRuntimeLog("Steer motor #2 fault 0x6207 active").has_value());
}

TEST(VelocityConditionerTest, StandstillAlignmentLatchHoldsHeadingSteady)
{
    VelocityConditioner cond;
    const Twist2D zero_meas{0.0, 0.0, 0.0};

    // Initial startup command while stationary
    const auto o1 = cond.step({0.14, 0.00, 0.0}, true, zero_meas, true, 1.00);
    EXPECT_TRUE(o1.align_latched);
    EXPECT_TRUE(o1.should_publish);
    const double heading1 = std::atan2(o1.cmd.vy, o1.cmd.vx);

    // Small lateral jitter from +/-7 mm localization noise should not disturb latched heading
    const auto o2 = cond.step({0.142, 0.015, 0.0}, true, zero_meas, true, 1.02);
    EXPECT_TRUE(o2.align_latched);
    const double heading2 = std::atan2(o2.cmd.vy, o2.cmd.vx);
    EXPECT_NEAR(heading1, heading2, 1e-9);

    // Lead clamp caps startup magnitude at max_linear_lead (0.09 m/s) while stationary
    VelocityConditioner::Output o_late;
    for (int i = 2; i <= 25; ++i)
    {
        o_late = cond.step({0.18, 0.0, 0.0}, true, zero_meas, true, 1.0 + i * 0.02);
    }
    EXPECT_LE(o_late.cmd.linearNorm(), 0.0901);
    EXPECT_NEAR(std::atan2(o_late.cmd.vy, o_late.cmd.vx), 0.0, 1e-9);
}

TEST(VelocityConditionerTest, LateralStartAlignHoldsHeadingAgainstOrthogonalDrift)
{
    VelocityConditioner cond;
    const Twist2D zero_meas{0.0, 0.0, 0.0};
    // Initial pure lateral +y command latches 90 deg steering alignment
    const auto o1 = cond.step({0.0, 0.14, 0.0}, true, zero_meas, true, 1.00);
    EXPECT_TRUE(o1.align_latched);
    EXPECT_NEAR(o1.cmd.vx, 0.0, 1e-9);
    EXPECT_GT(o1.cmd.vy, 0.0);

    // Mid-alignment orthogonal drift (vx=0.06, wz=-0.03 while vy=0.15) must NOT reset START_ALIGN
    const auto o2 = cond.step({0.06, 0.15, -0.03}, true, zero_meas, true, 1.50);
    EXPECT_TRUE(o2.align_latched);
    EXPECT_NEAR(o2.cmd.vx, 0.0, 1e-9);
    EXPECT_GT(o2.cmd.vy, 0.0);
    EXPECT_NEAR(o2.cmd.wz, 0.0, 1e-9);

    // Genuine > 60 deg reversal (vy=-0.14) breaks the latch cleanly
    const auto o3 = cond.step({0.0, -0.14, 0.0}, true, zero_meas, true, 1.52);
    EXPECT_LT(o3.cmd.vy, o2.cmd.vy);
}

TEST(VelocityConditionerTest, StandstillLatchScalesMagnitudePastBreakawayWithoutChangingHeading)
{
    VelocityConditioner cond;
    const Twist2D zero_meas{0.0, 0.0, 0.0};

    // Initial tick just above stop_linear_deadband (0.028) but below static breakaway (0.042)
    const auto o1 = cond.step({0.031, 0.0, 0.0}, true, zero_meas, true, 1.00);
    EXPECT_TRUE(o1.align_latched);
    EXPECT_NEAR(std::atan2(o1.cmd.vy, o1.cmd.vx), 0.0, 1e-9);

    // Subsequent WBC ramp to strong diagonal command must NOT freeze magnitude at 0.031 m/s:
    // heading stays strictly latched at 0 deg while speed ramps up to max_linear_lead (0.09 m/s).
    VelocityConditioner::Output o_late;
    for (int i = 1; i <= 25; ++i)
    {
        o_late = cond.step({0.20, -0.13, 0.05}, true, zero_meas, true, 1.00 + i * 0.02);
    }
    EXPECT_TRUE(o_late.align_latched);
    EXPECT_NEAR(o_late.cmd.vy, 0.0, 1e-9);
    EXPECT_NEAR(o_late.cmd.wz, 0.0, 1e-9);
    EXPECT_NEAR(o_late.cmd.vx, 0.09, 1e-3);
}

TEST(VelocityConditionerTest, YawLeadClampIgnoresOppositeSignFloorScrubbingKick)
{
    VelocityConditioner cond;
    // Ramp up negative yaw command while stationary, then inject opposite-sign +0.086 rad/s
    // floor-scrubbing kick observed on W2-019 during tangential in-place START_ALIGN.
    VelocityConditioner::Output out;
    for (int i = 0; i < 30; ++i)
    {
        out = cond.step({0.0, 0.0, -0.25}, true, {0.0, 0.0, 0.0}, true, 1.00 + i * 0.02);
    }
    EXPECT_NEAR(out.cmd.wz, -0.18, 1e-3);

    const auto kicked = cond.step({0.0, 0.0, -0.25}, true, {0.0, 0.0, +0.086}, true, 1.62);
    // Must NOT choke down to (+0.086 - 0.18 = -0.094); must stay steady at -0.18 rad/s!
    EXPECT_NEAR(kicked.cmd.wz, -0.18, 1e-3);

    // Mid-motion friction dip (od_wz briefly drops to -0.026 while commanding -0.16) must NOT choke cmd_wz.
    const auto dipped = cond.step({0.0, 0.0, -0.16}, true, {0.0, 0.0, -0.026}, true, 1.64);
    EXPECT_NEAR(dipped.cmd.wz, -0.16, 1e-3);
}

TEST(VelocityConditionerTest, SpinDominantSuppressesLinearDeadbandChatter)
{
    VelocityConditioner cond;
    const Twist2D spinning{0.0, 0.0, -0.15};

    // During in-place rotation, small XY drift commands (0.03..0.075 m/s) must be suppressed
    // so 4 swerve wheels stay smoothly on the tangent circle without 0 <-> 0.07 m/s chatter.
    for (int i = 0; i < 20; ++i)
    {
        const double vx = (i % 2 == 0) ? 0.035 : 0.075;
        const auto o = cond.step({vx, 0.02, -0.16}, true, spinning, true, 1.00 + i * 0.02);
        EXPECT_NEAR(o.cmd.vx, 0.0, 1e-9);
        EXPECT_NEAR(o.cmd.vy, 0.0, 1e-9);
        EXPECT_LT(o.cmd.wz, 0.0);
    }

    // Genuine strong linear demand (>= 0.085 m/s) activates smoothly and stays active down to 0.045 m/s.
    const auto enter = cond.step({0.12, 0.0, -0.16}, true, spinning, true, 1.42);
    EXPECT_GT(enter.cmd.vx, 0.0);
    const auto hold = cond.step({0.06, 0.0, -0.16}, true, {0.06, 0.0, -0.15}, true, 1.44);
    EXPECT_GT(hold.cmd.vx, 0.0);
    // Dropping below exit deadband (0.045 m/s) returns cleanly to pure spin.
    VelocityConditioner::Output exited;
    for (int i = 1; i <= 10; ++i)
    {
        exited = cond.step({0.035, 0.0, -0.16}, true, {0.02, 0.0, -0.15}, true, 1.44 + i * 0.02);
    }
    EXPECT_NEAR(exited.cmd.vx, 0.0, 1e-9);
    EXPECT_NEAR(exited.cmd.vy, 0.0, 1e-9);
}

TEST(VelocityConditionerTest, ReverseMinorAxisNoiseSnappedToZero)
{
    VelocityConditioner cond;
    // Moving in reverse (-vx) with tiny vy & wz noise
    const Twist2D meas{-0.10, 0.0, 0.0};
    const auto out = cond.step({-0.12, 0.005, -0.010}, true, meas, true, 1.00);
    EXPECT_NEAR(out.cmd.vy, 0.0, 1e-9);
    EXPECT_NEAR(out.cmd.wz, 0.0, 1e-9);
    EXPECT_LT(out.cmd.vx, 0.0);
}

TEST(VelocityConditionerTest, SubBreakawayTailDroppedAndZeroBurstSilenced)
{
    VelocityConditioner cond;
    const Twist2D meas{0.0, 0.0, 0.0};

    // Start moving briefly so zero burst activates on stop
    const auto active = cond.step({0.10, 0.0, 0.0}, true, {0.05, 0.0, 0.0}, true, 1.00);
    EXPECT_TRUE(active.should_publish);
    EXPECT_GT(active.cmd.vx, 0.0);

    // Sub-breakaway tail command (0.02 m/s < 0.028 m/s) snaps to zero
    VelocityConditioner::Output o;
    for (int i = 1; i <= 10; ++i)
    {
        o = cond.step({0.02, 0.0, 0.0}, true, meas, true, 1.0 + i * 0.02);
    }
    EXPECT_TRUE(o.cmd.isZero());
    EXPECT_TRUE(o.should_publish);

    // After zero_burst_duration (0.60 s), stops publishing so chassis releases WBC_CMD_VEL
    const auto silent = cond.step({0.0, 0.0, 0.0}, true, meas, true, 2.00);
    EXPECT_TRUE(silent.cmd.isZero());
    EXPECT_FALSE(silent.should_publish);
}

TEST(VelocityConditionerTest, FaultAndOdomTimeoutForceZero)
{
    VelocityConditioner cond;
    const auto o1 = cond.step({0.12, 0.0, 0.0}, true, {0.06, 0.0, 0.0}, true, 1.00);
    EXPECT_GT(o1.cmd.vx, 0.0);

    // Odom timeout zeroes immediately
    const auto o2 = cond.step({0.12, 0.0, 0.0}, true, {0.06, 0.0, 0.0}, false, 1.02);
    EXPECT_TRUE(o2.cmd.isZero());
    EXPECT_TRUE(o2.should_publish);

    // Active fault zeroes until cleared
    cond.latchFault("fault_report(emergency_stop)");
    const auto o3 = cond.step({0.12, 0.0, 0.0}, true, {0.06, 0.0, 0.0}, true, 1.04);
    EXPECT_TRUE(o3.cmd.isZero());
    EXPECT_TRUE(o3.fault_latched);

    cond.clearFault();
    const auto o4 = cond.step({0.12, 0.0, 0.0}, true, {0.06, 0.0, 0.0}, true, 1.06);
    EXPECT_GT(o4.cmd.vx, 0.0);
    EXPECT_FALSE(o4.fault_latched);
}

TEST(PoseStabilizerTest, StationaryDeadbandHoldsPoseUnderJitter)
{
    PoseStabilizer stab;
    const auto p0 = stab.update({0.0, 0.0, 0.0}, true, 1.00);
    EXPECT_NEAR(p0.x, 0.0, 1e-9);

    // +/-6 mm and +/-0.01 rad jitter stays strictly inside 10 mm / 0.015 rad deadband
    for (int i = 1; i <= 50; ++i)
    {
        const double s = (i % 2 == 0) ? 1.0 : -1.0;
        const auto p = stab.update({0.006 * s, -0.005 * s, 0.010 * s}, true, 1.00 + i * 0.011);
        EXPECT_NEAR(p.x, 0.0, 1e-9);
        EXPECT_NEAR(p.y, 0.0, 1e-9);
        EXPECT_NEAR(p.yaw, 0.0, 1e-9);
    }
}

TEST(PoseStabilizerTest, CrossingDeadbandIsContinuousWithNoStepJump)
{
    PoseStabilizer stab;
    stab.update({0.0, 0.0, 0.0}, true, 1.00);

    // Ramp raw pose across the 10 mm deadband boundary in 0.2 mm steps at 90 Hz
    Pose2D prev{0.0, 0.0, 0.0};
    double max_tick_step = 0.0;
    for (int i = 1; i <= 150; ++i)
    {
        const double raw_x = 0.0002 * i;  // reaches 30 mm
        const auto cur = stab.update({raw_x, 0.0, 0.0}, true, 1.00 + i * 0.011);
        const double step = std::abs(cur.x - prev.x);
        max_tick_step = std::max(max_tick_step, step);
        prev = cur;
    }
    // Must never jump by 10 mm at boundary; every single tick is sub-millimeter
    EXPECT_LT(max_tick_step, 0.001);
    // Still follows large real drift (~30 mm raw -> ~18-20 mm published)
    EXPECT_GT(prev.x, 0.012);
}

TEST(PoseStabilizerTest, IdleToMovingTransitionHasNoJump)
{
    PoseStabilizer stab;
    stab.update({0.0, 0.0, 0.0}, true, 1.00);
    // Offset 8 mm inside deadband while stationary
    const auto held = stab.update({0.008, 0.0, 0.0}, true, 1.02);
    EXPECT_NEAR(held.x, 0.0, 1e-9);

    // Pure idle->moving trigger before wheel motion starts: must glide across 8 mm with < 1 mm/tick
    Pose2D prev = held;
    double max_release_step = 0.0;
    for (int i = 1; i <= 150; ++i)
    {
        const double t = 1.02 + i * 0.011;
        const auto cur = stab.update({0.008, 0.0, 0.0}, false, t);
        max_release_step = std::max(max_release_step, std::abs(cur.x - prev.x));
        prev = cur;
    }
    EXPECT_LT(max_release_step, 0.0010);
    EXPECT_NEAR(stab.deadbandBlend(), 0.0, 1e-6);
    EXPECT_NEAR(prev.x, 0.008, 0.001);
}

TEST(PoseStabilizerTest, ComplementaryFilterRejects10HzSlamJumpsWhileTrackingMotion)
{
    PoseStabilizer stab;
    const double dt = 1.0 / 90.0;
    const double vx = 0.15;
    const double wz = 0.20;
    double true_x = 0.0;
    double true_y = 0.0;
    double true_yaw = 0.0;
    stab.update({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false, 1.0);

    Pose2D prev{0.0, 0.0, 0.0};
    double max_tick_step_excess = 0.0;
    double sq_err_sum = 0.0;
    int count = 0;
    for (int i = 1; i <= 360; ++i)  // 4.0 s at 90 Hz
    {
        const double t = 1.0 + i * dt;
        const double mid_yaw = true_yaw + 0.5 * wz * dt;
        true_x += vx * std::cos(mid_yaw) * dt;
        true_y += vx * std::sin(mid_yaw) * dt;
        true_yaw = wrapAnglePi(true_yaw + wz * dt);

        // Alternating +/-4.5 mm discrete 10 Hz SLAM step jumps (every 9 ticks)
        const double jump = ((i / 9) % 2 == 0) ? 0.0045 : -0.0045;
        const Pose2D raw{true_x + jump, true_y - 0.8 * jump, true_yaw};
        const Twist2D twist{vx, 0.0, wz};

        const auto cur = stab.update(raw, twist, false, t);
        const double step = std::hypot(cur.x - prev.x, cur.y - prev.y);
        const double true_step = vx * dt;
        if (i >= 25)  // after initial ~0.25 s twist-LPF spin-up from zero
        {
            max_tick_step_excess = std::max(max_tick_step_excess, std::abs(step - true_step));
        }
        if (i >= 45)  // after initial 0.5 s transient
        {
            const double err = std::hypot(cur.x - true_x, cur.y - true_y);
            sq_err_sum += err * err;
            ++count;
        }
        prev = cur;
    }

    const double rms_err = std::sqrt(sq_err_sum / std::max(1, count));
    // Raw 10 Hz jump is 9.0 mm peak-to-peak; complementary filter must keep excess step < 0.3 mm
    // and RMS tracking error vs true motion < 1.5 mm.
    EXPECT_LT(max_tick_step_excess, 0.0003);
    EXPECT_LT(rms_err, 0.0015);
}

TEST(PoseStabilizerTest, TwistLpfSuppresses10HzChassisVelocityRipple)
{
    PoseStabilizer::Params p_raw;
    p_raw.twist_lpf_tau_sec = 0.0;
    PoseStabilizer stab_raw(p_raw);
    PoseStabilizer stab_lpf;  // default twist_lpf_tau_sec = 0.038 s

    const double dt = 0.01;  // 100 Hz onTfTick
    const double mean_wz = 0.09;
    const double ripple_amp = 0.10;
    const double ripple_hz = 10.5;
    double true_yaw = 0.0;
    stab_raw.update({0.0, 0.0, 0.0}, {0.0, 0.0, mean_wz}, false, 0.0);
    stab_lpf.update({0.0, 0.0, 0.0}, {0.0, 0.0, mean_wz}, false, 0.0);

    std::vector<double> yaw_raw{0.0};
    std::vector<double> yaw_lpf{0.0};
    for (int i = 1; i <= 300; ++i)
    {
        const double t = i * dt;
        const double wz_meas = mean_wz + ripple_amp * std::sin(2.0 * M_PI * ripple_hz * t);
        true_yaw = wrapAnglePi(true_yaw + wz_meas * dt);
        yaw_raw.push_back(stab_raw.update({0.0, 0.0, true_yaw}, {0.0, 0.0, wz_meas}, false, t).yaw);
        yaw_lpf.push_back(stab_lpf.update({0.0, 0.0, true_yaw}, {0.0, 0.0, wz_meas}, false, t).yaw);
    }

    auto calc_acc_rms = [&](const std::vector<double>& y) {
        double sum_sq = 0.0;
        int n = 0;
        for (size_t i = 50; i + 2 < y.size(); ++i)
        {
            const double v1 = wrapAnglePi(y[i] - y[i - 1]) / dt;
            const double v2 = wrapAnglePi(y[i + 1] - y[i]) / dt;
            const double a = (v2 - v1) / dt;
            sum_sq += a * a;
            ++n;
        }
        return std::sqrt(sum_sq / std::max(1, n));
    };

    const double acc_raw = calc_acc_rms(yaw_raw);
    const double acc_lpf = calc_acc_rms(yaw_lpf);
    // Twist LPF must cut 10.5 Hz angular acceleration by > 55% while staying within 0.3 deg of true_yaw
    EXPECT_LT(acc_lpf, 0.45 * acc_raw);
    EXPECT_NEAR(wrapAnglePi(yaw_lpf.back() - true_yaw), 0.0, 0.005);
}

TEST(PoseStabilizerTest, ComplementaryFilterCorrectsWheelScaleDriftSmoothly)
{
    PoseStabilizer stab;
    const double dt = 1.0 / 90.0;
    const double true_vx = 0.15;
    const double biased_vx = 0.135;  // 10% wheel scale underestimate
    double true_x = 0.0;
    stab.update({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false, 1.0);

    Pose2D cur{0.0, 0.0, 0.0};
    for (int i = 1; i <= 450; ++i)  // 5.0 s -> 0.75 m traveled
    {
        true_x += true_vx * dt;
        cur = stab.update({true_x, 0.0, 0.0}, {biased_vx, 0.0, 0.0}, false, 1.0 + i * dt);
    }
    // Steady-state lag from 10% velocity bias is (0.015 m/s * 0.35 s) = ~5.25 mm,
    // and once stopped (remaining at true_x) it converges cleanly without jumping.
    EXPECT_NEAR(cur.x, true_x, 0.007);
}

}  // namespace
}  // namespace base_pose_sim
