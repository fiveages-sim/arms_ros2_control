#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Geometry>

#include "arms_target_manager/vr/VrRuntime.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace
{
    using arms_ros2_control::command::Action;
    using namespace arms_ros2_control::command::vr;

    constexpr double kEps = 1e-9;

    Pose makePose(double x, double y, double z,
                  const Eigen::Quaterniond& q = Eigen::Quaterniond::Identity())
    {
        Pose pose;
        pose.position = Eigen::Vector3d(x, y, z);
        pose.orientation = q;
        return pose;
    }

    Eigen::Quaterniond yawQuat(double radians)
    {
        return Eigen::Quaterniond(Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitZ()));
    }
} // namespace

// =============================================================================
// 相对映射
// =============================================================================

TEST(RelativeTarget, IdentityBasisAddsDeltaToRobotOrigin)
{
    const Pose current = makePose(1.0, 2.0, 3.0);
    const Pose vr_origin = makePose(0.0, 0.0, 0.0);
    const Pose robot_origin = makePose(10.0, -1.0, 0.5);

    const Pose out = math::relativeTarget(current, vr_origin, robot_origin,
                                          /*mirror=*/false, MirrorProfile::A);

    EXPECT_NEAR(out.position.x(), 11.0, kEps);
    EXPECT_NEAR(out.position.y(), 1.0, kEps);
    EXPECT_NEAR(out.position.z(), 3.5, kEps);
    EXPECT_NEAR(out.orientation.angularDistance(Eigen::Quaterniond::Identity()), 0.0, kEps);
}

TEST(RelativeTarget, LocalizesDeltaInVrOriginOrientation)
{
    // 手柄基准朝向绕 Z 转 +90°，世界 +X 在该局部系里是 -Y。
    const Pose vr_origin = makePose(0.0, 0.0, 0.0, yawQuat(M_PI / 2.0));
    const Pose current = makePose(1.0, 0.0, 0.0);
    const Pose robot_origin = makePose(0.0, 0.0, 0.0);

    const Pose out = math::relativeTarget(current, vr_origin, robot_origin,
                                          /*mirror=*/false, MirrorProfile::A);

    EXPECT_NEAR(out.position.x(), 0.0, 1e-9);
    EXPECT_NEAR(out.position.y(), -1.0, 1e-9);
}

TEST(RelativeTarget, MirrorAFlipsLocalYAndQuaternionXZ)
{
    const Pose vr_origin = makePose(0.0, 0.0, 0.0);
    const Pose robot_origin = makePose(0.0, 0.0, 0.0);
    // 局部 +X / +Y / +Z 各 0.2
    const Pose current = makePose(0.2, 0.3, 0.4, yawQuat(0.1));

    const Pose plain = math::relativeTarget(current, vr_origin, robot_origin,
                                            false, MirrorProfile::A);
    const Pose mirrored = math::relativeTarget(current, vr_origin, robot_origin,
                                               true, MirrorProfile::A);

    EXPECT_NEAR(mirrored.position.x(), plain.position.x(), kEps);
    EXPECT_NEAR(mirrored.position.y(), -plain.position.y(), kEps);
    EXPECT_NEAR(mirrored.position.z(), plain.position.z(), kEps);
    // 方案 A：姿态翻转 x / z 分量
    EXPECT_NEAR(mirrored.orientation.x(), -plain.orientation.x(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.y(), plain.orientation.y(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.z(), -plain.orientation.z(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.w(), plain.orientation.w(), 1e-9);
}

TEST(RelativeTarget, MirrorBFlipsLocalXYAndQuaternionXY)
{
    const Pose vr_origin = makePose(0.0, 0.0, 0.0);
    const Pose robot_origin = makePose(0.0, 0.0, 0.0);
    const Pose current = makePose(0.2, 0.3, 0.4, yawQuat(0.1));

    const Pose plain = math::relativeTarget(current, vr_origin, robot_origin,
                                            false, MirrorProfile::A);
    const Pose mirrored = math::relativeTarget(current, vr_origin, robot_origin,
                                               true, MirrorProfile::B);

    EXPECT_NEAR(mirrored.position.x(), -plain.position.x(), kEps);
    EXPECT_NEAR(mirrored.position.y(), -plain.position.y(), kEps);
    EXPECT_NEAR(mirrored.position.z(), plain.position.z(), kEps);
    EXPECT_NEAR(mirrored.orientation.x(), -plain.orientation.x(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.y(), -plain.orientation.y(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.z(), plain.orientation.z(), 1e-9);
    EXPECT_NEAR(mirrored.orientation.w(), plain.orientation.w(), 1e-9);
}

// =============================================================================
// 摇杆累积
// =============================================================================

TEST(AccumulateStick, XyPlaneNegatesBothAxes)
{
    StickOffset offset;
    math::accumulateStick(Eigen::Vector2d(0.5, -0.25), /*z_yaw=*/false,
                          /*linear_scale=*/0.1, /*angular_scale=*/0.2, offset);

    // Y 轴 → X 平移，X 轴 → Y 平移，且都取负（VR 轴符号与机器人相反）。
    EXPECT_NEAR(offset.translation.x(), 0.025, kEps);
    EXPECT_NEAR(offset.translation.y(), -0.05, kEps);
    EXPECT_NEAR(offset.translation.z(), 0.0, kEps);
    EXPECT_NEAR(offset.yaw, 0.0, kEps);
}

TEST(AccumulateStick, ZYawPlaneMapsYToHeightAndXToYaw)
{
    StickOffset offset;
    math::accumulateStick(Eigen::Vector2d(0.5, -0.25), /*z_yaw=*/true,
                          /*linear_scale=*/0.1, /*angular_scale=*/0.2, offset);

    EXPECT_NEAR(offset.translation.x(), 0.0, kEps);
    EXPECT_NEAR(offset.translation.y(), 0.0, kEps);
    EXPECT_NEAR(offset.translation.z(), 0.025, kEps);
    EXPECT_NEAR(offset.yaw, -0.1, kEps);
}

TEST(AccumulateStick, AccumulatesAcrossFrames)
{
    StickOffset offset;
    for (int i = 0; i < 3; ++i)
    {
        math::accumulateStick(Eigen::Vector2d(0.0, 1.0), false, 0.1, 0.2, offset);
    }
    EXPECT_NEAR(offset.translation.x(), -0.3, 1e-9);
}

// =============================================================================
// 摇杆偏移叠加
// =============================================================================

TEST(ApplyStickOffset, RotatesTranslationIntoWorldFrame)
{
    const Pose pose = makePose(2.0, 0.0, 0.0);
    StickOffset offset;
    offset.translation = Eigen::Vector3d(0.0, 1.0, 0.0); // 局部 +Y

    // 基准朝向绕 Z +90°：局部 +Y 在世界里是 -X，因此 (2,0,0) + (-1,0,0) = (1,0,0)。
    const Pose out = math::applyStickOffset(pose, yawQuat(M_PI / 2.0), offset);

    EXPECT_NEAR(out.position.x(), 1.0, 1e-9);
    EXPECT_NEAR(out.position.y(), 0.0, 1e-9);
    EXPECT_NEAR(out.position.z(), 0.0, 1e-9);
}

TEST(ApplyStickOffset, AppliesYawOnlyWhenAboveDeadband)
{
    const Pose pose = makePose(0.0, 0.0, 0.0);
    StickOffset tiny;
    tiny.yaw = 5e-4; // 低于 1e-3 死区
    EXPECT_NEAR(math::applyStickOffset(pose, Eigen::Quaterniond::Identity(), tiny)
                    .orientation.angularDistance(Eigen::Quaterniond::Identity()),
                0.0, 1e-12);

    StickOffset real;
    real.yaw = 0.3;
    const Pose rotated =
        math::applyStickOffset(pose, Eigen::Quaterniond::Identity(), real);
    EXPECT_NEAR(rotated.orientation.angularDistance(yawQuat(0.3)), 0.0, 1e-9);
}

// =============================================================================
// 模式规则
// =============================================================================

TEST(ModeRules, IdleAllowsNothing)
{
    for (Action action : {Action::UpdateToggle, Action::MirrorToggle,
                          Action::WholeBodyToggle, Action::ChassisToggle})
    {
        EXPECT_FALSE(modeRule(ModeId::Idle).allowed.has(action));
    }
}

TEST(ModeRules, NormalAllowsLocalControlsButNotWholeBodyTracking)
{
    const ActionSet& allowed = modeRule(ModeId::NormalUpdate).allowed;
    EXPECT_TRUE(allowed.has(Action::UpdateToggle));
    EXPECT_TRUE(allowed.has(Action::MirrorToggle));
    EXPECT_TRUE(allowed.has(Action::MirrorProfileToggle));
    EXPECT_TRUE(allowed.has(Action::YbSemanticsToggle));
    EXPECT_TRUE(allowed.has(Action::ChassisToggle));
    EXPECT_TRUE(allowed.has(Action::BimanualToggle));
    EXPECT_TRUE(allowed.has(Action::BaseToggle));
    EXPECT_TRUE(allowed.has(Action::HomeJointToggle));
    EXPECT_TRUE(allowed.has(Action::BodyVertical));
    EXPECT_TRUE(allowed.has(Action::ArmToggleLeft));
    EXPECT_FALSE(allowed.has(Action::AbsoluteTrackingToggle));
}

TEST(ModeRules, WholeBodyDropsChassisAndLocalOnlyActions)
{
    const ActionSet& allowed = modeRule(ModeId::WholeBodyIdle).allowed;
    EXPECT_TRUE(allowed.has(Action::AbsoluteTrackingToggle));
    EXPECT_TRUE(allowed.has(Action::BaseToggle));
    EXPECT_TRUE(allowed.has(Action::ArmToggleLeft));
    EXPECT_TRUE(allowed.has(Action::ArmToggleRight));
    EXPECT_TRUE(allowed.has(Action::WholeBodyToggle));
    EXPECT_TRUE(allowed.has(Action::FsmNext));
    EXPECT_TRUE(allowed.has(Action::HandSwitchLeft));
    // 全身模式仅包含全身专属与通用动作，排除底盘遥控/更新/镜像等普通模式动作。
    EXPECT_FALSE(allowed.has(Action::ChassisToggle));
    EXPECT_FALSE(allowed.has(Action::UpdateToggle));
    EXPECT_FALSE(allowed.has(Action::MirrorToggle));
    EXPECT_FALSE(allowed.has(Action::MirrorProfileToggle));
    EXPECT_FALSE(allowed.has(Action::YbSemanticsToggle));
    EXPECT_FALSE(allowed.has(Action::BodyTracking));
    EXPECT_FALSE(allowed.has(Action::BimanualToggle));
    EXPECT_FALSE(allowed.has(Action::HomeJointToggle));
}

TEST(ModeRules, StorageAndUpdateShareTheSameSet)
{
    const ActionSet& storage = modeRule(ModeId::NormalStorage).allowed;
    const ActionSet& update = modeRule(ModeId::NormalUpdate).allowed;
    for (uint16_t raw = 0; raw < static_cast<uint16_t>(Action::Count); ++raw)
    {
        const auto action = static_cast<Action>(raw);
        EXPECT_EQ(storage.has(action), update.has(action)) << "action=" << raw;
    }
}

TEST(ActionSet, UnionAndIntersectionBehave)
{
    const ActionSet set = Action::MirrorToggle | Action::UpdateToggle;
    EXPECT_TRUE(set.has(Action::MirrorToggle));
    EXPECT_TRUE(set.has(Action::UpdateToggle));
    EXPECT_FALSE(set.has(Action::ChassisToggle));
}

// =============================================================================
// 目标台账
// =============================================================================

TEST(TargetLedger, RecordAndReadBack)
{
    TargetLedger ledger(2);
    EXPECT_FALSE(ledger.last(Side::Left).valid);

    ledger.record(Side::Left, makePose(1.0, 2.0, 3.0));
    const TargetLedger::Snapshot snapshot = ledger.last(Side::Left);
    EXPECT_TRUE(snapshot.valid);
    EXPECT_NEAR(snapshot.pose.position.x(), 1.0, kEps);
    EXPECT_FALSE(ledger.last(Side::Right).valid);
}

TEST(TargetLedger, ForgetKeepsValuesButInvalidates)
{
    TargetLedger ledger(2);
    ledger.record(Side::Right, makePose(1.0, 0.0, 0.0));
    ledger.forget(Side::Right);

    const TargetLedger::Snapshot snapshot = ledger.last(Side::Right);
    EXPECT_FALSE(snapshot.valid);
    EXPECT_NEAR(snapshot.pose.position.x(), 1.0, kEps);
}

TEST(TargetLedger, NormalMotionPassesThroughUnchanged)
{
    TargetLedger ledger(2);
    for (int i = 0; i < 5; ++i)
    {
        const Pose in = makePose(0.01 * i, 0.0, 0.0);
        const Pose out = ledger.smooth(Side::Left, in);
        EXPECT_NEAR(out.position.x(), in.position.x(), 1e-12);
    }
}

TEST(TargetLedger, FrozenUpstreamIsSpreadOverFrames)
{
    TargetLedger ledger(2);
    const Pose frozen = makePose(0.0, 0.0, 0.0);
    for (int i = 0; i < 3; ++i)
    {
        const Pose out = ledger.smooth(Side::Left, frozen);
        EXPECT_NEAR(out.position.x(), 0.0, 1e-12);
    }

    // 上游冻结 2 帧后一次性补齐 0.3 m：第一帧只放一半。
    const Pose jump = makePose(0.3, 0.0, 0.0);
    EXPECT_NEAR(ledger.smooth(Side::Left, jump).position.x(), 0.15, 1e-9);
    EXPECT_NEAR(ledger.smooth(Side::Left, jump).position.x(), 0.3, 1e-9);
}

TEST(TargetLedger, ResetSmoothingRestartsWithoutSpreading)
{
    TargetLedger ledger(2);
    const Pose frozen = makePose(0.0, 0.0, 0.0);
    for (int i = 0; i < 3; ++i)
    {
        (void)ledger.smooth(Side::Left, frozen);
    }
    ledger.resetSmoothing();

    const Pose jump = makePose(0.3, 0.0, 0.0);
    EXPECT_NEAR(ledger.smooth(Side::Left, jump).position.x(), 0.3, 1e-9);
}

// =============================================================================
// 值类型
// =============================================================================

TEST(Pose, RejectsNonFiniteAndDegenerateQuaternion)
{
    Pose pose = makePose(0.0, 0.0, 0.0);
    EXPECT_TRUE(pose.finite());

    pose.position.x() = std::nan("");
    EXPECT_FALSE(pose.finite());

    Pose degenerate;
    degenerate.orientation = Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0);
    EXPECT_FALSE(degenerate.finite());
}

TEST(Math, YawOfExtractsOnlyRotationAboutZ)
{
    EXPECT_NEAR(math::yawOf(yawQuat(0.7)), 0.7, 1e-9);
    EXPECT_NEAR(math::yawOf(Eigen::Quaterniond::Identity()), 0.0, 1e-12);
}

TEST(StickOffset, ClearResetsBothComponents)
{
    StickOffset offset;
    offset.translation = Eigen::Vector3d(1.0, 2.0, 3.0);
    offset.yaw = 0.5;
    offset.clear();
    EXPECT_TRUE(offset.isZero());
}

TEST(FsmFlow, ComplianceStateIsKnownAndBackReturnsToHold)
{
    using arms_ros2_control::command::FsmIntent;
    using arms_ros2_control::command::FsmState;
    using arms_ros2_control::command::fsmStateName;
    using arms_ros2_control::command::planFsmCommand;

    EXPECT_EQ(static_cast<int32_t>(FsmState::Compliance), 5);
    EXPECT_STREQ(fsmStateName(FsmState::Compliance), "COMPLIANCE");
    EXPECT_FALSE(planFsmCommand(FsmState::Compliance, FsmIntent::Next).has_value());
    const auto back = planFsmCommand(FsmState::Compliance, FsmIntent::Back);
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(*back, 2);
}
