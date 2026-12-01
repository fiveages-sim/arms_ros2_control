//
// test_vr_session.cpp - 会话层状态机测试。
//
// 覆盖范围（真实 ROS 节点 + 假控制器，不需要 TF / marker / 真实硬件）：
//   * 模式锁存：未使能 → 存储 → 更新，以及镜像/方案切换把状态打回存储；
//   * 全身会话：缺骨架拒绝进入、进入时下发的命令、全部跟踪开关、自动退出；
//   * WBC 请求：确认 + 摇杆回中才解除、2 s 超时、耦合时的拒绝条件、底盘三态；
//   * 单臂相位：暂停/恢复、WBC 禁用抑制、Y/B 语义转换；
//   * 握把短按：切摇杆平面（含镜像）。
//
// 这些用例锁的是“状态迁移”这一层的行为；目标位姿的数值由 test_vr_teleop 覆盖。
//
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <arms_ros2_control_msgs/msg/wbc_capability.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "arms_target_manager/core/FsmClient.h"
#include "arms_target_manager/core/HumanoidModeClient.h"
#include "arms_target_manager/vr/VrRuntime.h"
#include "arms_target_manager/vr/VrSession.h"

#include "vr_test_env.h"

// Zenoh 的 atexit 钩子会在进程退出时再次调用 rmw API，此时 Tokio 线程局部存储
// 已销毁，钩子内部 panic 并 abort。必须在 main 返回前显式 shutdown。
[[maybe_unused]] const int kRosShutdownGuard =
    vr_test::registerRosShutdownGuard();

namespace
{
    using arms_ros2_control::command::Action;
    using arms_ros2_control::command::FsmClient;
    using arms_ros2_control::command::HumanoidModeClient;
    using arms_ros2_control::command::Side;
    using namespace arms_ros2_control::command::vr;
    using WbcState = arms_ros2_control_msgs::msg::WbcCurrentState;

    constexpr int32_t kOcs2 = 3;
    constexpr int32_t kHold = 2;

    /**
     * @brief 惰性初始化 rclcpp
     *
     * 不用自定义 main（ament_add_gtest 会链接 gtest_main）；退出前由
     * vr_test::RosShutdownGuard 统一 shutdown。
     */
    void ensureRosInitialized()
    {
        vr_test::ensureRosInitialized();
    }

    /** 建一个测试用节点（context 只初始化一次）。 */
    rclcpp::Node::SharedPtr makeNode()
    {
        ensureRosInitialized();
        return rclcpp::Node::make_shared("vr_session_test");
    }

    /**
     * @brief 会话层测试台
     *
     * 提供真实的 FsmClient / HumanoidModeClient（用假话题驱动）与会话所需的全部依赖，
     * 拓扑、缺骨架、命令出口都用可替换的回调注入，因此用例之间互不影响。
     */
    class SessionHarness
    {
    public:
        SessionHarness()
            : node_(makeNode())
            , executor_(std::make_shared<rclcpp::executors::SingleThreadedExecutor>())
        {
            ledger_ = std::make_unique<TargetLedger>(2);
            tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
            ee_frame_ = "world";
            follow_frame_ = "world";
            ee_ready_ = true;

            Rebaser::Context context;
            context.node = node_.get();
            context.tf = tf_.get();
            context.ee_frame = &ee_frame_;
            context.ee_ready = &ee_ready_;
            context.follow_frame = &follow_frame_;
            context.arms = &arms_;
            context.ledger = ledger_.get();
            rebaser_ = std::make_unique<Rebaser>(std::move(context));

            grips_ = std::make_unique<GripCombo>(node_.get());
            session_ = std::make_unique<VrSession>(node_.get());

            fsm_ = std::make_unique<FsmClient>(node_, "fsm_state", "fsm_command");
            mode_client_ =
                std::make_unique<HumanoidModeClient>(node_, "test_controller", "mode_command");

            // 假控制器的状态与命令通道。
            fsm_pub_ = node_->create_publisher<std_msgs::msg::Int32>(
                "fsm_state", rclcpp::QoS(1).reliable().transient_local());
            wbc_pub_ = node_->create_publisher<WbcState>(
                "test_controller/current_state", rclcpp::QoS(1).reliable().transient_local());
            caps_pub_ = node_->create_publisher<arms_ros2_control_msgs::msg::WbcCapability>(
                "wbc_capabilities", rclcpp::QoS(1).reliable().transient_local());
            command_sub_ = node_->create_subscription<std_msgs::msg::String>(
                "mode_command", 20,
                [this](const std_msgs::msg::String::SharedPtr msg)
                { commands_.push_back(msg->data); });

            executor_->add_node(node_);

            // 初始状态：控制器报「锁定 + 身体自由 + 双臂使能 + 头部关闭」。
            publishWbc();
            publishCaps();

            VrSession::Deps deps;
            deps.handles = &handles_;
            deps.arms = &arms_;
            deps.rebaser = rebaser_.get();
            deps.ledger = ledger_.get();
            deps.optical = nullptr; // 本用例集覆盖“无光学握手”的主路径
            deps.grips = grips_.get();
            deps.topology = [this]() { return topology_; };
            deps.ensure_continuous = [this]() { ++continuous_calls; };
            deps.stop_head_tracking = [this]() { ++head_stops; };
            deps.reset_mapping = [this]() { ++mapping_resets; };
            deps.begin_tracking = [this]() { ++begin_tracking_calls; };
            deps.suspend_normal = [this]()
            {
                ++suspend_calls;
                session_->suspendNormal();
            };
            deps.resume_normal = [this]()
            {
                ++resume_calls;
                session_->resetNormalRunState();
            };
            deps.missing_skeleton = [this]() { return missing_; };
            session_->bind(std::move(deps));
            session_->attachFsm(fsm_.get());
            session_->attachModeClient(mode_client_.get());
            spin(30);
        }

        /** 推进执行器一段时间（毫秒）。 */
        void spin(int ms)
        {
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
            while (std::chrono::steady_clock::now() < deadline)
            {
                executor_->spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }

        void publishFsm(int32_t state)
        {
            std_msgs::msg::Int32 msg;
            msg.data = state;
            fsm_pub_->publish(msg);
            spin(30);
        }

        /** 按需改写 WBC 状态并发布（默认值见构造函数）。 */
        void publishWbc(const std::function<void(WbcState&)>& mutate = {})
        {
            WbcState msg;
            msg.base_state = WbcState::BASE_LOCKED;
            msg.body_state = WbcState::BODY_FREE;
            msg.head_state = WbcState::HEAD_DISABLED;
            msg.bimanual_state = WbcState::BIMANUAL_INDEPENDENT;
            msg.left_arm_state = WbcState::ARM_ENABLED;
            msg.right_arm_state = WbcState::ARM_ENABLED;
            msg.home_joint_reference_enabled = false;
            if (mutate)
            {
                mutate(msg);
            }
            wbc_pub_->publish(msg);
            spin(30);
        }

        void publishCaps()
        {
            arms_ros2_control_msgs::msg::WbcCapability caps;
            caps.has_home_joint_reference = true;
            caps_pub_->publish(caps);
            spin(20);
        }

        void setStick(Side side, double x, double y)
        {
            handles_[index(side)].stick = Eigen::Vector2d(x, y);
        }

        void setMeasured(Side side, double x, double y, double z)
        {
            ArmState& arm = arms_[index(side)];
            arm.measured.position = Eigen::Vector3d(x, y, z);
            arm.measured.orientation = Eigen::Quaterniond::Identity();
            arm.has_measured = true;
        }

        void setHandlePose(Side side, double x, double y, double z)
        {
            HandleState& handle = handles_[index(side)];
            handle.pose.position = Eigen::Vector3d(x, y, z);
            handle.pose.orientation = Eigen::Quaterniond::Identity();
            handle.seen = true;
        }

        /** 命令是异步到达的：读之前先把执行器推一小段。 */
        bool hasCommand(const std::string& command)
        {
            spin(20);
            for (const auto& item : commands_)
            {
                if (item == command)
                {
                    return true;
                }
            }
            return false;
        }

        std::string lastCommand()
        {
            spin(20);
            return commands_.empty() ? std::string{} : commands_.back();
        }

        void clearCommands() { commands_.clear(); }

        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;

        std::array<HandleState, 2> handles_;
        std::array<ArmState, 2> arms_;
        std::unique_ptr<TargetLedger> ledger_;
        std::shared_ptr<tf2_ros::Buffer> tf_;
        std::unique_ptr<Rebaser> rebaser_;
        std::unique_ptr<GripCombo> grips_;
        std::unique_ptr<VrSession> session_;
        std::unique_ptr<FsmClient> fsm_;
        std::unique_ptr<HumanoidModeClient> mode_client_;

        std::string ee_frame_;
        std::string follow_frame_;
        bool ee_ready_{true};
        Topology topology_{Topology::SplitBody};
        std::vector<std::string> missing_;

        int continuous_calls{0};
        int head_stops{0};
        int mapping_resets{0};
        int begin_tracking_calls{0};
        int suspend_calls{0};
        int resume_calls{0};

        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr fsm_pub_;
        rclcpp::Publisher<WbcState>::SharedPtr wbc_pub_;
        rclcpp::Publisher<arms_ros2_control_msgs::msg::WbcCapability>::SharedPtr caps_pub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;

    private:
        std::vector<std::string> commands_;
    };

    /** 把会话推进到「已使能 + OCS2 + 更新模式」这一常用起点。 */
    void enterUpdateMode(SessionHarness& harness)
    {
        harness.session_->setEnabled(true);
        harness.publishFsm(kOcs2);
        harness.session_->toggleUpdate();
        harness.spin(30);
    }
} // namespace

// =============================================================================
// 模式锁存
// =============================================================================

TEST(VrSession, IdleByDefaultAndRejectsEveryAction)
{
    SessionHarness harness;
    EXPECT_FALSE(harness.session_->enabled());
    EXPECT_EQ(harness.session_->mode(), ModeId::Idle);
    EXPECT_FALSE(harness.session_->allows(Action::UpdateToggle));
    EXPECT_FALSE(harness.session_->allows(Action::WholeBodyToggle));
    EXPECT_FALSE(harness.session_->allows(Action::None));
}

TEST(VrSession, EnablingStartsInStorageAndAllowsLocalControls)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);

    EXPECT_EQ(harness.session_->mode(), ModeId::NormalStorage);
    EXPECT_TRUE(harness.session_->allows(Action::UpdateToggle));
    EXPECT_TRUE(harness.session_->allows(Action::MirrorToggle));
    EXPECT_TRUE(harness.session_->allows(Action::ChassisToggle));
    // 全身模式专属动作在普通模式不可用。
    EXPECT_FALSE(harness.session_->allows(Action::AbsoluteTrackingToggle));
}

TEST(VrSession, UpdateToggleIsIgnoredOutsideOcs2)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);
    harness.publishFsm(kHold);

    harness.session_->toggleUpdate();
    EXPECT_EQ(harness.session_->mode(), ModeId::NormalStorage);

    harness.publishFsm(kOcs2);
    harness.session_->toggleUpdate();
    EXPECT_EQ(harness.session_->mode(), ModeId::NormalUpdate);
}

TEST(VrSession, EnteringUpdateAnchorsBothArmsAndClearsSticks)
{
    SessionHarness harness;
    harness.setMeasured(Side::Left, 0.3, 0.2, 0.5);
    harness.setMeasured(Side::Right, 0.3, -0.2, 0.5);
    harness.arms_[index(Side::Left)].stick.translation = Eigen::Vector3d(1, 2, 3);
    harness.arms_[index(Side::Right)].stick.yaw = 0.4;

    enterUpdateMode(harness);

    EXPECT_EQ(harness.session_->mode(), ModeId::NormalUpdate);
    EXPECT_TRUE(harness.arms_[index(Side::Left)].origin_valid);
    EXPECT_TRUE(harness.arms_[index(Side::Right)].origin_valid);
    EXPECT_TRUE(harness.arms_[index(Side::Left)].stick.isZero());
    EXPECT_TRUE(harness.arms_[index(Side::Right)].stick.isZero());
    EXPECT_EQ(harness.continuous_calls, 1);
}

TEST(VrSession, LeavingUpdateStopsHeadTracking)
{
    SessionHarness harness;
    enterUpdateMode(harness);
    const int before = harness.head_stops;

    harness.session_->toggleUpdate();
    EXPECT_EQ(harness.session_->mode(), ModeId::NormalStorage);
    EXPECT_GT(harness.head_stops, before);
}

TEST(VrSession, MirrorToggleForcesStorageAndResetsProfile)
{
    SessionHarness harness;
    enterUpdateMode(harness);

    harness.session_->toggleMirror();
    EXPECT_TRUE(harness.session_->mirror());
    EXPECT_EQ(harness.session_->mode(), ModeId::NormalStorage);

    harness.session_->toggleMirrorProfile();
    EXPECT_EQ(harness.session_->mirrorProfile(), MirrorProfile::B);

    harness.session_->toggleMirror();
    EXPECT_FALSE(harness.session_->mirror());
    // 关闭镜像时方案复位为 A，避免下次开启带着旧方案。
    EXPECT_EQ(harness.session_->mirrorProfile(), MirrorProfile::A);
}

TEST(VrSession, MirrorProfileIsIgnoredWhenMirrorOff)
{
    SessionHarness harness;
    harness.session_->toggleMirrorProfile();
    EXPECT_EQ(harness.session_->mirrorProfile(), MirrorProfile::A);
}

TEST(VrSession, HandleOfArmFollowsMirror)
{
    SessionHarness harness;
    EXPECT_EQ(harness.session_->handleOf(Side::Left), Side::Left);

    harness.session_->toggleMirror();
    EXPECT_EQ(harness.session_->handleOf(Side::Left), Side::Right);
    EXPECT_EQ(harness.session_->handleOf(Side::Right), Side::Left);
}

// =============================================================================
// 单臂相位
// =============================================================================

TEST(VrSession, PauseThenResumeRebuildsAnchorAndClearsStick)
{
    SessionHarness harness;
    harness.setMeasured(Side::Left, 0.3, 0.2, 0.5);
    enterUpdateMode(harness);

    harness.arms_[index(Side::Left)].stick.translation = Eigen::Vector3d(0.1, 0.0, 0.0);
    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_TRUE(harness.session_->armPaused(Side::Left));
    EXPECT_TRUE(harness.arms_[index(Side::Left)].origin_valid); // 暂停不清锚点

    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_FALSE(harness.session_->armPaused(Side::Left));
    EXPECT_TRUE(harness.arms_[index(Side::Left)].origin_valid);
    EXPECT_TRUE(harness.arms_[index(Side::Left)].stick.isZero());
}

TEST(VrSession, ArmToggleIgnoredOutsideUpdateMode)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);

    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_FALSE(harness.session_->armPaused(Side::Left));
}

TEST(VrSession, ArmToggleIgnoredWhileTopologyUnknown)
{
    SessionHarness harness;
    harness.topology_ = Topology::Unknown;
    enterUpdateMode(harness);

    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_FALSE(harness.session_->armPaused(Side::Left));
}

TEST(VrSession, ArmSuppressionOnlyAppliesInFullBody)
{
    SessionHarness harness;
    harness.topology_ = Topology::SplitBody;
    harness.publishWbc([](WbcState& msg) { msg.left_arm_state = WbcState::ARM_DISABLED; });

    EXPECT_FALSE(harness.session_->armSuppressed(Side::Left));

    harness.topology_ = Topology::FullBody;
    EXPECT_TRUE(harness.session_->armSuppressed(Side::Left));
    EXPECT_FALSE(harness.session_->armSuppressed(Side::Right));
}

TEST(VrSession, ReEnablingArmRequestsRebaseAndSuppressesUntilReady)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.publishWbc([](WbcState& msg) { msg.left_arm_state = WbcState::ARM_DISABLED; });

    // 控制器把该臂切回使能：进入“等待重建”相位。
    harness.publishWbc();
    EXPECT_TRUE(harness.session_->armRebasePending(Side::Left));
    EXPECT_TRUE(harness.session_->armSuppressed(Side::Left));

    // 实测位姿可用后，恢复流程应当一次成功并解除抑制。
    harness.setMeasured(Side::Left, 0.4, 0.1, 0.6);
    EXPECT_TRUE(harness.session_->prepareArmInput(Side::Left));
    EXPECT_FALSE(harness.session_->armSuppressed(Side::Left));
    EXPECT_FALSE(harness.session_->armRebasePending(Side::Left));
}

TEST(VrSession, PrepareArmInputFailsWithoutMeasuredPose)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.publishWbc([](WbcState& msg) { msg.left_arm_state = WbcState::ARM_DISABLED; });
    harness.publishWbc();

    // 没有实测位姿：本帧无法建立锚点，必须继续抑制而不是放行。
    EXPECT_FALSE(harness.session_->prepareArmInput(Side::Left));
    EXPECT_TRUE(harness.session_->armSuppressed(Side::Left));
}

// =============================================================================
// WBC 请求
// =============================================================================

TEST(VrSession, BaseToggleInNormalModeCyclesLockAndUnlock)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.setStick(Side::Right, 0.0, 0.0);
    harness.clearCommands();

    ASSERT_TRUE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));
    EXPECT_EQ(harness.lastCommand(), "BASE_UNLOCK");
    // 摇杆未回中时请求保持 pending。
    harness.setStick(Side::Right, 0.9, 0.0);
    EXPECT_TRUE(harness.session_->advanceWbcToggle());

    // 控制器确认 + 摇杆回中 → 解除。
    harness.publishWbc([](WbcState& msg) { msg.base_state = WbcState::BASE_UNLOCKED; });
    harness.setStick(Side::Right, 0.0, 0.0);
    EXPECT_FALSE(harness.session_->advanceWbcToggle());

    // 已是随动：下一次切回锁定。
    ASSERT_TRUE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));
    EXPECT_EQ(harness.lastCommand(), "BASE_LOCK");
}

TEST(VrSession, BaseToggleInWholeBodyCyclesLockAndTrack)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();
    harness.spin(30);
    ASSERT_TRUE(harness.session_->wholeBody());
    harness.clearCommands();

    ASSERT_TRUE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));
    EXPECT_EQ(harness.lastCommand(), "BASE_TRACK");
}

TEST(VrSession, BaseToggleRequiresFullBodyAndOcs2)
{
    SessionHarness harness;
    harness.topology_ = Topology::SplitBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);

    EXPECT_FALSE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));
}

TEST(VrSession, ArmToggleRejectedWhileBimanualCoupled)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.publishWbc([](WbcState& msg) { msg.bimanual_state = WbcState::BIMANUAL_COUPLED; });
    harness.clearCommands();

    EXPECT_FALSE(harness.session_->requestWbcToggle(WbcTarget::LeftArm, "test"));
    EXPECT_TRUE(harness.session_->wbc().bimanual == WbcState::BIMANUAL_COUPLED);
    EXPECT_TRUE(harness.lastCommand().empty());
}

TEST(VrSession, BimanualCouplingRejectedWhenAnArmDisabled)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.publishWbc([](WbcState& msg) { msg.right_arm_state = WbcState::ARM_DISABLED; });

    EXPECT_FALSE(harness.session_->requestWbcToggle(WbcTarget::Bimanual, "test"));
}

TEST(VrSession, HomeJointRejectedWithoutCapability)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);

    arms_ros2_control_msgs::msg::WbcCapability caps;
    caps.has_home_joint_reference = false;
    harness.caps_pub_->publish(caps);
    harness.spin(30);

    EXPECT_FALSE(harness.session_->requestWbcToggle(WbcTarget::HomeJoint, "test"));
}

TEST(VrSession, ToggleRequestTimesOutOnlyAfterStickCenters)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.setStick(Side::Right, 0.0, 0.0);
    ASSERT_TRUE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));

    // 控制器一直不确认；摇杆按住时请求不能丢，否则松手会误触发别的功能。
    harness.setStick(Side::Right, 0.8, 0.0);
    harness.spin(2100);
    EXPECT_TRUE(harness.session_->advanceWbcToggle());

    // 回中后超时才生效。
    harness.setStick(Side::Right, 0.0, 0.0);
    EXPECT_FALSE(harness.session_->advanceWbcToggle());
}

TEST(VrSession, BodyModeRequestRequiresOcs2AndFullBody)
{
    SessionHarness harness;
    harness.topology_ = Topology::SplitBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.clearCommands();

    EXPECT_FALSE(harness.session_->requestBodyMode(WbcState::BODY_TRACKING, "test"));

    harness.topology_ = Topology::FullBody;
    EXPECT_TRUE(harness.session_->requestBodyMode(WbcState::BODY_TRACKING, "test"));
    EXPECT_EQ(harness.lastCommand(), "BODY_TRACKING");
}

TEST(VrSession, BodyModeRequestConfirmsOnBodyStateAndStickCenter)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.setStick(Side::Left, 0.0, 0.0);
    ASSERT_TRUE(harness.session_->requestBodyMode(WbcState::BODY_TRACKING, "test"));

    harness.publishWbc([](WbcState& msg) { msg.body_state = WbcState::BODY_TRACKING; });
    EXPECT_FALSE(harness.session_->advanceBodyRequest());
    EXPECT_TRUE(harness.session_->bodyTrackingActive());
}

// =============================================================================
// Y/B 语义
// =============================================================================

TEST(VrSession, YbSemanticsEnablesDisabledArmThenKeepsItPaused)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.publishWbc([](WbcState& msg) { msg.left_arm_state = WbcState::ARM_DISABLED; });
    harness.clearCommands();

    EXPECT_FALSE(harness.session_->ybPauseSemantics());
    harness.session_->toggleYbSemantics();
    EXPECT_TRUE(harness.session_->ybPauseSemantics());
    // 切到「VR 暂停」语义时，被控制器禁用的手臂要先使能。
    EXPECT_TRUE(harness.hasCommand("LEFT_ARM_ENABLE"));
    EXPECT_TRUE(harness.session_->ybConversionPending());

    // 控制器确认使能：进入「等待重建」，转换标志必须保留——重建完成后才知道是否保持暂停。
    harness.publishWbc();
    EXPECT_TRUE(harness.session_->armRebasePending(Side::Left));
    EXPECT_TRUE(harness.session_->ybConversionPending());

    // 实测位姿就绪后重建完成：按 Y/B 语义该臂保持暂停。
    harness.setMeasured(Side::Left, 0.4, 0.1, 0.6);
    EXPECT_TRUE(harness.session_->prepareArmInput(Side::Left));
    EXPECT_FALSE(harness.session_->ybConversionPending());
    EXPECT_TRUE(harness.session_->armPaused(Side::Left));
}

TEST(VrSession, YbConversionIsRejectedWhileWbcRequestPending)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.setStick(Side::Right, 0.0, 0.0);
    ASSERT_TRUE(harness.session_->requestWbcToggle(WbcTarget::Base, "test"));

    harness.session_->toggleYbSemantics();
    EXPECT_FALSE(harness.session_->ybPauseSemantics());
}

/**
 * 语义锁存与 OCS2 无关：用户经常在进入 OCS2 之前就先配好。
 *
 * 之前的实现要求 OCS2，普通模式下按 16 会被静默拒绝，于是 Y/B 永远停在
 * 默认的「WBC 单臂禁用」语义上——这就是「语义切换不起作用」的现象。
 */
TEST(VrSession, YbSemanticsTogglesOutsideOcs2)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kHold);
    harness.clearCommands();

    ASSERT_FALSE(harness.session_->ybPauseSemantics());
    harness.session_->toggleYbSemantics();
    EXPECT_TRUE(harness.session_->ybPauseSemantics());

    // 非 OCS2 时控制器不消费 mode_command：锁存切换不能顺手发命令。
    harness.spin(30);
    EXPECT_TRUE(harness.lastCommand().empty());

    harness.session_->toggleYbSemantics();
    EXPECT_FALSE(harness.session_->ybPauseSemantics());
}

/** 「VR 暂停」语义下，普通模式的 Y/B 不再碰控制器单臂使能。 */
TEST(VrSession, YbPauseSemanticsMakesNormalModeTogglePauseVr)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    enterUpdateMode(harness);
    harness.setMeasured(Side::Left, 0.40, 0.10, 0.60);

    harness.session_->toggleYbSemantics();
    ASSERT_TRUE(harness.session_->ybPauseSemantics());
    harness.clearCommands();

    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_TRUE(harness.session_->armPaused(Side::Left));
    harness.spin(30);
    EXPECT_TRUE(harness.lastCommand().empty());

    harness.session_->toggleArm(Side::Left, "test");
    EXPECT_FALSE(harness.session_->armPaused(Side::Left));
}

// =============================================================================
// 全身会话
// =============================================================================

TEST(VrSession, WholeBodyRejectedWhenSkeletonMissing)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.missing_ = {"左肩", "人体基坐标系"};

    harness.session_->toggleWholeBody();
    EXPECT_FALSE(harness.session_->wholeBody());
    EXPECT_EQ(harness.session_->mode(), ModeId::NormalStorage);
}

TEST(VrSession, WholeBodyRejectedWithoutFullBodyTopology)
{
    SessionHarness harness;
    harness.topology_ = Topology::SplitBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);

    harness.session_->toggleWholeBody();
    EXPECT_FALSE(harness.session_->wholeBody());
}

TEST(VrSession, WholeBodyEnterSuspendsNormalModeAndRequestsTracking)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleMirror(); // 进入全身前应被清掉
    // 普通模式遗留的「随动」：进入全身后必须改成「追踪」。
    harness.publishWbc([](WbcState& msg) { msg.base_state = WbcState::BASE_UNLOCKED; });
    harness.clearCommands();

    harness.session_->toggleWholeBody();
    harness.spin(30);

    EXPECT_TRUE(harness.session_->wholeBody());
    EXPECT_EQ(harness.session_->mode(), ModeId::WholeBodyIdle);
    EXPECT_FALSE(harness.session_->mirror());
    EXPECT_FALSE(harness.session_->updateMode());
    EXPECT_EQ(harness.suspend_calls, 1);
    EXPECT_TRUE(harness.hasCommand("BODY_TRACKING"));
    EXPECT_TRUE(harness.hasCommand("HEAD_TRACKING"));
    EXPECT_TRUE(harness.hasCommand("BASE_TRACK"));
}

TEST(VrSession, WholeBodyTrackingToggleSwitchesMode)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();

    harness.session_->toggleAbsoluteTracking();
    EXPECT_EQ(harness.session_->mode(), ModeId::WholeBodyTrack);
    EXPECT_EQ(harness.begin_tracking_calls, 1);

    harness.session_->toggleAbsoluteTracking();
    EXPECT_EQ(harness.session_->mode(), ModeId::WholeBodyIdle);
    EXPECT_GT(harness.mapping_resets, 0);
}

TEST(VrSession, WholeBodyExitReleasesBaseTrackingAndResumesNormal)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();
    harness.publishWbc([](WbcState& msg) { msg.base_state = WbcState::BASE_TRACKING; });
    harness.clearCommands();

    harness.session_->toggleWholeBody();
    harness.spin(30);

    EXPECT_FALSE(harness.session_->wholeBody());
    EXPECT_EQ(harness.resume_calls, 1);
    EXPECT_EQ(harness.lastCommand(), "BASE_LOCK");
}

TEST(VrSession, LeavingOcs2ExitsWholeBodyAutomatically)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();
    ASSERT_TRUE(harness.session_->wholeBody());

    harness.publishFsm(kHold);
    harness.session_->onFsmChanged();

    EXPECT_FALSE(harness.session_->wholeBody());
    EXPECT_EQ(harness.resume_calls, 1);
}

TEST(VrSession, LosingFullBodyTopologyExitsWholeBody)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();

    harness.session_->onTopologyChanged(Topology::SplitBody);
    EXPECT_FALSE(harness.session_->wholeBody());
}

TEST(VrSession, DisablingVrDropsWholeBodyLatches)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    harness.session_->setEnabled(true);
    harness.publishFsm(kOcs2);
    harness.session_->toggleWholeBody();
    harness.session_->toggleAbsoluteTracking();

    harness.session_->setEnabled(false);
    EXPECT_FALSE(harness.session_->wholeBody());
    EXPECT_FALSE(harness.session_->absoluteTracking());
    EXPECT_EQ(harness.session_->mode(), ModeId::Idle);
}

// =============================================================================
// 握把短按
// =============================================================================

TEST(VrSession, GripShortPressTogglesStickPlane)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);

    harness.grips_->update(/*left=*/true, /*right=*/false);
    harness.grips_->update(/*left=*/false, /*right=*/false);
    EXPECT_TRUE(harness.session_->armStickZYaw(Side::Left));
    EXPECT_FALSE(harness.session_->armStickZYaw(Side::Right));

    harness.grips_->update(false, true);
    harness.grips_->update(false, false);
    EXPECT_TRUE(harness.session_->armStickZYaw(Side::Right));
}

TEST(VrSession, GripShortPressAppliesToMirroredArm)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);
    harness.session_->toggleMirror();

    harness.grips_->update(true, false);
    harness.grips_->update(false, false);
    // 镜像后左手柄控制右臂。
    EXPECT_TRUE(harness.session_->armStickZYaw(Side::Right));
    EXPECT_FALSE(harness.session_->armStickZYaw(Side::Left));
}

TEST(VrSession, ConsumedComboDoesNotFireShortPress)
{
    SessionHarness harness;
    harness.session_->setEnabled(true);

    harness.grips_->update(true, true);
    harness.grips_->markConsumed(true, true);
    harness.grips_->update(false, false);
    EXPECT_FALSE(harness.session_->armStickZYaw(Side::Left));
    EXPECT_FALSE(harness.session_->armStickZYaw(Side::Right));
}

// =============================================================================
// HUD 快照
// =============================================================================

TEST(VrSession, SnapshotReflectsLatches)
{
    SessionHarness harness;
    harness.topology_ = Topology::FullBody;
    enterUpdateMode(harness);
    harness.session_->toggleMirror();

    ModeSnapshot snapshot;
    harness.session_->fillSnapshot(snapshot);

    EXPECT_TRUE(snapshot.enabled);
    EXPECT_FALSE(snapshot.update_mode); // 镜像切换后回到存储态
    EXPECT_TRUE(snapshot.mirror);
    EXPECT_EQ(snapshot.topology, Topology::FullBody);
    EXPECT_EQ(snapshot.left_stick_plane, StickPlane::Xy);
}
