#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "arms_target_manager/core/TargetRouter.h"

#include "vr_test_env.h"

namespace arc = arms_ros2_control::command;

namespace
{
    static const int kRosGuard = vr_test::registerRosShutdownGuard();

    using Pose = geometry_msgs::msg::Pose;
    using PoseStamped = geometry_msgs::msg::PoseStamped;
    using Channel = arc::Channel;
    using SourceId = arc::SourceId;
    using Priority = arc::Priority;
    using VerdictCode = arc::VerdictCode;
    using Intent = arc::Intent;
    using TargetRouter = arc::TargetRouter;

    /** 控制系 / marker 系都取这个值：两者相同即不需要 TF。 */
    constexpr const char* kFrame = "world";

    Pose makePose(double x, double y, double z)
    {
        Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.w = 1.0;
        return pose;
    }

    /** 构造一次提交；坐标系固定为 kFrame，租约由调用方给。 */
    Intent makeIntent(Channel channel, SourceId source, Priority priority,
                      const Pose& pose, std::chrono::milliseconds lease,
                      bool publish = true, const std::string& frame = kFrame)
    {
        Intent intent;
        intent.channel = channel;
        intent.source = source;
        intent.priority = priority;
        intent.position = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
        intent.orientation =
            Eigen::Quaterniond(pose.orientation.w, pose.orientation.x,
                               pose.orientation.y, pose.orientation.z);
        intent.frame = frame;
        intent.lease = lease;
        intent.publish = publish;
        return intent;
    }

    /** sut 与 io 分属两个节点，挂载同一执行器以便同步接收回调。 */
    class RouterHarness
    {
    public:
        explicit RouterHarness(bool dual_arm = true)
        {
            vr_test::ensureRosInitialized();

            sut_ = rclcpp::Node::make_shared("router_sut");
            io_ = rclcpp::Node::make_shared("router_io");

            executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
            executor_->add_node(sut_);
            executor_->add_node(io_);

            tf_ = std::make_shared<tf2_ros::Buffer>(sut_->get_clock());

            TargetRouter::Config config;
            config.control_frame = kFrame;
            config.marker_frame = kFrame;
            config.dual_arm = dual_arm;
            config.publish_rate = 20.0;
            router_ = std::make_unique<TargetRouter>(sut_, tf_, config);

            auto left = sut_->create_publisher<Pose>("left_target", 1);
            auto left_stamped = sut_->create_publisher<PoseStamped>("left_target/stamped", 1);
            rclcpp::Publisher<Pose>::SharedPtr right;
            rclcpp::Publisher<PoseStamped>::SharedPtr right_stamped;
            if (dual_arm)
            {
                right = sut_->create_publisher<Pose>("right_target", 1);
                right_stamped = sut_->create_publisher<PoseStamped>("right_target/stamped", 1);
            }
            router_->start(left, left_stamped, right, right_stamped);

            subscribe<Pose>("left_target", left_);
            subscribe<PoseStamped>("left_target/stamped", left_stamped_);
            subscribe<Pose>("right_target", right_);
            subscribe<Pose>("head_target", head_);
            subscribe<Pose>("body_target", body_);
            subscribe<Pose>("base_target", base_);
            subscribe<nav_msgs::msg::Path>("dual_target/stamped", dual_);

            spin(30);
        }

        ~RouterHarness()
        {
            // 先摘掉节点再析构，避免执行器持有已销毁节点。
            if (executor_)
            {
                executor_->cancel();
            }
            router_.reset();
            executor_.reset();
            io_.reset();
            sut_.reset();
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

        TargetRouter& router() { return *router_; }
        const rclcpp::Node::SharedPtr& ioNode() const { return io_; }

        const std::vector<Pose>& left() const { return left_; }
        const std::vector<PoseStamped>& leftStamped() const { return left_stamped_; }
        const std::vector<Pose>& right() const { return right_; }
        const std::vector<Pose>& head() const { return head_; }
        const std::vector<Pose>& body() const { return body_; }
        const std::vector<Pose>& base() const { return base_; }
        const std::vector<nav_msgs::msg::Path>& dual() const { return dual_; }

        void clear() 
        {
            spin(20);
            left_.clear();
            left_stamped_.clear();
            right_.clear();
            head_.clear();
            body_.clear();
            base_.clear();
            dual_.clear();
        }

    private:
        template <typename MsgT>
        void subscribe(const std::string& topic, std::vector<MsgT>& sink)
        {
            subs_.push_back(io_->create_subscription<MsgT>(
                topic, 10, [&sink](const typename MsgT::ConstSharedPtr msg) { sink.push_back(*msg); }));
        }

        rclcpp::Node::SharedPtr sut_;
        rclcpp::Node::SharedPtr io_;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
        std::shared_ptr<tf2_ros::Buffer> tf_;
        std::unique_ptr<TargetRouter> router_;
        std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;

        std::vector<Pose> left_;
        std::vector<PoseStamped> left_stamped_;
        std::vector<Pose> right_;
        std::vector<Pose> head_;
        std::vector<Pose> body_;
        std::vector<Pose> base_;
        std::vector<nav_msgs::msg::Path> dual_;
    };
} // namespace

// ===========================================================================
// 拒绝路径
// ===========================================================================

/** 单臂模式下右臂通道没有发布器，任何提交都应被拒绝而不是静默丢弃。 */
TEST(TargetRouter, RejectsWhenChannelHasNoPublisher)
{
    RouterHarness harness(/*dual_arm=*/false);
    EXPECT_FALSE(harness.router().hasPublisher(Channel::ArmRight));

    const auto verdict = harness.router().submit(
        makeIntent(Channel::ArmRight, SourceId::Vr, Priority::Normal,
                   makePose(1.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_FALSE(verdict.accepted);
    EXPECT_EQ(verdict.code, VerdictCode::NoPublisher);
}

/** 没有声明来源的提交将被拒绝。 */
TEST(TargetRouter, RejectsIntentWithoutSource)
{
    RouterHarness harness;
    const auto verdict = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::None, Priority::Normal,
                   makePose(1.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_FALSE(verdict.accepted);
    EXPECT_EQ(verdict.code, VerdictCode::NoSource);
}

/** 非有限位姿必须被挡在发布之前，不能送到控制器。 */
TEST(TargetRouter, RejectsNonFinitePose)
{
    RouterHarness harness;
    Pose pose = makePose(1.0, 0.0, 0.0);
    pose.position.x = std::nan("");
    const auto verdict = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal, pose,
                   std::chrono::milliseconds(500)));

    EXPECT_FALSE(verdict.accepted);
    EXPECT_EQ(verdict.code, VerdictCode::InvalidPose);
    harness.spin(20);
    EXPECT_TRUE(harness.left().empty());
}

/** 坐标系换算不可用时返回 NoTransform 并拒绝发布。 */
TEST(TargetRouter, RejectsWhenTransformUnavailable)
{
    RouterHarness harness;
    // TF 缓冲为空，"base_link" → "world" 必然失败。
    const auto verdict = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                   makePose(1.0, 0.0, 0.0), std::chrono::milliseconds(500),
                   /*publish=*/true, /*frame=*/"base_link"));

    EXPECT_FALSE(verdict.accepted);
    EXPECT_EQ(verdict.code, VerdictCode::NoTransform);
    harness.spin(20);
    EXPECT_TRUE(harness.left().empty());
}

// ===========================================================================
// 仲裁
// ===========================================================================

/** RViz 拖拽（High）永远能抢占 VR（Normal）。 */
TEST(TargetRouter, RvizPreemptsVr)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);

    const auto rviz = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::Rviz, Priority::High,
                   makePose(2.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_TRUE(rviz.accepted) << "RViz 应能抢占 VR，实际原因：" << rviz.reason;

    // 抢占后 VR 这一帧必须被拒，且是可识别的"被占用"类拒绝。
    const auto vr_again = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                   makePose(3.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_FALSE(vr_again.accepted);
    EXPECT_EQ(vr_again.code, VerdictCode::ManualOverride);
    EXPECT_TRUE(arc::isContentionVerdict(vr_again.code));
}

/** 同优先级之间先占先得，后到者返回 Busy。 */
TEST(TargetRouter, SamePriorityCannotPreempt)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);

    const auto other = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::ControlInput, Priority::Normal,
                   makePose(2.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_FALSE(other.accepted);
    EXPECT_EQ(other.code, VerdictCode::Busy);
}

/** 租约到期即自动交还：不需要显式 release，另一来源就能写。 */
TEST(TargetRouter, LeaseExpiryFreesChannel)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(60)))
                    .accepted);

    // 租约内：另一来源被挡。
    EXPECT_FALSE(harness.router()
                     .submit(makeIntent(Channel::ArmLeft, SourceId::ControlInput,
                                        Priority::Normal, makePose(2.0, 0.0, 0.0),
                                        std::chrono::milliseconds(60)))
                     .accepted);

    // 租约外：通道自动可写。
    harness.spin(200);
    const auto after = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::ControlInput, Priority::Normal,
                   makePose(2.0, 0.0, 0.0), std::chrono::milliseconds(60)));
    EXPECT_TRUE(after.accepted) << "租约到期后应可写，实际原因：" << after.reason;
}

/** 屏蔽表：被屏蔽的来源写不进去，解除后恢复。 */
TEST(TargetRouter, BlockedSourceCannotWrite)
{
    RouterHarness harness;

    harness.router().setBlocked(Channel::ArmLeft, SourceId::ControlInput, true);
    EXPECT_FALSE(harness.router().canWrite(Channel::ArmLeft, SourceId::ControlInput));
    // 屏蔽只针对该来源，Rviz 不受影响。
    EXPECT_TRUE(harness.router().canWrite(Channel::ArmLeft, SourceId::Rviz));

    const auto blocked = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::ControlInput, Priority::Normal,
                   makePose(1.0, 0.0, 0.0), std::chrono::milliseconds(500)));
    EXPECT_FALSE(blocked.accepted);
    EXPECT_EQ(blocked.code, VerdictCode::Blocked);

    harness.router().setBlocked(Channel::ArmLeft, SourceId::ControlInput, false);
    EXPECT_TRUE(harness.router().canWrite(Channel::ArmLeft, SourceId::ControlInput));
    EXPECT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::ControlInput,
                                       Priority::Normal, makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
}

// ===========================================================================
// 预览与发布
// ===========================================================================

/** 连续模式：一次接受即发出一条 left_target。 */
TEST(TargetRouter, PublishesContinuousTarget)
{
    RouterHarness harness;
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.5, -0.5, 0.25),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(50);

    ASSERT_EQ(harness.left().size(), 1U);
    EXPECT_NEAR(harness.left().front().position.x, 1.5, 1e-9);
    EXPECT_NEAR(harness.left().front().position.y, -0.5, 1e-9);
    EXPECT_NEAR(harness.left().front().position.z, 0.25, 1e-9);
    // 预览/发布的分流：连续通道不走 stamped 话题。
    EXPECT_TRUE(harness.leftStamped().empty());
}

/** 预览：publish=false 只记录并刷新显示，不发任何话题。 */
TEST(TargetRouter, PreviewDoesNotPublish)
{
    RouterHarness harness;

    std::vector<Pose> viewed;
    harness.router().setView(Channel::ArmLeft, [&viewed](const Pose& pose)
                             { viewed.push_back(pose); });

    const auto verdict = harness.router().submit(
        makeIntent(Channel::ArmLeft, SourceId::Rviz, Priority::High,
                   makePose(2.0, 0.0, 0.0), std::chrono::milliseconds(500),
                   /*publish=*/false));
    EXPECT_TRUE(verdict.accepted);
    EXPECT_EQ(verdict.code, VerdictCode::Preview);

    harness.spin(50);
    EXPECT_TRUE(harness.left().empty()) << "预览不应该发目标话题";
    ASSERT_FALSE(viewed.empty()) << "预览必须刷新显示";
    EXPECT_NEAR(viewed.back().position.x, 2.0, 1e-9);
}

/** 单次发送：预览之后由菜单触发 publishNow(stamped=true) 才真正下发。 */
TEST(TargetRouter, PublishNowSendsStampedTarget)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Rviz, Priority::High,
                                       makePose(2.0, 1.0, 0.0),
                                       std::chrono::milliseconds(500),
                                       /*publish=*/false))
                    .accepted);
    harness.spin(20);

    ASSERT_TRUE(harness.router().publishNow(Channel::ArmLeft, /*stamped=*/true));
    harness.spin(50);

    ASSERT_EQ(harness.leftStamped().size(), 1U);
    EXPECT_NEAR(harness.leftStamped().front().pose.position.x, 2.0, 1e-9);
    EXPECT_EQ(harness.leftStamped().front().header.frame_id, kFrame);
    EXPECT_TRUE(harness.left().empty());
}

/** 交还控制权后，缓存的命令目标必须失效，避免菜单把过期值再发一次。 */
TEST(TargetRouter, ReleaseDropsCachedCommand)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(2.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500),
                                       /*publish=*/false))
                    .accepted);
    EXPECT_TRUE(harness.router().refreshViewFromLastCommand(Channel::ArmLeft));

    harness.router().release(Channel::ArmLeft, SourceId::Vr);
    EXPECT_FALSE(harness.router().refreshViewFromLastCommand(Channel::ArmLeft));
    EXPECT_FALSE(harness.router().publishNow(Channel::ArmLeft, false));
}

// ===========================================================================
// 交接渐入
// ===========================================================================

/** 租约到期后由另一来源接管时，首帧从上一次实际发出值渐入。 */
TEST(TargetRouter, HandoverRampsFromLastPublished)
{
    RouterHarness harness;

    // 先真正发一次 (1,0,0)，建立 last_published。
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(60)))
                    .accepted);
    harness.spin(50);
    harness.clear();

    // 等租约过期，再由另一来源接管一个明显不同的目标。
    harness.spin(200);
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::ControlInput,
                                       Priority::Normal, makePose(2.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(50);

    ASSERT_EQ(harness.left().size(), 1U);
    const double x = harness.left().front().position.x;
    // 渐入起点是 1.0；若没有交接，这里会是 2.0。
    EXPECT_GT(x, 0.9) << "交接首帧不应直接跳到新目标";
    EXPECT_LT(x, 1.3) << "交接首帧应当接近上一次实际发出值";
}

// ===========================================================================
// 通道与双臂合成
// ===========================================================================

/** 头 / 胸 / 底盘通道与手臂共享同一套发布逻辑。 */
TEST(TargetRouter, PublishesHeadBodyBaseChannels)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::Head, SourceId::Vr, Priority::Normal,
                                       makePose(0.0, 0.0, 1.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::Body, SourceId::Vr, Priority::Normal,
                                       makePose(0.0, 0.0, 0.5),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::Base, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 1.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(50);

    ASSERT_EQ(harness.head().size(), 1U);
    ASSERT_EQ(harness.body().size(), 1U);
    ASSERT_EQ(harness.base().size(), 1U);
    EXPECT_NEAR(harness.head().front().position.z, 1.0, 1e-9);
    EXPECT_NEAR(harness.base().front().position.x, 1.0, 1e-9);
}

/** 双臂合成：任一侧没有已发布目标时拒绝，两侧就绪后 Path 含 2 个位姿。 */
TEST(TargetRouter, DualPublishRequiresBothArms)
{
    RouterHarness harness(/*dual_arm=*/true);

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(30);
    EXPECT_FALSE(harness.router().publishDual(false)) << "只有左臂目标时不应合成";

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmRight, SourceId::Vr, Priority::Normal,
                                       makePose(-1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(30);

    harness.clear();
    ASSERT_TRUE(harness.router().publishDual(/*include_body=*/false));
    harness.spin(50);

    ASSERT_EQ(harness.dual().size(), 1U);
    ASSERT_EQ(harness.dual().front().poses.size(), 2U);
    EXPECT_NEAR(harness.dual().front().poses[0].pose.position.x, 1.0, 1e-9);
    EXPECT_NEAR(harness.dual().front().poses[1].pose.position.x, -1.0, 1e-9);
}

// ===========================================================================
// 模式边界复位
// ===========================================================================

/** 进入 OCS2 时把期望位姿对齐到实测：之后的发送从实测位姿出发。 */
TEST(TargetRouter, ResetChannelToMeasuredAlignsCommand)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(2.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500),
                                       /*publish=*/false))
                    .accepted);

    PoseStamped measured;
    measured.header.frame_id = kFrame;
    measured.pose = makePose(0.5, 0.5, 0.5);
    ASSERT_TRUE(harness.router().resetChannelToMeasured(Channel::ArmLeft, measured));

    ASSERT_TRUE(harness.router().publishNow(Channel::ArmLeft, /*stamped=*/false));
    harness.spin(50);

    ASSERT_EQ(harness.left().size(), 1U);
    EXPECT_NEAR(harness.left().front().position.x, 0.5, 1e-9);
    EXPECT_NEAR(harness.left().front().position.z, 0.5, 1e-9);
}

/** 实测消息缺少坐标系时拒绝复位，保留原有目标。 */
TEST(TargetRouter, ResetRejectsMeasuredWithoutFrame)
{
    RouterHarness harness;

    PoseStamped measured;
    measured.header.frame_id.clear();
    measured.pose = makePose(0.5, 0.5, 0.5);
    EXPECT_FALSE(harness.router().resetChannelToMeasured(Channel::ArmLeft, measured));
}

/** invalidate() 清掉全部通道缓存，之后不能再用旧命令发目标。 */
TEST(TargetRouter, InvalidateClearsCommands)
{
    RouterHarness harness;

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Vr, Priority::Normal,
                                       makePose(1.0, 0.0, 0.0),
                                       std::chrono::milliseconds(500),
                                       /*publish=*/false))
                    .accepted);
    ASSERT_TRUE(harness.router().refreshViewFromLastCommand(Channel::ArmLeft));

    harness.router().invalidate();
    EXPECT_FALSE(harness.router().refreshViewFromLastCommand(Channel::ArmLeft));
    EXPECT_FALSE(harness.router().publishNow(Channel::ArmLeft, false));
}

/** 单次预览与实测复位后，publishDual 应读取待发命令并记录已发布位姿以供后续交接。 */
TEST(TargetRouter, DualPublishUsesStagedCommandsAfterResetAndPreview)
{
    RouterHarness harness(/*dual_arm=*/true);

    PoseStamped left_meas;
    left_meas.header.frame_id = kFrame;
    left_meas.pose = makePose(0.5, 0.4, 0.9);
    PoseStamped right_meas;
    right_meas.header.frame_id = kFrame;
    right_meas.pose = makePose(0.5, -0.4, 0.9);
    PoseStamped body_meas;
    body_meas.header.frame_id = kFrame;
    body_meas.pose = makePose(0.0, 0.0, 0.8);

    ASSERT_TRUE(harness.router().resetChannelToMeasured(Channel::ArmLeft, left_meas));
    ASSERT_TRUE(harness.router().resetChannelToMeasured(Channel::ArmRight, right_meas));
    ASSERT_TRUE(harness.router().resetChannelToMeasured(Channel::Body, body_meas));

    harness.clear();
    ASSERT_TRUE(harness.router().publishDual(/*include_body=*/true));
    harness.spin(50);

    ASSERT_EQ(harness.dual().size(), 1U);
    ASSERT_EQ(harness.dual().front().poses.size(), 3U);
    EXPECT_NEAR(harness.dual().front().poses[0].pose.position.y, 0.4, 1e-9);
    EXPECT_NEAR(harness.dual().front().poses[1].pose.position.y, -0.4, 1e-9);
    EXPECT_NEAR(harness.dual().front().poses[2].pose.position.z, 0.8, 1e-9);

    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Rviz, Priority::High,
                                       makePose(1.5, 0.3, 1.0),
                                       std::chrono::milliseconds(80),
                                       /*publish=*/false))
                    .accepted);
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmRight, SourceId::Rviz, Priority::High,
                                       makePose(1.5, -0.3, 1.0),
                                       std::chrono::milliseconds(80),
                                       /*publish=*/false))
                    .accepted);

    harness.clear();
    ASSERT_TRUE(harness.router().publishDual(/*include_body=*/false));
    harness.spin(50);

    ASSERT_EQ(harness.dual().size(), 1U);
    ASSERT_EQ(harness.dual().front().poses.size(), 2U);
    EXPECT_NEAR(harness.dual().front().poses[0].pose.position.x, 1.5, 1e-9);
    EXPECT_NEAR(harness.dual().front().poses[1].pose.position.x, 1.5, 1e-9);

    // 租约过期后切换输入源，应从双臂发布记录的 1.5 处开始交接渐入。
    harness.spin(120);
    harness.clear();
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::ControlInput,
                                       Priority::Normal, makePose(3.0, 0.3, 1.0),
                                       std::chrono::milliseconds(500)))
                    .accepted);
    harness.spin(50);
    ASSERT_EQ(harness.left().size(), 1U);
    EXPECT_GT(harness.left().front().position.x, 1.4);
    EXPECT_LT(harness.left().front().position.x, 2.0);
}

/** *_current_target 回显订阅在连续模式下刷新视图，单次模式下抑制并用 syncFromReported 对齐。 */
TEST(TargetRouter, ReportedTargetEchoRespectsEchoToViewAndSyncFromReported)
{
    RouterHarness harness(/*dual_arm=*/true);

    std::vector<Pose> views;
    harness.router().setView(Channel::ArmLeft, [&views](const Pose& p) { views.push_back(p); });

    auto reported_pub = harness.ioNode()->create_publisher<PoseStamped>("left_current_target", 10);
    harness.spin(40);

    PoseStamped reported;
    reported.header.frame_id = kFrame;
    reported.pose = makePose(0.4, 0.2, 0.9);
    harness.router().setEchoToView(true);
    reported_pub->publish(reported);
    harness.spin(50);

    ASSERT_FALSE(views.empty());
    EXPECT_NEAR(views.back().position.x, 0.4, 1e-9);

    harness.router().setEchoToView(false);
    ASSERT_TRUE(harness.router()
                    .submit(makeIntent(Channel::ArmLeft, SourceId::Rviz, Priority::High,
                                       makePose(0.1, 0.2, 0.9),
                                       std::chrono::milliseconds(200),
                                       /*publish=*/false))
                    .accepted);
    const std::size_t preview_count = views.size();
    ASSERT_NEAR(views.back().position.x, 0.1, 1e-9);

    reported.pose = makePose(0.8, 0.2, 0.9);
    reported_pub->publish(reported);
    harness.spin(50);
    EXPECT_EQ(views.size(), preview_count);
    EXPECT_NEAR(views.back().position.x, 0.1, 1e-9);

    ASSERT_TRUE(harness.router().syncFromReported(Channel::ArmLeft));
    EXPECT_NEAR(views.back().position.x, 0.8, 1e-9);

    harness.clear();
    ASSERT_TRUE(harness.router().publishNow(Channel::ArmLeft, /*stamped=*/false));
    harness.spin(40);
    ASSERT_EQ(harness.left().size(), 1U);
    EXPECT_NEAR(harness.left().front().position.x, 0.8, 1e-9);
}

/** resetChannelToPose 与 stagedPoseInFrame 可写入并查询底盘初始位姿。 */
TEST(TargetRouter, ResetChannelToPoseAndStagedPoseInFrame)
{
    RouterHarness harness(/*dual_arm=*/true);

    ASSERT_TRUE(harness.router().resetChannelToPose(
        Channel::Base, makePose(1.2, -0.4, 0.0), kFrame));
    const auto staged = harness.router().stagedPoseInFrame(Channel::Base, kFrame);
    ASSERT_TRUE(staged.has_value());
    EXPECT_NEAR(staged->position.x, 1.2, 1e-9);
    EXPECT_NEAR(staged->position.y, -0.4, 1e-9);

    harness.clear();
    ASSERT_TRUE(harness.router().publishNow(Channel::Base, /*stamped=*/false));
    harness.spin(40);
    ASSERT_EQ(harness.base().size(), 1U);
    EXPECT_NEAR(harness.base().front().position.x, 1.2, 1e-9);
}
