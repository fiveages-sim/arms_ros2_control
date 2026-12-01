//
// marker 层测试：spec 表、消息构建、显示场景可见性、耦合跟随几何。
//
// 覆盖重点：
//   ① MarkerSpec 表本身自洽（名字唯一、数量与枚举一致、手柄形态无矛盾组合）；
//   ② MarkerBuilder 的硬约束——controls 永不为空（空 controls 会让 RViz 段错误）、
//      stamp 恒为 0、不可交互时缩到不可见且全透明；
//   ③ MarkerScene 的可见性跟随快照，且"不存在"的目标（单臂模式右臂、
//      未开启的头部）不会被插入；
//   ④ 耦合跟随保持相对位姿。
//
#include <array>
#include <cmath>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>

#include "arms_target_manager/detail/PoseFilters.h"
#include "arms_target_manager/marker/MarkerBuilder.h"
#include "arms_target_manager/marker/MarkerScene.h"
#include "arms_target_manager/marker/MarkerSpec.h"
#include "vr_test_env.h"

namespace arc = arms_ros2_control::command;

namespace
{
    static const int kRosGuard = vr_test::registerRosShutdownGuard();

    geometry_msgs::msg::Pose makePose(double x, double y, double z)
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.w = 1.0;
        return pose;
    }

    /** 统计某个 control 里出现的 marker 类型。 */
    std::size_t countType(const visualization_msgs::msg::InteractiveMarker& marker,
                          int32_t type)
    {
        std::size_t count = 0;
        for (const auto& control : marker.controls)
        {
            for (const auto& body : control.markers)
            {
                if (body.type == type)
                {
                    ++count;
                }
            }
        }
        return count;
    }

    /** 统计某个交互模式的 control 数量。 */
    std::size_t countMode(const visualization_msgs::msg::InteractiveMarker& marker,
                          uint8_t mode)
    {
        std::size_t count = 0;
        for (const auto& control : marker.controls)
        {
            if (control.interaction_mode == mode)
            {
                ++count;
            }
        }
        return count;
    }
} // namespace

// ===========================================================================
// MarkerSpec 表
// ===========================================================================

TEST(MarkerSpec, TableMatchesEnumCount)
{
    EXPECT_EQ(arc::kMarkerCount, arc::kMarkerSpecs.size());
    EXPECT_EQ(arc::kMarkerCount, static_cast<std::size_t>(arc::MarkerId::Count));
}

TEST(MarkerSpec, NamesAreUniqueAndNonEmpty)
{
    std::set<std::string> names;
    for (const auto& spec : arc::kMarkerSpecs)
    {
        ASSERT_NE(spec.name, nullptr);
        EXPECT_FALSE(std::string(spec.name).empty());
        EXPECT_TRUE(names.insert(spec.name).second) << "重复的 marker 名: " << spec.name;
        EXPECT_NE(spec.description, nullptr);
        EXPECT_NE(spec.color, nullptr);
        EXPECT_GT(spec.interactive_scale, 0.0);
    }
}

TEST(MarkerSpec, LookupRoundTripsThroughName)
{
    for (std::size_t i = 0; i < arc::kMarkerCount; ++i)
    {
        const auto id = static_cast<arc::MarkerId>(i);
        EXPECT_EQ(arc::markerIdFromName(arc::markerName(id)), id);
        EXPECT_STREQ(arc::markerSpec(id).name, arc::kMarkerSpecs[i].name);
    }
    EXPECT_EQ(arc::markerIdFromName("no_such_marker"), arc::MarkerId::Count);
}

TEST(MarkerSpec, TfLinkAlwaysHasDefault)
{
    for (const auto& spec : arc::kMarkerSpecs)
    {
        if (spec.tf_link_param != nullptr)
        {
            EXPECT_NE(spec.tf_link_default, nullptr)
                << spec.name << " 声明了 TF 参数却没有默认值";
            EXPECT_FALSE(std::string(spec.tf_link_default).empty());
        }
    }
}

// ===========================================================================
// MarkerBuilder
// ===========================================================================

TEST(MarkerBuilder, ControlsAreNeverEmpty)
{
    // 空 controls 会让 RViz 的交互 marker 客户端清空队列后段错误，必须始终非空。
    const arc::MarkerBuilder builder("world");
    for (const auto& spec : arc::kMarkerSpecs)
    {
        const auto id = arc::markerIdFromName(spec.name);
        for (const auto mode : {arc::MarkerState::SingleShot, arc::MarkerState::Continuous})
        {
            for (const bool interactive : {true, false})
            {
                const auto marker = builder.build(id, makePose(0, 0, 0), mode, interactive);
                EXPECT_FALSE(marker.controls.empty())
                    << spec.name << " mode=" << static_cast<int>(mode)
                    << " interactive=" << interactive;
                EXPECT_STREQ(marker.name.c_str(), spec.name);
                EXPECT_EQ(marker.header.frame_id, "world");
            }
        }
    }
}

TEST(MarkerBuilder, StampIsZeroSoRvizRetransforms)
{
    const arc::MarkerBuilder builder("world");
    const auto marker = builder.build(
        arc::MarkerId::ArmLeft, makePose(0, 0, 0), arc::MarkerState::Continuous, true);
    EXPECT_EQ(marker.header.stamp.sec, 0);
    EXPECT_EQ(marker.header.stamp.nanosec, 0u);
}

TEST(MarkerBuilder, ContinuousUsesSphereAndSingleShotUsesCube)
{
    const arc::MarkerBuilder builder("world");
    const auto continuous = builder.build(
        arc::MarkerId::ArmLeft, makePose(0, 0, 0), arc::MarkerState::Continuous, true);
    const auto single = builder.build(
        arc::MarkerId::ArmLeft, makePose(0, 0, 0), arc::MarkerState::SingleShot, true);

    EXPECT_EQ(countType(continuous, visualization_msgs::msg::Marker::SPHERE), 1u);
    EXPECT_EQ(countType(continuous, visualization_msgs::msg::Marker::CUBE), 0u);
    EXPECT_EQ(countType(single, visualization_msgs::msg::Marker::CUBE), 1u);
    EXPECT_EQ(countType(single, visualization_msgs::msg::Marker::SPHERE), 0u);
}

TEST(MarkerBuilder, NonInteractiveShrinksAndTurnsTransparent)
{
    const arc::MarkerBuilder builder("world");
    const auto visible = builder.build(
        arc::MarkerId::Body, makePose(0, 0, 0), arc::MarkerState::Continuous, true);
    const auto hidden = builder.build(
        arc::MarkerId::Body, makePose(0, 0, 0), arc::MarkerState::Continuous, false);

    EXPECT_GT(visible.scale, 0.01);
    EXPECT_LT(hidden.scale, 0.01);

    for (const auto& control : hidden.controls)
    {
        for (const auto& body : control.markers)
        {
            EXPECT_FLOAT_EQ(body.color.a, 0.0f);
        }
    }
    // 不可交互时不应再有拖拽手柄。
    EXPECT_EQ(countMode(hidden, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS), 0u);
    EXPECT_EQ(countMode(hidden, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS), 0u);
}

TEST(MarkerBuilder, ArmLikeGetsSixDofHandles)
{
    const arc::MarkerBuilder builder("world");
    const auto marker = builder.build(
        arc::MarkerId::ArmLeft, makePose(0, 0, 0), arc::MarkerState::Continuous, true);

    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS), 3u);
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS), 3u);
    // 主体本身可拖动。
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D), 1u);
}

TEST(MarkerBuilder, BaseLikeGetsPlanarHandlesOnly)
{
    const arc::MarkerBuilder builder("world");
    const auto marker = builder.build(
        arc::MarkerId::Base, makePose(0, 0, 0), arc::MarkerState::Continuous, true);

    // 平面：x/y 平移 + 偏航旋转，不能出现 z 平移或横滚/俯仰。
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS), 2u);
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS), 1u);
    // 主体只弹菜单，不参与拖动。
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D), 0u);
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MENU), 1u);
}

TEST(MarkerBuilder, HeadLikeCarriesArrow)
{
    const arc::MarkerBuilder builder("world");
    const auto marker = builder.build(
        arc::MarkerId::Head, makePose(0, 0, 0), arc::MarkerState::Continuous, true);

    EXPECT_EQ(countType(marker, visualization_msgs::msg::Marker::ARROW), 1u);
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS), 3u);
    EXPECT_EQ(countMode(marker, visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS), 3u);
}

// ===========================================================================
// 耦合跟随几何
// ===========================================================================

TEST(CoupledFollow, PreservesRelativePose)
{
    Eigen::Isometry3d old_anchor = Eigen::Isometry3d::Identity();
    old_anchor.translation() = Eigen::Vector3d(1.0, 0.0, 0.0);

    Eigen::Isometry3d old_follower = Eigen::Isometry3d::Identity();
    old_follower.translation() = Eigen::Vector3d(0.0, 1.0, 0.0);

    Eigen::Isometry3d new_anchor = Eigen::Isometry3d::Identity();
    new_anchor.translation() = Eigen::Vector3d(2.0, 3.0, 0.0);

    const Eigen::Isometry3d new_follower =
        arc::detail::followRelative(old_anchor, old_follower, new_anchor);

    // 相对位姿必须保持不变。
    const Eigen::Isometry3d before = old_anchor.inverse() * old_follower;
    const Eigen::Isometry3d after = new_anchor.inverse() * new_follower;
    EXPECT_TRUE(after.matrix().isApprox(before.matrix(), 1e-9));
    // 纯平移场景下 follower 也应平移同样的量。
    EXPECT_TRUE(new_follower.translation().isApprox(
        Eigen::Vector3d(1.0, 4.0, 0.0), 1e-9));
}

TEST(CoupledFollow, RotatingAnchorRotatesFollowerAroundIt)
{
    Eigen::Isometry3d old_anchor = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d old_follower = Eigen::Isometry3d::Identity();
    old_follower.translation() = Eigen::Vector3d(1.0, 0.0, 0.0);

    Eigen::Isometry3d new_anchor = Eigen::Isometry3d::Identity();
    new_anchor.linear() =
        Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    const Eigen::Isometry3d new_follower =
        arc::detail::followRelative(old_anchor, old_follower, new_anchor);

    // 绕 z 转 90° 后，原本在 +x 的 follower 应落到 +y。
    EXPECT_TRUE(new_follower.translation().isApprox(
        Eigen::Vector3d(0.0, 1.0, 0.0), 1e-9));
}

// ===========================================================================
// MarkerScene 可见性（需要真实节点：InteractiveMarkerServer 会建发布器）
// ===========================================================================

namespace
{
    /** 测试用场景：快照由用例直接改写。 */
    class SceneFixture : public ::testing::Test
    {
    protected:
        void SetUp() override
        {
            vr_test::ensureRosInitialized();
            node_ = std::make_shared<rclcpp::Node>("marker_scene_test");
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());

            arc::MarkerScene::Ports ports;
            ports.snapshot = [this]() { return snapshot_; };
            ports.on_feedback = [](const arc::MarkerScene::FeedbackPtr&) {};
            ports.on_send = [](arc::MarkerId) {};
            ports.on_toggle_mode = []() {};
            ports.on_send_dual = []() {};
            scene_ = std::make_unique<arc::MarkerScene>(
                node_, tf_buffer_, "world", dual_arm_, 0.05, std::move(ports));
        }

        void TearDown() override
        {
            scene_.reset();
            tf_buffer_.reset();
            node_.reset();
        }

        void show(std::initializer_list<arc::MarkerId> ids)
        {
            snapshot_.show = {};
            for (const auto id : ids)
            {
                snapshot_.show[arc::markerIndex(id)] = true;
            }
        }

        bool dual_arm_{true};
        arc::MarkerScene::Snapshot snapshot_;
        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::unique_ptr<arc::MarkerScene> scene_;
    };
} // namespace

TEST_F(SceneFixture, VisibilityFollowsSnapshot)
{
    show({arc::MarkerId::ArmLeft, arc::MarkerId::Body});
    scene_->start();

    EXPECT_TRUE(scene_->visible(arc::MarkerId::ArmLeft));
    EXPECT_TRUE(scene_->visible(arc::MarkerId::Body));
    EXPECT_FALSE(scene_->visible(arc::MarkerId::ArmRight));
    EXPECT_FALSE(scene_->visible(arc::MarkerId::Head));
    EXPECT_FALSE(scene_->visible(arc::MarkerId::Base));

    // 关掉左臂、打开右臂：可见性必须跟着快照走。
    show({arc::MarkerId::ArmRight});
    scene_->rebuild();

    EXPECT_FALSE(scene_->visible(arc::MarkerId::ArmLeft));
    EXPECT_TRUE(scene_->visible(arc::MarkerId::ArmRight));
    EXPECT_FALSE(scene_->visible(arc::MarkerId::Body));
}

TEST_F(SceneFixture, RightArmNeverShownInSingleArmMode)
{
    dual_arm_ = false;
    scene_.reset();

    arc::MarkerScene::Ports ports;
    ports.snapshot = [this]() { return snapshot_; };
    scene_ = std::make_unique<arc::MarkerScene>(
        node_, tf_buffer_, "world", /*dual_arm=*/false, 0.05, std::move(ports));

    show({arc::MarkerId::ArmLeft, arc::MarkerId::ArmRight});
    scene_->start();

    EXPECT_FALSE(scene_->exists(arc::MarkerId::ArmRight));
    EXPECT_TRUE(scene_->exists(arc::MarkerId::ArmLeft));
    EXPECT_TRUE(scene_->visible(arc::MarkerId::ArmLeft));
    EXPECT_FALSE(scene_->visible(arc::MarkerId::ArmRight));
}

TEST_F(SceneFixture, HeadRequiresEnableParameter)
{
    // 默认 enable_wbc_head_tracking_marker=false：头部目标整体不存在。
    EXPECT_FALSE(scene_->headEnabled());
    EXPECT_FALSE(scene_->exists(arc::MarkerId::Head));

    show({arc::MarkerId::Head});
    scene_->start();
    EXPECT_FALSE(scene_->visible(arc::MarkerId::Head));
}

TEST_F(SceneFixture, PoseRoundTripWithoutServerPush)
{
    show({arc::MarkerId::ArmLeft});
    scene_->start();

    const auto pose = makePose(0.4, -0.2, 0.9);
    scene_->setPose(arc::MarkerId::ArmLeft, pose);

    const auto read_back = scene_->pose(arc::MarkerId::ArmLeft);
    EXPECT_DOUBLE_EQ(read_back.position.x, pose.position.x);
    EXPECT_DOUBLE_EQ(read_back.position.y, pose.position.y);
    EXPECT_DOUBLE_EQ(read_back.position.z, pose.position.z);
}

TEST_F(SceneFixture, DefaultPoseComesFromSpec)
{
    const auto spec = arc::markerSpec(arc::MarkerId::Body);
    const auto pose = scene_->pose(arc::MarkerId::Body);
    EXPECT_DOUBLE_EQ(pose.position.x, spec.default_position[0]);
    EXPECT_DOUBLE_EQ(pose.position.y, spec.default_position[1]);
    EXPECT_DOUBLE_EQ(pose.position.z, spec.default_position[2]);
    EXPECT_DOUBLE_EQ(pose.orientation.w, 1.0);
}

TEST_F(SceneFixture, CoupledFollowMovesFollower)
{
    show({arc::MarkerId::ArmLeft, arc::MarkerId::ArmRight});
    scene_->start();

    const auto old_left = makePose(0.0, 0.5, 1.0);
    const auto old_right = makePose(0.0, -0.5, 1.0);
    const auto new_left = makePose(0.3, 0.5, 1.0);

    scene_->followCoupled(arc::MarkerId::ArmLeft, old_left, old_right, new_left);

    const auto new_right = scene_->pose(arc::MarkerId::ArmRight);
    // 左臂沿 +x 移动 0.3，右臂应跟随同样的位移（相对位姿不变）。
    EXPECT_NEAR(new_right.position.x, 0.3, 1e-9);
    EXPECT_NEAR(new_right.position.y, -0.5, 1e-9);
}

TEST_F(SceneFixture, ModeToggleKeepsSceneUsable)
{
    show({arc::MarkerId::ArmLeft});
    scene_->start();

    EXPECT_EQ(scene_->mode(), arc::MarkerState::SingleShot);
    scene_->setMode(arc::MarkerState::Continuous);
    scene_->rebuild();
    EXPECT_EQ(scene_->mode(), arc::MarkerState::Continuous);
    EXPECT_TRUE(scene_->visible(arc::MarkerId::ArmLeft));

    scene_->setMode(arc::MarkerState::SingleShot);
    scene_->rebuild();
    EXPECT_TRUE(scene_->visible(arc::MarkerId::ArmLeft));
}
