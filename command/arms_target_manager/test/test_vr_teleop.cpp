//
// test_vr_teleop.cpp - VR 遥操作端到端回归。
//
// 覆盖范围（真节点 + 真 ArmsTargetManager + 真 VrTeleopHandler，假设备与假控制器）：
//   * 使能：右手柄不触发、左手柄到达即自动使能；
//   * 普通模式：存储态不发目标、更新态按相对增量下发、退回存储即冻结；
//   * 镜像：切换后左手柄驱动右臂，且镜像会把状态打回存储；
//   * 单臂：暂停后目标冻结、恢复后从最后一次下发目标连续续接；
//   * 全身：缺骨架拒绝、进入时下发 BODY/HEAD 跟踪、底盘锁定↔追踪、四类目标与底盘目标；
//   * 底盘遥控：摇杆 → /cmd_vel 数值；
//   * 夹爪：扳机模拟量 → 比例目标；
//   * FSM 离开 OCS2：自动退回存储并停止下发。
//
// 约定：
//   * 增量参考系、实测位姿与目标坐标系都取 "world"，因此本测试不需要任何 TF；
//   * 假控制器只实现“收到命令就改状态并回读”的最小闭环，用来验证确认/回中逻辑；
//   * 断言看的是话题上的数值，不是内部字段——这样才真的回答“机器人会不会动”。
//
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <controller_manager_msgs/msg/controller_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <arms_ros2_control_msgs/msg/teleop_mode_state.hpp>
#include <arms_ros2_control_msgs/msg/wbc_capability.hpp>
#include <arms_ros2_control_msgs/msg/wbc_current_state.hpp>

#include "arms_target_manager/ArmsTargetManager.h"
#include "arms_target_manager/VrTeleopHandler.h"
#include "arms_target_manager/core/FsmClient.h"
#include "arms_target_manager/core/HumanoidModeClient.h"

#include "vr_test_env.h"

// Zenoh 的 atexit 钩子会在进程退出时再次调用 rmw API，此时 Tokio 线程局部存储
// 已销毁，钩子内部 panic 并 abort（退出码 134/134→-6）。必须在 main 返回前显式
// shutdown，钩子才会变成空操作。
[[maybe_unused]] const int kRosShutdownGuard =
    vr_test::registerRosShutdownGuard();

namespace
{
    using arms_ros2_control::command::ArmsTargetManager;
    using arms_ros2_control::command::FsmClient;
    using arms_ros2_control::command::HumanoidModeClient;
    using arms_ros2_control::command::VrTeleopHandler;
    using arms_ros2_control::command::vr::Side;
    using WbcState = arms_ros2_control_msgs::msg::WbcCurrentState;
    using ListControllers = controller_manager_msgs::srv::ListControllers;

    constexpr int32_t kFsmHold = 2;
    constexpr int32_t kFsmOcs2 = 3;

    /** 事件编号（与 core/Action.h 的绑定表一致）。 */
    constexpr int32_t kEvArmLeft = 3;
    constexpr int32_t kEvUpdate = 4;
    constexpr int32_t kEvMirror = 7;
    constexpr int32_t kEvFsmNext = 11;
    constexpr int32_t kEvFsmBack = 12;
    constexpr int32_t kEvChassis = 20;
    constexpr int32_t kEvBase = 26;
    constexpr int32_t kEvWholeBody = 30;

    void ensureRosInitialized()
    {
        vr_test::ensureRosInitialized();
    }

    /**
     * @brief 先初始化 ROS 再建执行器
     *
     * executor 构造时就要在全局 context 上建 guard condition，
     * 因此它不能出现在 ensureRosInitialized() 之前的成员初始化列表里。
     */
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> makeExecutor()
    {
        ensureRosInitialized();
        return std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    }

    geometry_msgs::msg::Pose makePose(double x, double y, double z)
    {
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.w = 1.0;
        return pose;
    }

    /**
     * @brief 端到端测试台
     *
     * 两个节点：
     *   sut   —— 被测系统（ArmsTargetManager + VrTeleopHandler + 统一入口）；
     *   io    —— 假设备与假控制器，并订阅全部目标话题。
     * ROS 2 节点收不到自己发布的消息，所以发布与订阅必须分节点。
     */
    class TeleopHarness
    {
    public:
        /**
         * @param active_controllers 假 controller_manager 报告的激活控制器
         *        （ocs2_arm_controller = 分体双臂，ocs2_wbc_controller = 全身）
         */
        explicit TeleopHarness(std::vector<std::string> active_controllers =
                                   {"ocs2_arm_controller"},
                               const std::string& node_namespace = "/")
            : executor_(makeExecutor())
        {
            sut_ = rclcpp::Node::make_shared("vr_teleop_sut", node_namespace);
            io_ = rclcpp::Node::make_shared("vr_teleop_io", node_namespace);
            executor_->add_node(sut_);
            executor_->add_node(io_);

            buildSystemUnderTest();
            buildFakeDevices();
            buildFakeController(std::move(active_controllers));
            probeTargets();

            // 拓扑探测是 1 Hz 轮询，等它至少完成一次。
            spin(1200);
        }

        // ---- 时间推进 ----

        void spin(int milliseconds)
        {
            const auto deadline = std::chrono::steady_clock::now() +
                                  std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < deadline)
            {
                executor_->spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }

        bool waitFor(const std::function<bool()>& predicate, int timeout_ms = 2000)
        {
            const auto deadline = std::chrono::steady_clock::now() +
                                  std::chrono::milliseconds(timeout_ms);
            while (std::chrono::steady_clock::now() < deadline)
            {
                executor_->spin_some();
                if (predicate())
                {
                    return true;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            executor_->spin_some();
            return predicate();
        }

        // ---- 假 VR 设备 ----

        void sendHand(Side side, double x, double y, double z)
        {
            (side == Side::Left ? left_hand_pub_ : right_hand_pub_)
                ->publish(makePose(x, y, z));
            spin(30);
        }

        void sendSticks(double lx, double ly, double rx, double ry,
                        bool left_grip = false, bool right_grip = false)
        {
            geometry_msgs::msg::Twist msg;
            msg.linear.x = lx;
            msg.linear.y = ly;
            msg.linear.z = left_grip ? 1.0 : 0.0;
            msg.angular.x = rx;
            msg.angular.y = ry;
            msg.angular.z = right_grip ? 1.0 : 0.0;
            sticks_pub_->publish(msg);
            spin(30);
        }

        void sendTriggers(double left_pull, double right_pull)
        {
            geometry_msgs::msg::Twist msg;
            msg.linear.x = left_pull;
            msg.angular.x = right_pull;
            triggers_pub_->publish(msg);
            spin(30);
        }

        void sendButton(int32_t code)
        {
            std_msgs::msg::Int32 msg;
            msg.data = code;
            button_pub_->publish(msg);
            spin(60);
        }

        /**
         * @brief 一帧完整骨架：全身准入与映射都需要它保持新鲜。
         *
         * 连发两遍：全身准入要求躯干/双臂/footprint 同时新鲜，而 DDS 不保证跨话题
         * 送达顺序——第一遍里 spine3 的回调可能早于肩部/手部/footprint 到达，于是
         * 那一次触发会因「骨架超时」被拒绝。第二遍的触发一定能看到完整的一帧。
         * 真实头显是连续流（30~90 Hz），等效于天然的多次重发。
         */
        void sendSkeleton(double hand_forward = 0.30,
                          double footprint_x = 0.0,
                          double footprint_yaw = 0.0)
        {
            for (int pass = 0; pass < 2; ++pass)
            {
                pelvis_pub_->publish(makePose(0.0, 0.0, 1.00));
                spine3_pub_->publish(makePose(0.0, 0.0, 1.20));
                body_head_pub_->publish(makePose(0.0, 0.0, 1.60));
                left_shoulder_pub_->publish(makePose(0.0, 0.20, 1.40));
                right_shoulder_pub_->publish(makePose(0.0, -0.20, 1.40));
                left_body_hand_pub_->publish(makePose(hand_forward, 0.20, 1.10));
                right_body_hand_pub_->publish(makePose(hand_forward, -0.20, 1.10));

                geometry_msgs::msg::Pose footprint;
                footprint.position.x = footprint_x;
                footprint.position.y = 0.0;
                footprint.position.z = 0.0;
                footprint.orientation.z = std::sin(footprint_yaw * 0.5);
                footprint.orientation.w = std::cos(footprint_yaw * 0.5);
                footprint_pub_->publish(footprint);
                spin(20);
            }
        }

        void sendFootprint(double x, double yaw)
        {
            geometry_msgs::msg::Pose footprint;
            footprint.position.x = x;
            footprint.position.y = 0.0;
            footprint.position.z = 0.0;
            footprint.orientation.z = std::sin(yaw * 0.5);
            footprint.orientation.w = std::cos(yaw * 0.5);
            footprint_pub_->publish(footprint);
            spin(30);
        }

        /** 机器人实测末端（决定目标表达坐标系，也作为基准重建锚点）。 */
        void sendMeasured(Side side, double x, double y, double z)
        {
            geometry_msgs::msg::PoseStamped msg;
            msg.header.frame_id = "world";
            msg.header.stamp = io_->now();
            msg.pose = makePose(x, y, z);
            (side == Side::Left ? left_measured_pub_ : right_measured_pub_)
                ->publish(msg);
            spin(30);
        }

        void sendMeasuredBody(double x, double y, double z)
        {
            geometry_msgs::msg::PoseStamped msg;
            msg.header.frame_id = "world";
            msg.header.stamp = io_->now();
            msg.pose = makePose(x, y, z);
            body_measured_pub_->publish(msg);
            spin(30);
        }

        // ---- 假控制器 ----

        void publishFsm(int32_t state)
        {
            std_msgs::msg::Int32 msg;
            msg.data = state;
            fsm_pub_->publish(msg);
            spin(50);
        }

        /** 直接改写控制器回读值并发布（模拟外部面板改动）。 */
        void publishWbc(const std::function<void(WbcState&)>& mutate = {})
        {
            if (mutate)
            {
                mutate(wbc_state_);
            }
            wbc_pub_->publish(wbc_state_);
            spin(50);
        }

        [[nodiscard]] bool hasCommand(const std::string& command) const
        {
            for (const auto& item : commands_)
            {
                if (item == command)
                {
                    return true;
                }
            }
            return false;
        }

        void clearCommands() { commands_.clear(); }

        /** 已发出的 FSM 命令帧（11 = 前进、12 = 后退）。 */
        [[nodiscard]] const std::vector<int32_t>& fsmCommands() const
        {
            return fsm_commands_;
        }
        void clearFsmCommands() { fsm_commands_.clear(); }

        // ---- 目标观测 ----

        [[nodiscard]] int leftTargets() const { return left_count_; }
        [[nodiscard]] int rightTargets() const { return right_count_; }
        [[nodiscard]] int bodyTargets() const { return body_count_; }
        [[nodiscard]] int headTargets() const { return head_count_; }
        [[nodiscard]] int baseTargets() const { return base_count_; }
        [[nodiscard]] int cmdVelCount() const { return cmd_vel_count_; }
        [[nodiscard]] int gripperPercentCount() const { return gripper_count_; }

        [[nodiscard]] geometry_msgs::msg::Pose leftTarget() const { return left_target_; }
        [[nodiscard]] geometry_msgs::msg::Pose rightTarget() const { return right_target_; }
        [[nodiscard]] geometry_msgs::msg::Pose bodyTarget() const { return body_target_; }
        [[nodiscard]] geometry_msgs::msg::Pose baseTarget() const { return base_target_; }
        [[nodiscard]] geometry_msgs::msg::Twist cmdVel() const { return cmd_vel_; }
        [[nodiscard]] double gripperPercent() const { return gripper_percent_; }
        [[nodiscard]] bool modeStateReceived() const { return mode_state_received_; }
        [[nodiscard]] bool modeStateEnabled() const { return mode_state_enabled_; }
        [[nodiscard]] bool modeStateUpdate() const { return mode_state_update_; }

        [[nodiscard]] VrTeleopHandler* controller() { return vr_.get(); }
        [[nodiscard]] ArmsTargetManager* manager() { return manager_.get(); }

        /** 进入「已使能 + OCS2 + 更新态」这一常用起点（实测位姿先就位）。 */
        void enterNormalUpdate(double measured_x = 0.40, double measured_z = 0.50)
        {
            sendMeasured(Side::Left, measured_x, 0.0, measured_z);
            sendMeasured(Side::Right, measured_x, 0.0, measured_z);
            sendHand(Side::Left, 0.0, 0.0, 0.0);
            sendHand(Side::Right, 0.0, 0.0, 0.0);
            publishFsm(kFsmOcs2);
            sendButton(kEvUpdate);
        }

    private:
        void buildSystemUnderTest()
        {
            left_target_pub_ =
                sut_->create_publisher<geometry_msgs::msg::Pose>("left_target", 1);
            left_stamped_pub_ = sut_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "left_target/stamped", 1);
            right_target_pub_ =
                sut_->create_publisher<geometry_msgs::msg::Pose>("right_target", 1);
            right_stamped_pub_ = sut_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "right_target/stamped", 1);

            manager_ = std::make_shared<ArmsTargetManager>(
                sut_, /*dualArmMode=*/true, /*frameId=*/"world",
                /*markerFixedFrame=*/"world", /*publishRate=*/20.0,
                /*disableAutoUpdateStates=*/std::vector<int32_t>{kFsmOcs2},
                /*markerUpdateInterval=*/0.05);
            manager_->initialize(left_target_pub_, left_stamped_pub_,
                                 right_target_pub_, right_stamped_pub_);

            fsm_ = std::make_shared<FsmClient>(sut_, "fsm_state", "fsm_command");
            manager_->attachFsmClient(fsm_.get());

            mode_client_ = std::make_shared<HumanoidModeClient>(
                sut_, "test_wbc", "mode_command");
            manager_->attachHumanoidModeClient(mode_client_.get());

            vr_ = std::make_shared<VrTeleopHandler>(
                sut_, manager_.get(),
                std::vector<std::string>{"left_hand_controller",
                                         "right_hand_controller"},
                /*stickLinear=*/0.005, /*stickAngular=*/0.05,
                /*poseScale=*/1.0, /*vrFollowFrame=*/"world");
            vr_->attachFsmClient(fsm_.get());
            vr_->attachHumanoidModeClient(mode_client_.get());

            std::weak_ptr<VrTeleopHandler> weak = vr_;
            manager_->setCurrentPoseCallback(
                "left",
                [weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
                {
                    if (auto vr = weak.lock())
                    {
                        vr->onMeasuredArm(arms_ros2_control::command::vr::Side::Left,
                                          *msg);
                    }
                });
            manager_->setCurrentPoseCallback(
                "right",
                [weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
                {
                    if (auto vr = weak.lock())
                    {
                        vr->onMeasuredArm(arms_ros2_control::command::vr::Side::Right,
                                          *msg);
                    }
                });
            manager_->setCurrentPoseCallback(
                "body",
                [weak](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
                {
                    if (auto vr = weak.lock())
                    {
                        vr->onMeasuredBody(*msg);
                    }
                });
        }

        void buildFakeDevices()
        {
            left_hand_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/left_ee_pose", 10);
            right_hand_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/right_ee_pose", 10);
            sticks_pub_ = io_->create_publisher<geometry_msgs::msg::Twist>(
                "teleop/thumbstick_axes", 10);
            triggers_pub_ = io_->create_publisher<geometry_msgs::msg::Twist>(
                "teleop/trigger_values", 10);
            button_pub_ = io_->create_publisher<std_msgs::msg::Int32>(
                "teleop/controller_state", 10);

            pelvis_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_pelvis_pose", 10);
            spine3_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_spine3_pose", 10);
            body_head_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_head_pose", 10);
            left_shoulder_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_left_shoulder_pose", 10);
            right_shoulder_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_right_shoulder_pose", 10);
            left_body_hand_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_left_hand_pose", 10);
            right_body_hand_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/body_right_hand_pose", 10);
            footprint_pub_ = io_->create_publisher<geometry_msgs::msg::Pose>(
                "teleop/human_footprint_pose", 10);

            left_measured_pub_ = io_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "left_current_pose", 10);
            right_measured_pub_ = io_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "right_current_pose", 10);
            body_measured_pub_ = io_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "body_current_pose", 10);

            // 模式锁存反馈（相对名）：验证 ATM 的所有遥操话题都跟随节点命名空间。
            mode_state_sub_ = io_->create_subscription<arms_ros2_control_msgs::msg::TeleopModeState>(
                "teleop/mode_state", rclcpp::QoS(1).reliable().transient_local(),
                [this](const arms_ros2_control_msgs::msg::TeleopModeState::ConstSharedPtr& msg)
                {
                    mode_state_received_ = true;
                    mode_state_enabled_ = msg->enabled;
                    mode_state_update_ = msg->update_mode;
                });
        }

        void buildFakeController(std::vector<std::string> active_controllers)
        {
            fsm_pub_ = io_->create_publisher<std_msgs::msg::Int32>(
                "fsm_state", rclcpp::QoS(1).reliable().transient_local());
            wbc_pub_ = io_->create_publisher<WbcState>(
                "test_wbc/current_state", rclcpp::QoS(1).reliable().transient_local());
            caps_pub_ = io_->create_publisher<arms_ros2_control_msgs::msg::WbcCapability>(
                "test_wbc/wbc_capabilities",
                rclcpp::QoS(1).reliable().transient_local());

            // 命令闭环：收到命令就改自己的回读值，再发一帧。
            command_sub_ = io_->create_subscription<std_msgs::msg::String>(
                "mode_command", 20,
                [this](const std_msgs::msg::String::SharedPtr msg)
                {
                    commands_.push_back(msg->data);
                    applyCommand(msg->data);
                });

            // FSM 命令：11/12 必须真的发到 fsm_command 上。
            fsm_command_sub_ = io_->create_subscription<std_msgs::msg::Int32>(
                "fsm_command", 20,
                [this](const std_msgs::msg::Int32::SharedPtr msg)
                {
                    fsm_commands_.push_back(msg->data);
                });

            // 拓扑：controller_manager 的激活列表。
            topology_service_ = io_->create_service<ListControllers>(
                "controller_manager/list_controllers",
                [active = std::move(active_controllers)](
                    const std::shared_ptr<ListControllers::Request>,
                    std::shared_ptr<ListControllers::Response> response)
                {
                    for (const auto& name : active)
                    {
                        controller_manager_msgs::msg::ControllerState state;
                        state.name = name;
                        state.state = "active";
                        response->controller.push_back(state);
                    }
                });

            // 初始回读值：锁定 / 身体自由 / 头部关闭 / 双臂独立且使能。
            wbc_state_.base_state = WbcState::BASE_LOCKED;
            wbc_state_.body_state = WbcState::BODY_FREE;
            wbc_state_.head_state = WbcState::HEAD_DISABLED;
            wbc_state_.bimanual_state = WbcState::BIMANUAL_INDEPENDENT;
            wbc_state_.left_arm_state = WbcState::ARM_ENABLED;
            wbc_state_.right_arm_state = WbcState::ARM_ENABLED;
            wbc_state_.home_joint_reference_enabled = false;

            arms_ros2_control_msgs::msg::WbcCapability caps;
            caps.has_home_joint_reference = true;

            publishFsm(kFsmHold);
            wbc_pub_->publish(wbc_state_);
            caps_pub_->publish(caps);
            spin(120);
        }

        void applyCommand(const std::string& command)
        {
            if (command == "BODY_TRACKING")
            {
                wbc_state_.body_state = WbcState::BODY_TRACKING;
            }
            else if (command == "BODY_LOCK")
            {
                wbc_state_.body_state = WbcState::BODY_LOCKED;
            }
            else if (command == "BODY_RELATIVE")
            {
                wbc_state_.body_state = WbcState::BODY_VERTICAL;
            }
            else if (command == "BODY_CUSTOM_LOCK")
            {
                wbc_state_.body_state = WbcState::BODY_CUSTOM_LOCKED;
            }
            else if (command == "HEAD_TRACKING")
            {
                wbc_state_.head_state = WbcState::HEAD_TRACKING;
            }
            else if (command == "HEAD_DISABLED")
            {
                wbc_state_.head_state = WbcState::HEAD_DISABLED;
            }
            else if (command == "BASE_TRACK")
            {
                wbc_state_.base_state = WbcState::BASE_TRACKING;
            }
            else if (command == "BASE_UNLOCK")
            {
                wbc_state_.base_state = WbcState::BASE_UNLOCKED;
            }
            else if (command == "BASE_LOCK")
            {
                wbc_state_.base_state = WbcState::BASE_LOCKED;
            }
            else if (command == "ARMS_COUPLED")
            {
                wbc_state_.bimanual_state = WbcState::BIMANUAL_COUPLED;
            }
            else if (command == "ARMS_INDEPENDENT")
            {
                wbc_state_.bimanual_state = WbcState::BIMANUAL_INDEPENDENT;
            }
            else if (command == "LEFT_ARM_ENABLE")
            {
                wbc_state_.left_arm_state = WbcState::ARM_ENABLED;
            }
            else if (command == "LEFT_ARM_DISABLE")
            {
                wbc_state_.left_arm_state = WbcState::ARM_DISABLED;
            }
            else if (command == "RIGHT_ARM_ENABLE")
            {
                wbc_state_.right_arm_state = WbcState::ARM_ENABLED;
            }
            else if (command == "RIGHT_ARM_DISABLE")
            {
                wbc_state_.right_arm_state = WbcState::ARM_DISABLED;
            }
            else if (command == "HOME_JOINT_ON")
            {
                wbc_state_.home_joint_reference_enabled = true;
            }
            else if (command == "HOME_JOINT_OFF")
            {
                wbc_state_.home_joint_reference_enabled = false;
            }
            else
            {
                return;
            }
            wbc_pub_->publish(wbc_state_);
        }

        void probeTargets()
        {
            left_target_sub_ = io_->create_subscription<geometry_msgs::msg::Pose>(
                "left_target", 10,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg)
                {
                    left_target_ = *msg;
                    ++left_count_;
                });
            right_target_sub_ = io_->create_subscription<geometry_msgs::msg::Pose>(
                "right_target", 10,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg)
                {
                    right_target_ = *msg;
                    ++right_count_;
                });
            body_target_sub_ = io_->create_subscription<geometry_msgs::msg::Pose>(
                "body_target", 10,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg)
                {
                    body_target_ = *msg;
                    ++body_count_;
                });
            head_target_sub_ = io_->create_subscription<geometry_msgs::msg::Pose>(
                "head_target", 10,
                [this](const geometry_msgs::msg::Pose::SharedPtr /*msg*/)
                {
                    ++head_count_;
                });
            base_target_sub_ = io_->create_subscription<geometry_msgs::msg::Pose>(
                "base_target", 10,
                [this](const geometry_msgs::msg::Pose::SharedPtr msg)
                {
                    base_target_ = *msg;
                    ++base_count_;
                });
            cmd_vel_sub_ = io_->create_subscription<geometry_msgs::msg::Twist>(
                "cmd_vel", 10,
                [this](const geometry_msgs::msg::Twist::SharedPtr msg)
                {
                    cmd_vel_ = *msg;
                    ++cmd_vel_count_;
                });
            gripper_percent_sub_ = io_->create_subscription<std_msgs::msg::Float64>(
                "left_hand_controller/target_percent", 10,
                [this](const std_msgs::msg::Float64::SharedPtr msg)
                {
                    gripper_percent_ = msg->data;
                    ++gripper_count_;
                });
        }

        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
        rclcpp::Node::SharedPtr sut_;
        rclcpp::Node::SharedPtr io_;

        // 被测系统
        std::shared_ptr<ArmsTargetManager> manager_;
        std::shared_ptr<FsmClient> fsm_;
        std::shared_ptr<HumanoidModeClient> mode_client_;
        std::shared_ptr<VrTeleopHandler> vr_;

        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_target_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_stamped_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_target_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_stamped_pub_;

        // 假设备
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_hand_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_hand_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr sticks_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr triggers_pub_;
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr button_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pelvis_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr spine3_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr body_head_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_shoulder_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_shoulder_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr left_body_hand_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr right_body_hand_pub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr footprint_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_measured_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_measured_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr body_measured_pub_;

        // 假控制器
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr fsm_pub_;
        rclcpp::Publisher<WbcState>::SharedPtr wbc_pub_;
        rclcpp::Publisher<arms_ros2_control_msgs::msg::WbcCapability>::SharedPtr caps_pub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_command_sub_;
        rclcpp::Service<ListControllers>::SharedPtr topology_service_;
        WbcState wbc_state_;
        std::vector<std::string> commands_;
        std::vector<int32_t> fsm_commands_;
        // 观测
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr left_target_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr right_target_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr body_target_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr head_target_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr base_target_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_percent_sub_;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::TeleopModeState>::SharedPtr mode_state_sub_;

        geometry_msgs::msg::Pose left_target_;
        geometry_msgs::msg::Pose right_target_;
        geometry_msgs::msg::Pose body_target_;
        geometry_msgs::msg::Pose base_target_;
        geometry_msgs::msg::Twist cmd_vel_;
        double gripper_percent_{0.0};
        int left_count_{0};
        int right_count_{0};
        int body_count_{0};
        int head_count_{0};
        int base_count_{0};
        int cmd_vel_count_{0};
        int gripper_count_{0};
        bool mode_state_received_{false};
        bool mode_state_enabled_{false};
        bool mode_state_update_{false};
    };
} // namespace

// =============================================================================
// 使能与存储态
// =============================================================================

TEST(VrTeleop, RightHandAloneDoesNotEnable)
{
    TeleopHarness harness;
    EXPECT_FALSE(harness.controller()->enabled());

    harness.sendHand(Side::Right, 0.0, 0.0, 0.0);
    EXPECT_FALSE(harness.controller()->enabled());
    EXPECT_EQ(harness.leftTargets(), 0);
}

TEST(VrTeleop, LeftHandAutoEnablesButStorageSendsNoTarget)
{
    TeleopHarness harness;
    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);

    ASSERT_TRUE(harness.waitFor([&] { return harness.controller()->enabled(); }));
    EXPECT_EQ(harness.leftTargets(), 0);

    // 存储态下移动手柄仍然不发目标。
    harness.sendHand(Side::Left, 0.25, 0.0, 0.0);
    harness.spin(120);
    EXPECT_EQ(harness.leftTargets(), 0);
}

// =============================================================================
// 命名空间：所有遥操话题都必须是相对名
// =============================================================================

TEST(VrTeleop, TeleopTopicsFollowNodeNamespace)
{
    // 两个节点都放进 /robot_a：假设备只发相对话题，ATM 也只用相对话题订阅，
    // 如果还残留绝对 /teleop/*，手柄位姿收不到、模式锁存不会变成 enabled。
    TeleopHarness harness({"ocs2_arm_controller"}, "/robot_a");

    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    ASSERT_TRUE(harness.waitFor([&] { return harness.modeStateEnabled(); }));

    // 事件总线（controller_state）同样走相对名：/robot_a 下更新态切换必须闭环。
    harness.publishFsm(kFsmOcs2);
    harness.sendButton(kEvUpdate);
    ASSERT_TRUE(harness.waitFor([&] { return harness.modeStateUpdate(); }));
}

// =============================================================================
// 普通模式：相对映射
// =============================================================================

TEST(VrTeleop, UpdateModePublishesRelativeTarget)
{
    TeleopHarness harness;
    harness.enterNormalUpdate(/*measured_x=*/0.40, /*measured_z=*/0.50);

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));

    // 手柄在 x 上前进 0.1 m，目标应相对实测锚点同样前进 0.1 m。
    const auto target = harness.leftTarget();
    EXPECT_NEAR(target.position.x, 0.50, 1e-6);
    EXPECT_NEAR(target.position.y, 0.00, 1e-6);
    EXPECT_NEAR(target.position.z, 0.50, 1e-6);
}

TEST(VrTeleop, UpdateModeTracksEachArmIndependently)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    harness.sendHand(Side::Right, 0.00, 0.20, 0.00);

    ASSERT_TRUE(harness.waitFor(
        [&] { return harness.leftTargets() > 0 && harness.rightTargets() > 0; }));

    EXPECT_NEAR(harness.leftTarget().position.x, 0.50, 1e-6);
    EXPECT_NEAR(harness.leftTarget().position.y, 0.00, 1e-6);
    EXPECT_NEAR(harness.rightTarget().position.x, 0.40, 1e-6);
    EXPECT_NEAR(harness.rightTarget().position.y, 0.20, 1e-6);
}

TEST(VrTeleop, LeavingUpdateFreezesTargets)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));
    const auto frozen = harness.leftTarget();

    harness.sendButton(kEvUpdate); // 回到存储态
    harness.sendHand(Side::Left, 0.40, 0.00, 0.00);
    harness.spin(150);

    const auto after = harness.leftTarget();
    EXPECT_NEAR(after.position.x, frozen.position.x, 1e-9);
    EXPECT_NEAR(after.position.y, frozen.position.y, 1e-9);
    EXPECT_NEAR(after.position.z, frozen.position.z, 1e-9);
}

TEST(VrTeleop, FsmLeavingOcs2DropsUpdateMode)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));
    const auto frozen = harness.leftTarget();

    harness.publishFsm(kFsmHold);
    harness.sendHand(Side::Left, 0.30, 0.00, 0.00);
    harness.spin(150);

    const auto after = harness.leftTarget();
    EXPECT_NEAR(after.position.x, frozen.position.x, 1e-9);
}

/**
 * 进入 OCS2 是「期望位姿重新成为真值」的时刻。
 *
 * 单次发送模式下 RViz 拖动只改预览、不发话题；如果退出再进入 OCS2 后这个预览
 * 还留着，「发送目标」/「切换连续发布」就会把 marker 甩回拖动后的位置。
 * 对齐之后两边都必须是机器人当前实测位姿。
 */
TEST(VrTeleop, EnteringOcs2AlignsExpectationToMeasured)
{
    using arms_ros2_control::command::Channel;
    using arms_ros2_control::command::Intent;
    using arms_ros2_control::command::Priority;
    using arms_ros2_control::command::SourceId;

    TeleopHarness harness;
    harness.enterNormalUpdate(/*measured_x=*/0.40, /*measured_z=*/0.50);

    // 模拟「单次发送模式下手动拖动 marker」：只记预览，不发话题。
    Intent preview;
    preview.channel = Channel::ArmLeft;
    preview.source = SourceId::Rviz;
    preview.priority = Priority::High;
    preview.frame = "world";
    preview.position = Eigen::Vector3d(0.90, 0.20, 0.80);
    preview.publish = false;
    ASSERT_TRUE(harness.manager()->router()->submit(preview).accepted);

    // 退出再进入 OCS2：拖动预览必须作废。
    harness.publishFsm(kFsmHold);
    harness.publishFsm(kFsmOcs2);

    const int before = harness.leftTargets();
    ASSERT_TRUE(harness.manager()->router()->publishNow(Channel::ArmLeft, /*stamped=*/false));
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > before; }));

    const auto sent = harness.leftTarget();
    EXPECT_NEAR(sent.position.x, 0.40, 1e-6);
    EXPECT_NEAR(sent.position.y, 0.00, 1e-6);
    EXPECT_NEAR(sent.position.z, 0.50, 1e-6);
}

/**
 * @brief 11 / 12 必须真的发到 fsm_command 上
 *
 * 回归用例：动作路由在构造时 FsmClient 还不存在，`attachFsmClient` 曾经漏了回填
 * 动作路由的指针，导致真实设备上按 11/12 只打
 * 「FSM 请求被忽略：未接入 FsmClient」，而状态机与门面都正常。
 * 光看日志无法区分"没接入"和"状态不允许"，所以必须断言话题上真的收到了命令。
 */
TEST(VrTeleop, FsmButtonsReachCommandTopic)
{
    TeleopHarness harness;
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0); // 自动使能，否则所有动作都被拒
    harness.publishFsm(kFsmHold);

    // HOLD 下"前进"= 进 OCS2（协议里状态值与命令值同号）。
    harness.clearFsmCommands();
    harness.sendButton(kEvFsmNext);
    ASSERT_TRUE(harness.waitFor([&] { return !harness.fsmCommands().empty(); }))
        << "按 11 后 fsm_command 上没有任何命令：动作路由可能没拿到 FsmClient";
    EXPECT_EQ(harness.fsmCommands().front(), kFsmOcs2);

    // OCS2 下"后退"= 回 HOLD。
    harness.publishFsm(kFsmOcs2);
    harness.clearFsmCommands();
    harness.sendButton(kEvFsmBack);
    ASSERT_TRUE(harness.waitFor([&] { return !harness.fsmCommands().empty(); }))
        << "按 12 后 fsm_command 上没有任何命令";
    EXPECT_EQ(harness.fsmCommands().front(), kFsmHold);
}

// =============================================================================
// 镜像
// =============================================================================

TEST(VrTeleop, MirrorDrivesOppositeArm)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendButton(kEvMirror);
    ASSERT_TRUE(harness.controller()->mirror());

    // 镜像会把状态打回存储，需要重新进入更新。
    harness.sendButton(kEvUpdate);
    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);

    ASSERT_TRUE(harness.waitFor([&] { return harness.rightTargets() > 0; }));
    EXPECT_NEAR(harness.rightTarget().position.x, 0.50, 1e-6);

    // 左手柄不应再驱动左臂。
    const int left_before = harness.leftTargets();
    harness.sendHand(Side::Left, 0.20, 0.00, 0.00);
    harness.spin(120);
    EXPECT_EQ(harness.leftTargets(), left_before);
}

// =============================================================================
// 单臂暂停 / 恢复
// =============================================================================

TEST(VrTeleop, PausedArmKeepsTargetFrozen)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));

    harness.sendButton(kEvArmLeft); // 暂停左臂
    harness.spin(80);
    const auto frozen = harness.leftTarget();

    harness.sendHand(Side::Left, 0.35, 0.00, 0.00);
    harness.spin(150);

    const auto after = harness.leftTarget();
    EXPECT_NEAR(after.position.x, frozen.position.x, 1e-6);
    EXPECT_NEAR(after.position.z, frozen.position.z, 1e-6);
}

TEST(VrTeleop, ResumedArmContinuesFromLastCommand)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    harness.sendHand(Side::Left, 0.10, 0.00, 0.00);
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));

    harness.sendButton(kEvArmLeft); // 暂停
    harness.spin(80);
    const auto frozen = harness.leftTarget();

    harness.sendButton(kEvArmLeft); // 恢复：以最后一次下发目标为锚点
    harness.spin(120);

    const auto resumed = harness.leftTarget();
    EXPECT_NEAR(resumed.position.x, frozen.position.x, 1e-3);
    EXPECT_NEAR(resumed.position.z, frozen.position.z, 1e-3);

    // 恢复后再移动，目标应从冻结位置继续，而不是跳回手柄的绝对位置。
    harness.sendHand(Side::Left, 0.15, 0.00, 0.00);
    harness.spin(120);
    const auto moved = harness.leftTarget();
    EXPECT_NEAR(moved.position.x, frozen.position.x + 0.05, 1e-3);
}

// =============================================================================
// 普通模式：腰部摇杆
// =============================================================================

/**
 * 身体模式 = 跟随时，左摇杆必须驱动腰部。
 *
 * 关键点：`body_current_pose` 是持续发布的实测位姿。如果显示层每帧都用实测位姿
 * 覆盖 marker 位姿，摇杆累积的增量会在下一帧被抹掉，`/body_target` 永远停在实测
 * 位姿附近——表现就是「腰部摇杆失灵」。
 */
TEST(VrTeleop, BodyStickDrivesWaistWhileTracking)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();
    harness.publishWbc([](WbcState& msg) { msg.body_state = WbcState::BODY_TRACKING; });
    harness.sendMeasuredBody(0.0, 0.0, 1.20);
    harness.spin(80);

    const int before = harness.bodyTargets();
    for (int i = 0; i < 6; ++i)
    {
        harness.sendSticks(/*lx=*/0.0, /*ly=*/0.6, 0.0, 0.0);
        // 控制器仍在按 30 Hz 以上发实测位姿。
        harness.sendMeasuredBody(0.0, 0.0, 1.20);
    }
    ASSERT_TRUE(harness.waitFor([&] { return harness.bodyTargets() > before; }));
    EXPECT_GT(std::abs(harness.bodyTarget().position.x), 1e-3)
        << "腰部目标没有随左摇杆移动";
}

// =============================================================================
// 全身模式
// =============================================================================

TEST(VrTeleop, WholeBodyRejectedWithoutSkeleton)
{
    TeleopHarness harness({"ocs2_wbc_controller"});
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendButton(kEvWholeBody); // 没有骨架数据

    EXPECT_FALSE(harness.controller()->wholeBodyActive());
    EXPECT_FALSE(harness.hasCommand("BODY_TRACKING"));
}

TEST(VrTeleop, WholeBodyEnterRequestsTrackingAndPublishesTargets)
{
    TeleopHarness harness({"ocs2_wbc_controller"});
    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendMeasuredBody(0.0, 0.0, 1.20);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);

    harness.sendSkeleton();
    harness.sendButton(kEvWholeBody);

    ASSERT_TRUE(harness.controller()->wholeBodyActive());
    EXPECT_TRUE(harness.hasCommand("BODY_TRACKING"));
    EXPECT_TRUE(harness.hasCommand("HEAD_TRACKING"));

    // 全身模式下右摇杆短按 = 全部跟踪。
    harness.sendSkeleton();
    harness.sendButton(kEvUpdate);
    ASSERT_TRUE(harness.controller()->absoluteTrackingActive());

    // 标定窗口（capture_settle_sec）过后才会开始下发。
    harness.spin(350);
    harness.sendSkeleton(/*hand_forward=*/0.35);
    ASSERT_TRUE(harness.waitFor([&] { return harness.bodyTargets() > 0; }));
    ASSERT_TRUE(harness.waitFor([&] { return harness.leftTargets() > 0; }));
    ASSERT_TRUE(harness.waitFor([&] { return harness.rightTargets() > 0; }));

    // 手在人体前方 0.35 m，目标也应落在前方（映射是固定几何，不是绝对位姿回放）。
    EXPECT_GT(harness.leftTarget().position.x, 0.2);
    EXPECT_GT(harness.rightTarget().position.x, 0.2);
}

TEST(VrTeleop, WholeBodyBaseToggleTracksAndDrivesBaseTarget)
{
    TeleopHarness harness({"ocs2_wbc_controller"});
    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendSkeleton();
    harness.sendButton(kEvWholeBody);
    ASSERT_TRUE(harness.controller()->wholeBodyActive());

    harness.sendSkeleton();
    harness.sendButton(kEvUpdate); // 全部跟踪
    ASSERT_TRUE(harness.controller()->absoluteTrackingActive());
    harness.clearCommands();

    // 全身模式下底盘在「锁定 ↔ 追踪」之间切换。
    harness.sendButton(kEvBase);
    ASSERT_TRUE(harness.waitFor([&] { return harness.hasCommand("BASE_TRACK"); }));

    // 追踪建立后，人体 footprint 的位移应驱动 base_target。
    harness.sendSkeleton(0.30, /*footprint_x=*/0.0);
    harness.spin(80);
    const int before = harness.baseTargets();

    harness.sendFootprint(/*x=*/0.20, /*yaw=*/0.0);
    ASSERT_TRUE(harness.waitFor([&] { return harness.baseTargets() > before; }));
    EXPECT_NEAR(harness.baseTarget().position.x, 0.20, 1e-3);
    EXPECT_NEAR(harness.baseTarget().position.z, 0.0, 1e-9);
}

/**
 * 底盘目标与胸/头/双臂同源：没有开「全部跟踪」时一律不下发。
 *
 * 全身模式进入时会把底盘切到 BASE_TRACKING，如果底盘目标只看底盘状态，
 * 那么一个还没按「全部跟踪」的用户会看到底盘自己追着人体走。
 */
TEST(VrTeleop, WholeBodyBaseIgnoresFootprintWithoutTracking)
{
    TeleopHarness harness({"ocs2_wbc_controller"});
    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendSkeleton();
    harness.sendButton(kEvWholeBody);
    ASSERT_TRUE(harness.controller()->wholeBodyActive());

    harness.sendButton(kEvBase); // 底盘进追踪，但还没开「全部跟踪」
    ASSERT_TRUE(harness.waitFor([&] { return harness.hasCommand("BASE_TRACK"); }));
    EXPECT_FALSE(harness.controller()->absoluteTrackingActive());

    const int before = harness.baseTargets();
    harness.sendFootprint(/*x=*/0.30, /*yaw=*/0.0);
    harness.sendSkeleton(0.30, /*footprint_x=*/0.30);
    harness.spin(150);
    EXPECT_EQ(harness.baseTargets(), before);

    // 打开「全部跟踪」后才允许底盘跟随 footprint。
    harness.sendButton(kEvUpdate);
    ASSERT_TRUE(harness.controller()->absoluteTrackingActive());
    harness.sendSkeleton(0.30, /*footprint_x=*/0.30);
    ASSERT_TRUE(harness.waitFor([&] { return harness.baseTargets() > before; }));
}

TEST(VrTeleop, WholeBodyExitReleasesBaseTracking)
{
    TeleopHarness harness({"ocs2_wbc_controller"});
    harness.sendMeasured(Side::Left, 0.40, 0.0, 0.50);
    harness.sendMeasured(Side::Right, 0.40, 0.0, 0.50);
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendSkeleton();
    harness.sendButton(kEvWholeBody);
    ASSERT_TRUE(harness.controller()->wholeBodyActive());

    harness.sendButton(kEvBase); // 切到追踪
    ASSERT_TRUE(harness.waitFor([&] { return harness.hasCommand("BASE_TRACK"); }));
    harness.clearCommands();

    harness.sendButton(kEvWholeBody); // 退出
    EXPECT_FALSE(harness.controller()->wholeBodyActive());
    EXPECT_TRUE(harness.hasCommand("BASE_LOCK"));

    // 退出后回到普通模式：不再下发骨架目标。
    const int bodies = harness.bodyTargets();
    harness.sendSkeleton(0.50);
    harness.spin(150);
    EXPECT_EQ(harness.bodyTargets(), bodies);
}

// =============================================================================
// 底盘遥控 / 夹爪
// =============================================================================

TEST(VrTeleop, ChassisTeleopPublishesCommandVelocity)
{
    TeleopHarness harness;
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendButton(kEvChassis);

    // 左摇杆前推（VR 约定 y 为负）+ 右摇杆右推（x 为负）。
    harness.sendSticks(/*lx=*/-1.0, /*ly=*/-1.0, /*rx=*/-1.0, /*ry=*/0.0);
    ASSERT_TRUE(harness.waitFor([&] { return harness.cmdVelCount() > 0; }));

    const auto velocity = harness.cmdVel();
    EXPECT_NEAR(velocity.linear.x, 0.25, 1e-6);
    EXPECT_NEAR(velocity.linear.y, 0.25, 1e-6);
    EXPECT_NEAR(velocity.angular.z, 0.50, 1e-6);
}

TEST(VrTeleop, ChassisTeleopStopsWhenToggledOff)
{
    TeleopHarness harness;
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);
    harness.publishFsm(kFsmOcs2);
    harness.sendButton(kEvChassis);
    harness.sendSticks(-1.0, -1.0, 0.0, 0.0);
    ASSERT_TRUE(harness.waitFor([&] { return harness.cmdVelCount() > 0; }));

    harness.sendButton(kEvChassis); // 退出底盘遥控：应发一帧零速
    ASSERT_TRUE(harness.waitFor(
        [&]
        {
            const auto velocity = harness.cmdVel();
            return std::abs(velocity.linear.x) < 1e-9 &&
                   std::abs(velocity.linear.y) < 1e-9 &&
                   std::abs(velocity.angular.z) < 1e-9;
        }));
}

TEST(VrTeleop, GripperIgnoredInStorageUntilUpdate)
{
    TeleopHarness harness;
    harness.sendHand(Side::Left, 0.0, 0.0, 0.0);

    // 存储态：VR 扳机不得覆盖摇杆/键盘/面板的 hand_command。
    harness.sendTriggers(/*left_pull=*/0.0, /*right_pull=*/0.0);
    harness.sendTriggers(/*left_pull=*/0.5, /*right_pull=*/0.0);
    harness.spin(300);
    EXPECT_EQ(harness.gripperPercentCount(), 0);

    // 进入更新态后才允许 VR 扳机控制夹爪。
    harness.publishFsm(kFsmOcs2);
    harness.sendButton(kEvUpdate);
    harness.sendTriggers(/*left_pull=*/0.0, /*right_pull=*/0.0);
    harness.sendTriggers(/*left_pull=*/0.5, /*right_pull=*/0.0);
    ASSERT_TRUE(harness.waitFor([&] { return harness.gripperPercentCount() > 0; }));
    EXPECT_NEAR(harness.gripperPercent(), 0.5, 1e-6);
}

TEST(VrTeleop, GripperPercentFollowsTriggerAfterTakeover)
{
    TeleopHarness harness;
    harness.enterNormalUpdate();

    // 比例模式：先松手完成接管，再扣到 0.5（仅更新态下发）。
    harness.sendTriggers(/*left_pull=*/0.0, /*right_pull=*/0.0);
    harness.sendTriggers(/*left_pull=*/0.5, /*right_pull=*/0.0);

    ASSERT_TRUE(harness.waitFor([&] { return harness.gripperPercentCount() > 0; }));
    EXPECT_NEAR(harness.gripperPercent(), 0.5, 1e-6);
}
