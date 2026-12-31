//
// Common StateCompliance — first-order hybrid force/position control
//
// Shared by ocs2_arm_controller (and any controller that instantiates it).
// Entered from HOLD via fsm_command=5; returns to HOLD on fsm_command=2.
//
// Per-axis control law (base frame, each cycle):
//   S(i)=1 (force):  v = (F_err + I) / D_force   (first-order admittance)
//   S(i)=0 (pos):    v = K_pos/(1+D) · Δx + I     (softened proportional)
//                    + v_ff（compliance_path 回放时的解析目标速度前馈，开环）
//
//   qdot = J⁺_DLS · v,  q += qdot · dt,  clamp.
//
#pragma once

#include "arms_controller_common/FSM/FSMState.h"
#include "arms_controller_common/FSM/ComplianceSupport.h"
#include "arms_controller_common/FSM/CompliancePath.h"
#include "arms_controller_common/FSM/PositionServoGuard.h"
#include "arms_controller_common/utils/CollisionAvoidance.h"
#include "arms_controller_common/utils/GravityCompensation.h"
#include "arms_controller_common/utils/Kinematics.h"

#include <atomic>
#include <array>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <arms_ros2_control_msgs/action/execute_compliance_path.hpp>
#include <arms_ros2_control_msgs/msg/compliance_force_status.hpp>
#include <arms_ros2_control_msgs/msg/compliance_path.hpp>
#include <arms_ros2_control_msgs/srv/set_compliance_path_settings.hpp>
#include <arms_ros2_control_msgs/srv/set_surface_tracking.hpp>
#include <arms_ros2_control_msgs/srv/set_task_axis_frame.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_listener.h>

namespace arms_controller_common
{
    class StateCompliance : public FSMState
    {
    public:
        explicit StateCompliance(CtrlInterfaces& ctrl_interfaces,
                                 std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr,
                                 const std::shared_ptr<GravityCompensation>& gravity_compensation = nullptr,
                                 const std::shared_ptr<ArmKinematics>& kinematics = nullptr);

        void enter() override;
        void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
        void exit() override;
        FSMStateName checkChange() override;

        /** Process tare requests and publish compensated FT telemetry in other FSM states. */
        void publishWrenchTelemetry(const rclcpp::Time& time, const rclcpp::Duration& period);

        /**
         * @brief 告知宿主控制器的关节布局。
         *
         * 分体模式：手臂占前 14 个接口（arm_offset = 0，无腰部）。
         * 全身模式（WBC）：[body×4 | left×7 | right×7 | head×2]，口径为
         * arm_offset = 4、waist_index = 3 — 腰部是同一控制器的关节，
         * 可以直接写指令，不需要跨控制器话题。
         * waist_index < 0 表示未提供腰部。
         *
         * 兼容旧接口：这里只登记单个 yaw 腰关节；全身模式再调用
         * setWaistJointLayout() 把 body_joint1..4 全部登记进来。
         */
        void setJointLayout(const std::vector<std::string>& controller_joint_names,
                            size_t arm_offset, int waist_index);

        /**
         * @brief 登记所有参与联合 QP 的腰关节（全身模式）。
         *
         * waist_indices 按 controller 关节顺序排列，yaw_index 是其中用于
         * follow_target / manual 的 yaw 关节（body_joint4）。后登记的列表
         * 会覆盖 setJointLayout() 里的单关节登记。
         */
        void setWaistJointLayout(const std::vector<int>& waist_indices,
                                 int yaw_index);

        /**
         * @brief 注入自碰撞模型（与 MOVEJ/OCS2 同一套 collisionLinkPairs）。
         *
         * 有了模型，本状态按**指令构型**自己算距离与距离梯度，把
         * ḋ = ∂d/∂q·q̇ 作为速度约束直接塞进逆解（QP/DLS 都吃），手臂在求解
         * 阶段就沿约束滑动而不是冲着身体去。minimum_distance 是停机阈值
         * （模型里的 selfCollision.minimumDistance）：低于它就在保持实测位置
         * 并锁存到 HOLD，作为避让失败的最后一层。
         */
        void setCollisionModel(const pinocchio::Model& model,
                               const pinocchio::GeometryModel& geometry,
                               const std::vector<std::string>& joint_names,
                               double minimum_distance);

    private:
        enum class AlignmentMethod
        {
            kForceNormal,       // 接触合力方向/曲面法向估计 -> 目标姿态追踪
            kTorqueAdmittance   // 腕部力矩误差 -> 导纳积分 -> 目标姿态偏置
        };

        // ── Per-arm runtime state (index 0 = left, 1 = right) ──
        struct ArmSide
        {
            EndEffectorPose cmd_pose;
            EndEffectorPose target;
            bool target_valid{false};
            EndEffectorPose diag_target;
            bool diag_target_valid{false};
            size_t target_updates{0};
            size_t diag_target_updates{0};

            geometry_msgs::msg::Pose pending_pose;
            bool pending_pose_valid{false};

            // ── 连续路径回放（compliance_path 一次下发；控制器本地按时推进 + 前馈）──
            // 订阅线程只写 pending_path / pending_path_valid（path_mutex_ 保护），
            // 控制线程在本周期开始处拷入 path 后独占使用。
            compliance_detail::PathPlan path;
            compliance_detail::PathPlan pending_path;
            bool pending_path_valid{false};
            bool path_active{false};
            bool path_done_logged{false};
            double path_t0{0.0};                  ///< 起始时刻 [s]（控制时基）
            /// 上一周期的路径时间 [s]：用来识别时钟回跳（sim time 重置 / NTP 校时）。
            double path_t_last{0.0};
            // 入段：当前 TCP → 路径起点 的直线（同一条梯形速度曲线）
            Eigen::Vector3d path_prologue_from{Eigen::Vector3d::Zero()};
            Eigen::Quaterniond path_prologue_from_q{Eigen::Quaterniond::Identity()};
            Eigen::Vector3d path_prologue_dir{Eigen::Vector3d::UnitX()};
            Eigen::Vector3d path_prologue_omega_per_m{Eigen::Vector3d::Zero()};
            double path_prologue_distance{0.0};
            double path_prologue_duration{0.0};
            /// 跟踪误差超限的累计时长 [s]（路径回放的安全守卫）
            double path_track_error_time{0.0};
            /// 上报给面板的路径事件（idle/queued/prologue/playing/done/cancelled/rejected）。
            /// 由 path_event_mutex_ 保护：订阅线程写、控制线程读。
            std::string path_event_state{"idle"};
            std::string path_event_message;
            uint32_t path_event_sequence{0};
            /// 本周期位控轴的速度前馈（base 系 6D，力控轴恒为 0）。
            Eigen::Matrix<double, 6, 1> target_twist{Eigen::Matrix<double, 6, 1>::Zero()};

            Eigen::Matrix<double, 6, 1> pos_integral{Eigen::Matrix<double, 6, 1>::Zero()};
            Eigen::Matrix<double, 6, 1> force_integral{Eigen::Matrix<double, 6, 1>::Zero()};
            Eigen::Matrix<double, 6, 1> force_disp{Eigen::Matrix<double, 6, 1>::Zero()};
            // 平移力控轴的实测位移参考点，**保存在 base 系**。
            // 不能用任务系坐标向量：只初始化激活轴分量后，任务系一旋转，
            // 未激活轴的历史分量就会混入当前轴（surface 模式会误报超行程）。
            Eigen::Vector3d workspace_position_reference{Eigen::Vector3d::Zero()};
            // 力控旋转轴的加性逐轴行程 [rad]：每周期把实测姿态的小角度增量按
            // base 轴分量累加。原实现用 log(R·R_refᵀ) 的投影，有两个致命缺陷：
            // (1) 总转角接近 180° 时该投影会失真甚至恒为 0 → 越界保护完全失效；
            // (2) 旋转不可交换，别的轴转出来的姿态会被算进本轴行程 → 力矩轴的
            //     行程预算被别的轴吃掉，随后被软限位静默冻结、无法再调整。
            Eigen::Vector3d workspace_rot_travel{Eigen::Vector3d::Zero()};
            Eigen::Matrix3d workspace_rot_prev{Eigen::Matrix3d::Identity()};
            bool workspace_rot_prev_valid{false};
            std::array<bool, 6> workspace_axis_active{};
            // 力控轴行程已顶到软限位且仍在往外推（本周期输出被强制为 0）。
            std::array<bool, 6> force_disp_pinned{};
            // 力控轴"导纳自身"的虚拟位移（积分 v_des，有界）——软限位门限用它。
            // 用实测位移做门限时，运动被堵住它不增长 → 门限永不触发 → 位置指令
            // 无界累积（"力矩读数一直涨"）。对自己的状态限幅后，即使环境完全
            // 没有响应，指令也停在 ±xmax。同时它是"响应守卫"的分子/分母之一。
            Eigen::Matrix<double, 6, 1> force_vdisp{Eigen::Matrix<double, 6, 1>::Zero()};
            // 响应守卫：连续处于"请求了但实测没动"的时长 [s] 与确认标志。
            std::array<double, 6> force_stall_time{};
            std::array<bool, 6> force_axis_stalled{};
            // 接触门控的迟滞锁存：进用 contact_eps，退用 0.6·contact_eps。
            std::array<bool, 6> force_in_contact{};
            // 力矩积分模式状态（compliance_align_method=torque_admittance）。
            compliance_detail::AlignmentState alignment;
            // 曲面贴合：粗先验 + 切向力闭环的目标姿态偏置（base 系旋转矩阵）。
            // 只修改目标姿态，不做位置补偿。
            Eigen::Matrix3d surface_orientation_bias{Eigen::Matrix3d::Identity()};
            // 贴合完成判定：角度 + 切向力 + 接触连续满足 hold_time。
            bool surface_orientation_aligned{false};
            double surface_orientation_stable_time{0.0};
            // 纯力法向姿态跟踪：参考法向捕获/冻结、阻尼复测、接触点与位置补偿。
            Eigen::Vector3d surface_orientation_normal_base{Eigen::Vector3d::Zero()};
            bool surface_orientation_normal_valid{false};
            double surface_orientation_contact_time{0.0};
            double surface_orientation_contact_lost_time{0.0};
            double surface_orientation_refine_time{0.0};
            Eigen::Vector3d surface_orientation_refine_avg{Eigen::Vector3d::Zero()};
            int surface_orientation_refine_count{0};
            bool surface_orientation_refine_done{false};
            double surface_orientation_refine_total{0.0};
            Eigen::Matrix3d surface_orientation_contact_H{Eigen::Matrix3d::Zero()};
            Eigen::Vector3d surface_orientation_contact_g{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_orientation_contact_point{Eigen::Vector3d::Zero()};
            bool surface_orientation_contact_point_valid{false};
            Eigen::Vector3d surface_orientation_position_bias{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_orientation_capture_axis{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_orientation_pivot_offset{Eigen::Vector3d::Zero()};
            bool surface_orientation_pivot_valid{false};
            Eigen::Matrix3d surface_orientation_pivot_bias_anchor{Eigen::Matrix3d::Identity()};
            Eigen::Vector3d surface_orientation_position_bias_anchor{Eigen::Vector3d::Zero()};
            bool surface_orientation_pivot_anchor_valid{false};
            // surface 法向更新的稳态力/加速度门控与按弧长空间弦滤波：
            // 短时间微分速度在慢速滑动（10 mm/s）下水平跨度仅 1~2 mm，会把 ±0.4 mm 的
            // 粘滑/力环微抖放大成 ±10° 假坡度；改用按接触点弧长更新的双极空间弦
            // chord = p_front(L1=5mm) - p_back(L2=18mm) 估计切向，速度无关且抗微抖。
            double surface_normal_force_prev{0.0};
            double surface_normal_force_rate{0.0};
            bool surface_normal_force_prev_valid{false};
            Eigen::Vector3d surface_normal_pos_prev{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_normal_pos_front{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_normal_pos_back{Eigen::Vector3d::Zero()};
            Eigen::Vector3d surface_normal_force_filt{Eigen::Vector3d::Zero()};
            bool surface_normal_meas_filt_valid{false};
            Eigen::Matrix<double, 6, 1> wrench_filt{Eigen::Matrix<double, 6, 1>::Zero()};
            // Low-pass filtered force-axis velocity (adds virtual inertia / damping
            // to the admittance law, suppresses low-frequency drag oscillation).
            Eigen::Matrix<double, 6, 1> v_des_filt{Eigen::Matrix<double, 6, 1>::Zero()};
            EndEffectorPose measured_prev;
            bool measured_prev_valid{false};
            Eigen::Matrix<double, 6, 1> measured_velocity{Eigen::Matrix<double, 6, 1>::Zero()};
            Eigen::Matrix<double, 6, 1> measured_acceleration{Eigen::Matrix<double, 6, 1>::Zero()};
            Eigen::Matrix<double, 6, 1> command_lead{Eigen::Matrix<double, 6, 1>::Zero()};
            bool servo_limited{false};
            // 力控轴「领先量守卫」的按轴缩放（任务空间）：1.0 = 不限制。
            // 只作用于该力控轴自己的 v_des，位置轴完全不受影响 —— 与关节空间那个
            // 全臂共享的 path scale 解耦，避免「位置轴一动就把力控轴补偿掉」。
            std::array<double, 6> force_lead_scale{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
            bool force_feedback_valid{false};

            // 上一周期解算的关节速度（位控轴速度阻尼反馈用）：J·qdot_prev
            // 近似任务速度。不用实测位置差分——底层反馈有延迟且刷新/量化
            // 会造成与速度成正比的差分纹波，直接反馈会引入高频抖动。
            Eigen::VectorXd qdot_prev;
            // 上一周期位置轴 v_des（加速度斜坡限幅用）。力控轴恒置 0。
            Eigen::Matrix<double, 6, 1> v_pos_prev{Eigen::Matrix<double, 6, 1>::Zero()};
            // 斜坡后的低通状态（拐角圆滑/S 曲线化，压反向时的加速度突变）。
            Eigen::Matrix<double, 6, 1> v_pos_filt{Eigen::Matrix<double, 6, 1>::Zero()};
            std::array<double, 6> zero_cal_sum{};
            long zero_cal_samples{0};
            std::array<double, 6> wrench_bias{};

            // FT diagnostics persist across FSM changes; throttle each arm independently.
            bool wrench_diag_valid{false};
            bool wrench_diag_gravity_ok{false};
            std::array<double, 6> wrench_diag_raw{}, wrench_diag_gravity{},
                wrench_diag_bias{}, wrench_diag_output{};
            std::string wrench_diag_reference;
            std::chrono::steady_clock::time_point wrench_diag_last_log{};
            // TF warnings must not suppress a later single-cycle force spike.
            std::chrono::steady_clock::time_point wrench_diag_last_force_log{};
            bool wrench_diag_force_alarm{false};

            std::array<double, 6> wrench{};
            bool ft_active{false};
            rclcpp::Time ft_stamp{0, 0, RCL_ROS_TIME};
            std::string wrench_frame_id;

            Eigen::VectorXd joint_lower;
            Eigen::VectorXd joint_upper;
            std::vector<double> dyn_param;
            size_t joint_count{0};

            std::string wrench_topic;
            rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub;
            rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_sub;
            rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_stamped_sub;
            rclcpp::Subscription<arms_ros2_control_msgs::msg::CompliancePath>::SharedPtr path_sub;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub;
            rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr filtered_wrench_pub;

            void resetSurfaceAlignmentState()
            {
                alignment.reset();
                surface_orientation_bias.setIdentity();
                surface_orientation_aligned = false;
                surface_orientation_stable_time = 0.0;
                surface_orientation_normal_base.setZero();
                surface_orientation_normal_valid = false;
                surface_orientation_contact_time = 0.0;
                surface_orientation_contact_lost_time = 0.0;
                surface_orientation_refine_time = 0.0;
                surface_orientation_refine_avg.setZero();
                surface_orientation_refine_count = 0;
                surface_orientation_refine_done = false;
                surface_orientation_refine_total = 0.0;
                surface_orientation_contact_H.setZero();
                surface_orientation_contact_g.setZero();
                surface_orientation_contact_point.setZero();
                surface_orientation_contact_point_valid = false;
                surface_orientation_position_bias.setZero();
                surface_orientation_capture_axis.setZero();
                surface_orientation_pivot_offset.setZero();
                surface_orientation_pivot_valid = false;
                surface_orientation_pivot_bias_anchor.setIdentity();
                surface_orientation_position_bias_anchor.setZero();
                surface_orientation_pivot_anchor_valid = false;
                surface_normal_force_prev = 0.0;
                surface_normal_force_rate = 0.0;
                surface_normal_force_prev_valid = false;
                surface_normal_pos_prev.setZero();
                surface_normal_pos_front.setZero();
                surface_normal_pos_back.setZero();
                surface_normal_force_filt.setZero();
                surface_normal_meas_filt_valid = false;
            }

            void resetControlState()
            {
                wrench_filt.setZero();
                v_des_filt.setZero();
                force_integral.setZero();
                pos_integral.setZero();
                force_disp.setZero();
                force_vdisp.setZero();
                force_stall_time.fill(0.0);
                force_axis_stalled.fill(false);
                force_in_contact.fill(false);
                measured_prev_valid = false;
                measured_velocity.setZero();
                measured_acceleration.setZero();
                command_lead.setZero();
                servo_limited = false;
                force_lead_scale.fill(1.0);
                force_feedback_valid = false;
                resetSurfaceAlignmentState();
                qdot_prev.resize(0);
                v_pos_prev.setZero();
                v_pos_filt.setZero();
                target_valid = false;
                diag_target_valid = false;
                target_updates = 0;
                diag_target_updates = 0;
                pending_pose_valid = false;
                // 路径回放随会话一起清空：重新进入 COMPLIANCE 时不会自动续走。
                path_active = false;
                pending_path_valid = false;
                path_done_logged = false;
                path_prologue_distance = 0.0;
                path_prologue_duration = 0.0;
                path_t_last = 0.0;
                target_twist.setZero();
            }

            void resetComplianceIo()
            {
                target_sub.reset();
                target_stamped_sub.reset();
                path_sub.reset();
                pose_pub.reset();
                target_pub.reset();
            }
        };

        struct WrenchSnapshot
        {
            std::array<std::array<double, 6>, 2> net{};
            std::array<bool, 2> active{false, false};
            std::array<std::string, 2> frame_id;
        };

        // ── 联合 QP 的本周期输入（每臂一份）──
        // 控制律（位置/力 → 笛卡尔速度）在 stepHybridControl 里算，关节速度
        // 由 solveJointAndFinalize() 统一求解（腰部与双臂同一组变量）；单臂
        // 模式下则就地求解后走同一套收尾（限位逃逸/诊断/下发）。
        struct ArmSolve
        {
            bool valid{false};
            Eigen::MatrixXd J;                        // 6×nq（该臂）
            Eigen::Matrix<double, 6, 1> v_des{Eigen::Matrix<double, 6, 1>::Zero()};
            Eigen::VectorXd vmax_up, vmax_dn;
            EndEffectorPose cur, tgt;
            size_t nq{0};
            size_t offset{0};
            bool diag_due{false};
            std::array<double, 6> diag_err{};
            std::array<double, 6> diag_f_err{};
            std::array<double, 6> diag_f_eff{};
            // 力控轴「为什么不动」定位用：生效阻尼、积分、响应确认、接触门控。
            std::array<double, 6> diag_f_damping{};
            std::array<double, 6> diag_f_integral{};
            std::array<bool, 6> diag_f_realized{};
            std::array<bool, 6> diag_f_contact{};
            std::string diag_jlim, diag_bounds, diag_saturated;
        };

        ArmSide& arm(bool is_left) { return arms_[is_left ? 0 : 1]; }
        const std::vector<double>& taskSelectionFor(bool is_left) const
        { return task_selection_[is_left ? 0 : 1]; }
        const std::vector<double>& forceSetpointFor(bool is_left) const
        { return force_setpoint_[is_left ? 0 : 1]; }
        /** 6 轴全力控且目标力全为 0 的自由拖动示教模式（不受 ±xmax 笼子/停滞锁死限制）。 */
        bool isFreeDragMode(int side) const;

        /**
         * 刷新 compliance_* 参数。只在参数变化（on-set 回调置 dirty）时才真正读取，
         * 另有 1 Hz 兜底刷新：本类的一次刷新是 70+ 次参数查询，每周期做会吃掉
         * 500 Hz 控制周期的很大一块预算。
         */
        void updateParam();
        bool checkMeasuredWorkspace();
        bool checkAndHandleSelfCollision();
        /** 按指令构型刷新最小距离与碰撞速度约束（降频，默认 50 Hz）。 */
        void updateCollisionConstraints(double dt);
        /**
         * @brief 逆解 + 碰撞速度约束（ḋ ≥ −ξ(d)）。
         *
         * h = JᵀJ + diag(λ²)、g = Jᵀv，先解不含碰撞约束的基线（传了速度盒就是盒约束
         * QP，传 nullptr 就是 DLS——DLS 本来没有盒），再把违反的约束当等式用 KKT
         * 重新求解（任务在约束子空间里重新最优），夹盒后仍违反就丢更远的行重解。
         * qp_to_model_v：QP 每个变量对应的模型速度索引（-1 = 该变量不参与约束）。
         */
        Eigen::VectorXd solveVelocityWithCollision(
            const Eigen::MatrixXd& J, const Eigen::VectorXd& v_des,
            const Eigen::VectorXd& lambda,
            const Eigen::VectorXd* vmax_up, const Eigen::VectorXd* vmax_dn,
            const std::vector<Eigen::Index>& qp_to_model_v);
        /** 把 controller 关节区间 [offset, offset+nq) 的模型速度索引写进 dst[dst_offset..]。 */
        void fillVelocityMap(std::vector<Eigen::Index>& dst, size_t dst_offset,
                             size_t offset, size_t nq) const;
        bool stopForWorkspaceViolation(const std::string& reason);
        /** 统一的锁存式安全停机：保持实测关节位置并请求 HOLD。 */
        bool stopForSafetyViolation(const std::string& category, const std::string& reason);
        void setupWrenchSubscriptions();
        void setupTeleopSubscriptions();

        /**
         * @brief 收到 compliance_path：规划成 PathPlan 并交给控制线程回放。
         *
         * 规划在订阅线程完成（圆角 + 时间参数化，O(角点数)），控制线程每周期
         * 只做一次 61 KB 拷贝和采样 —— 控制周期内不分配内存。
         *
         * 话题和服务共用这一条路径：成功返回 true 并把规划摘要写进 summary；
         * 失败返回 false，reason 里是拒绝原因（同时打日志 + 发路径事件给面板）。
         */
        bool onPathMessage(bool is_left, const arms_ros2_control_msgs::msg::CompliancePath& msg,
                           std::string* summary = nullptr, std::string* reason = nullptr);

        /** 推进路径回放并把 (位姿, 目标速度) 写进 a.target / a.target_twist。 */
        void updatePathTarget(bool is_left, const EndEffectorPose& current,
                              const rclcpp::Time& time, double dt);

        /** 单点目标 / 轴切换 / 会话退出时抢占路径。 */
        void cancelPath(bool is_left, const char* reason);

        /**
         * @brief 把 50 Hz 刷新的碰撞距离一阶推进到当前构型。
         *
         * d(q_now) ≈ d(q_eval) + g·(q_now − q_eval)。梯度本来就有，代价是
         * 每条约束一次点积；作用是让 500 Hz 的约束行不再停留在 20 ms 前的几何上。
         */
        void updatePredictedCollisionDistances();

        /** 记录一条路径事件（写 path_event_*，供面板显示）。任意线程可调。 */
        void recordPathEvent(bool is_left, const char* state, const std::string& message);
        /**
         * @brief 把规划好的路径自动发到 RViz（MoveC 圆弧按真实几何采样）。
         *
         * 订阅线程在 plan.build() 成功后调用：发到 /compliance_path_markers，
         * 所以不管路径是面板、脚本还是别的节点发的，RViz 上都会自动出现。
         * 只读 plan，不改任何控制状态。
         */
        void publishPathPreview(
            bool is_left, const compliance_detail::PathPlan& plan,
            const std::string& frame_id);
        void setupZeroWrenchService();
        void setupSurfaceTrackingService();
        void setupTaskAxisFrameService();

        // ── 腰部（同一控制器的关节，直接写指令；见 setJointLayout）──
        void setupWaistChannel();
        void runWaistChannel(const rclcpp::Time& time, double dt);
        /** 实测腰角（未使能/无腰部时为 0）。 */
        double waistYawMeasured() const;
        /** 有效目标在模型系里的平均方位角（= 世界方位 − 腰角）。 */
        double waistTargetResidualAzimuth() const;
        /** 两臂雅可比条件数的最大值（"手臂病态程度"，<=0 表示未计算）。 */
        void updateArmConditioning();
        /** 把非手臂关节（腰/头）的当前指令值写入运动学模型，使 FK/Jacobian 与实际一致。 */
        void syncAuxJointPositions();
        WrenchSnapshot sampleAndPublishWrenches(const rclcpp::Time& time);
        void updateZeroCalibration(const WrenchSnapshot& snapshot, const rclcpp::Time& time,
                                   const rclcpp::Duration& period);
        bool kinematicsAvailable() const;
        /** measured=true: joint state interfaces; else hold_positions_. */
        RobotState makeRobotState(bool measured) const;
        RobotState commandRobotState(const std::vector<double>& positions) const;
        bool guardPositionCommands(const std::vector<double>& previous, double dt);
        /** 力控外环速率上限（含 wrench / force_vel 低通滤波延迟）。 */
        double servoOuterRate() const;
        /** 位控外环速率上限（不含力传感器/导纳滤波延迟）。 */
        double servoPositionOuterRate() const;
        double servoResponseHorizon() const;

        bool computeToolGravityWrenchInSensorFrame(
            int side_index, const std::string& sensor_frame,
            Eigen::Matrix<double, 6, 1>& wrench_sensor,
            geometry_msgs::msg::TransformStamped& gravity_tf, std::string& status) const;
        Eigen::Matrix<double, 6, 1> wrenchToBase(int side_index,
                                                  const std::string& sensor_frame,
                                                  const std::array<double, 6>& wrench_ee) const;

        /** 任务轴系（力位与贴合共用）：base / ee / surface / quat / 静态 TF。 */
        bool taskFrameIsBase(int side) const;
        /** 返回 base ← task 的旋转；只取旋转，不使用原点。 */
        Eigen::Matrix3d taskFrameRotation(int side) const;
        /** 界面/遥测显示用的任务轴系名（base / ee / quat / TF frame）。 */
        std::string effectiveTaskFrame(int side) const;
        void refreshTaskFrame();
        /** 连续旋转的任务轴系（ee/surface）把按轴保存的向量状态转换到新轴系。 */
        void rotateTaskFrameState(int side, const Eigen::Matrix3d& old_to_new);
        /** 纯反馈曲面控制：用接触力和实测接触点滑动方向估计法向并更新任务轴系。 */
        void updateSurfaceTaskFrame(int side, int normal_axis,
                                    const EndEffectorPose& cur, double dt);
        /** 任务轴系切换时清空该臂按轴保存的力/位控状态并重捕获目标。 */
        void resetTaskFrameState(int side);

        bool stampedPoseToBase(const geometry_msgs::msg::PoseStamped& msg,
                               geometry_msgs::msg::Pose& pose_base) const;
        bool updateTargetFromPose(bool is_left, const geometry_msgs::msg::Pose& pose_base);

        void stepHybridControl(bool is_left, const rclcpp::Time& time, double dt,
                               const Eigen::Matrix<double, 6, 1>& contact_wrench,
                               bool ft_active);

        /** 模式是否要求腰部进联合 QP（qp_gated / qp_always）。 */
        bool waistQpRequested() const;
        /** 当前周期是否真的把腰部变量放进联合 QP（gated 模式按门控）。 */
        bool jointWaistSolveActive() const;
        /** 10 Hz 刷新 QP 门控（条件数 / 关节限位 / 伸展比）。 */
        void updateWaistQpGate();
        /** 双臂 + 腰部一次求解并下发（jointWaistSolveActive() 为真时由 run() 调用）。 */
        void solveJointAndFinalize(double dt);
        /** 单臂收尾：限位逃逸、诊断、写入 hold_positions_ 与腕部耦合投影。 */
        void finalizeArmSolve(bool is_left, const Eigen::VectorXd& qdot_in, double dt);
        /**
         * @brief 单臂逆解（QP/DLS + 碰撞约束），目标速度取 p.v_des。
         *
         * 被两处调用：联合 QP 未激活时直接解本臂；联合 QP 激活时用它把
         * 手臂按“扣掉腰部实测贡献”的 v_des 重解一次（A2 前馈）。
         */
        Eigen::VectorXd solveArmVelocity(const ArmSolve& p);
        /** 联合 QP 前，用腰部实测速度算每条臂要补的末端速度。 */
        void updateWaistFeedforward(double dt);
        /** 联合解出的所有腰速度：积分进 hold_positions_，限幅与软限位在此统一处理。 */
        void applyWaistQdots(const Eigen::VectorXd& qdot_w, double dt,
                            const std::vector<double>& lower,
                            const std::vector<double>& upper);

        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
        std::shared_ptr<GravityCompensation> gravity_compensation_;
        std::shared_ptr<ArmKinematics> kinematics_;

        std::array<ArmSide, 2> arms_;

        // 本周期各臂的联合 QP 输入（见 ArmSolve）。
        std::array<ArmSolve, 2> solve_;

        // ── Shared joint command buffer (left then right) ──
        std::vector<double> hold_positions_;
        // 锁存至重新进入 COMPLIANCE：工作空间越界或自碰撞都走同一条安全停机路径。
        bool safety_fault_{false};

        // ── 自碰撞：停机守卫 + 逆解内的速度约束（宿主注入；见 setCollisionModel）──
        CollisionAvoidance collision_;
        bool collision_guard_enabled_{true};        // compliance_collision_guard_enable
        bool collision_avoid_enabled_{true};        // compliance_collision_avoid_enable
        double collision_threshold_{0.01};          // [m] 停机阈值 = minimumDistance
        double collision_safe_distance_{0.02};      // [m] 允许停住的距离
        double collision_activate_distance_{0.06};  // [m] 进入该距离才参与求解
        double collision_approach_vel_{0.02};       // [m/s] 允许的最大接近速度
        double collision_soft_band_{0.02};          // [m] 软激活带宽（activate 内侧）
        double collision_check_period_{0.02};       // [s] 距离/梯度刷新周期
        double collision_budget_us_{500.0};         // [us] 单次评估的 FCL 时间预算
        int collision_max_pairs_{12};               // 单次最多跑 FCL 的碰撞对数
        double collision_eval_elapsed_{1.0};
        double collision_min_distance_{std::numeric_limits<double>::infinity()};
        bool collision_distance_valid_{false};
        std::vector<CollisionAvoidance::Constraint> collision_constraints_;
        /// evaluate() 时的构型快照 + 原始距离：控制周期用它把距离一阶推进到当前构型。
        /// 原始距离必须单独保存——constraint.distance 会被逐周期覆盖成预测值。
        std::vector<double> collision_eval_positions_;
        std::vector<double> collision_eval_distances_;
        int collision_active_rows_{0};

        // ── Teleop / selection ──
        bool teleop_enable_{true};
        std::string teleop_base_frame_{"base_link"};
        std::mutex teleop_mutex_;
        // 左/右臂各自独立的 6 轴力控选择（index 0=left, 1=right）。
        std::array<std::vector<double>, 2> task_selection_{
            std::vector<double>{1.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            std::vector<double>{1.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        // 力控→位置控切换检测：取消柔顺轴后需就地重捕获 target（防回弹）。
        std::array<std::vector<double>, 2> task_selection_prev_;
        std::array<bool, 2> pending_retarget_{false, false};
        // 旧版全局参数兼容：未提供侧参数时作为两侧初值，运行时变更时同步两侧。
        std::vector<double> legacy_task_selection_{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        std::vector<double> legacy_task_selection_prev_;
        bool legacy_task_selection_valid_{false};

        // ── Position-axis gains ──
        // 这里是所有 compliance_* 参数的唯一定义处：updateParam() 会用下面的
        // 初值在节点上补声明缺失参数，机型 YAML 覆盖同名参数即可生效。
        // 位置环实测延迟 τ≈34ms、>3Hz 谐振峰 → 环路带宽 ωc=K 须 <3Hz：
        // K=20(3.2Hz) 贴近上限；K=30(4.8Hz) 会来回振荡。D softens as K/(1+D).
        std::vector<double> hybrid_pos_stiffness_{20.0, 20.0, 20.0, 10.0, 10.0, 10.0};
        std::vector<double> hybrid_pos_damping_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        // 位控轴速度阻尼（随速度渐隐）：v -= B·fade·J·qdot_prev，|v|>vmax/3
        // 时全额生效（防拖动反转振荡/带速过零冲过头），低速接近目标时线性
        // 淡出（避免指令被提前压塌 → 末端刹停-爬行抖一下），末段交给纯 P。
        double hybrid_pos_vel_damping_{0.0};
        // 位控轴加速度斜坡：限制 v_des 每周期变化量 a=vmax/T。目标阶跃时
        // P 律瞬间饱和（0→vmax 台阶）、到达时指数衰减等效减速度过大 →
        // 底层急加/急减。起步/停止/反向均变为受限斜坡；0 关闭。
        double hybrid_pos_accel_ramp_{0.0};
        // 拐角圆滑时间常数 τ [s]（jerk 上界 ≈ 2·vmax/(T·τ)）。独立于加速
        // 度参数 T，可单独压 jerk；0 = 自动取 T/3（既有行为）。
        double hybrid_pos_jerk_tau_{0.0};
        double hybrid_pos_ki_{0.0};
        double hybrid_pos_ki_max_{0.02};

        // ── Force-axis gains ──
        std::vector<double> hybrid_force_damping_{5000.0, 5000.0, 5000.0, 250.0, 250.0, 250.0};
        // 力控轴速度阻尼 B：v -= B·fade·J·q̇。fade 随 |v|/(force_vmax/3) 渐显，
        // 低速不影响稳态力与慢速收敛；高速给 8~10 Hz 手腕/工具模态补阻尼。
        double hybrid_force_vel_damping_{0.0};
        // 力控轴上的回弹（位控）刚度 [1/s]：v -= K·实测行程。0 = 纯导纳（现状）。
        // 纯导纳没有恢复力：力/力矩误差一旦不可达（几何增益变号、被环境约束），
        // 轴会一路漂到行程限位，然后被软限位静默冻结——既不能继续调整，也不会
        // 自己回中。旋转力控轴设 0.5~2.0 可稳定在有限偏置并在误差消失后回中。
        std::vector<double> hybrid_force_pos_stiffness_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        // 响应守卫（鲁棒导纳）：请求了运动但实测几乎没动 → 判为"环路没合上"
        // （环境不给增益 / 被刚性约束堵住）→ 保持当前位形、不再加大指令，并让
        // 虚拟位移缓慢回退以自动重试。realize_tol：实测/指令行程比阈值；
        // stall_time：确认时长 [s]；stall_release：虚拟位移回退速率 [1/s]。
        double hybrid_force_realize_tol_{0.25};
        double hybrid_force_stall_time_{0.2};
        double hybrid_force_stall_release_{1.0};
        // ── 接触门控 / 软着陆（力控轴自己走去接触时用）──
        // 未接触时 f_err 恒等于 F_des，积分会以 ki·f_eff 一路充到 ki_max
        // （ki=1、F_des=5N → 4.5 N/s，1.1 s 充满），接触瞬间带着这个偏置压上去，
        // 实测过冲 ≈ 积分值。contact_eps > 0 时：未接触阶段积分强制清零、改用
        // approach_vel 低速接近；|F_meas| 超过 contact_eps 才进导纳+积分。
        // contact_eps ≤ 0 关闭门控（旧行为）。
        double hybrid_force_contact_eps_{0.0};       // [N]/[Nm]
        double hybrid_force_approach_vel_{0.0};      // [m/s]；≤0 则用 f_eff/D 接近
        // ── 曲面贴合：两种可切换的目标姿态偏置外环 ──
        // force_normal：粗先验 + 切向力闭环（接触合力方向/曲面法向）；
        // torque_admittance：旧版腕部力矩误差导纳积分。
        AlignmentMethod align_method_{AlignmentMethod::kForceNormal};
        bool align_enabled_{false};
        // 同一套切向力闭环的独立开关（脚本兼容）：与 align_enabled_ 任一为真即启用。
        bool surface_orientation_align_{false};
        // 冻结贴合外环更新（保留并继续叠加已有 bias；用于起点对准后纯轨迹回放）。
        bool surface_orientation_align_freeze_{false};
        // 路径回放期间继续更新贴合外环（保持切线姿态）；配合 task_frame=surface
        // 时法向由去摩擦接触力反馈持续更新。
        bool surface_orientation_align_during_path_{false};
        // 切到 surface 时用 task_quat_* 作为初始法向姿态（而不是当前 EE 姿态），
        // 让起点贴合外环可以在静止状态下从示教姿态收敛到给定法向。
        bool surface_seed_from_task_quat_{false};
        // 运动中曲面法向更新滤波时间常数 [s] 与最大角速度 [rad/s]。
        // 默认慢于姿态贴合环，避免法向轴转得比工具姿态快导致切向力/轨迹振荡。
        double surface_normal_filter_tau_{0.20};
        double surface_normal_max_rate_{0.15};
        // true: surface 任务系的力/位控轴固定（由种子 quat/初始姿态冻结），仅用独立的
        // surface_normal_rotation_ 估计实时法向去更新姿态贴合偏置；这样法向
        // 变化不会改变示教坐标系下的前进方向/位置控制轴（默认开启，防动态旋轴拉偏轨迹）。
        bool surface_axes_fixed_{true};
        double surface_orientation_align_max_rate_{0.15};  // rad/s
        double surface_orientation_align_deadband_{0.01};  // rad
        double surface_orientation_align_max_{1.0};        // rad
        // 贴合完成判据：切向力阈值 [N] + 连续满足时间 [s]。
        double surface_orientation_align_tangential_force_tol_{0.15};
        double surface_orientation_align_min_force_{1.0};  // 贴合接触判定最小法向力 [N]
        // 贴合开启时力控轴虚拟行程附加上限 [m]；0=仅用 hybrid_force_xmax_lin。
        // 与 hybrid_force_xmax_lin 分开，后者同时是实测位移安全限位，不能设得太小。
        double surface_orientation_align_travel_limit_{0.0};
        double surface_orientation_align_hold_time_{2.0};
        double surface_orientation_align_settle_time_{0.3};  // s，参考法向捕获/复测窗口
        bool surface_orientation_align_pivot_{true};         // 绕估计接触点旋转的位置补偿
        Eigen::Vector3d align_contact_offset_{Eigen::Vector3d::Zero()};  // 手动接触点 [m]
        // 工具法向轴（TCP/EE 局部系单位向量）；全零时沿用任务系力控轴编号 e_{normal_axis}。
        // 配了非零值后，可在 base 系 Z 力控下对齐工具 X 轴（不再强绑定轴号）。
        Eigen::Vector3d align_tool_axis_{Eigen::Vector3d::Zero()};
        // 按角度误差的比例接近增益 [1/s]：step_rate = min(max_rate, gain*angle)。
        double surface_orientation_align_approach_gain_{0.8};
        // 标称偏转（任务轴系 RPY [rad]，默认 base，开环叠在目标
        // 姿态上，力矩外环只修残余）。静态默认值来自参数 compliance_align_cmd_rpy；
        // 如果收到过 left/right_align_cmd 话题（逐周期可调），以话题值为准。
        Eigen::Vector3d align_cmd_{Eigen::Vector3d::Zero()};
        std::mutex align_cmd_mutex_;
        std::array<Eigen::Vector3d, 2> align_cmd_stream_{
            Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
        std::array<bool, 2> align_cmd_stream_valid_{{false, false}};
        std::array<rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr, 2>
            align_cmd_subs_;
        double align_max_{0.26};        // 偏置上限 [rad]（15°）
        double align_release_{1.0};     // 无接触时偏置的回中速率 [1/s]
        double align_torque_deadband_{0.02};  // Nm, independent of force-axis deadband
        double align_rotational_damping_{20.0};  // Nm s/rad
        // 任务轴系（compliance_task_frame_left/right，配合 compliance_task_quat_*）：
        // 贴合偏置、力控/位控的 S、F_des、限位与行程都在该坐标系里解释；只使用旋转，不使用原点。
        //   "base"/空/与 teleop_base_frame 同名：固定 base 系（默认）；
        //   "quat"：使用 task_quat_[side] 给出的相对 base 固定四元数 [x,y,z,w]；
        //   "ee" / "surface"：实时被控 EE 姿态（曲面贴合时作为粗先验轴系）；
        //   其他：静态 TF frame 名（查 base <- frame 的 rotation）。
        std::array<std::string, 2> task_frame_{{"base", "base"}};
        std::array<bool, 2> task_frame_changed_{{false, false}};
        std::array<std::vector<double>, 2> task_quat_{
            std::vector<double>{0.0, 0.0, 0.0, 1.0},
            std::vector<double>{0.0, 0.0, 0.0, 1.0}};
        Eigen::Matrix3d task_frame_rotation_[2] = {
            Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
        // 独立于受控任务轴系的实时曲面姿态估计（surface_axes_fixed_ 时使用）。
        std::array<Eigen::Matrix3d, 2> surface_normal_rotation_{
            Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
        std::array<bool, 2> surface_frame_ready_{{false, false}};
        Eigen::Vector3d align_curvature_direction_{Eigen::Vector3d::Zero()};
        double hybrid_force_ki_{2.0};
        double hybrid_force_ki_max_{10.0};
        double hybrid_force_ki_leak_{0.5};        // integral leakage [1/s], anti-windup during drag
        double hybrid_force_deadband_{0.5};
        std::array<std::vector<double>, 2> force_setpoint_{
            std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::vector<double> legacy_force_setpoint_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        std::vector<double> legacy_force_setpoint_prev_;
        bool legacy_force_setpoint_valid_{false};
        double force_feedback_sign_{-1.0};
        // Low-pass on admittance output v_des (virtual inertia). Smaller = more damping.
        double force_vel_lpf_alpha_{0.3};

        // Third-party position servo: estimates, not an identified plant model.
        bool servo_guard_enabled_{true};
        double servo_delay_{0.04};              // transport / execution delay [s]
        // 路径顶点停留 [s]：仅 blend_radius=0（每段停到 0）时生效。
        // 让实际位置环在顶点收敛后再走下一段，避免“没到顶点就切段”。
        double path_corner_dwell_{0.0};
        // 路径 doubleS jerk [m/s³]：仅 blend_radius=0 时生效；0 = 梯形。
        // >0 时段首/段末 v=0、a=0，消掉梯形速度曲线的加速度阶跃。
        double path_jerk_{0.0};
        double servo_bandwidth_hz_{3.0};        // lowest useful inner-loop bandwidth
        double servo_bandwidth_ratio_{0.2};     // outer / inner bandwidth ceiling
        std::vector<double> servo_stiffness_bound_{50000., 50000., 50000., 100., 100., 100.};
        // Command-lead bound, kept at ~1.25 * force_vmax * T_resp: a steady
        // approach at force_vmax must not trip the guard, anything beyond does.
        std::vector<double> servo_max_lead_{0.0003, 0.0003, 0.0003, 0.015, 0.015, 0.015};
        std::vector<double> force_vmax_{0.002, 0.002, 0.002, 0.05, 0.05, 0.05};

        // ── Limits ──
        std::vector<double> hybrid_cart_vmax_{0.15, 0.15, 0.15, 0.6, 0.6, 0.6};
        double hybrid_force_xmax_lin_{0.2};
        double hybrid_force_xmax_ang_{0.3};
        double hybrid_force_xmax_margin_ratio_{0.2};  // soft-limit fade margin as fraction of xmax
        // true: 6 轴全力控且目标力全 0（手动示教自由拖动）时取消 ±xmax 行程笼子与
        // 停滞锁死，并清零力积分防松手回弹；仍保留自碰撞、关节/腕部限位与领先量守卫。
        bool free_drag_unlimited_{true};
        double hybrid_joint_vmax_{0.8};
        double hybrid_joint_limit_margin_{0.02};
        // 关节接近软限位时，在完整 6D 任务的精确零空间内向中位回退。
        // 默认关闭；具体机型通过 compliance.yaml 配置。
        double hybrid_joint_limit_avoidance_gain_{0.0};
        // 6/7 轴关节位置耦合限位（说明书图 4-4）：可行域八边形的四条斜边统一为
        // L1 约束 |q6|+|q7| ≤ max（M6 CCS 为 110°，左右臂相同；直边已由 URDF 覆盖）。
        // compliance_wrist_coupling_max 配置，≤0 时关闭。
        double wrist_coupling_max_{0.0};
        double hybrid_dls_lambda_{0.05};
        double hybrid_qp_lambda_{1.0};              // QP 逆解正则化权重（≥DLS λ，保证投影梯度收敛）
        // QP 平移行权重（旋转=1）：平移/旋转冲突时平移软优先（残差权重 w²）。
        // 代码默认 1.0=无权重（保持基线行为），机型配置经 compliance.yaml
        // 设 5.0；过大（>10）在近奇异时反而诱发旋转反号。
        double hybrid_lin_task_weight_{1.0};
        std::string hybrid_inverse_method_{"DLS"};  // 逆解方法: "DLS" 或 "QP"
        // 配置文件里的原始选择（未被腰部联合求解强制改写），仅用于日志/告警。
        std::string inverse_method_config_{"DLS"};

        // ── Wrench / zero-cal ──
        double wrench_lpf_alpha_{0.15};
        double zero_cal_duration_{10.0};
        double zero_cal_settle_{0.2};
        double zero_cal_still_vel_{0.02};
        // Start automatically on first COMPLIANCE entry, or explicitly via service.
        bool zero_cal_enabled_{false};
        bool zero_cal_pending_{false};
        bool zero_cal_running_{false};
        std::array<bool, 2> zero_cal_done_{false, false};
        rclcpp::Time zero_cal_start_;

        // ── 诊断日志（排查"追踪不到位/下垂"：奇异衰减/关节限位/力轴残差/硬件跟踪间隙）──
        // 默认关闭：正常使用 1 s 一行 × 2 臂会淹没其它日志。
        // 排查时把 compliance_diag_log 设为 true 打开（周期由 compliance_diag_log_period 控制）。
        bool diag_log_{false};
        double diag_log_period_{1.0};
        std::array<std::chrono::steady_clock::time_point, 2> last_diag_log_{};

        Eigen::VectorXd q_meas_prev_all_;
        double measured_joint_vel_max_{0.0};
        double gravity_accel_{9.81};

        // ── TF / topics ──
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::string gravity_frame_{"world"};
        double ft_timeout_sec_{0.2};

        static constexpr const char* kFtFrame[2]  = {"left_ft_sensor_link", "right_ft_sensor_link"};
        static constexpr const char* kTcpFrame[2] = {"left_tcp", "right_tcp"};
        static constexpr const char* kTargetTopic[2] = {"left_target", "right_target"};
        static constexpr const char* kTargetStampedTopic[2] = {
            "left_target/stamped", "right_target/stamped"};
        /// 连续路径：一条消息带全部角点，控制器本地规划 + 回放 + 速度前馈。
        static constexpr const char* kPathTopic[2] = {
            "left_compliance_path", "right_compliance_path"};
        /// 逐周期流式标称偏转：Float64MultiArray[3] = 任务轴系 RPY [rad]。
        static constexpr const char* kAlignCmdTopic[2] = {
            "left_align_cmd", "right_align_cmd"};
        static constexpr const char* kCurrentPoseTopic[2] = {
            "left_current_pose", "right_current_pose"};
        static constexpr const char* kCurrentTargetTopic[2] = {
            "left_current_target", "right_current_target"};
        static constexpr const char* kDefaultWrenchTopic[2] = {
            "/left_ft_broadcaster/wrench", "/right_ft_broadcaster/wrench"};
        static constexpr const char* kFilteredWrenchTopic[2] = {
            "/left_ft_broadcaster/wrench_filtered",
            "/right_ft_broadcaster/wrench_filtered"};
        static constexpr const char* kArmName[2] = {"left", "right"};

        /// 轨迹设置（Service）/ 轨迹下发（Action）名字。
        /// 两者与 /<arm>_compliance_path 同生命周期，只在 COMPLIANCE 状态存在。
        /// 下发用 Action 而不用 Service：一条轨迹可能跑几十秒，中间要进度、要能取消，
        /// 结束还有 done / aborted / cancelled 三种结局。
        static constexpr const char* kPathSettingsSrv = "compliance_path_settings";
        static constexpr const char* kSendPathAction = "compliance_send_path";

        /// 轨迹设置：CompliancePath 里「0 / 空 = 用默认」的字段在这里存默认值。
        /// 下发时消息里对应字段非 0（frame_id 非空）就以消息为准，消息永远优先。
        struct PathSettings
        {
            std::string frame_id;      // 角点坐标系；空 = 保持原值
            double speed{0.0};         // [m/s] 0 = 控制器名义值
            double accel{0.0};         // [m/s^2] 0 = 控制器默认
            double lat_accel{0.0};     // [m/s^2] 0 = 不限；仅 blend_radius>0 有效
            double duration{0.0};      // [s] 0 = 不用，按 speed/accel 规划
            int loops{1};              // 圈数；0 按 1
        };
        std::array<PathSettings, 2> path_settings_{};

        // ── 轨迹下发 Action ──
        using PathAction = arms_ros2_control_msgs::action::ExecuteCompliancePath;
        /// 注意：rclcpp_action::ServerGoalHandle 本身没有 ::SharedPtr 成员，
        /// goal handle 一直是用 std::shared_ptr 持有的。
        using PathGoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<PathAction>>;

        /// 每臂一个在飞的 goal（新 goal 会抢占旧的：旧 goal 以 aborted 结束）。
        struct PathGoalSlot
        {
            PathGoalHandle handle;
            uint32_t base_sequence{0};   ///< 接受瞬间的 path_event_sequence
            bool cancel_requested{false};
            std::chrono::steady_clock::time_point t_accept{};
        };
        std::mutex path_goal_mutex_;
        std::array<PathGoalSlot, 2> path_goal_slots_{};

        /// 控制线程 → 反馈定时器的实时进度。RT 侧只做 relaxed 存储，不加锁。
        struct PathProgress
        {
            std::atomic<bool> active{false};
            std::atomic<double> time{0.0};      ///< 已回放 [s]（入段期间为 0）
            std::atomic<double> prologue{0.0};  ///< 入段时长 [s]
            std::atomic<double> total{0.0};     ///< 回放总时长 [s]（含圈数）
        };
        std::array<PathProgress, 2> path_progress_{};
        /// Action 取消请求（executor 线程写、控制线程消费，不直接碰 path_active）。
        std::array<std::atomic<bool>, 2> path_cancel_requested_{{false, false}};

        rclcpp_action::Server<PathAction>::SharedPtr path_action_server_;
        /// 10 Hz：把 path_progress_ 转成 feedback，并把终态写回 goal。
        rclcpp::TimerBase::SharedPtr path_feedback_timer_;

        /** 建轨迹下发 Action server（与话题同生命周期，在 enter() 里调）。 */
        void setupPathAction();
        rclcpp_action::GoalResponse handlePathGoal(
            const rclcpp_action::GoalUUID& uuid,
            std::shared_ptr<const PathAction::Goal> goal);
        rclcpp_action::CancelResponse handlePathCancel(
            const PathGoalHandle& goal_handle);
        void handlePathAccepted(const PathGoalHandle& goal_handle);
        /** 10 Hz 心跳：发 feedback，并检测 done / cancelled 收尾。 */
        void publishPathFeedback();

        rclcpp::Publisher<arms_ros2_control_msgs::msg::ComplianceForceStatus>::SharedPtr
            force_status_pub_;
        /// 路径自动预览（MoveC 圆弧按真实几何采样）；话题与 RViz 面板共用。
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr path_viz_pub_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_wrench_service_;
        rclcpp::Service<arms_ros2_control_msgs::srv::SetSurfaceTracking>::SharedPtr surface_tracking_service_;
        rclcpp::Service<arms_ros2_control_msgs::srv::SetTaskAxisFrame>::SharedPtr task_axis_frame_service_;
        /// 轨迹设置服务 + 轨迹下发 Action（与 /<arm>_compliance_path 同生命周期）。
        rclcpp::Service<arms_ros2_control_msgs::srv::SetCompliancePathSettings>::SharedPtr
            set_path_settings_service_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr force_setpoint_callback_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_dirty_callback_;
        std::atomic<bool> params_dirty_{true};
        std::chrono::steady_clock::time_point last_param_refresh_{};
        std::atomic_bool zero_cal_requested_{false};
        rclcpp::Time last_force_status_pub_{0, 0, RCL_ROS_TIME};

        std::mutex wrench_mutex_;
        /// pending_path 的交接锁（订阅线程 → 控制线程，只在换路径时持有）。
        std::mutex path_mutex_;
        /// path_settings_ 与跨线程路径规划配置（teleop_base_frame_ / path_vmax_）的互斥锁。
        mutable std::mutex path_config_mutex_;
        double path_vmax_cached_{0.15};
        std::string path_base_frame_cached_{"base_link"};
        /// 路径事件的读写锁（订阅线程写 / 控制线程读，20 Hz，临界区只拷两个字符串）。
        std::mutex path_event_mutex_;

        // ── 腰部柔顺通道状态 ──
        bool waist_enabled_{false};
        std::string waist_joint_{"body_joint4"};
        std::string waist_target_topic_{"/compliance_waist_target"};
        double waist_soft_limit_{1.047};  // rad, |q| 上限（≈60°）
        double waist_rate_{0.15};         // rad/s，关节指令速率上限
        double waist_gain_{0.5};          // 1/s，方位残差 → 角速率
        double waist_deadband_{0.005};    // rad
        // 宿主控制器的关节布局（见 setJointLayout）
        size_t arm_offset_{0};
        int waist_index_{-1};   // yaw（body_joint4），follow_target/manual 用
        // 全身模式：所有参与联合 QP 的腰关节（body_joint1..4），按 controller 顺序。
        std::vector<int> waist_indices_;
        bool waist_qp_requested_{false};   // 模式请求：qp_gated / qp_always
        bool waist_qp_active_{false};      // 本周期门控结果
        bool waist_qp_gate_cond_{false};   // 诊断：条件数触发
        bool waist_qp_gate_limit_{false};  // 诊断：关节限位触发
        bool waist_qp_gate_reach_{false};  // 诊断：伸展比触发
        // 腰部实测速度前馈（A2）：手臂按腰“实际”造成的末端速度补偿。
        // compliance_waist_ff_enable（默认 false）——试验开关，出问题能在线关掉。
        bool waist_ff_enabled_{false};
        bool waist_ff_valid_{false};                // 本周期的补偿量是否可用
        std::array<Eigen::Matrix<double, 6, 1>, 2> waist_ff_{};
        // 腰速指令平滑（插补）：联合 QP 解出的腰速先过一阶低通再下发，并把
        // **平滑后的值**当作已知量扣给手臂。腰和手臂刚体上并联到同一个末端
        // 自由度，两者带宽差一大截，不平滑时起步那 0.2~0.4 s 会因差速滞后
        // 在末端拉出 1~2 mm（实测 dz 与腰速 r≈-0.9、lag≈100 ms）。
        // tau<=0 时退回原行为（等于不过滤）。
        double waist_alloc_tau_{0.0};               // s，compliance_waist_alloc_tau
        Eigen::VectorXd waist_alloc_filt_;          // 平滑后的腰速指令
        bool waist_alloc_filt_valid_{false};
        // 实测腰速的一阶低通：驱动上报的速度是 int16（rpm），关节侧量化台阶
        // ≈0.0018 rad/s，直接拿去前馈会往手臂注入 ≈0.3 mm 的抖动。
        double waist_ff_tau_{0.03};                 // s，compliance_waist_ff_tau
        Eigen::VectorXd waist_ff_vel_filt_;
        // 速度接口的量纲：jx_hardware 上报的是**电机侧 rad/s**（raw_vel(rpm)
        // ×2π/60，但没除减速比），所以必须 ÷161 才是关节 rad/s。直接当关节
        // rad/s 用会让手臂被要求补 161 倍的腰速 → 指令指数发散（实测 5 cm
        // 测试中 Fz 0.5→49 N）。
        // 实测校验（5 cm 六轴 × 多段，∫q̇dt 对比 Δq）：等效减速比 150~162，
        // 均值 ≈157，与铭牌 161 差 2.5%（传动损失）。
        double waist_ff_vel_scale_{1.0 / 161.0};    // compliance_waist_ff_vel_scale
        // 前馈量的硬幅值上限 [m/s]。腰贡献的末端速度物理上远小于此值，
        // 超过说明量纲/标度错了，夹住比发散安全。
        double waist_ff_max_{0.03};                 // compliance_waist_ff_max
        double arm_min_limit_margin_{1e9}; // [rad] 两臂到限位的最小距离
        double arm_reach_ratio_{0.0};      // 肩-腕距离 / 最大伸展
        std::vector<std::string> controller_joint_names_;
        mutable std::mutex waist_mutex_;
        double waist_position_{0.0};      // 最近实测腰角 [rad]
        bool waist_position_valid_{false};
        double waist_target_{0.0};        // 外部目标 [rad]（manual 模式）
        bool waist_target_valid_{false};
        double waist_command_{0.0};       // 实际下发（已速率/限幅）[rad]
        bool waist_command_valid_{false};
        // ── 腰/臂策略分配 ──
        // "manual"：跟 /compliance_waist_target；"follow_target"：yaw 跟随目标方位；
        // "qp_gated"：按需把 body_joint1..4 放进联合 QP（cond>阈值或接近限位/伸展）；
        // "qp_always"：所有腰关节常驻联合 QP（旧 "qp" 的别名）；
        // "off"：腰关节全部保持当前指令，不参与任何主动运动。
        std::string waist_mode_{"manual"};
        // 联合 QP 参与的手："both" / "left" / "right"（compliance_joint_solve_arms）。
        // both：腰部 + 双臂任务行一次求解（默认）；
        // left/right：只把该侧手臂放进 QP，另一侧关节指令冻结（不进求解、也不下发），
        // 腰部只服务被选中的那只手。冻结的是关节——腰部运动仍会带着那条手臂平移。
        std::string joint_solve_arms_{"both"};
        bool jointSolveIncludesArm(bool is_left) const
        {
            return joint_solve_arms_ == "both" ||
                   joint_solve_arms_ == (is_left ? "left" : "right");
        }
        double waist_comfort_{0.35};      // rad，残差方位超过该值才动腰
        bool waist_follow_engaged_{false};
        // qp_gated / qp_always：腰部正则强度相对手臂的倍数。<1 → 更愿意用腰；>1 → 少用腰。
        double qp_waist_weight_{1.0};
        // body_joint1..3（三连杆升降/俯仰）的独立参数。
        double qp_waist_lift_weight_{5.0};       // 正则倍数；50 太保守（实测几乎不动）
        double waist_lift_rate_{0.04};           // rad/s，速度盒上限
        double waist_lift_limit_margin_{0.05};   // rad，URDF 限位内缩
        double waist_gate_joint_margin_{0.10};   // rad，手臂接近限位触发门控
        double waist_gate_reach_ratio_{0.90};    // 肩-腕伸展比触发门控
        double arm_max_reach_{0.602};            // m，肩到腕最大距离
        // 手臂病态程度（雅可比条件数 σmax/σmin）：超门槛时把介入门限收紧一半。
        double waist_cond_max_{12.0};     // <=0 关闭该触发条件
        double arm_cond_badness_{0.0};    // 当前两臂最大条件数
        int cond_update_counter_{0};      // 降频计数器（条件数 10 Hz 更新即可）
        // 方位残差一阶低通：不让目标抖动去激励本来就慢、延迟又大的腰部回路。
        double waist_filter_tau_{0.2};    // s，<=0 关闭
        double waist_azimuth_filt_{0.0};
        bool waist_azimuth_filt_valid_{false};
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr waist_target_sub_;
    };

    /**
     * @brief 把宿主控制器的自碰撞检测注入 COMPLIANCE（两个控制器共用）。
     *
     * MOVEJ 用的是同一个 FCL 结果；这里把同一份几何模型交给 COMPLIANCE，
     * 让它在逆解里用距离梯度做速度约束。CtrlComponent / WbcCtrlComponent 的
     * 相关接口一致，所以用模板，省掉两份 20 行的重复代码。
     */
    template <class CtrlComponent>
    inline void bindComplianceCollision(StateCompliance& state,
                                        const std::shared_ptr<CtrlComponent>& ctrl_comp,
                                        const std::vector<std::string>& joint_names)
    {
        if (!ctrl_comp || !ctrl_comp->interface_->isSelfCollisionEnabled()) return;
        auto geometry = ctrl_comp->interface_->getPinocchioGeometryInterface();
        if (!geometry) return;
        state.setCollisionModel(ctrl_comp->interface_->getPinocchioInterface().getModel(),
                                geometry->getGeometryModel(), joint_names,
                                ctrl_comp->interface_->getSelfCollisionMinimumDistance());
    }
} // namespace arms_controller_common
