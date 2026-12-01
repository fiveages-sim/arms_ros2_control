//
// VrTypes.h - VR 遥操作的词汇表与纯计算。
//
// 角色：定义 VR 侧全部值类型（位姿、摇杆偏移、模式规则、手柄/手臂状态）以及不依赖
//       任何 ROS 接口的纯函数（相对映射、摇杆累积、镜像翻转）。任何模块都可以包含
//       本文件而不引入 rclcpp / tf2 / 消息包依赖。
// 输入：无（纯值语义）。
// 输出：类型、常量表与 constexpr 模式规则。
// 注意：本文件禁止 include ROS 头。新增字段前先问“这是不是值语义”，不是就不要放这里；
//       需要节点、话题或 TF 的东西一律放到 Runtime / Session / Mapping 层。
//
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "arms_target_manager/core/Action.h"
#include "arms_target_manager/core/TeleopTypes.h"

namespace arms_ros2_control::command::vr
{
    using Side = arms_ros2_control::command::Side;

    /** 取反一侧。镜像映射、左右扳机互换都靠它，避免到处写三元表达式。 */
    constexpr Side opposite(Side side)
    {
        return side == Side::Left ? Side::Right : Side::Left;
    }

    /** 数组下标：0=左，1=右。 */
    constexpr size_t index(Side side)
    {
        return side == Side::Left ? 0u : 1u;
    }

    constexpr Side sideAt(size_t i)
    {
        return i == 0u ? Side::Left : Side::Right;
    }

    // =========================================================================
    // 1. 基础值类型
    // =========================================================================

    /** 镜像处理方案。切换方案会让相对基准失效，必须回到存储态重新进入。 */
    enum class MirrorProfile : uint8_t
    {
        A = 0, ///< 前后翻转，姿态翻转 x/z
        B = 1, ///< 前后左右翻转，姿态翻转 x/y
    };

    /** 主控制器拓扑：分体双臂 / 全身。由 controller_manager 的实际激活列表决定。 */
    enum class Topology : uint8_t
    {
        Unknown = 0,
        SplitBody,
        FullBody,
    };

    /** 摇杆平面。XY 平面控制平移，Z/Yaw 平面控制高度与偏航。 */
    enum class StickPlane : uint8_t
    {
        Xy = 0,
        ZYaw = 1,
    };

    /** 位姿（位置 + 单位化姿态）。所有 VR 侧计算都用它，避免裸 Eigen 对到处传。 */
    struct Pose
    {
        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};

        [[nodiscard]] bool finite() const
        {
            return position.allFinite() && orientation.coeffs().allFinite() &&
                   orientation.norm() > 1e-9;
        }

        [[nodiscard]] Pose normalized() const
        {
            Pose out;
            out.position = position;
            out.orientation = orientation.normalized();
            return out;
        }

        static Pose identity()
        {
            return Pose{};
        }
    };

    /** 摇杆累积偏移：平移与偏航分开存，清零时机由调用方决定。 */
    struct StickOffset
    {
        Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
        double yaw{0.0};

        void clear()
        {
            translation.setZero();
            yaw = 0.0;
        }

        [[nodiscard]] bool isZero() const
        {
            return translation.isZero(0.0) && yaw == 0.0;
        }
    };

    /**
     * 全身骨架绝对位姿映射的可调参数。
     *
     * 只在全身遥操作 + 「全部跟踪」同时开启时生效；普通模式的存储/更新、摇杆微调、
     * 镜像等行为完全不受影响。底盘跟随由 OCS2 负责，本节点不做速度外环。
     */
    struct AbsoluteTeleopOptions
    {
        /// 双臂末端数据源：hand / wrist
        std::string ee_source{"hand"};

        /// 「数据源坐标系 → 机器人目标坐标系」的固定旋转偏置（在手部体坐标系里右乘）。
        /// 固定轴 RPY，单位度，R = Rz(yaw)·Ry(pitch)·Rx(roll)。
        std::vector<double> hand_to_ee_rpy_deg_left{-90.0, 0.0, 0.0};
        std::vector<double> hand_to_ee_rpy_deg_right{90.0, 0.0, 0.0};
        std::vector<double> body_src_to_ee_rpy_deg{0.0, 0.0, 0.0};
        std::vector<double> head_src_to_ee_rpy_deg{0.0, 0.0, 0.0};

        /// 骨架分段尺度：在人体根坐标系里对段向量缩放，只改位置不改姿态。
        double body_length_scale{1.0};
        double shoulder_width_scale{1.0};
        double arm_length_scale{1.0};

        /// 「人体关键点 → 机器人关键点」的固定平移偏置 [x, y, z]，单位米。
        std::vector<double> human_to_robot_offset_xyz{0.0, 0.0, 0.0};

        /// 绝对目标的一阶低通系数（0 = 不滤波，越大越跟随）。
        double filter_alpha{0.3};
        /// 开始跟踪后等待骨架稳定的时长 [s]。
        double capture_settle_sec{0.2};
        /// 骨架单关节看门狗 [s]；超时只冻结对应任务，不影响其它通道。
        double skeleton_timeout_sec{0.2};
        /// 胸部位置沿脊柱轴的锚点比例：0 = spine3，1 = pelvis。
        double body_anchor_lambda{1.0};
        /// 骨架几何一致性容差（臂长相对偏离）。
        double geometry_tolerance{0.2};

        /// 接管渐入：只在开启跟踪与数据恢复的过渡段限速。
        bool pose_ramp_enable{true};
        double pose_ramp_max_linear_velocity{0.15};
        double pose_ramp_max_angular_velocity{0.4};
        double pose_ramp_min_duration_sec{0.2};
        double pose_ramp_max_duration_sec{3.0};
        double pose_ramp_resume_gap_sec{0.3};
    };

    // =========================================================================
    // 2. 手柄侧 / 手臂侧状态
    // =========================================================================

    /**
     * 一只手柄的状态。
     *
     * 只放“这只手柄自己的数据”：当前位姿、暂停瞬间的冻结位姿、进入更新时的基准位姿。
     * 与“驱动哪条机器人手臂”无关——那个关系由镜像开关在读取时决定。
     */
    struct HandleState
    {
        Pose pose;        ///< 当前位姿（位置已乘过缩放系数）
        Pose paused_pose; ///< 暂停瞬间冻结的位姿
        Pose origin;      ///< 进入更新模式时的手柄基准位姿
        Eigen::Vector2d stick{Eigen::Vector2d::Zero()}; ///< 归一化轴值（可能被抑制清零）
        bool seen{false}; ///< 是否收到过有效帧

        /** 当前应作为映射输入的位姿：暂停时用冻结值。 */
        [[nodiscard]] const Pose& inputPose(bool paused) const
        {
            return paused ? paused_pose : pose;
        }
    };

    /**
     * 一条机器人手臂的状态。
     *
     * 只放“这条手臂自己的数据”：锚点、暂停相位、摇杆累积与实测位姿。
     */
    struct ArmState
    {
        /**
         * 机器人锚点，表达在跟随系（`vr_follow_frame`，通常是机器人底座）中。
         *
         * 不在控制器系里锁存，是为了让“目标相对底盘保持”：底盘移动时锚点跟着
         * 一起走，重新换算到控制器系后目标仍然贴在机器人上，而不是留在世界系
         * 的旧位置把手臂拉过去。
         */
        Pose origin;
        bool origin_valid{false};                          ///< 锚点是否已建立
        bool paused{false};                                ///< VR 暂停相位
        StickOffset stick;                                 ///< 摇杆累积（属于目标臂）
        bool stick_z_yaw{false};                           ///< 摇杆平面
        Pose measured;                                     ///< 实测末端位姿（控制器系）
        bool has_measured{false};                          ///< 是否收到过有效实测

        void clearStick() { stick.clear(); }

        void clearPause()
        {
            paused = false;
        }
    };

    // =========================================================================
    // 3. 模式规则
    // =========================================================================

    /** 工作模式。决定 `allows(action)` 的答案，也是 HUD 与日志的唯一口径。 */
    enum class ModeId : uint8_t
    {
        Idle = 0,       ///< VR 未使能
        NormalStorage,  ///< 普通模式 / 存储
        NormalUpdate,   ///< 普通模式 / 更新
        WholeBodyIdle,  ///< 全身模式 / 未开跟踪
        WholeBodyTrack, ///< 全身模式 / 全部跟踪
        Count,
    };

    /** 动作集合。动作数量小于 64，用一个 64 位掩码即可在编译期组合。 */
    class ActionSet
    {
    public:
        constexpr ActionSet() = default;

        constexpr explicit ActionSet(Action action)
            : bits_(uint64_t{1} << static_cast<uint64_t>(action))
        {
        }

        constexpr ActionSet operator|(ActionSet other) const
        {
            return ActionSet(bits_ | other.bits_);
        }
        constexpr ActionSet operator&(ActionSet other) const
        {
            return ActionSet(bits_ & other.bits_);
        }
        constexpr ActionSet& operator|=(ActionSet other)
        {
            bits_ |= other.bits_;
            return *this;
        }
        [[nodiscard]] constexpr bool has(Action action) const
        {
            return (bits_ & (uint64_t{1} << static_cast<uint64_t>(action))) != 0;
        }

    private:
        constexpr explicit ActionSet(uint64_t bits)
            : bits_(bits)
        {
        }
        uint64_t bits_{0};
    };

    inline constexpr ActionSet operator|(Action action, Action other)
    {
        return ActionSet(action) | ActionSet(other);
    }
    inline constexpr ActionSet operator|(ActionSet set, Action action)
    {
        return set | ActionSet(action);
    }

    struct ModeRule
    {
        ModeId id;
        std::string_view name;
        ActionSet allowed;
    };

    /** 两种模式共用的系统级动作。底盘遥控故意不在这里：全身模式只允许「锁定/追踪」。 */
    inline constexpr ActionSet kCommonActions =
        Action::FsmNext | Action::FsmBack |
        Action::HandSwitchLeft | Action::HandSwitchRight |
        Action::HandModeToggleLeft | Action::HandModeToggleRight |
        Action::WholeBodyToggle;

    /** 普通模式独有：更新/存储、镜像、身体模式、WBC 组合键、底盘遥控。 */
    inline constexpr ActionSet kNormalActions =
        kCommonActions |
        Action::UpdateToggle | Action::ArmToggleLeft | Action::ArmToggleRight |
        Action::MirrorToggle | Action::MirrorProfileToggle | Action::YbSemanticsToggle |
        Action::BodyVertical | Action::BodyLocked | Action::BodyTracking | Action::BodyCustom |
        Action::BimanualToggle | Action::BaseToggle | Action::HomeJointToggle |
        Action::ChassisToggle;

    /** 全身模式：全部跟踪、底盘锁定/追踪，以及左 Y / 右 B 的 WBC 单臂开关。 */
    inline constexpr ActionSet kWholeBodyActions =
        kCommonActions | Action::AbsoluteTrackingToggle | Action::BaseToggle |
        Action::ArmToggleLeft | Action::ArmToggleRight;

    inline constexpr std::array<ModeRule, static_cast<size_t>(ModeId::Count)> kModeRules{{
        {ModeId::Idle, "未使能", ActionSet{}},
        {ModeId::NormalStorage, "普通/存储", kNormalActions},
        {ModeId::NormalUpdate, "普通/更新", kNormalActions},
        {ModeId::WholeBodyIdle, "全身/未开跟踪", kWholeBodyActions},
        {ModeId::WholeBodyTrack, "全身/全部跟踪", kWholeBodyActions},
    }};

    [[nodiscard]] inline const ModeRule& modeRule(ModeId id)
    {
        const size_t i = static_cast<size_t>(id);
        return kModeRules[i < kModeRules.size() ? i : 0u];
    }

    [[nodiscard]] inline const char* modeName(ModeId id)
    {
        return modeRule(id).name.data();
    }

    // =========================================================================
    // 4. HUD 快照
    // =========================================================================

    /** 与 ROS 无关的模式快照；由各模块填报，最后由 Reporter 转成话题消息。 */
    struct ModeSnapshot
    {
        bool enabled{false};
        bool update_mode{false};
        bool chassis_mode{false};
        bool yb_pause_semantics{false};
        bool left_arm_paused{false};
        bool right_arm_paused{false};
        StickPlane left_stick_plane{StickPlane::Xy};
        StickPlane right_stick_plane{StickPlane::Xy};
        StickPlane body_stick_plane{StickPlane::Xy};
        StickPlane body_right_stick_plane{StickPlane::Xy};
        bool left_gripper_percent{true};
        bool right_gripper_percent{true};
        bool mirror{false};
        uint8_t mirror_profile{0};
        Topology topology{Topology::Unknown};
    };

    // =========================================================================
    // 5. 纯计算
    // =========================================================================

    namespace math
    {
        /**
         * @brief 在 VR 位姿上叠加摇杆累积偏移与偏航
         *
         * 偏移是在「进入更新时的手柄朝向」局部系里累积的，先旋到世界系再相加。
         *
         * @param pose 当前（或暂停冻结的）手柄位姿
         * @param origin_orientation 进入更新时的手柄朝向
         * @param offset 目标臂的摇杆累积
         * @return 叠加后的位姿
         */
        [[nodiscard]] Pose applyStickOffset(const Pose& pose,
                                            const Eigen::Quaterniond& origin_orientation,
                                            const StickOffset& offset);

        /**
         * @brief 把一帧摇杆轴值累积到偏移里
         *
         * @param axes 数据来源侧的轴值（原始 VR 符号）
         * @param z_yaw true = Y→Z、X→Yaw；false = Y→X、X→Y
         * @param linear_scale 平移比例 [m/step]
         * @param angular_scale 旋转比例 [rad/step]
         * @param offset 原地累积
         */
        void accumulateStick(const Eigen::Vector2d& axes,
                             bool z_yaw,
                             double linear_scale,
                             double angular_scale,
                             StickOffset& offset);

        /**
         * @brief 按 VR 相对增量计算机器人目标
         *
         * 位置增量先在 VR 基准姿态的局部系里表达，镜像时按方案翻转；姿态增量同样按
         * 方案翻转，最后叠加到机器人锚点上。
         *
         * @param current 当前 VR 位姿
         * @param vr_origin 进入更新时的 VR 基准位姿
         * @param robot_origin 机器人锚点
         * @param mirror 是否镜像
         * @param profile 镜像方案
         * @return 机器人目标位姿
         */
        [[nodiscard]] Pose relativeTarget(const Pose& current,
                                          const Pose& vr_origin,
                                          const Pose& robot_origin,
                                          bool mirror,
                                          MirrorProfile profile);

        /** 四元数对应旋转的偏航角（只取 Z 轴分量）。 */
        [[nodiscard]] double yawOf(const Eigen::Quaterniond& q);
    } // namespace math

    // =========================================================================
    // 6. 相位/触发枚举
    // =========================================================================

    /** 机器人锚点的取值来源。 */
    enum class AnchorSource : uint8_t
    {
        LastCommand,  ///< 本节点最后一次真正下发的目标（保持输出连续）
        MeasuredPose, ///< 机器人实测末端（开启跟踪时用，避免从旧目标飞过来）
    };

    /** 进入更新模式的触发来源。三个入口共用同一段状态迁移。 */
    enum class UpdateTrigger : uint8_t
    {
        UserToggle,       ///< 右摇杆短按（事件 4）
        OpticalHandshake, ///< 光学 R0 合同帧到达
        Restore,          ///< 系统事件（离开 OCS2 后恢复等）
    };

    /** 回到存储态时要连带清理的范围。 */
    enum class ResetScope : uint8_t
    {
        LatchOnly, ///< 只切锁存并取消光学握手
        ArmState,  ///< 另外清空摇杆累积与暂停位姿
    };

    /** 手臂事件的触发来源。三条恢复路径共用同一段状态迁移。 */
    enum class ArmEvent : uint8_t
    {
        PauseToggle,     ///< 左 Y / 右 B（Y/B = VR 暂停语义）
        WbcReEnable,     ///< 控制器把该臂从禁用切回使能
        WholeBodyReEnable, ///< 全身模式下控制器把该臂切回使能
    };

    /** 光学合同帧的结果。 */
    enum class ContractResult : uint8_t
    {
        Snapped,       ///< 收到 R=I 合同帧，基准姿态取单位旋转
        TopicFallback, ///< 超时，退回主话题四元数（腕部姿态可能有偏置）
    };

    /** WBC 可翻转的开关。底盘是三态，单独处理。 */
    enum class WbcTarget : uint8_t
    {
        None = 0,
        Base,
        Bimanual,
        LeftArm,
        RightArm,
        HomeJoint,
    };

    /** 把 WbcTarget 转成手臂侧（非手臂目标返回 false）。 */
    constexpr bool isArmTarget(WbcTarget target, Side& out)
    {
        if (target == WbcTarget::LeftArm)
        {
            out = Side::Left;
            return true;
        }
        if (target == WbcTarget::RightArm)
        {
            out = Side::Right;
            return true;
        }
        return false;
    }

} // namespace arms_ros2_control::command::vr
