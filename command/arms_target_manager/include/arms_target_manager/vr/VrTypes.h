// VR 遥操作的值类型、模式规则表与纯计算（无 ROS 依赖）。
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "arms_target_manager/vr/Action.h"
#include "arms_target_manager/core/TeleopTypes.h"

namespace arms_ros2_control::command::vr
{
    using Side = arms_ros2_control::command::Side;

    constexpr Side opposite(Side side)
    {
        return side == Side::Left ? Side::Right : Side::Left;
    }

    /** 数组下标：0=Left, 1=Right。 */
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

    /** 镜像方案（切换时触发返回存储态）。 */
    enum class MirrorProfile : uint8_t
    {
        A = 0, ///< 前后翻转，姿态翻转 x/z
        B = 1, ///< 前后左右翻转，姿态翻转 x/y
    };

    enum class Topology : uint8_t
    {
        Unknown = 0,
        SplitBody,
        FullBody,
    };

    enum class StickPlane : uint8_t
    {
        Xy = 0,
        ZYaw = 1,
    };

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

    /** 全身骨架绝对位姿映射参数。 */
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

    struct HandleState
    {
        Pose pose;        ///< 当前位姿（位置已应用 pose_scale）
        Pose paused_pose; ///< 暂停冻结位姿
        Pose origin;      ///< 进入更新时的手柄基准位姿
        Eigen::Vector2d stick{Eigen::Vector2d::Zero()};
        bool seen{false};

        [[nodiscard]] const Pose& inputPose(bool paused) const
        {
            return paused ? paused_pose : pose;
        }
    };

    struct ArmState
    {
        /** 机器人锚点，表达在跟随系 vr_follow_frame 下以随底盘移动保持相对位置。 */
        Pose origin;
        bool origin_valid{false};
        bool paused{false};
        StickOffset stick;
        bool stick_z_yaw{false};
        Pose measured; ///< 控制器坐标系下的实测末端位姿
        bool has_measured{false};

        void clearStick() { stick.clear(); }

        void clearPause()
        {
            paused = false;
        }
    };

    // =========================================================================
    // 3. 模式规则
    // =========================================================================

    enum class ModeId : uint8_t
    {
        Idle = 0,       ///< VR 未使能
        NormalStorage,  ///< 普通模式 / 存储
        NormalUpdate,   ///< 普通模式 / 更新
        WholeBodyIdle,  ///< 全身模式 / 未开跟踪
        WholeBodyTrack, ///< 全身模式 / 全部跟踪
        Count,
    };

    /** 基于 64 位掩码的编译期动作集合。 */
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

    inline constexpr ActionSet kCommonActions =
        Action::FsmNext | Action::FsmBack |
        Action::HandSwitchLeft | Action::HandSwitchRight |
        Action::HandModeToggleLeft | Action::HandModeToggleRight |
        Action::WholeBodyToggle;

    inline constexpr ActionSet kNormalActions =
        kCommonActions |
        Action::UpdateToggle | Action::ArmToggleLeft | Action::ArmToggleRight |
        Action::MirrorToggle | Action::MirrorProfileToggle | Action::YbSemanticsToggle |
        Action::BodyVertical | Action::BodyLocked | Action::BodyTracking | Action::BodyCustom |
        Action::BimanualToggle | Action::BaseToggle | Action::HomeJointToggle |
        Action::ChassisToggle;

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
        /** 将进入更新时手柄局部系下的摇杆偏移旋到世界系并叠加到位姿上。 */
        [[nodiscard]] Pose applyStickOffset(const Pose& pose,
                                            const Eigen::Quaterniond& origin_orientation,
                                            const StickOffset& offset);

        /** 按平面模式（z_yaw: Y->Z/X->Yaw，否则 Y->X/X->Y）累积摇杆偏移（单位 m/step, rad/step）。 */
        void accumulateStick(const Eigen::Vector2d& axes,
                             bool z_yaw,
                             double linear_scale,
                             double angular_scale,
                             StickOffset& offset);

        /** 按手柄相对增量与镜像方案计算机器人末端目标位姿。 */
        [[nodiscard]] Pose relativeTarget(const Pose& current,
                                          const Pose& vr_origin,
                                          const Pose& robot_origin,
                                          bool mirror,
                                          MirrorProfile profile);

        [[nodiscard]] double yawOf(const Eigen::Quaterniond& q);
    } // namespace math

    // =========================================================================
    // 6. 相位/触发枚举
    // =========================================================================

    enum class AnchorSource : uint8_t
    {
        LastCommand,
        MeasuredPose,
    };

    enum class UpdateTrigger : uint8_t
    {
        UserToggle,
        OpticalHandshake,
        Restore,
    };

    enum class ResetScope : uint8_t
    {
        LatchOnly,
        ArmState,
    };

    enum class ArmEvent : uint8_t
    {
        PauseToggle,
        WbcReEnable,
        WholeBodyReEnable,
    };

    enum class ContractResult : uint8_t
    {
        Snapped,
        TopicFallback,
    };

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
