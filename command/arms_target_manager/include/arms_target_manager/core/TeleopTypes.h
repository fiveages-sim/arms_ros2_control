// 遥操作目标链路的公共基础类型（纯 C++，无 ROS 逻辑）。
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>

namespace arms_ros2_control::command
{
    /** 控制器 FSM 状态（与 fsm_state 话题数值对应）。 */
    enum class FsmState : int32_t
    {
        Reset = 0,
        Home = 1,
        Hold = 2,
        Ocs2 = 3,
        MoveJ = 4,
        Compliance = 5,
    };

    /** 状态枚举转英文名。 */
    inline const char* fsmStateName(FsmState state) noexcept
    {
        switch (state)
        {
            case FsmState::Reset:
                return "RESET";
            case FsmState::Home:
                return "HOME";
            case FsmState::Hold:
                return "HOLD";
            case FsmState::Ocs2:
                return "OCS2";
            case FsmState::MoveJ:
                return "MOVEJ";
            case FsmState::Compliance:
                return "COMPLIANCE";
        }
        return "UNKNOWN";
    }

    enum class Side : uint8_t
    {
        Left = 0,
        Right = 1,
    };

    /** 可下发目标的通道，同一时刻最多由一个输入源持有。 */
    enum class Channel : uint8_t
    {
        ArmLeft = 0,
        ArmRight = 1,
        Head = 2,
        Body = 3,
        Base = 4,
        Count = 5,
    };

    enum class SourceId : uint8_t
    {
        None = 0,
        Vr = 1,            // VR 手柄 / 全身骨架
        Rviz = 2,          // RViz 里拖动 marker 或菜单发送
        ControlInput = 3,  // 摇杆 / 键盘的 control_input 速度流
    };

    /** 绝对目标抢占优先级（高优先级可抢占低优先级，同级先占先得）。 */
    enum class Priority : uint8_t
    {
        Normal = 20,
        High = 30,   // 手动拖动（Rviz）
    };

    /** 目标提交参数（frame 留空表示控制坐标系；lease 期满自动释放）。 */
    struct Intent
    {
        Channel channel{Channel::ArmLeft};
        SourceId source{SourceId::None};
        Priority priority{Priority::Normal};

        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
        std::string frame;

        std::chrono::milliseconds lease{0};
        /** false 表示仅更新显示与内部记录，不发布话题。 */
        bool publish{true};
    };

    /** 提交结果码（业务判断依据 code，reason 仅用于日志）。 */
    enum class VerdictCode : uint8_t
    {
        Ok = 0,
        Preview,          ///< 只记录了预览目标，没有发布
        NoSource,         ///< 提交方没有声明来源
        Blocked,          ///< 该来源对这条通道被屏蔽
        Busy,             ///< 同级来源正持有控制权
        LowerPriority,    ///< 被更高优先级（自动源）占用
        ManualOverride,   ///< 被手动拖动（High 优先级）占用
        NoTransform,      ///< 源系到控制系的换算失败
        InvalidPose,      ///< 位姿含非有限值
        NoPublisher,      ///< 通道未绑定发布器
        PublishFailed,    ///< 发布器拒绝本次发送
        NoManager,        ///< 目标管理器缺失
        NoRouter,         ///< 目标汇聚器缺失
    };

    struct Verdict
    {
        bool accepted{false};
        VerdictCode code{VerdictCode::Ok};
        const char* reason{"ok"};

        explicit operator bool() const { return accepted; }
    };

    /** 是否因通道被其他来源占用而被拒（区别于格式或配置错误）。 */
    [[nodiscard]] inline bool isContentionVerdict(VerdictCode code)
    {
        return code == VerdictCode::Blocked ||
               code == VerdictCode::Busy ||
               code == VerdictCode::LowerPriority ||
               code == VerdictCode::ManualOverride;
    }



} // namespace arms_ros2_control::command
