// VR 按键编号与动作（Action）绑定表及 FSM 命令规划。
#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

#include "arms_target_manager/core/TeleopTypes.h"

namespace arms_ros2_control::command
{
    enum class Action : uint16_t
    {
        None = 0,
        // 状态机
        FsmNext,
        FsmBack,
        // 手臂更新
        UpdateToggle,
        ArmToggleLeft,
        ArmToggleRight,
        MirrorToggle,
        MirrorProfileToggle,
        YbSemanticsToggle,
        // 全身
        WholeBodyToggle,
        AbsoluteTrackingToggle,
        // 握持与夹爪
        HandSwitchLeft,
        HandSwitchRight,
        HandModeToggleLeft,
        HandModeToggleRight,
        // 身体模式
        BodyVertical,
        BodyLocked,
        BodyTracking,
        BodyCustom,
        // WBC 开关
        BimanualToggle,
        BaseToggle,
        HomeJointToggle,
        // 底盘
        ChassisToggle,
        Count,
    };

    enum class Modifier : uint16_t
    {
        None = 0,
        LeftGrip = 1u << 0,
        RightGrip = 1u << 1,
        LeftTrigger = 1u << 2,
        RightTrigger = 1u << 3,
    };

    using ModifierMask = uint16_t;

    constexpr ModifierMask operator|(Modifier a, Modifier b)
    {
        return static_cast<ModifierMask>(a) | static_cast<ModifierMask>(b);
    }

    struct BindingRule
    {
        int32_t code;
        ModifierMask require;
        ModifierMask forbid;
        Action action;
    };

    /** 默认按键编号到 Action 的绑定表。 */
    inline constexpr BindingRule kDefaultBindings[] = {
        {3, 0, 0, Action::ArmToggleLeft},
        {6, 0, 0, Action::ArmToggleRight},
        {4, 0, 0, Action::UpdateToggle},          // 普通模式；全身模式另解（见 ModeSpec）
        {7, 0, 0, Action::MirrorToggle},
        {9, 0, 0, Action::HandSwitchLeft},
        {10, 0, 0, Action::HandSwitchRight},
        {11, 0, 0, Action::FsmNext},
        {12, 0, 0, Action::FsmBack},
        {13, 0, 0, Action::HandModeToggleLeft},
        {14, 0, 0, Action::HandModeToggleRight},
        // 15 与 16 均触发 Y/B 语义切换。
        {15, 0, 0, Action::YbSemanticsToggle},
        {16, 0, 0, Action::YbSemanticsToggle},
        {20, 0, 0, Action::ChassisToggle},
        {21, 0, 0, Action::BodyVertical},
        {22, 0, 0, Action::BodyLocked},
        {23, 0, 0, Action::BodyTracking},
        {24, 0, 0, Action::BodyCustom},
        {25, 0, 0, Action::BimanualToggle},
        {26, 0, 0, Action::BaseToggle},
        {28, 0, 0, Action::HomeJointToggle},
        {29, 0, 0, Action::MirrorProfileToggle},
        {30, 0, 0, Action::WholeBodyToggle},
    };

    enum class FsmIntent : uint8_t
    {
        Next, ///< HOME -> HOLD -> OCS2
        Back, ///< OCS2/MOVEJ/COMPLIANCE -> HOLD -> HOME（HOME 下切换预设姿态）
    };

    /** 按当前 FSM 状态与意图映射出 fsm_command 命令号（100 表示切换预设姿态）。 */
    inline std::optional<int32_t> planFsmCommand(FsmState current, FsmIntent intent)
    {
        switch (intent)
        {
            case FsmIntent::Next:
                if (current == FsmState::Home)
                {
                    return 2;
                }
                if (current == FsmState::Hold)
                {
                    return 3;
                }
                return std::nullopt;

            case FsmIntent::Back:
                if (current == FsmState::Ocs2 || current == FsmState::MoveJ ||
                    current == FsmState::Compliance)
                {
                    return 2;
                }
                if (current == FsmState::Hold)
                {
                    return 1;
                }
                return 100;
        }
        return std::nullopt;
    }

    inline Action decodeAction(int32_t code, ModifierMask held = 0)
    {
        for (const auto& rule : kDefaultBindings)
        {
            if (rule.code != code)
            {
                continue;
            }
            if ((held & rule.require) != rule.require)
            {
                continue;
            }
            if ((held & rule.forbid) != 0)
            {
                continue;
            }
            return rule.action;
        }
        return Action::None;
    }

    inline const char* actionName(Action action)
    {
        switch (action)
        {
            case Action::None:
                return "none";
            case Action::FsmNext:
                return "FSM 前进";
            case Action::FsmBack:
                return "FSM 后退";
            case Action::UpdateToggle:
                return "更新/存储切换";
            case Action::ArmToggleLeft:
                return "左臂暂停/恢复";
            case Action::ArmToggleRight:
                return "右臂暂停/恢复";
            case Action::MirrorToggle:
                return "镜像开关";
            case Action::MirrorProfileToggle:
                return "镜像方案切换";
            case Action::YbSemanticsToggle:
                return "Y/B 语义切换";
            case Action::WholeBodyToggle:
                return "全身模式开关";
            case Action::AbsoluteTrackingToggle:
                return "全部跟踪开关";
            case Action::HandSwitchLeft:
                return "左手开关";
            case Action::HandSwitchRight:
                return "右手开关";
            case Action::HandModeToggleLeft:
                return "左手模式切换";
            case Action::HandModeToggleRight:
                return "右手模式切换";
            case Action::BodyVertical:
                return "身体竖直";
            case Action::BodyLocked:
                return "身体锁定";
            case Action::BodyTracking:
                return "身体跟随";
            case Action::BodyCustom:
                return "身体自定义";
            case Action::BimanualToggle:
                return "双臂耦合开关";
            case Action::BaseToggle:
                return "底盘解锁/锁定";
            case Action::HomeJointToggle:
                return "参考关节开关";
            case Action::ChassisToggle:
                return "底盘遥控开关";
            case Action::Count:
                break;
        }
        return "unknown";
    }

} // namespace arms_ros2_control::command
