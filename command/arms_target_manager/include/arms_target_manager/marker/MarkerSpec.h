// 可交互 marker 规格描述表（纯 C++ 常量，无 ROS 调用）。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace arms_ros2_control::command
{
    /** 发布模式：连续用球体表示，单次用方块表示。 */
    enum class MarkerState
    {
        SingleShot,
        Continuous
    };

    enum class MarkerId : std::uint8_t
    {
        ArmLeft = 0,
        ArmRight,
        Head,
        Body,
        Base,
        Count
    };

    inline constexpr std::size_t kMarkerCount = static_cast<std::size_t>(MarkerId::Count);

    inline constexpr std::size_t markerIndex(MarkerId id)
    {
        return static_cast<std::size_t>(id);
    }

    /** 交互形态：决定主体外形、主体交互模式与拖拽手柄。 */
    enum class MarkerKind : std::uint8_t
    {
        ArmLike,  ///< 方块/球主体可直接拖动 + 6 自由度手柄（手臂、胸部）
        HeadLike, ///< 箭头 + 中心球主体只弹菜单 + 6 自由度手柄
        BaseLike, ///< 方块/球主体只弹菜单 + 平面手柄（x/y 平移 + 偏航）
    };

    struct MarkerSpec
    {
        const char* name;                       ///< 交互 marker 名（反馈回调靠它区分）
        const char* description;                ///< RViz 面板上的描述
        const char* color;                      ///< 主体颜色名
        MarkerKind kind;                        ///< 外形与手柄
        double interactive_scale;               ///< 可拖动时的整体缩放
        std::array<double, 3> default_position; ///< 收到实测位姿前的显示位置
        const char* tf_link_param;              ///< 非空：首次显示时按该参数里的 link 名用 TF 定位
        const char* tf_link_default;            ///< tf_link_param 的默认值
        const char* enable_param;               ///< 非空：该 bool 参数为 false 时整个 marker 不显示
        bool refresh_on_show;                   ///< 首次显示时跳到最近一帧实测位姿
        bool always_live;                       ///< 不受 disable_auto_update_states 限制，显示时始终可拖动
    };

    /** 五个可交互目标的静态规格表。 */
    inline constexpr std::array<MarkerSpec, kMarkerCount> kMarkerSpecs{{
        {"left_arm_target", "Left Arm Target", "blue", MarkerKind::ArmLike, 0.2,
         {0.0, 0.5, 1.0}, nullptr, nullptr, nullptr, true, false},
        {"right_arm_target", "Right Arm Target", "red", MarkerKind::ArmLike, 0.2,
         {0.0, -0.5, 1.0}, nullptr, nullptr, nullptr, true, false},
        {"head_target", "Head Target", "red", MarkerKind::HeadLike, 0.25,
         {1.0, 0.0, 1.5}, "head_link_name", "head_link2",
         "enable_wbc_head_tracking_marker", false, false},
        {"body_target", "Body Target", "green", MarkerKind::ArmLike, 0.2,
         {0.0, 0.0, 0.9}, nullptr, nullptr, nullptr, false, true},
        {"base_target", "Base Target", "yellow", MarkerKind::BaseLike, 0.75,
         {0.0, 0.0, 0.0}, "base_link_name", "base_footprint", nullptr, false, true},
    }};

    inline constexpr const MarkerSpec& markerSpec(MarkerId id)
    {
        const std::size_t index = markerIndex(id);
        return index < kMarkerCount ? kMarkerSpecs[index] : kMarkerSpecs[0];
    }

    inline constexpr const char* markerName(MarkerId id)
    {
        return markerSpec(id).name;
    }

    inline MarkerId markerIdFromName(const std::string& name)
    {
        for (std::size_t i = 0; i < kMarkerCount; ++i)
        {
            if (name == kMarkerSpecs[i].name)
            {
                return static_cast<MarkerId>(i);
            }
        }
        return MarkerId::Count;
    }

} // namespace arms_ros2_control::command
