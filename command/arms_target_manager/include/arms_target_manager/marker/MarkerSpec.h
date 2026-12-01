//
// MarkerSpec.h - 五个可交互目标的差异表。
//
// 为什么是数据表而不是类层次：
//   五个 marker 的差异全是数据（名字、描述、颜色、外形、手柄、初始位姿、TF 来源、
//   额外开关），没有一处行为差异。旧实现为此写了 1 个基类 + 4 个子类，其中 2 个
//   子类还各自复制了一份 TF 换算。表驱动之后，新增目标只是多一行。
//
// 注意：
//   本文件只放常量与查表，不含 ROS 调用，也不做任何显示决策。
//   显示决策（哪个该显示、能不能拖）由 MarkerScene::Snapshot 提供。
//
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace arms_ros2_control::command
{
    /** 发布模式：连续用球表示会持续下发，单次用方块表示需要手动发送。 */
    enum class MarkerState
    {
        SingleShot,
        Continuous
    };

    /** 五个可交互目标。取值即数组下标，新增目标只加一行 spec。 */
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

    /**
     * 交互形态：决定主体外形、主体 control 的交互模式与拖拽手柄。
     *
     * 三者是绑定的，所以合成一个枚举而不是三个独立开关——拆开之后可以写出
     * "箭头主体 + 平面手柄" 这种没有意义的组合。
     */
    enum class MarkerKind : std::uint8_t
    {
        ArmLike,  ///< 方块/球主体可直接拖动 + 6 自由度手柄（手臂、胸部）
        HeadLike, ///< 箭头 + 中心球主体只弹菜单 + 6 自由度手柄
        BaseLike, ///< 方块/球主体只弹菜单 + 平面手柄（x/y 平移 + 偏航）
    };

    /** 一条 marker 的全部差异。 */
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
        bool always_live;                       ///< 始终可拖动，且始终用实测位姿驱动显示
    };

    /**
     * 五个 marker 的差异表。字段顺序：
     *   name, description, color, kind, interactive_scale, default_position,
     *   tf_link_param, tf_link_default, enable_param, refresh_on_show, always_live
     *
     * `always_live` 的由来：手臂与头部在「允许自动更新」的状态下会缩到不可见并
     * 全透明，只剩位置提示；胸部和底盘是遥操作的主目标，任何状态下都保持可拖动，
     * 并且一直用实测位姿刷新显示。这是既有行为，改动会直接影响调试手感。
     */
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
        {"base_target", "Base Target", "yellow", MarkerKind::BaseLike, 0.25,
         {0.0, 0.0, 0.0}, "base_link_name", "base_footprint", nullptr, false, true},
    }};

    /** 取一条 spec。越界返回第一条，避免调用方到处判空。 */
    inline constexpr const MarkerSpec& markerSpec(MarkerId id)
    {
        const std::size_t index = markerIndex(id);
        return index < kMarkerCount ? kMarkerSpecs[index] : kMarkerSpecs[0];
    }

    /** marker 名（日志与反馈分发用）。 */
    inline constexpr const char* markerName(MarkerId id)
    {
        return markerSpec(id).name;
    }

    /** 按名字反查 id；找不到返回 MarkerId::Count。 */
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
