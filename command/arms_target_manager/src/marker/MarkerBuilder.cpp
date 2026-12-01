//
// MarkerBuilder 实现：只生成 marker 消息，不含状态与发布逻辑。
//
// 关键点：
//   * header.stamp 故意留 0（见头文件约束①）；
//   * 无论是否可交互，主体 control 一定存在，controls 不会为空（约束②）；
//   * 三种交互形态（ArmLike / HeadLike / BaseLike）的差异只在这里出现，
//     MarkerScene 不按 marker 写分支。
//
#include "arms_target_manager/marker/MarkerBuilder.h"

#include <array>
#include <cstdint>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <utility>

namespace arms_ros2_control::command
{
    namespace
    {
        /** 不可交互时的缩放：小到看不见，但仍是一条合法 marker。 */
        constexpr double kHiddenScale = 0.001;
        /** 主体尺寸（方块与球共用）。 */
        constexpr double kBodySize = 0.1;
        constexpr double kArrowLength = 0.15;
        constexpr double kArrowWidth = 0.03;
        /** 正常不透明度。 */
        constexpr float kBodyAlpha = 0.7f;

        using Control = visualization_msgs::msg::InteractiveMarkerControl;
        using Marker = visualization_msgs::msg::Marker;
    } // namespace

    MarkerBuilder::MarkerBuilder(std::string frame_id)
        : frame_id_(std::move(frame_id))
    {
    }

    visualization_msgs::msg::InteractiveMarker MarkerBuilder::build(
        MarkerId id,
        const geometry_msgs::msg::Pose& pose,
        MarkerState mode,
        bool interactive) const
    {
        const MarkerSpec& spec = markerSpec(id);

        visualization_msgs::msg::InteractiveMarker marker;
        marker.header.frame_id = frame_id_;
        // stamp=0：让 RViz 每帧重新换算到 Fixed Frame（见头文件约束①）。
        marker.header.stamp = builtin_interfaces::msg::Time();
        marker.name = spec.name;
        marker.description = spec.description;
        marker.pose = pose;
        marker.scale = interactive ? spec.interactive_scale : kHiddenScale;

        // 主体 control：一定会 push_back，保证 controls 非空（见头文件约束②）。
        Control body;
        body.always_visible = true;

        switch (spec.kind)
        {
            case MarkerKind::HeadLike:
                // 箭头表示朝向，中心球/方块表示模式。
                body.markers.push_back(arrowMarker(interactive));
                body.markers.push_back(bodyMarker(spec, mode, interactive));
                body.interaction_mode = interactive ? Control::MENU : Control::NONE;
                break;

            case MarkerKind::BaseLike:
                // 底盘只有平面位姿：拖动交给平面手柄，主体只负责弹菜单。
                body.markers.push_back(bodyMarker(spec, mode, interactive));
                body.interaction_mode = interactive ? Control::MENU : Control::NONE;
                break;

            case MarkerKind::ArmLike:
            default:
                // 手臂/胸部：主体本身可直接拖动，与手柄等效，操作更顺手。
                body.markers.push_back(bodyMarker(spec, mode, interactive));
                body.interaction_mode = interactive ? Control::MOVE_ROTATE_3D
                                                    : Control::NONE;
                break;
        }
        marker.controls.push_back(body);

        if (interactive)
        {
            if (spec.kind == MarkerKind::BaseLike)
            {
                appendPlanar(marker);
            }
            else
            {
                appendFull6Dof(marker);
            }
        }
        return marker;
    }

    visualization_msgs::msg::Marker MarkerBuilder::bodyMarker(
        const MarkerSpec& spec, MarkerState mode, bool interactive)
    {
        Marker marker;
        marker.type = (mode == MarkerState::Continuous) ? Marker::SPHERE : Marker::CUBE;
        marker.scale.x = kBodySize;
        marker.scale.y = kBodySize;
        marker.scale.z = kBodySize;
        applyColor(marker, spec.color);
        if (!interactive)
        {
            marker.color.a = 0.0f;
        }
        return marker;
    }

    visualization_msgs::msg::Marker MarkerBuilder::arrowMarker(bool interactive)
    {
        Marker marker;
        marker.type = Marker::ARROW;
        marker.scale.x = kArrowLength;
        marker.scale.y = kArrowWidth;
        marker.scale.z = kArrowWidth;
        applyColor(marker, "red");
        if (!interactive)
        {
            marker.color.a = 0.0f;
        }
        return marker;
    }

    /**
     * @brief 追加六个拖拽手柄
     *
     * MOVE_AXIS / ROTATE_AXIS 沿 control 的局部 x 轴，因此：
     *   绕 z 旋转 90° 把 x 轴映射到 y；绕 y 旋转 90° 把 x 轴映射到 z。
     */
    void MarkerBuilder::appendFull6Dof(
        visualization_msgs::msg::InteractiveMarker& marker)
    {
        const std::array<std::array<double, 4>, 3> axes{{
            {1.0, 1.0, 0.0, 0.0}, // x
            {1.0, 0.0, 0.0, 1.0}, // y
            {1.0, 0.0, 1.0, 0.0}, // z
        }};
        const char* const names[3][2] = {
            {"rotate_x", "move_x"},
            {"rotate_y", "move_y"},
            {"rotate_z", "move_z"},
        };

        for (std::size_t i = 0; i < axes.size(); ++i)
        {
            Control control;
            control.orientation.w = axes[i][0];
            control.orientation.x = axes[i][1];
            control.orientation.y = axes[i][2];
            control.orientation.z = axes[i][3];

            control.name = names[i][0];
            control.interaction_mode = Control::ROTATE_AXIS;
            marker.controls.push_back(control);

            control.name = names[i][1];
            control.interaction_mode = Control::MOVE_AXIS;
            marker.controls.push_back(control);
        }
    }

    /**
     * @brief 追加平面手柄
     *
     * 底盘只有平面位姿，z 平移与横滚/俯仰没有对应的求解目标，
     * 因此不提供这些手柄，避免用户拖出一个不会生效的方向。
     */
    void MarkerBuilder::appendPlanar(
        visualization_msgs::msg::InteractiveMarker& marker)
    {
        struct Axis
        {
            double x, y, z; // 四元数的 xyz（w 恒为 1）
            const char* name;
            std::uint8_t mode;
        };
        const Axis axes[] = {
            {1.0, 0.0, 0.0, "move_x", Control::MOVE_AXIS},
            {0.0, 0.0, 1.0, "move_y", Control::MOVE_AXIS},
            {0.0, 1.0, 0.0, "rotate_z", Control::ROTATE_AXIS},
        };

        for (const Axis& axis : axes)
        {
            Control control;
            control.orientation.w = 1.0;
            control.orientation.x = axis.x;
            control.orientation.y = axis.y;
            control.orientation.z = axis.z;
            control.name = axis.name;
            control.interaction_mode = axis.mode;
            marker.controls.push_back(control);
        }
    }

    void MarkerBuilder::applyColor(
        visualization_msgs::msg::Marker& marker, const char* color)
    {
        marker.color.a = kBodyAlpha;
        if (color == nullptr)
        {
            color = "grey";
        }

        const std::string name(color);
        if (name == "blue")
        {
            marker.color.r = 0.0f;
            marker.color.g = 0.0f;
            marker.color.b = 1.0f;
        }
        else if (name == "red")
        {
            marker.color.r = 1.0f;
            marker.color.g = 0.0f;
            marker.color.b = 0.0f;
        }
        else if (name == "green")
        {
            marker.color.r = 0.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
        }
        else if (name == "yellow")
        {
            marker.color.r = 1.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
        }
        else
        {
            // 未知颜色退化为灰色，避免默认黑（在深色背景上看不见）。
            marker.color.r = 0.5f;
            marker.color.g = 0.5f;
            marker.color.b = 0.5f;
        }
    }

} // namespace arms_ros2_control::command
