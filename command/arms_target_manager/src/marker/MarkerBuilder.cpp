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
        bool interactive,
        bool allow_base_lateral) const
    {
        const MarkerSpec& spec = markerSpec(id);

        visualization_msgs::msg::InteractiveMarker marker;
        marker.header.frame_id = frame_id_;
        // stamp 保持 0，使 RViz 每帧按最新 TF 换算到 Fixed Frame。
        marker.header.stamp = builtin_interfaces::msg::Time();
        marker.name = spec.name;
        marker.description = spec.description;
        marker.pose = pose;
        marker.scale = interactive ? spec.interactive_scale : kHiddenScale;

        // 始终追加主体 control，保证 controls 非空（RViz 客户端要求）。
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
                appendPlanar(marker, allow_base_lateral);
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

    // MOVE_AXIS / ROTATE_AXIS 沿 control 局部 x 轴；通过绕 z/y 旋转 90° 映射到 y/z 轴。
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

    // 底盘平面手柄（allow_lateral 为真时含 x/y 平移 + 偏航旋转，否则仅 x 平移 + 偏航）。
    void MarkerBuilder::appendPlanar(
        visualization_msgs::msg::InteractiveMarker& marker,
        bool allow_lateral)
    {
        struct Axis
        {
            double x, y, z; // 四元数的 xyz（w 恒为 1）
            const char* name;
            std::uint8_t mode;
            bool lateral;
        };
        const Axis axes[] = {
            {1.0, 0.0, 0.0, "move_x", Control::MOVE_AXIS, false},
            {0.0, 0.0, 1.0, "move_y", Control::MOVE_AXIS, true},
            {0.0, 1.0, 0.0, "rotate_z", Control::ROTATE_AXIS, false},
        };

        for (const Axis& axis : axes)
        {
            if (axis.lateral && !allow_lateral)
            {
                continue;
            }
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
            // 未知颜色默认使用灰色，在深色背景中仍可见。
            marker.color.r = 0.5f;
            marker.color.g = 0.5f;
            marker.color.b = 0.5f;
        }
    }

} // namespace arms_ros2_control::command
