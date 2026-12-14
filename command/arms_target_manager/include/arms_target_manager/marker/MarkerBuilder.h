// InteractiveMarker 消息构造器。
#pragma once

#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>

#include "arms_target_manager/marker/MarkerSpec.h"

namespace arms_ros2_control::command
{
    class MarkerBuilder
    {
    public:
        explicit MarkerBuilder(std::string frame_id);

        /** 生成 InteractiveMarker 消息（header.stamp 保持 0，controls 非空）。 */
        visualization_msgs::msg::InteractiveMarker build(
            MarkerId id,
            const geometry_msgs::msg::Pose& pose,
            MarkerState mode,
            bool interactive,
            bool allow_base_lateral = true) const;

    private:
        /** 主体形状：连续=球，单次=方块；不可交互时全透明。 */
        static visualization_msgs::msg::Marker bodyMarker(
            const MarkerSpec& spec, MarkerState mode, bool interactive);

        /** 头部朝向箭头。颜色恒为红：表示朝向，不随主体颜色变化。 */
        static visualization_msgs::msg::Marker arrowMarker(bool interactive);

        /** 追加 3 个平移轴 + 3 个旋转轴手柄。 */
        static void appendFull6Dof(visualization_msgs::msg::InteractiveMarker& marker);

        /** 追加平面手柄：allow_lateral 为真时含 x/y 平移 + 偏航旋转，否则仅 x 平移 + 偏航。 */
        static void appendPlanar(visualization_msgs::msg::InteractiveMarker& marker,
                                 bool allow_lateral);

        static void applyColor(visualization_msgs::msg::Marker& marker, const char* color);

        std::string frame_id_;
    };

} // namespace arms_ros2_control::command
