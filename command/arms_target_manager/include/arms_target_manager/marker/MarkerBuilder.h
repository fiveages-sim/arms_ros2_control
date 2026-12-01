//
// MarkerBuilder.h - 把 spec + 位姿 + 模式 变成一条 InteractiveMarker 消息。
//
// 三条硬约束（改动前请先确认）：
//   ① header.stamp 必须留 0。非零时间戳会把位姿冻结在 RViz 的 Fixed Frame 里，
//      拖动一个 marker 会让另一个按 T(marker_frame → Fixed Frame) 跳变。
//   ② controls 绝不能为空。RViz 的交互 marker 客户端收到空 controls 会取消订阅
//      并清空更新队列，随后在 pushUpdates() 里访问空队列导致段错误。
//   ③ 不可交互时主体缩到不可见并全透明：它只作为位置提示，不参与拖拽。
//
// 注意：
//   本类不持有状态、不订阅、不发布；只做消息构造。
//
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
        /**
         * @brief 构造 builder
         * @param frame_id marker 所在坐标系（RViz 的 Fixed Frame 由它换算）
         */
        explicit MarkerBuilder(std::string frame_id);

        /**
         * @brief 生成一条交互 marker
         * @param id 目标 id，决定外形、颜色与手柄
         * @param pose 显示系下的位姿
         * @param mode 单次/连续，决定主体是方块还是球
         * @param interactive false 时缩到不可见并去掉拖拽手柄
         * @return 可直接插入 InteractiveMarkerServer；controls 恒不为空
         */
        visualization_msgs::msg::InteractiveMarker build(
            MarkerId id,
            const geometry_msgs::msg::Pose& pose,
            MarkerState mode,
            bool interactive) const;

    private:
        /** 主体形状：连续=球，单次=方块；不可交互时全透明。 */
        static visualization_msgs::msg::Marker bodyMarker(
            const MarkerSpec& spec, MarkerState mode, bool interactive);

        /** 头部朝向箭头。颜色恒为红：表示朝向，不随主体颜色变化。 */
        static visualization_msgs::msg::Marker arrowMarker(bool interactive);

        /** 追加 3 个平移轴 + 3 个旋转轴手柄。 */
        static void appendFull6Dof(visualization_msgs::msg::InteractiveMarker& marker);

        /** 追加平面手柄：x/y 平移 + 偏航旋转。 */
        static void appendPlanar(visualization_msgs::msg::InteractiveMarker& marker);

        static void applyColor(visualization_msgs::msg::Marker& marker, const char* color);

        std::string frame_id_;
    };

} // namespace arms_ros2_control::command
