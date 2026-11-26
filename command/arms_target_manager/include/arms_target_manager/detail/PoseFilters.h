//
// 与 ROS 无关的纯计算：冻结追赶、低通、姿态分解、RPY 转旋转矩阵、相对位姿跟随。
//
// 作用：
//   StaleCatchUpFilter —— 上游冻结后恢复时的位移分帧摊平；
//   dropRoll           —— 去掉姿态的横滚分量；
//   rpyDegToMatrix     —— 固定轴 RPY（度）转旋转矩阵；
//   followRelative     —— 保持两点相对位姿的刚性跟随（双臂耦合拖动）。
//
// 为什么单独放 detail：
//   这些是纯数学，可以脱离节点写单测；一旦引入 ROS 依赖就测不了了。
//
// 注意：
//   本目录下的代码不得 include rclcpp 或访问任何节点状态。
//
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace arms_ros2_control::command::detail
{
    /**
     * 上游 XR 数据在链路没更新时会重复发送同一帧，恢复后一帧补齐整段位移。
     * 这里检测“逐位相同”的冻结，并把解冻时的缺口按冻结帧数摊到随后若干帧，
     * 正常运动逐位不受影响。
     */
    class StaleCatchUpFilter
    {
    public:
        struct State
        {
            bool has_previous_input{false};
            Eigen::Vector3d previous_input_position{Eigen::Vector3d::Zero()};
            Eigen::Quaterniond previous_input_orientation{Eigen::Quaterniond::Identity()};
            int frozen_frames{0};
            Eigen::Vector3d output_position{Eigen::Vector3d::Zero()};
            Eigen::Quaterniond output_orientation{Eigen::Quaterniond::Identity()};
            Eigen::Vector3d residual_position{Eigen::Vector3d::Zero()};
            Eigen::Quaterniond residual_orientation{Eigen::Quaterniond::Identity()};
            int remaining_frames{0};
        };

        explicit StaleCatchUpFilter(int min_frozen_frames = 2)
            : min_frozen_frames_(min_frozen_frames)
        {
        }

        /** 原地平滑。返回 true 表示本帧处于摊平过程中。 */
        bool apply(Eigen::Vector3d& position, Eigen::Quaterniond& orientation);

        void reset() { state_ = State{}; }

        [[nodiscard]] int frozenFrames() const { return state_.frozen_frames; }

    private:
        State state_;
        int min_frozen_frames_{2};
    };

    /** ZYX 分解后丢弃 roll，用于只有 yaw/pitch 自由度的任务。 */
    Eigen::Quaterniond dropRoll(const Eigen::Quaterniond& q);

    /** 固定轴 RPY（度）转旋转矩阵，与 URDF 的 rpy 约定一致。 */
    Eigen::Matrix3d rpyDegToMatrix(const double rpy_deg[3]);

    /**
     * @brief 保持两点相对位姿的刚性跟随
     *
     * 双臂耦合拖动：把 anchor 从 old_anchor 拖到 new_anchor 时，follower 应保持
     * 与 anchor 的相对位姿不变，即
     *   new_follower = new_anchor ⊗ old_anchor⁻¹ ⊗ old_follower
     *
     * @param old_anchor 拖动前的 anchor 位姿
     * @param old_follower 拖动前的 follower 位姿
     * @param new_anchor 拖动后的 anchor 位姿
     * @return 保持相对位姿不变的 follower 新位姿
     */
    Eigen::Isometry3d followRelative(const Eigen::Isometry3d& old_anchor,
                                     const Eigen::Isometry3d& old_follower,
                                     const Eigen::Isometry3d& new_anchor);

} // namespace arms_ros2_control::command::detail
