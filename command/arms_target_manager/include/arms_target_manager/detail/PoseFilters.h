// 纯 C++ 位姿滤波与几何辅助（无 ROS 依赖）。
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace arms_ros2_control::command::detail
{
    /** 冻结追赶滤波器：连续 N 帧输入逐位相同后的解冻跳变按 N-1 帧摊平。 */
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

    /** ZYX 分解并置零 roll，仅保留 yaw 与 pitch。 */
    Eigen::Quaterniond dropRoll(const Eigen::Quaterniond& q);

    /** 固定轴 RPY（度）转旋转矩阵：R = Rz * Ry * Rx。 */
    Eigen::Matrix3d rpyDegToMatrix(const double rpy_deg[3]);

    /** 计算保持相对位姿的刚性跟随位姿：new_anchor * old_anchor^-1 * old_follower。 */
    Eigen::Isometry3d followRelative(const Eigen::Isometry3d& old_anchor,
                                     const Eigen::Isometry3d& old_follower,
                                     const Eigen::Isometry3d& new_anchor);

} // namespace arms_ros2_control::command::detail
