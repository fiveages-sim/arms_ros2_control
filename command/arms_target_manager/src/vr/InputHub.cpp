#include "arms_target_manager/vr/InputHub.h"

#include <algorithm>

namespace arms_ros2_control::command
{
    bool InputHub::freshAt(const PoseSample& sample) const
    {
        if (sample.stamp.time_since_epoch().count() == 0)
        {
            return false;
        }
        const double age =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - sample.stamp).count();
        return age <= std::max(0.0, timeout_sec_) && sample.usable();
    }

    // 使用本地接收时间盖章，确保超时反映实际话题停流时长。
    void InputHub::setJoint(Joint joint, const PoseSample& pose)
    {
        auto& slot = joints_[static_cast<size_t>(joint)];
        slot = pose;
        slot.stamp = std::chrono::steady_clock::now();
        slot.valid = pose.position.allFinite() &&
            pose.orientation.coeffs().allFinite();
    }

    void InputHub::setFootprint(const PoseSample& pose)
    {
        footprint_ = pose;
        footprint_.stamp = std::chrono::steady_clock::now();
        footprint_.valid = pose.position.allFinite();
    }

    const PoseSample& InputHub::joint(Joint joint) const
    {
        return joints_[static_cast<size_t>(joint)];
    }

} // namespace arms_ros2_control::command
