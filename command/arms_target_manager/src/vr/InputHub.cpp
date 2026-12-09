//
// InputHub 实现：骨架关节与人体基坐标系的落库与新鲜度判定。
//
// 关键点：
//   * set 系列函数会重新盖时间戳，并顺便把“数值是否有限”写成 valid；
//   * 新鲜度判定只有一处（freshAt），调用方按单个关节或 footprint 查询。
//
// 注意：
//   本文件不打印日志；用户可读的提示由调用方拼装。
//
#include "arms_target_manager/vr/InputHub.h"

#include <algorithm>

namespace arms_ros2_control::command
{
    /**
     * @brief 判断一个位姿采样是否既有效又未超时
     * @param sample 待检查的采样
     * @return true 表示可以直接用于计算
     */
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

    /**
     * @brief 上报一个骨架关节
     *
     * 时间戳由本函数盖章（不用消息里的时间），因此新鲜度反映的是“多久没收到”，
     * 同时把数值是否有限写成 valid。
     */
    void InputHub::setJoint(Joint joint, const PoseSample& pose)
    {
        auto& slot = joints_[static_cast<size_t>(joint)];
        slot = pose;
        slot.stamp = std::chrono::steady_clock::now();
        slot.valid = pose.position.allFinite() &&
            pose.orientation.coeffs().allFinite();
    }

    /** @brief 上报人体基坐标系（footprint）位姿 */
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
