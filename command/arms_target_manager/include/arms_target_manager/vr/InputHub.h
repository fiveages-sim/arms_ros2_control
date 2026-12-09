//
// InputHub - VR 骨架输入的缓存与新鲜度判定。
//
// 作用：
//   全身遥操作只读两类设备数据：
//     * 骨架关节（骨盆 / 脊柱 / 头 / 双肩 / 双手）——绝对位姿映射的输入；
//     * 人体基坐标系 footprint——把人体位姿搬到机器人底座系的基准。
//   本类把这两类数据落库，并回答两个问题：某个关节现在能用吗（jointFresh）、
//   这次操作需要的数据齐了吗（missingSkeleton 由调用方用 jointFresh 拼装）。
//
// 为什么只存这些：
//   手柄位姿、头显位姿、摇杆、扳机都是"来一帧就用一帧"，由 vr::DeviceInput
//   的回调直接分发，没有人回头读它们；早先把它们也存进来，等于写了一半
//   永远没人读的状态。这里只保留真正被回读的两类数据。
//
// 注意：
//   时间戳由 set 系列函数盖章（不用消息自带的时间），
//   因此"新鲜"反映的是"多久没收到"，而不是设备自己认为过了多久。
//
#pragma once

#include <array>
#include <chrono>
#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace arms_ros2_control::command
{
    /** 骨架关节。新增关节在这里加一项即可。 */
    enum class Joint : uint8_t
    {
        Pelvis = 0,
        Spine3,
        Head,
        ShoulderLeft,
        ShoulderRight,
        HandLeft,
        HandRight,
        Count,
    };

    /** 单次位姿采样：位置 + 姿态 + 有效性 + 时间戳。 */
    struct PoseSample
    {
        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
        bool valid{false};
        std::chrono::steady_clock::time_point stamp{};

        /** 数值可用：标记为有效且所有分量都是有限值。 */
        [[nodiscard]] bool usable() const
        {
            return valid && position.allFinite() && orientation.coeffs().allFinite();
        }
    };

    class InputHub
    {
    public:
        /**
         * @brief 构造输入缓存
         * @param timeout_sec 数据新鲜度阈值 [s]，超过即视为过期
         */
        explicit InputHub(double timeout_sec = 0.2)
            : timeout_sec_(timeout_sec)
        {
        }

        void setTimeout(double seconds) { timeout_sec_ = seconds; }

        // ---- 上报 ----
        void setJoint(Joint joint, const PoseSample& pose);
        void setFootprint(const PoseSample& pose);

        // ---- 读取 ----
        [[nodiscard]] const PoseSample& joint(Joint joint) const;
        [[nodiscard]] const PoseSample& footprint() const { return footprint_; }

        /** 某个骨架关节当前是否既有效又未超时。 */
        [[nodiscard]] bool jointFresh(Joint joint) const
        {
            return freshAt(joints_[static_cast<size_t>(joint)]);
        }

        /** 人体基坐标系当前是否既有效又未超时。 */
        [[nodiscard]] bool footprintFresh() const { return freshAt(footprint_); }

    private:
        [[nodiscard]] bool freshAt(const PoseSample& sample) const;

        double timeout_sec_{0.2};
        std::array<PoseSample, static_cast<size_t>(Joint::Count)> joints_;
        PoseSample footprint_;
    };

} // namespace arms_ros2_control::command
