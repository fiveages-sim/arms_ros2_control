// VR 骨架关节与人体 footprint 缓存及新鲜度判定（以接收时刻计时）。
#pragma once

#include <array>
#include <chrono>
#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace arms_ros2_control::command
{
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

    struct PoseSample
    {
        Eigen::Vector3d position{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
        bool valid{false};
        std::chrono::steady_clock::time_point stamp{};

        [[nodiscard]] bool usable() const
        {
            return valid && position.allFinite() && orientation.coeffs().allFinite();
        }
    };

    class InputHub
    {
    public:
        explicit InputHub(double timeout_sec = 0.2)
            : timeout_sec_(timeout_sec)
        {
        }

        void setTimeout(double seconds) { timeout_sec_ = seconds; }

        void setJoint(Joint joint, const PoseSample& pose);
        void setFootprint(const PoseSample& pose);

        [[nodiscard]] const PoseSample& joint(Joint joint) const;
        [[nodiscard]] const PoseSample& footprint() const { return footprint_; }

        [[nodiscard]] bool jointFresh(Joint joint) const
        {
            return freshAt(joints_[static_cast<size_t>(joint)]);
        }

        [[nodiscard]] bool footprintFresh() const { return freshAt(footprint_); }

    private:
        [[nodiscard]] bool freshAt(const PoseSample& sample) const;

        double timeout_sec_{0.2};
        std::array<PoseSample, static_cast<size_t>(Joint::Count)> joints_;
        PoseSample footprint_;
    };

} // namespace arms_ros2_control::command
