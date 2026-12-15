// VR 运行时基础设施：目标台账、坐标系基准重建、光学 R0 握手。
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_ros/buffer.hpp>

#include "arms_target_manager/detail/PoseFilters.h"
#include "arms_target_manager/vr/VrTypes.h"

namespace arms_ros2_control::command::vr
{
    /** 每臂最近下发目标台账与冻结追赶平滑。 */
    class TargetLedger
    {
    public:
        struct Snapshot
        {
            bool valid{false};
            Pose pose;
            std::chrono::steady_clock::time_point stamp{};
        };

        explicit TargetLedger(int stale_frozen_frames = 2);

        void record(Side side, const Pose& pose);

        /** 使缓存失效但保留位姿数值（用于解耦后重建右臂基准）。 */
        void forget(Side side);

        void reset(Side side);
        void resetAll();

        [[nodiscard]] Snapshot last(Side side) const;

        [[nodiscard]] Pose smooth(Side side, const Pose& target);

        void resetSmoothing(Side side);
        void resetSmoothing();

        void rearm(Side side, const Pose& anchor);

    private:
        struct Entry
        {
            explicit Entry(int min_frozen_frames)
                : catch_up(min_frozen_frames)
            {
            }

            bool valid{false};
            Pose pose;
            std::chrono::steady_clock::time_point stamp{};
            detail::StaleCatchUpFilter catch_up;
        };

        [[nodiscard]] Entry& entry(Side side) { return entries_[index(side)]; }
        [[nodiscard]] const Entry& entry(Side side) const { return entries_[index(side)]; }

        std::array<Entry, 2> entries_;
    };

    /** TF 坐标换算与跟随系机器人锚点管理。 */
    class Rebaser
    {
    public:
        struct Context
        {
            rclcpp::Node* node{nullptr};
            tf2_ros::Buffer* tf{nullptr};
            const std::string* ee_frame{nullptr};    ///< 控制器目标坐标系
            const bool* ee_ready{nullptr};
            const std::string* follow_frame{nullptr}; ///< VR 增量跟随坐标系
            std::array<ArmState, 2>* arms{nullptr};
            TargetLedger* ledger{nullptr};
        };

        explicit Rebaser(Context context);

        [[nodiscard]] bool transform(const char* tag,
                                     const Pose& input,
                                     const std::string& from,
                                     const std::string& to,
                                     Pose& output) const;

        bool anchor(Side arm, AnchorSource source);

        [[nodiscard]] bool anchorTarget(Side arm, Pose& output) const;

        [[nodiscard]] bool toControlFrame(const char* tag,
                                          const Pose& target_follow,
                                          Pose& output) const;

    private:
        [[nodiscard]] rclcpp::Node* node() const { return context_.node; }

        Context context_;
    };

    /** 光学 R0 合同帧握手协议客户端。 */
    class OpticalHandshake
    {
    public:
        static constexpr int32_t kCapsVersion = 1;
        // ready 仅在输入流动时更新，超时判定以合同截止时间（3 s）为准。
        static constexpr std::chrono::milliseconds kContractTimeout{3000};
        static constexpr std::chrono::milliseconds kAliveWindow{750};

        struct Client
        {
            std::function<void(ContractResult)> on_update_contract;
            std::function<void(Side arm, bool use_left_vr, ContractResult)> on_arm_contract;
            std::function<bool()> ocs2_active;
        };

        OpticalHandshake(rclcpp::Node* node, Client client);

        void start();

        [[nodiscard]] bool supported() const;
        [[nodiscard]] bool alive() const;
        [[nodiscard]] bool busy() const;

        void beginUpdateEnter();
        void cancelUpdateEnter();
        void beginArmResume(Side arm, bool use_left_vr);

        void cancel(const char* reason);

        void clearReady(bool use_left_vr);

        void refresh();

        void tick();

    private:
        void onCaps(const std_msgs::msg::Int32::SharedPtr& msg);
        void onReady(const std_msgs::msg::Int32::SharedPtr& msg);

        [[nodiscard]] int32_t desiredBits() const;
        void publishRequest(int32_t bits);
        [[nodiscard]] bool consumeReady(bool use_left_vr);
        void tryCompleteUpdate();
        void tryCompleteArms();
        void unlearn(const char* reason);

        rclcpp::Node* node_;
        Client client_;

        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr request_pub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr caps_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr ready_sub_;
        rclcpp::TimerBase::SharedPtr timer_;

        bool peer_supports_{false};
        bool caps_seen_{false};
        int32_t ready_bits_{0};
        int64_t ready_stamp_ns_{0};
        int32_t request_bits_{0};

        bool update_pending_{false};
        std::chrono::steady_clock::time_point update_since_{};

        std::array<bool, 2> arm_pending_{false, false};
        std::array<std::chrono::steady_clock::time_point, 2> arm_since_{};
        std::array<bool, 2> arm_use_left_vr_{false, false};

        bool warned_{false};
    };

} // namespace arms_ros2_control::command::vr
