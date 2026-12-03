#pragma once

#include <array>
#include <atomic>

#include <ocs2_controller_common/visualization/Ocs2PinocchioVisualizer.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_msgs/msg/mpc_observation.hpp>
#include <pthread.h>
#include <rclcpp/logger.hpp>
#include <rclcpp/publisher.hpp>

namespace ocs2::controller_common {

/// Transfers telemetry from one controller update thread to a non-RT worker.
class AsyncTelemetryPublisher {
public:
    using ObservationPublisher = rclcpp::Publisher<ocs2_msgs::msg::MpcObservation>;

    ~AsyncTelemetryPublisher();
    bool start(Ocs2PinocchioVisualizer& visualizer,
               const ObservationPublisher::SharedPtr& publisher,
               const SystemObservation& initial_observation,
               const rclcpp::Logger& logger);
    void stop();

    void queuePoses(const rclcpp::Time& time, const Ocs2PinocchioVisualizer::EndEffectorPoses& poses);
    void queueObservation(const SystemObservation& observation);
    void discardObservation();

private:
    template <typename Sample>
    class LatestSample {
    public:
        void reset(const Sample& initial = {}) {
            slots_.fill(initial);
            producer_ = 2;
            consumer_ = 0;
            middle_.store(1, std::memory_order_relaxed);
        }

        Sample& writeSlot() { return slots_[producer_]; }

        void commit() {
            producer_ = middle_.exchange(producer_ | kNew, std::memory_order_acq_rel) & kIndex;
        }

        const Sample* take() {
            if (!(middle_.load(std::memory_order_acquire) & kNew)) return nullptr;
            consumer_ = middle_.exchange(consumer_, std::memory_order_acq_rel) & kIndex;
            return &slots_[consumer_];
        }

    private:
        static_assert(std::atomic<unsigned>::is_always_lock_free);
        static constexpr unsigned kNew = 4;
        static constexpr unsigned kIndex = kNew - 1;
        // Producer, consumer and middle each own a different slot. Unread
        // samples may be replaced, but the producer never overwrites the
        // consumer's slot, even while a ROS publish is blocked.
        std::array<Sample, 3> slots_{};
        std::atomic<unsigned> middle_{1};
        unsigned producer_{2};
        unsigned consumer_{0};
    };

    struct PoseSample {
        rclcpp::Time time{0, 0, RCL_ROS_TIME};
        Ocs2PinocchioVisualizer::EndEffectorPoses poses;
    };

    struct ObservationSample {
        SystemObservation observation;
        unsigned generation{0};
    };

    void run();

    LatestSample<PoseSample> poses_;
    LatestSample<ObservationSample> observations_;
    std::atomic<unsigned> observation_generation_{0};
    std::atomic<bool> running_{false};
    pthread_t worker_{};
    Ocs2PinocchioVisualizer* visualizer_{nullptr};
    ObservationPublisher::SharedPtr publisher_;
    rclcpp::Logger logger_{rclcpp::get_logger("ocs2_telemetry")};
};

} // namespace ocs2::controller_common
