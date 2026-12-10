#pragma once

#include <atomic>

#include <ocs2_controller_common/rt/LatestSample.h>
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
    struct PoseSample {
        rclcpp::Time time{0, 0, RCL_ROS_TIME};
        Ocs2PinocchioVisualizer::EndEffectorPoses poses;
    };

    struct ObservationSample {
        SystemObservation observation;
        unsigned generation{0};
    };

    void updateObservationPublishing(bool enabled);
    void run();

    LatestSample<PoseSample> poses_;
    LatestSample<ObservationSample> observations_;
    // The low bit enables publication; the upper bits invalidate pending samples on toggles and OCS2 exit.
    static constexpr unsigned kObservationEnabled = 1;
    static constexpr unsigned kObservationGenerationStep = 2;
    std::atomic<unsigned> observation_generation_{0};
    std::atomic<bool> running_{false};
    pthread_t worker_{};
    Ocs2PinocchioVisualizer* visualizer_{nullptr};
    ObservationPublisher::SharedPtr publisher_;
    rclcpp::Logger logger_{rclcpp::get_logger("ocs2_telemetry")};
};

} // namespace ocs2::controller_common
