#include <ocs2_controller_common/rt/AsyncTelemetryPublisher.h>

#include <chrono>
#include <cstring>
#include <exception>
#include <thread>

#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <rclcpp/logging.hpp>
#include <sched.h>

namespace ocs2::controller_common {

AsyncTelemetryPublisher::~AsyncTelemetryPublisher() {
    stop();
}

bool AsyncTelemetryPublisher::start(Ocs2PinocchioVisualizer& visualizer,
                                    const ObservationPublisher::SharedPtr& publisher,
                                    const SystemObservation& initial_observation,
                                    const rclcpp::Logger& logger) {
    if (running_.load(std::memory_order_relaxed)) return true;

    poses_.reset();
    observations_.reset({initial_observation, 0});
    observation_generation_.store(0, std::memory_order_relaxed);
    visualizer_ = &visualizer;
    publisher_ = publisher;
    logger_ = logger;

    pthread_attr_t attrs;
    int error = pthread_attr_init(&attrs);
    if (error == 0) {
        // Activation may run on the controller manager's SCHED_FIFO thread.
        // Start the publisher with explicit normal scheduling.
        error = pthread_attr_setinheritsched(&attrs, PTHREAD_EXPLICIT_SCHED);
        if (error == 0) error = pthread_attr_setschedpolicy(&attrs, SCHED_OTHER);
        if (error == 0) {
            const sched_param priority{};
            error = pthread_attr_setschedparam(&attrs, &priority);
        }
        if (error == 0) {
            running_.store(true, std::memory_order_release);
            error = pthread_create(&worker_, &attrs, [](void* arg) -> void* {
                static_cast<AsyncTelemetryPublisher*>(arg)->run();
                return nullptr;
            }, this);
        }
        pthread_attr_destroy(&attrs);
    }
    if (error != 0) {
        running_.store(false, std::memory_order_release);
        publisher_.reset();
        visualizer_ = nullptr;
        RCLCPP_ERROR(logger_, "Could not start OCS2 telemetry publisher: %s", std::strerror(error));
        return false;
    }
    return true;
}

void AsyncTelemetryPublisher::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) return;
    pthread_join(worker_, nullptr);
    publisher_.reset();
    visualizer_ = nullptr;
}

void AsyncTelemetryPublisher::queuePoses(
    const rclcpp::Time& time, const Ocs2PinocchioVisualizer::EndEffectorPoses& poses) {
    if (!running_.load(std::memory_order_acquire)) return;
    auto& sample = poses_.writeSlot();
    sample.time = time;
    // All four pose vectors have size seven in both the input and the slots.
    sample.poses = poses;
    poses_.commit();
}

void AsyncTelemetryPublisher::queueObservation(const SystemObservation& observation) {
    if (!running_.load(std::memory_order_acquire)) return;
    auto& sample = observations_.writeSlot();
    if (sample.observation.state.size() != observation.state.size() ||
        sample.observation.input.size() != observation.input.size()) return;
    sample.observation = observation;
    sample.generation = observation_generation_.load(std::memory_order_relaxed);
    observations_.commit();
}

void AsyncTelemetryPublisher::discardObservation() {
    observation_generation_.fetch_add(1, std::memory_order_release);
}

void AsyncTelemetryPublisher::run() {
    while (running_.load(std::memory_order_acquire)) {
        try {
            if (const auto* sample = poses_.take()) {
                visualizer_->publishEndEffectorPoses(sample->time, sample->poses);
            }
            if (!running_.load(std::memory_order_acquire)) break;
            if (const auto* sample = observations_.take();
                sample && sample->generation == observation_generation_.load(std::memory_order_acquire)) {
                publisher_->publish(ros_msg_conversions::createObservationMsg(sample->observation));
            }
        } catch (const std::exception& error) {
            RCLCPP_WARN(logger_, "OCS2 telemetry publish failed: %s", error.what());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

} // namespace ocs2::controller_common
