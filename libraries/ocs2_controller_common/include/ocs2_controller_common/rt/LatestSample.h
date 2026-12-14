#pragma once

#include <array>
#include <atomic>

namespace ocs2::controller_common {

/// Latest-frame exchange for one producer and one consumer.
/// Reset only while both sides are stopped. A taken slot is valid until the
/// consumer takes another frame or the buffer is reset.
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

} // namespace ocs2::controller_common
