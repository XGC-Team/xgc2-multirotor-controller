#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/common/time.h"

namespace px4_multirotor_controller {

class MpcTrajectoryBuffer {
   public:
    static constexpr size_t kMaxPending = 8;

    MpcTrajectoryState& active() {
        return active_;
    }
    const MpcTrajectoryState& active() const {
        return active_;
    }

    uint64_t activeRevision() const { return active_revision_; }

    bool hasPending() const {
        return pending_count_ > 0;
    }
    size_t pendingCount() const {
        return pending_count_;
    }
    // Earliest-due pending stage (queue front).
    const MpcTrajectoryState& pending() const {
        return pending_count_ > 0 ? pending_queue_[pending_head_] : empty_pending_;
    }
    // Most-recently-queued pending stage (queue back).
    const MpcTrajectoryState& latestPending() const {
        return pending_count_ > 0
                   ? pending_queue_[(pending_head_ + pending_count_ - 1) % kMaxPending]
                   : empty_pending_;
    }

    // Legacy single-slot replacement (receipt-origin last-receipt-wins semantics).
    void cachePending(const MpcTrajectoryState& trajectory) {
        clearPending();
        pending_queue_[0] = trajectory;
        pending_queue_[0].is_valid = true;
        pending_queue_[0].new_data_received = false;
        pending_head_ = 0;
        pending_count_ = 1;
    }

    // Bounded chronological queue insertion for effective-time future stages.
    // Overwrites/prunes any queued entries superseded by an equal or earlier effective
    // timestamp, and preserves the earliest kMaxPending contiguous segments when full.
    bool enqueuePending(const MpcTrajectoryState& trajectory) {
        MpcTrajectoryState entry = trajectory;
        entry.is_valid = true;
        entry.new_data_received = false;
        while (pending_count_ > 0) {
            const auto& tail = latestPending();
            const bool superseded_header = entry.planning_time <= tail.planning_time;
            const bool superseded_steady =
                entry.steady_stage_start_s.has_value() && tail.steady_stage_start_s.has_value() &&
                *entry.steady_stage_start_s <= *tail.steady_stage_start_s;
            if (!superseded_header && !superseded_steady) {
                break;
            }
            const size_t tail_idx = (pending_head_ + pending_count_ - 1) % kMaxPending;
            pending_queue_[tail_idx] = MpcTrajectoryState{};
            --pending_count_;
        }
        if (pending_count_ >= kMaxPending) {
            return false;
        }
        const size_t insert_idx = (pending_head_ + pending_count_) % kMaxPending;
        pending_queue_[insert_idx] = entry;
        ++pending_count_;
        return true;
    }

    void shiftPendingSteadyStarts(double delta_s,
                                  std::optional<double> anchored_wall_minus_steady_s = std::nullopt) {
        for (size_t i = 0; i < pending_count_; ++i) {
            auto& entry = pending_queue_[(pending_head_ + i) % kMaxPending];
            if (entry.steady_stage_start_s.has_value() && !entry.anchor_steady_on_activation) {
                *entry.steady_stage_start_s += delta_s;
                if (anchored_wall_minus_steady_s.has_value()) {
                    entry.receipt_wall_minus_steady_s = *anchored_wall_minus_steady_s;
                }
            }
        }
    }

    bool promotePending(const Time& activation_time) {
        if (pending_count_ == 0 || !pending_queue_[pending_head_].is_valid) {
            return false;
        }

        active_ = pending_queue_[pending_head_];
        ++active_revision_;
        active_.planning_time = activation_time;
        active_.new_data_received = false;
        pending_queue_[pending_head_] = MpcTrajectoryState{};
        pending_head_ = (pending_head_ + 1) % kMaxPending;
        --pending_count_;
        if (pending_count_ == 0) {
            pending_head_ = 0;
        }
        return true;
    }

    void clearPending() {
        for (size_t i = 0; i < pending_count_; ++i) {
            pending_queue_[(pending_head_ + i) % kMaxPending] = MpcTrajectoryState{};
        }
        pending_head_ = 0;
        pending_count_ = 0;
    }

    void clear() {
        clearPending();
        active_ = MpcTrajectoryState{};
        ++active_revision_;
    }

   private:
    uint64_t active_revision_{0};
    MpcTrajectoryState active_;
    std::array<MpcTrajectoryState, kMaxPending> pending_queue_{};
    size_t pending_head_{0};
    size_t pending_count_{0};
    MpcTrajectoryState empty_pending_{};
};

}  // namespace px4_multirotor_controller
