#pragma once

#include <hover_thrust_estimator/hover_thrust_estimator_runtime.h>

#include <atomic>
#include <functional>
#include <memory>
#include <optional>

#include "px4_multirotor_controller/common/core_log.h"
#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/driver/body_inertial_input.h"
#include "px4_multirotor_controller/driver/nmpc_execution.h"
#include "px4_multirotor_controller/driver/pose_ingress.h"
#include "px4_multirotor_controller/driver/sensor_statistics.h"
#include "px4_multirotor_controller/driver/trajectory_ingress.h"

namespace px4_multirotor_controller {
// Owns domain scheduling and async work. The ROS node and the module only marshal
// inputs, supply the domain clock, and consume outputs; no transport-specific solver
// or second health policy lives beside this driver.
class ControllerDriver {
   public:
    // on_nmpc_result is called after every NMPC solve result (success, failure or
    // rejection) has been stored, from the solver's worker thread or
    // from the thread that requested the solve. The module wakes its host with it, so the
    // update that consumes the result runs now and not at the next period.
    explicit ControllerDriver(SensorData& sensor, std::function<void()> on_nmpc_result = {})
        : sensor_(sensor),
          controller_(sensor),
          statistics_(sensor),
          on_nmpc_result_(std::move(on_nmpc_result)),
          nmpc_(
              controller_, [this] { return Time().fromNSec(clock_ns_.load()); },
              [this] {
                  if (on_nmpc_result_)
                      on_nmpc_result_();
              }) {}
    DroneController& controller() {
        return controller_;
    }
    SensorStatistics& statistics() {
        return statistics_;
    }
    NmpcExecution& nmpc() {
        return nmpc_;
    }
    bool internalHoverThrust() const {
        return controller_.getConfig().hover_thrust.source == HoverThrustSource::INTERNAL;
    }
    bool usesNumericalImu() const {
        return sensor_.requires_calibrated_imu || sensor_.feedback_source == FeedbackSource::MAVROS_LOCAL ||
               hover_thrust_ != nullptr;
    }
    void onFreshImu() { controller_.onFreshImu(); }
    bool ingestBodyImu(const BodyInertialInput& input, double receipt_sec, double liveness_sec = 0.0) {
        const double liveness = liveness_sec > 0.0 ? liveness_sec : receipt_sec;
        if (sensor_.requires_calibrated_imu) {
            const double norm = input.orientation.norm();
            if (!std::isfinite(input.stamp_sec) || input.stamp_sec <= 0.0 ||
                !input.body_rate.allFinite() || !input.specific_force.allFinite() ||
                !std::isfinite(norm) || std::abs(norm - 1.0) > 0.05) return false;
            const uint64_t stamp = Time(input.stamp_sec).toNSec();
            const auto classified = evaluatePoseFreshnessAndReanchor(
                true, stamp, liveness, sensor_.calibrated_imu_stamp_ns,
                sensor_.calibrated_imu_monotonic_s, sensor_.imu_epoch_candidate);
            if (!isPoseIngressAccepted(classified)) return false;
            if (!ingestBodyInertial(sensor_, input, imu_gravity_)) return false;
            sensor_.calibrated_imu_stamp_ns = stamp;
            sensor_.calibrated_imu_rx_s = receipt_sec;
            sensor_.calibrated_imu_monotonic_s = liveness;
        } else if (sensor_.feedback_source == FeedbackSource::MAVROS_LOCAL) {
            ingestBodyInertial(sensor_, input, imu_gravity_);
        }
        if (hover_thrust_)
            hover_thrust_->ingestImu(input.specific_force.z(), input.stamp_sec, receipt_sec);
        return true;
    }
    void ingestThrust(double thrust, bool ignored, double stamp_sec, double receipt_sec) {
        if (hover_thrust_)
            hover_thrust_->ingestThrust(thrust, ignored, stamp_sec, receipt_sec);
    }
    void ingestAltitude(double altitude, double stamp_sec, double receipt_sec) {
        if (hover_thrust_)
            hover_thrust_->ingestAltitude(altitude, stamp_sec, receipt_sec);
    }
    void ingestPairedLocalPv(const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
                             double receipt_sec = 0.0, uint64_t stamp_ns = 0U,
                             double monotonic_rx_sec = 0.0,
                             bool require_accepted_pose_match = false,
                             double dispatch_liveness_sec = 0.0) {
        if (!position.allFinite() || !velocity.allFinite()) {
            invalidatePairedLocalPv();
            return;
        }
        // Reject unstamped (zero) pairs unconditionally (F-11a / R1).
        if (stamp_ns == 0U) {
            return;
        }
        if (!sensor_.fcu_connected || sensor_.fcu_disconnected_for_pv ||
            sensor_.paired_local_pv_awaiting_fresh_pose ||
            !sensor_.last_valid_local_stamp_ns.has_value()) {
            return;
        }
        if (require_accepted_pose_match &&
            !isAcceptedLocalPoseStampInCurrentEpoch(sensor_, stamp_ns)) {
            return;
        }
        if (sensor_.last_paired_local_pv_stamp_ns &&
            stamp_ns <= *sensor_.last_paired_local_pv_stamp_ns) {
            return;
        }
        if (sensor_.min_paired_local_pv_stamp_ns &&
            stamp_ns < *sensor_.min_paired_local_pv_stamp_ns) {
            return;
        }
        const uint64_t latest = *sensor_.last_valid_local_stamp_ns;
        const uint64_t max_lag_ns = static_cast<uint64_t>(std::llround(
            std::max(0.25, controller_.getConfig().safety.paired_local_pv_timeout_s) * 1e9));
        constexpr uint64_t kMaxLeadNs = 100000000ULL;
        if ((stamp_ns < latest && (latest - stamp_ns) > max_lag_ns) ||
            (stamp_ns > latest && (stamp_ns - latest) > kMaxLeadNs)) {
            return;
        }
        const double rx_s = (std::isfinite(receipt_sec) && receipt_sec > 0.0)
                                ? receipt_sec
                                : Time().fromNSec(clock_ns_.load()).toSec();
        const double mono_s =
            (std::isfinite(monotonic_rx_sec) && monotonic_rx_sec > 0.0) ? monotonic_rx_sec : rx_s;
        const SensorData::LocalPv pair{
            position, velocity, rx_s, stamp_ns, sensor_.local_pv_generation, mono_s};
        if (sensor_.local_clock_reset_count > 0) {
            // ExactTime matches header stamps only. Both transports need the
            // independently observed velocity epoch before attaching a pair.
            if (!pending_native_pv_ || pending_native_pv_->clock_generation != pair.clock_generation ||
                stamp_ns >= pending_native_pv_->pair_stamp_ns) pending_native_pv_ = pair;
            confirmPendingNativePv(dispatch_liveness_sec > 0.0 ? dispatch_liveness_sec : mono_s);
            return;
        }
        sensor_.paired_local_pv = pair;
        sensor_.last_paired_local_pv_stamp_ns = stamp_ns;
    }
    void ingestNativeLocalVelocity(const Eigen::Vector3d& velocity, uint64_t stamp_ns,
                                   double receipt_sec) {
        sensor_.local_vx = velocity.x();
        sensor_.local_vy = velocity.y();
        sensor_.local_vz = velocity.z();
        observeVelocityEpoch(velocity, stamp_ns, receipt_sec);
    }

    void observeVelocityEpoch(const Eigen::Vector3d& velocity, uint64_t stamp_ns,
                              double receipt_sec) {
        if (!stamp_ns || !velocity.allFinite()) return;
        const auto result = evaluatePoseFreshnessAndReanchor(true, stamp_ns, receipt_sec,
            native_velocity_stamp_, native_velocity_receipt_, native_velocity_candidate_);
        if (!isPoseIngressAccepted(result)) return;
        if (result == PoseIngressResult::AcceptedClockReset) native_velocity_history_.fill({});
        native_velocity_stamp_ = stamp_ns;
        native_velocity_receipt_ = receipt_sec;
        auto& observation = native_velocity_history_[native_velocity_head_];
        observation.stamp_ns = stamp_ns;
        observation.receipt_sec = receipt_sec;
        observation.value = velocity;
        native_velocity_head_ = (native_velocity_head_ + 1) % native_velocity_history_.size();
        confirmPendingNativePv(receipt_sec);
    }

    void confirmPendingNativePv(double liveness_sec) {
        if (!pending_native_pv_) return;
        const auto pair = *pending_native_pv_;
        const double age = liveness_sec - pair.pair_receipt_monotonic_s;
        if (pair.clock_generation != sensor_.local_pv_generation || age < 0.0 ||
            age > controller_.getConfig().safety.paired_local_pv_timeout_s) {
            pending_native_pv_.reset();
            return;
        }
        if (!sensor_.last_valid_local_stamp_ns || *sensor_.last_valid_local_stamp_ns < pair.pair_stamp_ns)
            return;
        // A position can be numerically identical in both epochs while the
        // velocity differs. Check the independently stamped velocity port too.
        const auto& local_epoch = sensor_.local_epoch_candidate;
        const auto observed = std::find_if(native_velocity_history_.begin(), native_velocity_history_.end(),
            [&](const NativeVelocityObservation& v) {
                const double observation_age = liveness_sec - v.receipt_sec;
                return v.stamp_ns == pair.pair_stamp_ns && v.receipt_sec >= local_epoch.reset_confirmed_s &&
                       observation_age >= 0.0 && observation_age <= controller_.getConfig().safety.paired_local_pv_timeout_s;
            });
        if (observed == native_velocity_history_.end()) return;

        // Independent ports may miss an entire clock reset. Within the old
        // admissible source interval, require a corroborated velocity reset
        // into this same timeline; outside it, exact, recent numerical matches
        // re-admit immediately, irrespective of earlier reset counts.
        const uint64_t stamp = pair.pair_stamp_ns;
        const uint64_t lag = static_cast<uint64_t>(std::llround(1e9 *
            std::max(0.25, controller_.getConfig().safety.paired_local_pv_timeout_s)));
        const bool overlaps_old =
            !(stamp < local_epoch.retired_first_ns && local_epoch.retired_first_ns - stamp > lag) &&
            !(stamp > local_epoch.retired_last_ns && stamp - local_epoch.retired_last_ns > 100000000ULL);
        if (overlaps_old) {
            const auto& velocity_epoch = native_velocity_candidate_;
            const bool contemporaneous = velocity_epoch.reset_confirmed_s >= local_epoch.reset_started_s &&
                local_epoch.reset_confirmed_s >= velocity_epoch.reset_started_s;
            const bool same_direction =
                (velocity_epoch.epoch_first_ns < velocity_epoch.retired_last_ns) ==
                (local_epoch.epoch_first_ns < local_epoch.retired_last_ns);
            if (!contemporaneous || !same_direction) return;
        }
        if (!isAcceptedLocalPoseStampInCurrentEpoch(sensor_, stamp) ||
            *sensor_.last_valid_local_stamp_ns - stamp > lag) return;
        const auto& history = sensor_.local_pose_ring;
        for (size_t i = 0; i < history.count; ++i) {
            const auto& pose = history.samples[(history.head + history.kCapacity - 1 - i) % history.kCapacity];
            if (pose.stamp_ns == stamp) {
                pending_native_pv_.reset();
                if (observed->value != pair.velocity || pose.x != pair.position.x() ||
                    pose.y != pair.position.y() || pose.z != pair.position.z()) return;
                sensor_.paired_local_pv = pair;
                sensor_.last_paired_local_pv_stamp_ns = stamp;
                return;
            }
            if (pose.clock_reset) return;
        }
    }
    void invalidatePairedLocalPv(bool fcu_disconnected = false) {
        if (fcu_disconnected) {
            sensor_.fcu_disconnected_for_pv = true;
        }
        invalidatePairedLocalPvState(sensor_, true, false, true);
    }
    const hover_thrust_estimator::HoverThrustEstimatorRuntime* hoverThrustRuntime() const {
        return hover_thrust_.get();
    }
    void start(const Time& now, const std::optional<Time>& liveness_time = {}) {
        const auto config = controller_.getConfig();
        sensor_.feedback_source = config.feedback_source;
        statistics_.setPoseStaleTimeout(config.safety.pose_stale_timeout_s);
        imu_gravity_ = config.nmpc.gravity;
        if (config.hover_thrust.source == HoverThrustSource::INTERNAL) {
            hover_thrust_ = std::make_unique<hover_thrust_estimator::HoverThrustEstimatorRuntime>();
            hover_thrust_->setConfig(config.hover_thrust.estimator);
            last_hover_update_sec_ = now.toSec();
            next_hover_deadline_sec_ = hover_thrust_->nextWake(now.toSec()).next_deadline_sec;
        }
        clock_ns_.store(now.toNSec());
        statistics_now_ = liveness_time.value_or(now);
        statistics_.start(statistics_now_);
        nmpc_.start();
        active_ = true;
    }
    bool update(const Time& now, double monotonic_now_s) {
        return update(now, std::isfinite(monotonic_now_s) && monotonic_now_s > 0.0
                               ? std::optional<Time>{Time(monotonic_now_s)} : std::nullopt);
    }
    bool update(const Time& now, const std::optional<Time>& liveness_time = {}) {
        if (!active_)
            return false;
        clock_ns_.store(now.toNSec());
        sensor_.current_monotonic_time = liveness_time;
        sensor_.current_monotonic_s = liveness_time ? liveness_time->toSec() : 0.0;
        const auto config = controller_.getConfig();
        statistics_.setPoseStaleTimeout(config.safety.pose_stale_timeout_s);
        statistics_now_ = liveness_time.value_or(now);
        statistics_.advance(statistics_now_);
        const double now_sec = now.toSec();
        // Invalidate paired_local_pv immediately on stream timeout, FCU disconnect, or TTL expiry
        // (retiring its generation while retaining the same-epoch source-stamp watermark).
        const bool streams_active =
            sensor_.local_pos_stats.is_active && sensor_.local_velocity_stats.is_active &&
            sensor_.state_stats.is_active && sensor_.fcu_connected && !sensor_.fcu_disconnected_for_pv;
        if (!streams_active && (paired_streams_were_active_ || sensor_.paired_local_pv)) {
            invalidatePairedLocalPvState(sensor_);
        } else if (sensor_.paired_local_pv && !sensor_checks::isPairedLocalPvFresh(
                       sensor_, now_sec, config.safety.paired_local_pv_timeout_s)) {
            invalidatePairedLocalPvState(sensor_, false, false, false);
        }
        paired_streams_were_active_ = streams_active;
        if (hover_thrust_ &&
            (hover_thrust_->hasPendingInput() || now_sec < last_hover_update_sec_ ||
             (next_hover_deadline_sec_ && now_sec >= *next_hover_deadline_sec_))) {
            hover_thrust_->update(now_sec);
            last_hover_update_sec_ = now_sec;
            next_hover_deadline_sec_ = hover_thrust_->nextWake(now_sec).next_deadline_sec;
            for (const auto& estimate : hover_thrust_->publishedEstimates()) {
                ingestHoverThrust(sensor_, estimate.output.hover_thrust, estimate.output.flags,
                                  estimate.stamp_sec, now_sec);
            }
        }
        return controller_.update(now);
    }
    // ROS advances statistics after a double round trip; the native host
    // supplies the original integer Time. Both use the same flight owner.
    std::optional<uint64_t> nextWake(bool ros_statistics_clock) const {
        if (!active_)
            return std::nullopt;
        std::optional<uint64_t> due;
        const auto include = [&](uint64_t candidate) {
            if (!due || candidate < *due) due = candidate;
        };
        if (const auto flight = controller_.nextWakeNs()) include(*flight);
        if (const auto deadline = statistics_.nextWake()) {
            const auto domain_now = Time().fromNSec(clock_ns_.load());
            const auto domain_due = domain_now + (*deadline - statistics_now_);
            include(ros_statistics_clock ? rosStatisticsWakeNs(domain_due) : domain_due.toNSec());
        }
        if (next_hover_deadline_sec_) include(controllerClockWakeNs(*next_hover_deadline_sec_));
        return due;
    }
    // In-flight completion is joined before return; no callback can outlive the
    // caller. Pending work is dropped and new dispatch is rejected by the same
    // original worker stop/busy gate used by ROS.
    void stop() {
        active_ = false;
        nmpc_.stop();
        hover_thrust_.reset();
        next_hover_deadline_sec_.reset();
    }

   private:
    SensorData& sensor_;
    std::optional<SensorData::LocalPv> pending_native_pv_;
    struct NativeVelocityObservation {
        uint64_t stamp_ns{0};
        double receipt_sec{0.0};
        Eigen::Vector3d value{Eigen::Vector3d::Zero()};
    };
    std::array<NativeVelocityObservation, 8> native_velocity_history_{};
    size_t native_velocity_head_{0};
    std::optional<uint64_t> native_velocity_stamp_;
    std::optional<double> native_velocity_receipt_;
    SensorData::PoseEpochCandidate native_velocity_candidate_;
    DroneController controller_;
    std::unique_ptr<hover_thrust_estimator::HoverThrustEstimatorRuntime> hover_thrust_;
    std::optional<double> next_hover_deadline_sec_;
    double last_hover_update_sec_{0.0};
    SensorStatistics statistics_;
    Time statistics_now_;
    bool paired_streams_were_active_{false};
    std::atomic<uint64_t> clock_ns_{0};
    std::function<void()> on_nmpc_result_;
    NmpcExecution nmpc_;
    double imu_gravity_{9.8066};
    bool active_{false};
};
}  // namespace px4_multirotor_controller
