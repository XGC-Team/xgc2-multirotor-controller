#include "px4_multirotor_controller/uav/state_machine/health_monitor_state.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "px4_multirotor_controller/common/controller_clock.h"
#include "px4_multirotor_controller/common/heading.h"
#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kErrorLogMinIntervalS = 1.0;
constexpr double kMocapQuarantineS = 0.150;
constexpr double kFcuStateTimeoutS = 2.5;
// Retain >1 s of 120 Hz samples so ground alignment can honor the 0.500 s lag window
// in either lead direction without dropping unpaired frames prematurely.
constexpr size_t kMaxPairingHistorySamples =
    SensorData::PoseRing::kCapacity > 128U ? SensorData::PoseRing::kCapacity : 128U;

double elapsedLivenessS(const SensorData& sd, const std::optional<double>& monotonic_rx_s,
                        const std::optional<double>& domain_rx_s, double now_domain_s) {
    if (std::isfinite(sd.current_monotonic_s) && sd.current_monotonic_s > 0.0 &&
        monotonic_rx_s && std::isfinite(*monotonic_rx_s) && *monotonic_rx_s > 0.0) {
        return std::max(0.0, sd.current_monotonic_s - *monotonic_rx_s);
    }
    if (domain_rx_s && std::isfinite(*domain_rx_s)) {
        return std::max(0.0, now_domain_s - *domain_rx_s);
    }
    return 0.0;
}

bool hasElapsedLivenessAtLeast(const SensorData& sd, const std::optional<double>& monotonic_rx_s,
                               const std::optional<double>& domain_rx_s, double now_domain_s,
                               double threshold_s, bool strict_gt) {
    if (std::isfinite(sd.current_monotonic_s) && sd.current_monotonic_s > 0.0 &&
        monotonic_rx_s && std::isfinite(*monotonic_rx_s) && *monotonic_rx_s > 0.0) {
        const double elapsed = sd.current_monotonic_s - *monotonic_rx_s;
        return strict_gt ? (elapsed > threshold_s) : (elapsed >= threshold_s);
    }
    if (domain_rx_s && std::isfinite(*domain_rx_s)) {
        const double elapsed = now_domain_s - *domain_rx_s;
        return strict_gt ? (elapsed > threshold_s) : (elapsed >= threshold_s);
    }
    return false;
}

double quaternionYawRad(double qx, double qy, double qz, double qw) {
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || norm <= 1.0e-12) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double x = qx / norm;
    const double y = qy / norm;
    const double z = qz / norm;
    const double w = qw / norm;
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

double shortestAngularDistanceRad(double a, double b) {
    if (!std::isfinite(a) || !std::isfinite(b)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    double diff = std::fmod(a - b + kPi, 2.0 * kPi);
    if (diff < 0.0) {
        diff += 2.0 * kPi;
    }
    return std::abs(diff - kPi);
}

void slerpQuaternion(double ax, double ay, double az, double aw,
                     double bx, double by, double bz, double bw,
                     double alpha,
                     double& ox, double& oy, double& oz, double& ow) {
    const double na = std::sqrt(ax * ax + ay * ay + az * az + aw * aw);
    const double nb = std::sqrt(bx * bx + by * by + bz * bz + bw * bw);
    if (na <= 1.0e-12 || nb <= 1.0e-12) {
        ox = ax;
        oy = ay;
        oz = az;
        ow = aw;
        return;
    }
    ax /= na;
    ay /= na;
    az /= na;
    aw /= na;
    bx /= nb;
    by /= nb;
    bz /= nb;
    bw /= nb;
    double dot = ax * bx + ay * by + az * bz + aw * bw;
    if (dot < 0.0) {
        dot = -dot;
        bx = -bx;
        by = -by;
        bz = -bz;
        bw = -bw;
    }
    dot = std::clamp(dot, 0.0, 1.0);
    if (dot > 0.9995) {
        ox = ax + alpha * (bx - ax);
        oy = ay + alpha * (by - ay);
        oz = az + alpha * (bz - az);
        ow = aw + alpha * (bw - aw);
        return;
    }
    const double theta = std::acos(dot);
    const double sin_theta = std::sin(theta);
    const double w0 = std::sin((1.0 - alpha) * theta) / sin_theta;
    const double w1 = std::sin(alpha * theta) / sin_theta;
    ox = w0 * ax + w1 * bx;
    oy = w0 * ay + w1 * by;
    oz = w0 * az + w1 * bz;
    ow = w0 * aw + w1 * bw;
}

void collectNewSamples(const SensorData::PoseRing& ring, uint64_t& last_seq,
                       std::vector<SensorData::PoseSample>& out) {
    out.clear();
    if (ring.count == 0) {
        return;
    }
    const size_t cap = SensorData::PoseRing::kCapacity;
    const size_t start = (ring.head + cap - ring.count) % cap;
    for (size_t i = 0; i < ring.count; ++i) {
        const auto& sample = ring.samples[(start + i) % cap];
        if (sample.seq > last_seq) {
            out.push_back(sample);
        }
    }
    if (!out.empty()) {
        last_seq = out.back().seq;
    }
}

double worldBoundsOvershoot(const WorldControlBounds& bounds, double x, double y, double z) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return std::numeric_limits<double>::infinity();
    }
    double max_over = 0.0;
    if (x < bounds.x_min) max_over = std::max(max_over, bounds.x_min - x);
    if (x > bounds.x_max) max_over = std::max(max_over, x - bounds.x_max);
    if (y < bounds.y_min) max_over = std::max(max_over, bounds.y_min - y);
    if (y > bounds.y_max) max_over = std::max(max_over, y - bounds.y_max);
    if (z < bounds.z_min) max_over = std::max(max_over, bounds.z_min - z);
    if (z > bounds.z_max) max_over = std::max(max_over, z - bounds.z_max);
    return max_over;
}

}  // namespace

HealthMonitorState::HealthMonitorState(DroneController& controller) : controller_(controller) {}

bool HealthMonitorState::isPoseTimedOut() const {
    const auto& sd = controller_.getSensorData();
    const auto& cfg = controller_.getConfig().safety;
    const double now = controller_.getCurrentTime();
    if (hasElapsedLivenessAtLeast(sd, sd.last_valid_local_rx_monotonic_s, sd.last_valid_local_rx_s,
                                  now, cfg.pose_stale_timeout_s, true)) {
        return true;
    }
    if (hasElapsedLivenessAtLeast(sd, sd.last_valid_vrpn_rx_monotonic_s, sd.last_valid_vrpn_rx_s,
                                  now, cfg.pose_stale_timeout_s, true)) {
        return true;
    }
    return false;
}

bool HealthMonitorState::isFcuStateTimedOut() const {
    const auto& sd = controller_.getSensorData();
    const double now = controller_.getCurrentTime();
    if (!sd.fcu_connected || !sd.state_stats.is_active) {
        return true;
    }
    if (hasElapsedLivenessAtLeast(sd, sd.last_fcu_connected_rx_monotonic_s,
                                  sd.last_fcu_connected_rx_s, now, kFcuStateTimeoutS, true)) {
        return true;
    }
    return false;
}

bool HealthMonitorState::isPairedLocalPvFresh() const {
    const auto& sd = controller_.getSensorData();
    const auto& cfg = controller_.getConfig().safety;
    return sensor_checks::isPairedLocalPvFresh(sd, controller_.getCurrentTime(),
                                               cfg.paired_local_pv_timeout_s);
}

bool HealthMonitorState::isAlignedPoseConsistentAndFresh() const {
    const auto& sd = controller_.getSensorData();
    const auto config = controller_.getConfig();
    const auto& cfg = config.safety;
    double optical_yaw, local_yaw;
    if (!tryQuaternionToYaw(sd.vrpn_qx, sd.vrpn_qy, sd.vrpn_qz, sd.vrpn_qw, optical_yaw) ||
        !tryQuaternionToYaw(sd.local_qx, sd.local_qy, sd.local_qz, sd.local_qw, local_yaw))
        return false;
    if (!groundAdmissionRemaining()) return false;
    const bool stamped = config.pose_source == "physical" ||
                         sd.requires_calibrated_imu || sd.last_valid_local_stamp_ns || sd.last_valid_vrpn_stamp_ns ||
                         cfg.localization_delay_s > 0.0;
    if (stamped) {
        if (!position_distance_.available || !position_distance_.headings_observable ||
            position_distance_.exceeded ||
            (config.enable_yaw_control && position_distance_.yaw_exceeded) ||
            !sd.last_valid_local_stamp_ns || !sd.last_valid_vrpn_stamp_ns ||
            *sd.last_valid_local_stamp_ns < position_distance_.local_target_ns ||
            *sd.last_valid_vrpn_stamp_ns < position_distance_.local_target_ns) return false;
        // The latest optical observation has a bracket. Reject a frozen optical
        // clock too, even if the local clock continues and receipts are fresh.
        const double lag = static_cast<double>(*sd.last_valid_local_stamp_ns -
                                               position_distance_.local_target_ns) * 1e-9;
        if (lag > cfg.localization_delay_s + cfg.ground_alignment_max_lag_s + 1e-9) return false;
        if (position_distance_.optical_seq == sd.vrpn_pose_seq &&
            position_distance_.local_bracket_end_seq == sd.local_pose_seq) return true;

        // A faster optical stream can have one local sampling interval awaiting
        // its right endpoint. Keep the verified source-time bracket, but grant
        // this bounded tail only while the new observations also agree. A stuck
        // or slowly advancing local clock cannot extend the source-time budget.
        const double uncovered_s = static_cast<double>(*sd.last_valid_vrpn_stamp_ns -
            position_distance_.local_target_ns) * 1e-9 - cfg.localization_delay_s;
        if (uncovered_s < -1e-9 || uncovered_s > cfg.ground_alignment_max_lag_s + 1e-9) return false;
    }
    const double pos_err =
        std::hypot(sd.vrpn_x - sd.local_x, sd.vrpn_y - sd.local_y, sd.vrpn_z - sd.local_z);
    const bool yaw_ok = !config.enable_yaw_control ||
                        shortestAngularDistanceRad(optical_yaw, local_yaw) <=
                            cfg.max_aligned_yaw_error_rad;
    return std::isfinite(pos_err) && pos_err <= cfg.max_aligned_position_error_m && yaw_ok;
}

std::optional<double> HealthMonitorState::groundAdmissionRemaining() const {
    const auto& sd = controller_.getSensorData();
    const auto config = controller_.getConfig();
    const auto& cfg = config.safety;
    const double now = controller_.getCurrentTime();
    // Bound ground admission and ARM leases to the configured pose staleness
    // timeout (or wider if localization_delay_s + 2 * max_pairing_gap_s exceeds it),
    // preventing false 200 ms lease expiry under CPU scheduling jitter.
    const double alignment_window =
        std::max(cfg.pose_stale_timeout_s, cfg.localization_delay_s + 2.0 * cfg.max_pairing_gap_s);
    double remaining = alignment_window;
    const bool steady = sd.current_monotonic_s > 0.0;
    const auto restrict_elapsed = [&](double age, double window) {
        if (!std::isfinite(age) || age < -1e-6) remaining = -1.0;
        else remaining = std::min(remaining, window - std::max(0.0, age));
    };
    const auto restrict_age = [&](const std::optional<double>& mono,
                                  const std::optional<double>& domain, double window) {
        if (steady && mono) restrict_elapsed(sd.current_monotonic_s - *mono, window);
        else if (domain) restrict_elapsed(now - *domain, window);
        else remaining = -1.0;
    };
    // Activity is recomputed at 1 Hz. A lease ends at the actual expiry
    // of the oldest required observation even between activity updates.
    const auto restrict_topic = [&](const SensorData::TopicStats& stats, double window) {
        if (steady && stats.last_liveness_time.isZero()) {
            remaining = -1.0;
            return;
        }
        restrict_elapsed(steady ? sd.current_monotonic_s - stats.last_liveness_time.toSec()
                                : now - stats.last_message_time.toSec(), window);
    };
    if (trackingUsesFusedEstimate(config.tracking_backend) &&
        sd.feedback_source == FeedbackSource::RIGID_ESTIMATE) {
        restrict_topic(sd.uav_state_estimate_stats, kSensorHeartbeatTimeoutS);
    } else {
        restrict_topic(sd.local_velocity_stats, kSensorHeartbeatTimeoutS);
        restrict_topic(sd.imu_stats, kSensorHeartbeatTimeoutS);
    }
    if (sd.last_valid_local_stamp_ns || sd.last_valid_vrpn_stamp_ns || cfg.localization_delay_s > 0.0) {
        if (!position_distance_.available) return {};
        restrict_age(position_distance_.oldest_receipt_monotonic_s,
                     position_distance_.oldest_receipt_s, alignment_window);
    }
    if (sd.last_valid_local_rx_s || sd.last_valid_local_rx_monotonic_s)
        restrict_age(sd.last_valid_local_rx_monotonic_s, sd.last_valid_local_rx_s, cfg.pose_stale_timeout_s);
    else
        restrict_topic(sd.local_pos_stats, cfg.pose_stale_timeout_s);
    if (sd.last_valid_vrpn_rx_s || sd.last_valid_vrpn_rx_monotonic_s)
        restrict_age(sd.last_valid_vrpn_rx_monotonic_s, sd.last_valid_vrpn_rx_s, cfg.pose_stale_timeout_s);
    else
        restrict_topic(sd.vrpn_pose_stats, cfg.pose_stale_timeout_s);
    if (sd.last_fcu_connected_rx_s || sd.last_fcu_connected_rx_monotonic_s)
        restrict_age(sd.last_fcu_connected_rx_monotonic_s, sd.last_fcu_connected_rx_s, kFcuStateTimeoutS);
    else if (config.pose_source == "physical")
        return {};
    else
        restrict_topic(sd.state_stats, kFcuStateTimeoutS);
    if (sd.requires_calibrated_imu)
        restrict_age(sd.calibrated_imu_monotonic_s, sd.calibrated_imu_rx_s, cfg.timeout_imu);
    return remaining > 0.0 ? std::optional<double>(remaining) : std::nullopt;
}

bool HealthMonitorState::isLocalPositionFaulted() const {
    const auto& sd = controller_.getSensorData();
    const auto& cfg = controller_.getConfig().safety;
    const double now = controller_.getCurrentTime();
    if (safety_state_.local_pose_faulted || safety_state_.local_pose_timed_out ||
        sd.local_pose_invalid || !sd.local_pos_stats.is_active) {
        return true;
    }
    if (hasElapsedLivenessAtLeast(sd, sd.last_valid_local_rx_monotonic_s, sd.last_valid_local_rx_s,
                                  now, cfg.pose_stale_timeout_s, true)) {
        return true;
    }
    return false;
}

bool HealthMonitorState::isCalibratedImuFresh() const {
    const auto& sd = controller_.getSensorData();
    if (!sd.requires_calibrated_imu) return true;
    return sd.calibrated_imu_rx_s && sd.mavros_inertial_valid && !hasElapsedLivenessAtLeast(
        sd, sd.calibrated_imu_monotonic_s, sd.calibrated_imu_rx_s,
        controller_.getCurrentTime(), controller_.getConfig().safety.timeout_imu, false);
}

void HealthMonitorState::resetSafetyLatches() {
    aligned_breach_since_s_.reset();
    const auto& sd = controller_.getSensorData();
    safety_state_.geofence_violated = false;
    safety_state_.mocap_gross_bounds_violated = false;
    safety_state_.local_gross_bounds_violated = false;
    safety_state_.local_pose_faulted = false;
    safety_state_.velocity_xy_exceeded = false;
    safety_state_.velocity_z_exceeded = false;
    safety_state_.last_seen_fcu_disconnect_count = sd.fcu_disconnect_count;
    aligned_error_streak_ = 0;
    aligned_error_last_s_ = -1.0;
    last_error_event_id_ = 0;
    last_error_log_s_ = -1.0e9;
    last_yaw_warn_s_ = -1.0e9;
    last_safety_trigger_ = SafetyTriggerEvidence{};
}

uint64_t HealthMonitorState::mocapStampAnomalyCount() const {
    return vrpn_tracker_.stamp_anomaly_count + controller_.getSensorData().vrpn_stamp_anomaly_count;
}

uint64_t HealthMonitorState::localStampAnomalyCount() const {
    return local_tracker_.stamp_anomaly_count +
           controller_.getSensorData().local_stamp_anomaly_count;
}

std::optional<double> HealthMonitorState::nextWake() const {
    const auto& sd = controller_.getSensorData();
    const auto& cfg = controller_.getConfig().safety;
    std::optional<double> due;
    const auto include = [&](std::optional<double> candidate) {
        if (!candidate) {
            return;
        }
        if (!due || *candidate < *due) {
            due = *candidate;
        }
    };
    const auto phase = controller_.flightState();
    if (phase == FlightState::Ready || phase == FlightState::TakeoffArmRequest) {
        if (const auto remaining = groundAdmissionRemaining())
            include(controllerStrictDueAt(controller_.getCurrentTime(), *remaining));
    }
    if (!safety_state_.state_estimate_unusable &&
        safety_state_.state_estimate_unusable_since >= 0.0) {
        const double now = controller_.getCurrentTime();
        const double mono = sd.current_monotonic_s > 0.0 ? sd.current_monotonic_s : now;
        include(controllerStrictDueAt(now, std::max(0.0, safety_state_.state_estimate_unusable_since +
                std::max(cfg.pose_stale_timeout_s, cfg.state_estimate_unusable_trip_delay) - mono)));
    }
    if (sd.last_valid_local_rx_s && safety_state_.was_local_pos_active &&
        !safety_state_.local_pose_timed_out) {
        include(sensor_checks::livenessDeadline(sd, controller_.getCurrentTime(),
            *sd.last_valid_local_rx_s, sd.last_valid_local_rx_monotonic_s.value_or(0.0),
            cfg.pose_stale_timeout_s, true));
    }
    if (sd.last_valid_vrpn_rx_s && safety_state_.was_vrpn_pose_active &&
        !safety_state_.vrpn_pose_timed_out) {
        include(sensor_checks::livenessDeadline(sd, controller_.getCurrentTime(),
            *sd.last_valid_vrpn_rx_s, sd.last_valid_vrpn_rx_monotonic_s.value_or(0.0),
            cfg.pose_stale_timeout_s, true));
    }
    if (sd.requires_calibrated_imu && sd.calibrated_imu_rx_s && safety_state_.was_imu_active) {
        const auto state = controller_.flightState();
        const bool ground = state == FlightState::SelfCheck || state == FlightState::Ready;
        include(sensor_checks::livenessDeadline(sd, controller_.getCurrentTime(), *sd.calibrated_imu_rx_s,
            sd.calibrated_imu_monotonic_s.value_or(0.0),
            ground ? cfg.timeout_imu : std::max(cfg.timeout_imu, cfg.pose_stale_timeout_s), !ground));
    }
    if (sd.last_fcu_connected_rx_s && safety_state_.was_state_active) {
        include(sensor_checks::livenessDeadline(sd, controller_.getCurrentTime(),
            *sd.last_fcu_connected_rx_s, sd.last_fcu_connected_rx_monotonic_s.value_or(0.0),
            kFcuStateTimeoutS, true));
    }
    if (usesPairedPvaTracking(controller_.getConfig().tracking_backend) &&
        sd.paired_local_pv.has_value() && isPairedLocalPvFresh()) {
        include(sensor_checks::livenessDeadline(sd, controller_.getCurrentTime(),
            sd.paired_local_pv->rx_s, sd.paired_local_pv->pair_receipt_monotonic_s,
            cfg.paired_local_pv_timeout_s, true));
    }
    return due;
}

void HealthMonitorState::emitSafetySignal(FlightSignal signal, const char* reason, double measured,
                                          double threshold, double dt_s, bool mark_local_fault) {
    const uint32_t event_id = static_cast<uint32_t>(signal);
    const double now = controller_.getCurrentTime();
    if (mark_local_fault) {
        safety_state_.local_pose_faulted = true;
    }

    const bool same_recent_landing_event =
        (controller_.flightState() == FlightState::Landing) &&
        (last_error_event_id_ == event_id) &&
        ((now - last_error_log_s_) < kErrorLogMinIntervalS);
    if (same_recent_landing_event) {
        return;
    }

    const bool first_or_changed_error = !last_safety_trigger_.triggered ||
                                        last_error_event_id_ != event_id ||
                                        ((now - last_error_log_s_) >= kErrorLogMinIntervalS);
    last_safety_trigger_.triggered = true;
    last_safety_trigger_.event_id = event_id;
    last_safety_trigger_.signal = signal;
    last_safety_trigger_.reason = reason ? reason : "unknown";
    last_safety_trigger_.measured = measured;
    last_safety_trigger_.threshold = threshold;
    last_safety_trigger_.dt_s = dt_s;
    last_safety_trigger_.timestamp_s = now;

    if (first_or_changed_error) {
        controller_.logError(
            "[HealthMonitor] safety_trigger reason=%s event_id=%u measured=%.4f "
            "threshold=%.4f dt_s=%.4f",
            last_safety_trigger_.reason.c_str(), event_id, measured, threshold, dt_s);
        last_error_event_id_ = event_id;
        last_error_log_s_ = now;
    }
    controller_.emitFlightSignal(signal);
}

bool HealthMonitorState::evaluatePoseSampleSafety(
    const SensorData::PoseSample& sample, PoseStreamTracker& tracker, bool& gross_violated_latch,
    FlightSignal gross_signal, const char* gross_reason, bool clear_pairing_on_reset,
    bool mark_local_fault) {
    const auto& cfg = controller_.getConfig().safety;

    const auto& sd = controller_.getSensorData();
    if (cfg.mocap_gross_bounds.outside(sample.x, sample.y, sample.z) &&
        (mark_local_fault || (!isLocalPositionFaulted() &&
         cfg.mocap_gross_bounds.outside(sd.local_x, sd.local_y, sd.local_z)))) {
        const double violation =
            worldBoundsOvershoot(cfg.mocap_gross_bounds, sample.x, sample.y, sample.z);
        if (!gross_violated_latch) {
            emitSafetySignal(gross_signal, gross_reason, violation, 0.0, 0.0, mark_local_fault);
        }
        gross_violated_latch = true;
    } else {
        gross_violated_latch = false;
    }

    const auto elapsed_rx_s = [](const SensorData::PoseSample& cur,
                                 const SensorData::PoseSample& prev) {
        if (cur.received_monotonic && prev.received_monotonic &&
            cur.monotonic_rx_s > 0.0 && prev.monotonic_rx_s > 0.0) {
            return cur.monotonic_rx_s - prev.monotonic_rx_s;
        }
        return cur.rx_s - prev.rx_s;
    };

    const auto reset_pairing = [&]() {
        if (clear_pairing_on_reset) {
            pending_vrpn_.clear();
            tracker.last_pairing_stamp_ns.reset();
            position_distance_ = PositionDistance{};
        } else {
            local_history_.clear();
            pending_vrpn_.clear();
            position_distance_ = PositionDistance{};
        }
        aligned_breach_since_s_.reset();
        aligned_error_streak_ = 0;
        aligned_error_last_s_ = -1.0;
    };

    bool stamp_regressed = false;
    if (sample.clock_reset) {
        tracker.prev_valid = sample;
        reset_pairing();
    } else if (!tracker.prev_valid) {
        tracker.prev_valid = sample;
    } else if (tracker.prev_valid->has_header_stamp != sample.has_header_stamp) {
        // Clock domain mismatch (stamped vs unstamped): never mix stamp_s and rx_s.
        ++tracker.stamp_anomaly_count;
        tracker.prev_valid = sample;
        reset_pairing();
    } else if (sample.has_header_stamp) {
        if (sample.stamp_ns <= tracker.prev_valid->stamp_ns) {
            ++tracker.stamp_anomaly_count;
            stamp_regressed = true;
        } else {
            tracker.prev_valid = sample;
        }
    } else {
        const double dt = elapsed_rx_s(sample, *tracker.prev_valid);
        if (dt <= 0.0) {
            ++tracker.stamp_anomaly_count;
        } else {
            tracker.prev_valid = sample;
        }
    }
    return stamp_regressed;
}

void HealthMonitorState::onTick() {
    const auto& sd = controller_.getSensorData();
    const auto& controller_config = controller_.getConfig();
    const auto& cfg = controller_config.safety;
    auto& ss = safety_state_;
    const double now = controller_.getCurrentTime();

    std::vector<SensorData::PoseSample> new_local;
    collectNewSamples(sd.local_pose_ring, last_processed_local_seq_, new_local);
    for (const auto& s : new_local) {
        const bool regressed = evaluatePoseSampleSafety(
            s, local_tracker_, ss.local_gross_bounds_violated, FlightSignal::LocalGrossBounds,
            "local_gross_bounds", false, true);
        if (!s.has_header_stamp || regressed) {
            if (!s.has_header_stamp) {
                ++local_tracker_.stamp_anomaly_count;
            }
            continue;
        }
        if (!local_history_.empty() && s.stamp_ns <= local_history_.back().stamp_ns) {
            local_history_.clear();
            pending_vrpn_.clear();
            position_distance_ = PositionDistance{};
        }
        local_history_.push_back(s);
        while (local_history_.size() > kMaxPairingHistorySamples) {
            local_history_.pop_front();
        }
    }

    std::vector<SensorData::PoseSample> new_vrpn;
    collectNewSamples(sd.vrpn_pose_ring, last_processed_vrpn_seq_, new_vrpn);
    for (const auto& v : new_vrpn) {
        const bool regressed = evaluatePoseSampleSafety(
            v, vrpn_tracker_, ss.mocap_gross_bounds_violated, FlightSignal::MocapGrossBounds,
            "mocap_gross_bounds", true, false);
        if (!v.has_header_stamp) {
            position_distance_ = PositionDistance{};
            continue;
        }
        if (regressed ||
            (vrpn_tracker_.last_pairing_stamp_ns &&
             v.stamp_ns <= *vrpn_tracker_.last_pairing_stamp_ns)) {
            position_distance_ = PositionDistance{};
            continue;
        }
        vrpn_tracker_.last_pairing_stamp_ns = v.stamp_ns;
        const int64_t delay_ns =
            static_cast<int64_t>(std::llround(std::max(0.0, cfg.localization_delay_s) * 1e9));
        const int64_t t_target_ns = static_cast<int64_t>(v.stamp_ns) - delay_ns;
        pending_vrpn_.push_back(PendingVrpnSample{v, t_target_ns});
        while (pending_vrpn_.size() > kMaxPairingHistorySamples) {
            pending_vrpn_.pop_front();
        }
    }

    const int64_t max_gap_ns =
        static_cast<int64_t>(std::llround(std::max(0.0, cfg.max_pairing_gap_s) * 1e9));
    bool aligned_error_tripped = false;
    bool aligned_pos_tripped = false;
    double aligned_pos_measured = 0.0;
    double aligned_yaw_measured = 0.0;

    const auto pending_vrpn_expired = [&](const PendingVrpnSample& item) {
        if (item.sample.received_monotonic &&
            std::isfinite(sd.current_monotonic_s) && sd.current_monotonic_s > 0.0 &&
            std::isfinite(item.sample.monotonic_rx_s) && item.sample.monotonic_rx_s > 0.0) {
            return (sd.current_monotonic_s - item.sample.monotonic_rx_s) > cfg.pose_stale_timeout_s;
        }
        return (now - item.sample.rx_s) > cfg.pose_stale_timeout_s;
    };

    while (!pending_vrpn_.empty()) {
        const auto& item = pending_vrpn_.front();
        if (item.t_target_ns < 0) {
            position_distance_ = PositionDistance{};
            pending_vrpn_.pop_front();
            continue;
        }
        if (local_history_.empty()) {
            if (pending_vrpn_expired(item)) {
                position_distance_ = PositionDistance{};
                pending_vrpn_.pop_front();
                continue;
            }
            if (pending_vrpn_.size() > kMaxPairingHistorySamples) {
                pending_vrpn_.pop_front();
                continue;
            }
            break;
        }
        const int64_t oldest_ns = static_cast<int64_t>(local_history_.front().stamp_ns);
        const int64_t newest_ns = static_cast<int64_t>(local_history_.back().stamp_ns);
        if (item.t_target_ns < oldest_ns) {
            position_distance_ = PositionDistance{};
            pending_vrpn_.pop_front();
            continue;
        }
        if (item.t_target_ns > newest_ns) {
            if (pending_vrpn_expired(item)) {
                position_distance_ = PositionDistance{};
                pending_vrpn_.pop_front();
                continue;
            }
            if (pending_vrpn_.size() > kMaxPairingHistorySamples) {
                // Shed only excess oldest unpaired optical samples; retain the last
                // verified aligned bracket subject to ground_alignment_max_lag_s and
                // pose_stale_timeout_s enforcement.
                pending_vrpn_.pop_front();
                continue;
            }
            break;
        }
        size_t idx = 0;
        while (idx + 1 < local_history_.size() &&
               static_cast<int64_t>(local_history_[idx + 1].stamp_ns) <= item.t_target_ns) {
            ++idx;
        }
        const auto& left = local_history_[idx];
        double lx = left.x;
        double ly = left.y;
        double lz = left.z;
        double lqx = left.qx;
        double lqy = left.qy;
        double lqz = left.qz;
        double lqw = left.qw;
        uint64_t bracket_end_seq = left.seq;
        bool paired = false;
        if (static_cast<int64_t>(left.stamp_ns) == item.t_target_ns) {
            paired = true;
        } else if (idx + 1 < local_history_.size()) {
            const auto& right = local_history_[idx + 1];
            const int64_t gap_ns =
                static_cast<int64_t>(right.stamp_ns) - static_cast<int64_t>(left.stamp_ns);
            if (gap_ns > 0 && gap_ns <= max_gap_ns) {
                bracket_end_seq = right.seq;
                const double alpha =
                    static_cast<double>(item.t_target_ns - static_cast<int64_t>(left.stamp_ns)) /
                    static_cast<double>(gap_ns);
                lx = left.x + alpha * (right.x - left.x);
                ly = left.y + alpha * (right.y - left.y);
                lz = left.z + alpha * (right.z - left.z);
                slerpQuaternion(left.qx, left.qy, left.qz, left.qw,
                                right.qx, right.qy, right.qz, right.qw,
                                alpha, lqx, lqy, lqz, lqw);
                paired = true;
            }
        }
        if (!paired) {
            position_distance_ = PositionDistance{};
            aligned_breach_since_s_.reset();
            aligned_error_streak_ = 0;
            aligned_error_last_s_ = -1.0;
        } else {
            const double err =
                std::hypot(item.sample.x - lx, item.sample.y - ly, item.sample.z - lz);
            const double yaw_err = shortestAngularDistanceRad(
                quaternionYawRad(item.sample.qx, item.sample.qy, item.sample.qz, item.sample.qw),
                quaternionYawRad(lqx, lqy, lqz, lqw));
            double checked_yaw;
            position_distance_.headings_observable =
                tryQuaternionToYaw(item.sample.qx, item.sample.qy, item.sample.qz, item.sample.qw, checked_yaw) &&
                tryQuaternionToYaw(lqx, lqy, lqz, lqw, checked_yaw);
            position_distance_.optical_seq = item.sample.seq;
            position_distance_.local_bracket_end_seq = bracket_end_seq;
            position_distance_.local_target_ns = static_cast<uint64_t>(item.t_target_ns);
            position_distance_.metres = err;
            position_distance_.yaw_error_rad = yaw_err;
            position_distance_.evaluated_at_s = now;
            position_distance_.oldest_receipt_s = std::min(left.rx_s, item.sample.rx_s);
            position_distance_.oldest_receipt_monotonic_s.reset();
            if (left.received_monotonic && item.sample.received_monotonic &&
                sd.last_valid_local_rx_monotonic_s && sd.last_valid_vrpn_rx_monotonic_s) {
                position_distance_.oldest_receipt_monotonic_s =
                    std::min(left.monotonic_rx_s, item.sample.monotonic_rx_s);
            }
            position_distance_.available = std::isfinite(err) && std::isfinite(yaw_err);
            position_distance_.exceeded =
                position_distance_.available && err > cfg.max_aligned_position_error_m;
            position_distance_.yaw_exceeded =
                position_distance_.available && yaw_err > cfg.max_aligned_yaw_error_rad;

            const bool yaw_enforced = controller_config.enable_yaw_control;
            if (!yaw_enforced && position_distance_.yaw_exceeded) {
                const double warn_now =
                    sd.current_monotonic_s > 0.0 ? sd.current_monotonic_s : now;
                if ((warn_now - last_yaw_warn_s_) >= kErrorLogMinIntervalS ||
                    warn_now < last_yaw_warn_s_) {
                    controller_.logWarn(
                        "[HealthMonitor] aligned_yaw_error advisory (enable_yaw_control=false): "
                        "measured=%.1f deg threshold=%.1f deg (warn-only)",
                        yaw_err * 180.0 / kPi, cfg.max_aligned_yaw_error_rad * 180.0 / kPi);
                    last_yaw_warn_s_ = warn_now;
                }
            }

            const bool moderate_breach =
                position_distance_.exceeded || (yaw_enforced && position_distance_.yaw_exceeded);
            if (moderate_breach) {
                const double sample_rx =
                    (item.sample.received_monotonic && item.sample.monotonic_rx_s > 0.0)
                        ? item.sample.monotonic_rx_s : item.sample.rx_s;
                if (!aligned_breach_since_s_ || sample_rx <= aligned_error_last_s_ ||
                    sample_rx - aligned_error_last_s_ > cfg.max_dt_local_pos + 1e-9) {
                    aligned_breach_since_s_ = sample_rx;
                    aligned_error_streak_ = 0;
                }
                if (aligned_error_streak_ < 10) ++aligned_error_streak_;
                aligned_error_last_s_ = sample_rx;
                const int required = std::max(1, cfg.aligned_pose_error_persist_count);
                if (aligned_error_streak_ >= required &&
                    sample_rx - *aligned_breach_since_s_ > cfg.aligned_pose_error_persist_s) {
                    aligned_error_tripped = true;
                    if (position_distance_.exceeded) {
                        aligned_pos_tripped = true;
                        aligned_pos_measured = std::max(aligned_pos_measured, err);
                    }
                    if (yaw_enforced && position_distance_.yaw_exceeded) {
                        aligned_yaw_measured = std::max(aligned_yaw_measured, yaw_err);
                    }
                }
            } else {
                aligned_breach_since_s_.reset();
                aligned_error_streak_ = 0;
                aligned_error_last_s_ = -1.0;
            }
        }
        pending_vrpn_.pop_front();
    }
    if (aligned_error_tripped) {
        if (aligned_pos_tripped) {
            emitSafetySignal(FlightSignal::AlignedPoseError, "aligned_pose_error",
                             aligned_pos_measured, cfg.max_aligned_position_error_m, 0.0);
        } else {
            emitSafetySignal(FlightSignal::AlignedPoseError, "aligned_yaw_error",
                             aligned_yaw_measured, cfg.max_aligned_yaw_error_rad, 0.0);
        }
    }

    // Only real, consecutive rejected arrivals establish a persistent reflection.
    // Timer wakes and coalesced invalid/valid callbacks do not add samples.
    const auto& rejection = sd.mocap_rejection;
    const double rejected_span_s = rejection.last_rx_s - rejection.first_rx_s;
    if (rejection.count >= 3U &&
        rejection.kind != SensorData::MocapRejection::Kind::Invalid &&
        rejected_span_s >= kMocapQuarantineS &&
        cfg.mocap_gross_bounds.outside(rejection.x, rejection.y, rejection.z) &&
        cfg.mocap_gross_bounds.outside(sd.local_x, sd.local_y, sd.local_z) &&
        !isLocalPositionFaulted()) {
        const double violation = worldBoundsOvershoot(cfg.mocap_gross_bounds, rejection.x,
                                                      rejection.y, rejection.z);
        emitSafetySignal(FlightSignal::MocapGrossBounds, "corroborated_mocap_gross_bounds",
                         violation, 0.0, rejected_span_s);
    }
    // Rejected mocap samples never refresh the trusted pose. Its strict 2 s receipt
    // timeout handles persistent invalidity, including silent and frozen streams.

    // Local ingress likewise keeps the last finite pose and immediately retires
    // its pair on a malformed frame. The trusted receipt deadline adjudicates loss.
    // Pose stream staleness checks across all backends (T_stale configurable, default 2.0 s).
    const double local_age =
        (sd.last_valid_local_rx_monotonic_s || sd.last_valid_local_rx_s)
            ? elapsedLivenessS(sd, sd.last_valid_local_rx_monotonic_s, sd.last_valid_local_rx_s, now)
            : sd.local_pos_stats.time_since_last_msg;
    const bool local_timed_out_by_rx =
        hasElapsedLivenessAtLeast(sd, sd.last_valid_local_rx_monotonic_s, sd.last_valid_local_rx_s,
                                  now, cfg.pose_stale_timeout_s, true);
    const bool local_currently_ok = sd.local_pos_stats.is_active && !local_timed_out_by_rx;
    if (ss.was_local_pos_active && !local_currently_ok) {
        emitSafetySignal(FlightSignal::TimeoutLocalPosition, "timeout_local_pose", local_age,
                         cfg.pose_stale_timeout_s, local_age, true);
    }
    ss.was_local_pos_active = local_currently_ok;
    ss.local_pose_timed_out = !local_currently_ok;

    const double vrpn_age =
        (sd.last_valid_vrpn_rx_monotonic_s || sd.last_valid_vrpn_rx_s)
            ? elapsedLivenessS(sd, sd.last_valid_vrpn_rx_monotonic_s, sd.last_valid_vrpn_rx_s, now)
            : sd.vrpn_pose_stats.time_since_last_msg;
    const bool vrpn_timed_out_by_rx =
        hasElapsedLivenessAtLeast(sd, sd.last_valid_vrpn_rx_monotonic_s, sd.last_valid_vrpn_rx_s,
                                  now, cfg.pose_stale_timeout_s, true);
    const bool vrpn_currently_ok = sd.vrpn_pose_stats.is_active && !vrpn_timed_out_by_rx;
    if (ss.was_vrpn_pose_active && !vrpn_currently_ok) {
        emitSafetySignal(FlightSignal::TimeoutVrpnPose, "timeout_vrpn_pose", vrpn_age,
                         cfg.pose_stale_timeout_s, vrpn_age);
    }
    ss.was_vrpn_pose_active = vrpn_currently_ok;
    ss.vrpn_pose_timed_out = !vrpn_currently_ok;

    const bool fused = trackingUsesFusedEstimate(controller_config.tracking_backend);
    const bool paired_pva = usesPairedPvaTracking(controller_config.tracking_backend);
    if (fused && sd.feedback_source == FeedbackSource::RIGID_ESTIMATE) {
        checkSensorActiveEdge(sd.uav_state_estimate_stats, ss.was_uav_state_estimate_active,
                              FlightSignal::TimeoutEstimate, "timeout_state_estimate", 2.5);
    }
    if ((fused && sd.feedback_source == FeedbackSource::MAVROS_LOCAL) || paired_pva) {
        checkSensorActiveEdge(sd.local_velocity_stats, ss.was_local_velocity_active,
                              FlightSignal::TimeoutLocalVelocity, "timeout_local_velocity", 2.5);
    }
    if (sd.requires_calibrated_imu) {
        const auto state = controller_.flightState();
        const bool ground = state == FlightState::Ready || state == FlightState::SelfCheck;
        const double budget = ground ? cfg.timeout_imu : std::max(cfg.timeout_imu, cfg.pose_stale_timeout_s);
        const bool fresh = sd.calibrated_imu_rx_s && !hasElapsedLivenessAtLeast(sd,
            sd.calibrated_imu_monotonic_s, sd.calibrated_imu_rx_s, now, budget, !ground);
        if (ss.was_imu_active && !fresh) {
            const double age = elapsedLivenessS(sd, sd.calibrated_imu_monotonic_s,
                                                sd.calibrated_imu_rx_s, now);
            emitSafetySignal(FlightSignal::TimeoutImu, "timeout_calibrated_imu", age, budget, age);
        }
        ss.was_imu_active = fresh;
    } else if ((fused && sd.feedback_source == FeedbackSource::MAVROS_LOCAL) || paired_pva) {
        checkSensorActiveEdge(sd.imu_stats, ss.was_imu_active, FlightSignal::TimeoutImu,
                              "timeout_imu", 2.5);
    }
    const bool fcu_disconnect_edge =
        sd.fcu_disconnect_count > ss.last_seen_fcu_disconnect_count;
    if (fcu_disconnect_edge) {
        ss.last_seen_fcu_disconnect_count = sd.fcu_disconnect_count;
    }
    const bool fcu_connected_timed_out = hasElapsedLivenessAtLeast(
        sd, sd.last_fcu_connected_rx_monotonic_s, sd.last_fcu_connected_rx_s, now,
        kFcuStateTimeoutS, true);
    const bool fcu_link_ok =
        sd.state_stats.is_active && sd.fcu_connected && !fcu_connected_timed_out;
    if (ss.was_state_active && (fcu_disconnect_edge || !fcu_link_ok)) {
        const bool disconnected = fcu_disconnect_edge || !sd.fcu_connected;
        const double measured =
            disconnected
                ? 0.0
                : ((sd.last_fcu_connected_rx_monotonic_s || sd.last_fcu_connected_rx_s)
                       ? elapsedLivenessS(sd, sd.last_fcu_connected_rx_monotonic_s,
                                          sd.last_fcu_connected_rx_s, now)
                       : sd.state_stats.time_since_last_msg);
        emitSafetySignal(FlightSignal::TimeoutFcuState,
                         disconnected ? "fcu_disconnected" : "timeout_fcu_state", measured,
                         kFcuStateTimeoutS, measured);
    }
    ss.was_state_active = fcu_link_ok;

    const bool control_state_unusable = fused && sensor_checks::isControlStateActive(sd) &&
                                        !sensor_checks::isControlStateUsableForControl(sd);
    if (control_state_unusable && ss.state_estimate_unusable_since < 0.0) {
        ss.state_estimate_unusable_since = sd.current_monotonic_s > 0.0 ? sd.current_monotonic_s : now;
    } else if (!control_state_unusable) {
        ss.state_estimate_unusable_since = -1.0;
    }

    const double liveness_now = sd.current_monotonic_s > 0.0 ? sd.current_monotonic_s : now;
    const double unusable_duration = ss.state_estimate_unusable_since >= 0.0
                                         ? liveness_now - ss.state_estimate_unusable_since : 0.0;
    const double estimator_budget = std::max(cfg.pose_stale_timeout_s, cfg.state_estimate_unusable_trip_delay);
    const bool estimate_unusable_trip =
        control_state_unusable && unusable_duration > estimator_budget;
    if (!ss.state_estimate_unusable && estimate_unusable_trip) {
        emitSafetySignal(FlightSignal::EstimateUnusable, "state_estimate_unusable",
                         unusable_duration, estimator_budget,
                         unusable_duration);
    }
    ss.state_estimate_unusable = estimate_unusable_trip;

    if (sensor_checks::isWorldPoseNew(sd, controller_config.tracking_backend)) {
        const double x = sensor_checks::worldX(sd, controller_config.tracking_backend);
        const double y = sensor_checks::worldY(sd, controller_config.tracking_backend);
        const double z = sensor_checks::worldZ(sd, controller_config.tracking_backend);
        const bool currently_violated = cfg.world_boundary && cfg.world_boundary->control_bounds &&
                                        cfg.world_boundary->control_bounds->outside(x, y, z);
        if (!ss.geofence_violated && currently_violated) {
            const double overshoot =
                worldBoundsOvershoot(*cfg.world_boundary->control_bounds, x, y, z);
            emitSafetySignal(FlightSignal::Geofence, "control_bounds_geofence", overshoot, 0.0,
                             0.0);
        }
        ss.geofence_violated = currently_violated;
    }

    const bool world_vel_new =
        sensor_checks::isWorldPoseNew(sd, controller_config.tracking_backend) ||
        ((sd.feedback_source == FeedbackSource::MAVROS_LOCAL ||
          !trackingUsesFusedEstimate(controller_config.tracking_backend)) &&
         sd.local_velocity_stats.is_new);
    if (world_vel_new) {
        const double vx = sensor_checks::worldVx(sd, controller_config.tracking_backend);
        const double vy = sensor_checks::worldVy(sd, controller_config.tracking_backend);
        const double vz = sensor_checks::worldVz(sd, controller_config.tracking_backend);

        bool xy_exceeded = false;
        double xy_measured = 0.0;
        double xy_threshold = cfg.max_velocity_xy;
        bool z_exceeded = false;
        double z_measured = std::abs(vz);
        double z_threshold = cfg.max_velocity_z;

        if (cfg.world_boundary && cfg.world_boundary->control_velocity_bounds) {
            const auto& vb = *cfg.world_boundary->control_velocity_bounds;
            const bool vx_bad = !std::isfinite(vx) || vx < vb.vx_min || vx > vb.vx_max;
            const bool vy_bad = !std::isfinite(vy) || vy < vb.vy_min || vy > vb.vy_max;
            xy_exceeded = vx_bad || vy_bad;
            if (vx_bad) {
                xy_measured = vx;
                xy_threshold = (!std::isfinite(vx) || vx > vb.vx_max) ? vb.vx_max : vb.vx_min;
            } else if (vy_bad) {
                xy_measured = vy;
                xy_threshold = (!std::isfinite(vy) || vy > vb.vy_max) ? vb.vy_max : vb.vy_min;
            } else {
                xy_measured = std::max(std::abs(vx), std::abs(vy));
                xy_threshold = std::max({std::abs(vb.vx_min), std::abs(vb.vx_max),
                                         std::abs(vb.vy_min), std::abs(vb.vy_max)});
            }

            z_exceeded = !std::isfinite(vz) || vz < vb.vz_min || vz > vb.vz_max;
            z_measured = vz;
            z_threshold = (!std::isfinite(vz) || vz > vb.vz_max) ? vb.vz_max : vb.vz_min;
        } else if (!cfg.require_control_velocity_bounds) {
            const double velocity_xy = std::sqrt(vx * vx + vy * vy);
            xy_measured = velocity_xy;
            xy_threshold = cfg.max_velocity_xy;
            xy_exceeded = !std::isfinite(velocity_xy) || velocity_xy > cfg.max_velocity_xy;

            z_measured = std::abs(vz);
            z_threshold = cfg.max_velocity_z;
            z_exceeded = !std::isfinite(vz) || z_measured > cfg.max_velocity_z;
        } else {
            xy_exceeded = true;
            z_exceeded = true;
            xy_measured = std::sqrt(vx * vx + vy * vy);
            xy_threshold = 0.0;
            z_measured = std::abs(vz);
            z_threshold = 0.0;
        }

        if (!ss.velocity_xy_exceeded && xy_exceeded) {
            emitSafetySignal(FlightSignal::VelocityXY, "velocity_xy_exceeded", xy_measured,
                             xy_threshold, 0.0);
        }
        ss.velocity_xy_exceeded = xy_exceeded;

        if (!ss.velocity_z_exceeded && z_exceeded) {
            emitSafetySignal(FlightSignal::VelocityZ, "velocity_z_exceeded", z_measured,
                             z_threshold, 0.0);
        }
        ss.velocity_z_exceeded = z_exceeded;
    }
}

void HealthMonitorState::onFreshImu(std::vector<FlightSignal>& signals) {
    const auto config = controller_.getConfig();
    const auto& sd = controller_.getSensorData();
    const bool position_command = config.tracking_backend == TrackingBackend::PX4_LOCAL ||
                                  usesPairedPvaTracking(config.tracking_backend);
    if (!position_command && !sd.requires_calibrated_imu) return;
    const auto& setpoint = controller_.getSetpoint();
    // A FORCE payload is in newtons. Only enabled acceleration axes carry a
    // demand in m/s²; the measured IMU envelope below remains independent.
    const bool acceleration_command = position_command && (setpoint.type_mask & kForceBit) == 0U;
    const auto demand = [&](double value, uint16_t ignore_bit) {
        return acceleration_command && (setpoint.type_mask & ignore_bit) == 0U ? value : 0.0;
    };
    // Measured ENU acceleration is gravity-compensated. Only a contiguous
    // calibrated IMU stream accumulates duration; a demand violation is immediate.
    const bool numerical = sd.requires_calibrated_imu && sd.calibrated_imu_monotonic_s.has_value();
    const double rx = sd.calibrated_imu_monotonic_s.value_or(0.0);
    if (numerical) {
        if (!previous_imu_s_ || rx < *previous_imu_s_ || rx - *previous_imu_s_ > config.safety.max_dt_imu) {
            acceleration_xy_since_s_.reset();
            acceleration_z_since_s_.reset();
        }
        previous_imu_s_ = rx;
    }
    const auto check_axis = [&](FlightSignal signal, const char* axis, double requested,
                                double measured, double limit, std::optional<double>& since) {
        if (!numerical || !std::isfinite(measured) || measured <= limit) since.reset();
        else if (!since) since = rx;
        const double duration = since ? rx - *since : 0.0;
        const bool imu_trip = duration > config.safety.pose_stale_timeout_s;
        const bool demand_trip = requested > limit;
        if (!imu_trip && !demand_trip) return;

        const char* source = imu_trip ? (demand_trip ? "demand_and_imu" : "imu") : "demand";
        const double value = imu_trip && demand_trip ? std::max(measured, requested)
                                                    : (imu_trip ? measured : requested);
        last_safety_trigger_ = {true, static_cast<uint32_t>(signal), signal,
            std::string("acc_saturation_") + axis + "_" + source, value, limit,
            imu_trip ? duration : 0.0, controller_.getCurrentTime()};
        controller_.logError("[HealthMonitor] safety_trigger reason=%s measured=%.3f threshold=%.3f duration_s=%.3f",
                             last_safety_trigger_.reason.c_str(), value, limit, last_safety_trigger_.dt_s);
        signals.push_back(signal);
    };
    check_axis(FlightSignal::SaturationXY, "xy", std::hypot(demand(setpoint.ax, kIgnoreAfxBit),
               demand(setpoint.ay, kIgnoreAfyBit)), std::hypot(sd.mavros_world_acceleration.x(),
               sd.mavros_world_acceleration.y()), config.safety.emergencyAccXy(), acceleration_xy_since_s_);
    check_axis(FlightSignal::SaturationZ, "z", std::abs(demand(setpoint.az, kIgnoreAfzBit)),
               std::abs(sd.mavros_world_acceleration.z()), config.safety.emergencyAccZ(),
               acceleration_z_since_s_);
}

void HealthMonitorState::checkSensorActiveEdge(const SensorData::TopicStats& stats,
                                               bool& was_active, FlightSignal signal,
                                               const char* reason, double threshold) {
    const bool currently_active = stats.is_active;
    if (was_active && !currently_active) {
        // A status flag by itself cannot prove a receipt timeout.
        if (!(stats.time_since_last_msg > threshold)) return;
        emitSafetySignal(signal, reason, stats.time_since_last_msg, threshold,
                         stats.time_since_last_msg);
    }
    was_active = currently_active;
}

}  // namespace px4_multirotor_controller
