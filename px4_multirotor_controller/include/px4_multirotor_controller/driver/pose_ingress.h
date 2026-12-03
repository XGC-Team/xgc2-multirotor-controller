#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "px4_multirotor_controller/common/types.h"

namespace px4_multirotor_controller {

enum class PoseIngressResult {
    RejectedInvalid = 0,
    AcceptedNonFreshStamp = 1,
    AcceptedFresh = 2,
    AcceptedClockReset = 3,
    RejectedJump = 4,
};

inline bool isPoseIngressAccepted(PoseIngressResult result) {
    return result == PoseIngressResult::AcceptedFresh ||
           result == PoseIngressResult::AcceptedClockReset;
}

constexpr double kPoseClockJumpToleranceS = 0.50;
constexpr double kMocapReacquisitionMaxLocalAgeS = 0.250;
constexpr double kOpticalObservationGapS = 0.400;
constexpr double kPoseMaxRegressedReanchorWindowS = 0.50;
constexpr size_t kPoseMinRegressedAdvancingFrames = SensorData::PoseEpochCandidate::kMinFrames;

inline bool isValidSe3Pose(double x, double y, double z, double qx, double qy, double qz,
                           double qw) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(qx) ||
        !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)) {
        return false;
    }
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    return std::isfinite(norm) && std::abs(norm - 1.0) <= 0.05;
}

inline void pushPoseSample(SensorData::PoseRing& ring, const SensorData::PoseSample& sample) {
    ring.samples[ring.head] = sample;
    ring.head = (ring.head + 1U) % SensorData::PoseRing::kCapacity;
    if (ring.count < SensorData::PoseRing::kCapacity) {
        ++ring.count;
    }
}

inline void recordAcceptedLocalPoseStamp(SensorData& sensor, uint64_t stamp_ns) {
    if (stamp_ns == 0U) {
        return;
    }
    sensor.accepted_local_pose_stamps_ns[sensor.accepted_local_pose_stamp_head] = stamp_ns;
    sensor.accepted_local_pose_stamp_head =
        (sensor.accepted_local_pose_stamp_head + 1U) % SensorData::kAcceptedPoseStampCapacity;
    if (sensor.accepted_local_pose_stamp_count < SensorData::kAcceptedPoseStampCapacity) {
        ++sensor.accepted_local_pose_stamp_count;
    }
}

inline bool isAcceptedLocalPoseStampInCurrentEpoch(const SensorData& sensor, uint64_t stamp_ns) {
    if (stamp_ns == 0U || sensor.accepted_local_pose_stamp_count == 0U) {
        return false;
    }
    const size_t cap = SensorData::kAcceptedPoseStampCapacity;
    const size_t start =
        (sensor.accepted_local_pose_stamp_head + cap - sensor.accepted_local_pose_stamp_count) %
        cap;
    for (size_t i = 0; i < sensor.accepted_local_pose_stamp_count; ++i) {
        if (sensor.accepted_local_pose_stamps_ns[(start + i) % cap] == stamp_ns) {
            return true;
        }
    }
    return false;
}

inline void clearPoseEpochCandidate(SensorData::PoseEpochCandidate& candidate) {
    candidate.count = 0U;
    candidate.forward_jump = false;
}

inline void resetAcceptedPoseStampHistory(SensorData::PoseEpochCandidate& epoch) {
    epoch.recent_head = 0U;
    epoch.recent_count = 0U;
}

inline void rememberAcceptedPoseStamp(SensorData::PoseEpochCandidate& epoch, uint64_t stamp_ns) {
    if (stamp_ns == 0U) {
        return;
    }
    epoch.recent_stamps[epoch.recent_head] = stamp_ns;
    epoch.recent_head =
        (epoch.recent_head + 1U) % SensorData::PoseEpochCandidate::kRecentStampCapacity;
    if (epoch.recent_count < SensorData::PoseEpochCandidate::kRecentStampCapacity) {
        ++epoch.recent_count;
    }
}

inline bool isRecentPoseStamp(const SensorData::PoseEpochCandidate& epoch, uint64_t stamp_ns) {
    if (stamp_ns == 0U || epoch.recent_count == 0U) {
        return false;
    }
    const uint64_t* const begin = epoch.recent_stamps.data();
    return std::find(begin, begin + epoch.recent_count, stamp_ns) != (begin + epoch.recent_count);
}

inline PoseIngressResult advancePoseEpochCandidate(SensorData::PoseEpochCandidate& candidate,
                                                   uint64_t stamp_ns, double rx_sec,
                                                   bool forward_jump, uint64_t retired_last_ns) {
    // Discard expired prefix entries so a delayed first frame never wedges future confirmation.
    while (candidate.count > 0U &&
           (rx_sec - candidate.rx_s[0]) > kPoseMaxRegressedReanchorWindowS) {
        for (size_t i = 1U; i < candidate.count; ++i) {
            candidate.stamp_ns[i - 1U] = candidate.stamp_ns[i];
            candidate.rx_s[i - 1U] = candidate.rx_s[i];
        }
        --candidate.count;
    }

    bool extends = (candidate.count > 0U && candidate.forward_jump == forward_jump);
    if (extends) {
        const uint64_t prev_stamp = candidate.stamp_ns[candidate.count - 1U];
        const double prev_rx = candidate.rx_s[candidate.count - 1U];
        if (stamp_ns <= prev_stamp || rx_sec <= prev_rx) {
            extends = false;
        } else {
            const double d_stamp_s = static_cast<double>(stamp_ns - prev_stamp) * 1e-9;
            const double d_rx_s = rx_sec - prev_rx;
            if ((d_stamp_s - d_rx_s) > kPoseClockJumpToleranceS) {
                extends = false;
            }
        }
    }

    if (!extends) {
        candidate.stamp_ns[0] = stamp_ns;
        candidate.rx_s[0] = rx_sec;
        candidate.count = 1U;
        candidate.forward_jump = forward_jump;
        return PoseIngressResult::AcceptedNonFreshStamp;
    }

    if (candidate.count < SensorData::PoseEpochCandidate::kMinFrames) {
        candidate.stamp_ns[candidate.count] = stamp_ns;
        candidate.rx_s[candidate.count] = rx_sec;
        ++candidate.count;
    } else {
        for (size_t i = 1U; i < SensorData::PoseEpochCandidate::kMinFrames; ++i) {
            candidate.stamp_ns[i - 1U] = candidate.stamp_ns[i];
            candidate.rx_s[i - 1U] = candidate.rx_s[i];
        }
        candidate.stamp_ns[SensorData::PoseEpochCandidate::kMinFrames - 1U] = stamp_ns;
        candidate.rx_s[SensorData::PoseEpochCandidate::kMinFrames - 1U] = rx_sec;
    }

    if (candidate.count >= kPoseMinRegressedAdvancingFrames &&
        (candidate.rx_s[candidate.count - 1U] - candidate.rx_s[0]) <=
            kPoseMaxRegressedReanchorWindowS) {
        candidate.retired_first_ns = candidate.epoch_first_ns;
        candidate.retired_last_ns = retired_last_ns;
        candidate.epoch_first_ns = candidate.stamp_ns[0];
        candidate.reset_started_s = candidate.rx_s[0];
        candidate.reset_confirmed_s = rx_sec;
        resetAcceptedPoseStampHistory(candidate);
        for (size_t i = 0; i < candidate.count; ++i)
            rememberAcceptedPoseStamp(candidate, candidate.stamp_ns[i]);
        clearPoseEpochCandidate(candidate);
        return PoseIngressResult::AcceptedClockReset;
    }
    return PoseIngressResult::AcceptedNonFreshStamp;
}

inline PoseIngressResult evaluatePoseFreshnessAndReanchor(
    bool has_header_stamp, uint64_t stamp_ns, double rx_sec,
    const std::optional<uint64_t>& last_stamp_ns, const std::optional<double>& last_rx_s,
    SensorData::PoseEpochCandidate& candidate) {
    if (!has_header_stamp) {
        clearPoseEpochCandidate(candidate);
        // An established stamped stream cannot shed its stamp to make frozen payloads
        // look fresh. Fully unstamped simulation/bench sources still use receipt cadence.
        if (!last_stamp_ns && (!last_rx_s || rx_sec > *last_rx_s)) {
            return PoseIngressResult::AcceptedFresh;
        }
        return PoseIngressResult::AcceptedNonFreshStamp;
    }

    if (last_rx_s && rx_sec < *last_rx_s) {
        clearPoseEpochCandidate(candidate);
        return PoseIngressResult::AcceptedNonFreshStamp;
    }
    // Rejected arrivals never evict trusted history. Any stamp seen in the recent 128-frame
    // ring cannot corroborate a new epoch, while genuinely advancing unseen timestamps confirm
    // a clock reset on frame 3 even when prior history had sub-microsecond jitter.
    if ((last_stamp_ns && stamp_ns == *last_stamp_ns) ||
        (last_stamp_ns && stamp_ns < *last_stamp_ns && isRecentPoseStamp(candidate, stamp_ns))) {
        clearPoseEpochCandidate(candidate);
        return PoseIngressResult::AcceptedNonFreshStamp;
    }
    if (!last_stamp_ns) {
        candidate.epoch_first_ns = stamp_ns;
        rememberAcceptedPoseStamp(candidate, stamp_ns);
        clearPoseEpochCandidate(candidate);
        return PoseIngressResult::AcceptedFresh;
    }

    if (stamp_ns > *last_stamp_ns) {
        const double d_stamp_s = static_cast<double>(stamp_ns - *last_stamp_ns) * 1e-9;
        const double d_rx_s = last_rx_s ? std::max(0.0, rx_sec - *last_rx_s) : d_stamp_s;
        if ((d_stamp_s - d_rx_s) <= kPoseClockJumpToleranceS) {
            rememberAcceptedPoseStamp(candidate, stamp_ns);
            clearPoseEpochCandidate(candidate);
            return PoseIngressResult::AcceptedFresh;
        }
        // Sudden forward source-stamp jump (e.g., interleaved pre-reset epoch packet or forward
        // TIMESYNC step): quarantine until 3 strictly advancing frames corroborate the new epoch.
        return advancePoseEpochCandidate(candidate, stamp_ns, rx_sec, true, *last_stamp_ns);
    }

    // Backward source-stamp step of any magnitude (e.g., MAVROS TIMESYNC regression): quarantine
    // until 3 strictly advancing frames in both stamp and receipt time within the sliding window
    // corroborate a genuine new clock epoch (blocking 1-frame glitches and 2-stamp replays).
    return advancePoseEpochCandidate(candidate, stamp_ns, rx_sec, false, *last_stamp_ns);
}

inline void invalidatePairedLocalPvState(SensorData& sensor, bool await_fresh_pose = true,
                                         bool reset_stamp_watermark = false,
                                         bool advance_epoch = true) {
    sensor.paired_local_pv.reset();
    ++sensor.local_pv_generation;
    if (reset_stamp_watermark) {
        sensor.last_paired_local_pv_stamp_ns.reset();
    }
    if (advance_epoch) {
        ++sensor.local_pose_epoch;
        sensor.accepted_local_pose_stamp_head = 0U;
        sensor.accepted_local_pose_stamp_count = 0U;
        sensor.min_paired_local_pv_stamp_ns.reset();
    }
    if (await_fresh_pose) {
        sensor.paired_local_pv_awaiting_fresh_pose = true;
    }
}

inline void ingestFcuConnection(SensorData& sensor, bool connected, double domain_rx_s,
                                double liveness_rx_s) {
    sensor.fcu_connected = connected;
    if (connected) {
        sensor.last_fcu_connected_rx_s = domain_rx_s;
        sensor.last_fcu_connected_rx_monotonic_s = liveness_rx_s;
        sensor.fcu_disconnected_for_pv = false;
    } else if (!sensor.fcu_disconnected_for_pv) {
        ++sensor.fcu_disconnect_count;
        sensor.fcu_disconnected_for_pv = true;
        invalidatePairedLocalPvState(sensor);
    }
}

inline PoseIngressResult ingestLocalPoseSample(SensorData& sensor, uint32_t stamp_sec,
                                               uint32_t stamp_nsec, double rx_sec, double x,
                                               double y, double z, double qx, double qy,
                                               double qz, double qw,
                                               double monotonic_rx_sec = 0.0) {
    if (!isValidSe3Pose(x, y, z, qx, qy, qz, qw)) {
        sensor.local_pose_invalid = true;
        ++sensor.local_pose_invalid_count;
        invalidatePairedLocalPvState(sensor, true, false, true);
        return PoseIngressResult::RejectedInvalid;
    }
    const bool has_header_stamp = (stamp_sec != 0U || stamp_nsec != 0U);
    const uint64_t stamp_ns =
        static_cast<uint64_t>(stamp_sec) * 1000000000ULL + static_cast<uint64_t>(stamp_nsec);
    const bool has_monotonic_rx = std::isfinite(monotonic_rx_sec) && monotonic_rx_sec > 0.0;
    const double liveness_rx = has_monotonic_rx ? monotonic_rx_sec : rx_sec;
    const auto& last_liveness_rx = has_monotonic_rx && sensor.last_valid_local_rx_monotonic_s.has_value()
                                       ? sensor.last_valid_local_rx_monotonic_s
                                       : sensor.last_valid_local_rx_s;
    const PoseIngressResult result = evaluatePoseFreshnessAndReanchor(
        has_header_stamp, stamp_ns, liveness_rx, sensor.last_valid_local_stamp_ns,
        last_liveness_rx, sensor.local_epoch_candidate);

    if (!isPoseIngressAccepted(result)) {
        ++sensor.local_stamp_anomaly_count;
        return PoseIngressResult::AcceptedNonFreshStamp;
    }

    SensorData::PoseSample sample;
    sample.seq = ++sensor.local_pose_seq;
    sample.stamp_ns = stamp_ns;
    sample.stamp_s = static_cast<double>(stamp_sec) + static_cast<double>(stamp_nsec) * 1e-9;
    sample.rx_s = rx_sec;
    sample.monotonic_rx_s = has_monotonic_rx ? monotonic_rx_sec : 0.0;
    sample.received_monotonic = has_monotonic_rx;
    sample.has_header_stamp = has_header_stamp;
    sample.clock_reset = (result == PoseIngressResult::AcceptedClockReset);
    sample.x = x;
    sample.y = y;
    sample.z = z;
    sample.qx = qx;
    sample.qy = qy;
    sample.qz = qz;
    sample.qw = qw;
    pushPoseSample(sensor.local_pose_ring, sample);

    if (result == PoseIngressResult::AcceptedClockReset) {
        ++sensor.local_clock_reset_count;
        invalidatePairedLocalPvState(sensor, false, true, true);
        if (has_header_stamp) {
            sensor.min_paired_local_pv_stamp_ns = stamp_ns;
        }
    }

    sensor.local_pose_invalid = false;
    if (sensor.paired_local_pv_awaiting_fresh_pose && !sensor.fcu_disconnected_for_pv) {
        sensor.paired_local_pv_awaiting_fresh_pose = false;
        if (has_header_stamp) {
            sensor.min_paired_local_pv_stamp_ns = stamp_ns;
        }
    }
    if (has_header_stamp) {
        recordAcceptedLocalPoseStamp(sensor, stamp_ns);
    }

    sensor.local_x = x;
    sensor.local_y = y;
    sensor.local_z = z;
    sensor.local_qx = qx;
    sensor.local_qy = qy;
    sensor.local_qz = qz;
    sensor.local_qw = qw;
    sensor.last_valid_local_rx_s = rx_sec;
    if (std::isfinite(monotonic_rx_sec) && monotonic_rx_sec > 0.0) {
        sensor.last_valid_local_rx_monotonic_s = monotonic_rx_sec;
    }
    if (has_header_stamp) {
        sensor.last_valid_local_stamp_ns = stamp_ns;
    }
    return result;
}

// A rejected sample must never replace the spatial baseline or refresh pose liveness.
inline void noteMocapRejection(SensorData& sensor, SensorData::MocapRejection::Kind kind,
                               double rx_s, double measured, double limit,
                               double x, double y, double z) {
    auto& fault = sensor.mocap_rejection;
    if (!fault.count || rx_s < fault.last_rx_s) {
        fault.count = 0;
        fault.first_rx_s = rx_s;
    }
    if (fault.count < 3U) ++fault.count;
    fault.kind = kind;
    fault.last_rx_s = rx_s;
    fault.measured = measured;
    fault.limit = limit;
    fault.x = x;
    fault.y = y;
    fault.z = z;
    sensor.vrpn_pose_invalid = true;
}

inline PoseIngressResult ingestVrpnPoseSample(SensorData& sensor, uint32_t stamp_sec,
                                              uint32_t stamp_nsec, double rx_sec, double x,
                                              double y, double z, double qx, double qy,
                                              double qz, double qw,
                                              double monotonic_rx_sec = 0.0,
                                              double position_jump_threshold = 1.0) {
    using Kind = SensorData::MocapRejection::Kind;
    const bool has_monotonic_rx = std::isfinite(monotonic_rx_sec) && monotonic_rx_sec > 0.0;
    const double liveness_rx = has_monotonic_rx ? monotonic_rx_sec : rx_sec;
    if (!isValidSe3Pose(x, y, z, qx, qy, qz, qw)) {
        noteMocapRejection(sensor, Kind::Invalid, liveness_rx, 1.0, 0.0, x, y, z);
        ++sensor.vrpn_pose_invalid_count;
        return PoseIngressResult::RejectedInvalid;
    }
    const bool has_header_stamp = stamp_sec != 0U || stamp_nsec != 0U;
    const uint64_t stamp_ns =
        static_cast<uint64_t>(stamp_sec) * 1000000000ULL + static_cast<uint64_t>(stamp_nsec);
    const PoseIngressResult result = evaluatePoseFreshnessAndReanchor(
        has_header_stamp, stamp_ns, liveness_rx, sensor.vrpn_raw_stamp_ns,
        sensor.vrpn_raw_rx_s, sensor.vrpn_epoch_candidate);

    if (!isPoseIngressAccepted(result)) {
        ++sensor.vrpn_stamp_anomaly_count;
        return PoseIngressResult::AcceptedNonFreshStamp;
    }

    const auto raw_rx = sensor.vrpn_raw_rx_s;
    const auto raw_stamp = sensor.vrpn_raw_stamp_ns;
    sensor.vrpn_raw_rx_s = liveness_rx;
    if (has_header_stamp) sensor.vrpn_raw_stamp_ns = stamp_ns;
    if (result == PoseIngressResult::AcceptedClockReset) {
        ++sensor.vrpn_clock_reset_count;
        sensor.vrpn_pending_clock_reset = true;
    }
    if (raw_rx && sensor.vrpn_pose_ring.count) {
        const auto& ring = sensor.vrpn_pose_ring;
        const auto& good = ring.samples[(ring.head + ring.kCapacity - 1U) % ring.kCapacity];
        // Compare to the last trusted spatial sample, with the actual interval between
        // raw frames. Repeated outliers cannot grow their own permitted displacement.
        double dt = liveness_rx - *raw_rx;
        if (has_header_stamp && raw_stamp && stamp_ns > *raw_stamp &&
            result != PoseIngressResult::AcceptedClockReset) {
            dt = static_cast<double>(stamp_ns - *raw_stamp) * 1e-9;
        }
        const auto displacement = [x, y, z](double px, double py, double pz) {
            return std::max({std::abs(x - px), std::abs(y - py), std::abs(z - pz)});
        };
        const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        const auto angle = [&](double px, double py, double pz, double pw) {
            const double previous_norm = std::sqrt(px * px + py * py + pz * pz + pw * pw);
            if (!std::isfinite(previous_norm) || previous_norm < 1e-9)
                return std::numeric_limits<double>::infinity();
            const double dot = (qx * px + qy * py + qz * pz + qw * pw) / (norm * previous_norm);
            return 2.0 * std::acos(std::clamp(std::abs(dot), 0.0, 1.0));
        };
        constexpr double rad = 3.14159265358979323846 / 180.0;
        const double base_position_jump =
            (std::isfinite(position_jump_threshold) && position_jump_threshold > 0.0)
                ? position_jump_threshold
                : 1.0;
        const auto max_position = [base_position_jump](double seconds) {
            return base_position_jump + 6.0 * seconds;
        };
        const auto max_angle = [rad](double seconds) {
            return std::max(15.0, 10.0 + 300.0 * seconds) * rad;
        };
        const double travel = displacement(good.x, good.y, good.z);
        const double rotation = angle(good.qx, good.qy, good.qz, good.qw);
        const double raw_gap = liveness_rx - *raw_rx;
        // After a gap, a long source interval describes possible travel, not
        // proof of where this first observation belongs.
        const bool new_gap = std::max(raw_gap, dt) > kOpticalObservationGapS + 1e-9;
        const bool reacquiring = new_gap || sensor.optical_reacquisition.has_value();
        const double comparison_dt = reacquiring ? std::clamp(dt, 0.0, kMocapReacquisitionMaxLocalAgeS)
                                                     : std::max(0.0, dt);
        const double pos_limit = max_position(comparison_dt);
        const double att_limit = max_angle(comparison_dt);
        if (reacquiring || travel > pos_limit || rotation > att_limit) {
            const auto& local_rx = has_monotonic_rx && sensor.last_valid_local_rx_monotonic_s
                                     ? sensor.last_valid_local_rx_monotonic_s : sensor.last_valid_local_rx_s;
            const double since_good = (has_monotonic_rx && good.received_monotonic)
                                          ? (monotonic_rx_sec - good.monotonic_rx_s)
                                          : (rx_sec - good.rx_s);
            const bool plausible = since_good > 0.0 &&
                travel <= max_position(since_good) && rotation <= max_angle(since_good);
            const bool fresh_local = !sensor.local_pose_invalid && sensor.local_pos_stats.is_active &&
                local_rx && liveness_rx >= *local_rx &&
                liveness_rx - *local_rx <= kMocapReacquisitionMaxLocalAgeS;
            const bool local_agrees = fresh_local &&
                displacement(sensor.local_x, sensor.local_y, sensor.local_z) <= pos_limit &&
                angle(sensor.local_qx, sensor.local_qy, sensor.local_qz, sensor.local_qw) <= att_limit;
            const auto& prev = sensor.optical_reacquisition;
            // Accept 2 consistent optical frames on post-gap recovery without an EKF
            // local-veto lock, so drifted EKF cannot reject recovering optical mocap.
            const bool prev_monotonic = prev && has_monotonic_rx && prev->received_monotonic;
            const bool optical_advancing =
                prev && (prev_monotonic ? (monotonic_rx_sec > prev->monotonic_rx_s)
                                        : (rx_sec > prev->rx_s));
            const double optical_dt =
                optical_advancing ? (prev_monotonic ? (monotonic_rx_sec - prev->monotonic_rx_s)
                                                    : (rx_sec - prev->rx_s))
                                  : 0.0;
            const bool optical_agrees = optical_advancing &&
                optical_dt <= kPoseMaxRegressedReanchorWindowS &&
                displacement(prev->x, prev->y, prev->z) <= max_position(optical_dt) &&
                angle(prev->qx, prev->qy, prev->qz, prev->qw) <= max_angle(optical_dt);
            const bool recovered_by_optical = reacquiring && optical_agrees;
            const bool recovered_by_local =
                plausible && (reacquiring || sensor.mocap_rejection.count > 0U) && local_agrees;
            if (!recovered_by_optical && !recovered_by_local) {
                if (reacquiring) {
                    SensorData::PoseSample candidate{};
                    candidate.rx_s = rx_sec;
                    candidate.monotonic_rx_s = has_monotonic_rx ? monotonic_rx_sec : 0.0;
                    candidate.received_monotonic = has_monotonic_rx;
                    candidate.x = x; candidate.y = y; candidate.z = z;
                    candidate.qx = qx; candidate.qy = qy; candidate.qz = qz; candidate.qw = qw;
                    sensor.optical_reacquisition = candidate;
                }
                const bool position_jump = travel > pos_limit;
                noteMocapRejection(sensor, position_jump ? Kind::PositionJump : Kind::AttitudeJump,
                                   liveness_rx, position_jump ? travel : rotation,
                                   position_jump ? pos_limit : att_limit, x, y, z);
                return PoseIngressResult::RejectedJump;
            }
        }
    }
    sensor.optical_reacquisition.reset();

    SensorData::PoseSample sample;
    sample.seq = ++sensor.vrpn_pose_seq;
    sample.stamp_ns = stamp_ns;
    sample.stamp_s = static_cast<double>(stamp_sec) + static_cast<double>(stamp_nsec) * 1e-9;
    sample.rx_s = rx_sec;
    sample.monotonic_rx_s = has_monotonic_rx ? monotonic_rx_sec : 0.0;
    sample.received_monotonic = has_monotonic_rx;
    sample.has_header_stamp = has_header_stamp;
    sample.clock_reset = sensor.vrpn_pending_clock_reset;
    sensor.vrpn_pending_clock_reset = false;
    sample.x = x;
    sample.y = y;
    sample.z = z;
    sample.qx = qx;
    sample.qy = qy;
    sample.qz = qz;
    sample.qw = qw;
    pushPoseSample(sensor.vrpn_pose_ring, sample);

    sensor.mocap_rejection = {};

    sensor.vrpn_pose_invalid = false;

    sensor.vrpn_x = x;
    sensor.vrpn_y = y;
    sensor.vrpn_z = z;
    sensor.vrpn_qx = qx;
    sensor.vrpn_qy = qy;
    sensor.vrpn_qz = qz;
    sensor.vrpn_qw = qw;
    sensor.last_valid_vrpn_rx_s = rx_sec;
    if (std::isfinite(monotonic_rx_sec) && monotonic_rx_sec > 0.0) {
        sensor.last_valid_vrpn_rx_monotonic_s = monotonic_rx_sec;
    }
    if (has_header_stamp) {
        sensor.last_valid_vrpn_stamp_ns = stamp_ns;
    }
    return result;
}

}  // namespace px4_multirotor_controller
