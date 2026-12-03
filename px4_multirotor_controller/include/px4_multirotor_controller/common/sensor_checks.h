#pragma once

#include <cmath>

#include "px4_multirotor_controller/common/controller_clock.h"
#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "px4_multirotor_controller/common/types.h"

namespace px4_multirotor_controller {
namespace sensor_checks {

constexpr double kAirborneAltitudeThreshold = 0.3;

// Timers are armed in controller time. In physical ROS mode the elapsed interval
// belongs to the steady receipt clock, even after a system-clock adjustment.
inline double livenessDeadline(const SensorData& sensor, double domain_now_s,
                               double domain_receipt_s, double monotonic_receipt_s,
                               double interval_s, bool strict = false) {
    const auto due = strict ? controllerStrictDueAt : controllerDueAt;
    if (!(sensor.current_monotonic_s > 0.0 && monotonic_receipt_s > 0.0) ||
        (domain_now_s == sensor.current_monotonic_s && domain_receipt_s == monotonic_receipt_s)) {
        return due(domain_receipt_s, interval_s);
    }
    const double remaining = due(monotonic_receipt_s, interval_s) - sensor.current_monotonic_s;
    return controllerDueAt(domain_now_s, std::max(0.0, remaining));
}

inline bool isControlStateActive(const SensorData& sensor) {
    return sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.uav_state_estimate_stats.is_active
               : sensor.local_pos_stats.is_active && sensor.local_velocity_stats.is_active &&
                     sensor.imu_stats.is_active;
}

inline bool isControlStateNew(const SensorData& sensor) {
    return sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.uav_state_estimate_stats.is_new
               : sensor.local_pos_stats.is_new || sensor.local_velocity_stats.is_new ||
                     sensor.imu_stats.is_new;
}

inline bool isWorldPoseNew(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) ? isControlStateNew(sensor)
                                              : sensor.local_pos_stats.is_new;
}

inline bool areBaseSensorsActive(const SensorData& sensor) {
    // Battery is Adapter/instrument/rosbag telemetry (W15 / T7). It is not readiness
    // and must not force Landing.
    return isControlStateActive(sensor) && sensor.state_stats.is_active && sensor.fcu_connected;
}

inline bool arePassThroughSensorsActive(const SensorData& sensor) {
    return sensor.local_pos_stats.is_active && !sensor.local_pose_invalid &&
           std::isfinite(sensor.local_x) && std::isfinite(sensor.local_y) &&
           std::isfinite(sensor.local_z) && sensor.local_velocity_stats.is_active &&
           sensor.imu_stats.is_active && sensor.state_stats.is_active && sensor.fcu_connected;
}

inline bool isPairedLocalPvFresh(const SensorData& sensor, double now_s, double timeout_s) {
    if (!sensor.paired_local_pv.has_value() || !sensor.fcu_connected ||
        sensor.fcu_disconnected_for_pv || sensor.paired_local_pv_awaiting_fresh_pose) {
        return false;
    }
    const auto& pv = *sensor.paired_local_pv;
    if (!pv.position.allFinite() || !pv.velocity.allFinite()) {
        return false;
    }
    if (pv.pair_stamp_ns == 0U) {
        return false;
    }
    if (pv.clock_generation != sensor.local_pv_generation) {
        return false;
    }
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
        return false;
    }
    if (std::isfinite(sensor.current_monotonic_s) && sensor.current_monotonic_s > 0.0 &&
        std::isfinite(pv.pair_receipt_monotonic_s) && pv.pair_receipt_monotonic_s > 0.0) {
        const double mono_age_s = sensor.current_monotonic_s - pv.pair_receipt_monotonic_s;
        return mono_age_s >= -1.0e-6 && mono_age_s <= timeout_s;
    }
    if (!std::isfinite(now_s) || !std::isfinite(pv.rx_s) || pv.rx_s <= 0.0) {
        return false;
    }
    const double age_s = now_s - pv.rx_s;
    return age_s >= -1.0e-6 && age_s <= timeout_s;
}

inline bool isPoseStreamReady(const SensorData::TopicStats& stats, bool invalid,
                              double x, double y, double z,
                              double qx, double qy, double qz, double qw) {
    if (!stats.is_active || invalid || !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(z) || !std::isfinite(qx) || !std::isfinite(qy) ||
        !std::isfinite(qz) || !std::isfinite(qw)) {
        return false;
    }
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    return std::isfinite(norm) && std::abs(norm - 1.0) <= 0.05;
}

inline bool areCanonicalPosesReady(const SensorData& sensor) {
    return isPoseStreamReady(sensor.local_pos_stats, sensor.local_pose_invalid,
                             sensor.local_x, sensor.local_y, sensor.local_z,
                             sensor.local_qx, sensor.local_qy, sensor.local_qz,
                             sensor.local_qw) &&
           isPoseStreamReady(sensor.vrpn_pose_stats, sensor.vrpn_pose_invalid,
                             sensor.vrpn_x, sensor.vrpn_y, sensor.vrpn_z,
                             sensor.vrpn_qx, sensor.vrpn_qy, sensor.vrpn_qz,
                             sensor.vrpn_qw);
}

inline bool isStateEstimateUsableForControl(const SensorData& sensor, bool allow_mocap_coasting = false) {
    constexpr uint32_t kBlockingFlags =
        state_estimate::FLAG_IMU_MISSING | state_estimate::FLAG_VRPN_MISSING |
        state_estimate::FLAG_IMU_STALE | state_estimate::FLAG_VRPN_STALE |
        state_estimate::FLAG_IMU_RATE_LOW | state_estimate::FLAG_VRPN_RATE_LOW |
        state_estimate::FLAG_TIME_JUMP | state_estimate::FLAG_FAULT |
        state_estimate::FLAG_EXTRINSIC_UNVERIFIED | state_estimate::FLAG_INVALID_IMU |
        state_estimate::FLAG_INVALID_VRPN | state_estimate::FLAG_VRPN_FAULT |
        state_estimate::FLAG_FILTER_IMU_ONLY;
    constexpr uint32_t kMocapFlags = state_estimate::FLAG_VRPN_MISSING | state_estimate::FLAG_VRPN_STALE |
        state_estimate::FLAG_VRPN_RATE_LOW | state_estimate::FLAG_INVALID_VRPN |
        state_estimate::FLAG_VRPN_FAULT | state_estimate::FLAG_FILTER_IMU_ONLY;
    const uint32_t blocking = allow_mocap_coasting ? kBlockingFlags & ~kMocapFlags : kBlockingFlags;
    const bool state_ok = sensor.uav_state_estimator_state == state_estimate::STATE_RUNNING ||
                          sensor.uav_state_estimator_state == state_estimate::STATE_COASTING;
    return sensor.uav_state_estimate_stats.is_active && state_ok &&
           (sensor.uav_state_estimator_flags & blocking) == 0u;
}

inline bool isControlStateUsableForControl(const SensorData& sensor, bool allow_mocap_coasting = false) {
    if (sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE)
        return isStateEstimateUsableForControl(sensor, allow_mocap_coasting);
    const double norm2 = sensor.local_qx * sensor.local_qx + sensor.local_qy * sensor.local_qy +
                         sensor.local_qz * sensor.local_qz + sensor.local_qw * sensor.local_qw;
    const bool trusted_pose = !sensor.local_pose_invalid ||
        (allow_mocap_coasting && sensor.last_valid_local_rx_s.has_value());
    return isControlStateActive(sensor) && trusted_pose && sensor.mavros_inertial_valid &&
           std::isfinite(sensor.local_x) && std::isfinite(sensor.local_y) &&
           std::isfinite(sensor.local_z) && std::isfinite(sensor.local_vx) &&
           std::isfinite(sensor.local_vy) && std::isfinite(sensor.local_vz) &&
           std::isfinite(norm2) && norm2 > 1.0e-18;
}

inline bool areSensorsAllActive(const SensorData& sensor) {
    return areBaseSensorsActive(sensor) && isControlStateUsableForControl(sensor);
}

inline bool areSensorsReady(const SensorData& sensor, TrackingBackend backend) {
    if (!areCanonicalPosesReady(sensor)) {
        return false;
    }
    if (!trackingUsesFusedEstimate(backend)) {
        return arePassThroughSensorsActive(sensor);
    }
    return areSensorsAllActive(sensor);
}

inline double worldX(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.x
               : sensor.local_x;
}

inline double worldY(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.y
               : sensor.local_y;
}

inline double worldZ(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.z
               : sensor.local_z;
}

inline double worldVx(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.vx
               : sensor.local_vx;
}

inline double worldVy(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.vy
               : sensor.local_vy;
}

inline double worldVz(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.vz
               : sensor.local_vz;
}

// Same declared control frame and feedback source as world position/velocity.
inline double worldQx(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.qx
               : sensor.local_qx;
}
inline double worldQy(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.qy
               : sensor.local_qy;
}
inline double worldQz(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.qz
               : sensor.local_qz;
}
inline double worldQw(const SensorData& sensor, TrackingBackend backend) {
    return trackingUsesFusedEstimate(backend) &&
                   sensor.feedback_source == FeedbackSource::RIGID_ESTIMATE
               ? sensor.qw
               : sensor.local_qw;
}

inline bool isFcuConnected(const SensorData& sensor) {
    return sensor.fcu_connected;
}

inline bool isFcuArmed(const SensorData& sensor) {
    return sensor.fcu_armed;
}

inline bool hasManualInput(const SensorData& sensor) {
    return sensor.fcu_manual_input;
}

inline bool isOffboardMode(const SensorData& sensor) {
    return sensor.fcu_mode == "OFFBOARD";
}

inline bool isAirborne(const SensorData& sensor, TrackingBackend backend) {
    return sensor.fcu_armed && worldZ(sensor, backend) > kAirborneAltitudeThreshold;
}

}  // namespace sensor_checks
}  // namespace px4_multirotor_controller
