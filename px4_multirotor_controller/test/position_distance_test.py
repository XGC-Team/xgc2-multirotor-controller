#!/usr/bin/env python3
"""Compile the production HealthMonitor against deterministic sensor boundaries.

Only ROS/controller/FSM boundaries are doubled. This does not run the full FSM,
ROS transport, MAVLink services, SITL, or a vehicle. The catkin runtime test covers
actual DroneController/FSM transitions separately.
"""
from pathlib import Path
import os
import re
import shlex
import shutil
import subprocess
import tempfile
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
SUPPORT = r'''
#pragma once
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "px4_multirotor_controller/common/world_boundary.h"
#include "px4_multirotor_controller/common/controller_clock.h"
#include "px4_multirotor_controller/common/time.h"
namespace px4_multirotor_controller {
enum class FlightSignal : uint32_t;
enum class FlightState : uint32_t { SelfCheck = 1, Ready = 2, TakeoffArmRequest = 5, Hover = 7, Custom1 = 8, Landing = 9 };
enum class TrackingBackend { PX4_LOCAL, NMPC, DFBC };
enum class FeedbackSource { RIGID_ESTIMATE, MAVROS_LOCAL };
inline bool trackingUsesFusedEstimate(TrackingBackend backend) {
    return backend != TrackingBackend::PX4_LOCAL;
}
inline bool usesPairedPvaTracking(TrackingBackend) { return false; }
constexpr double kSensorHeartbeatTimeoutS = 2.5;
struct SensorData {
    FeedbackSource feedback_source{FeedbackSource::RIGID_ESTIMATE};
    struct TopicStats { bool is_active{true}; bool is_new{false}; double time_since_last_msg{0}; Time last_message_time, last_liveness_time; };
    TopicStats vrpn_pose_stats, local_pos_stats, local_velocity_stats, uav_state_estimate_stats, state_stats, imu_stats;
    double vrpn_x{0}, vrpn_y{0}, vrpn_z{0}, vrpn_qx{0}, vrpn_qy{0}, vrpn_qz{0}, vrpn_qw{1};
    double local_x{0}, local_y{0}, local_z{0}, local_qx{0}, local_qy{0}, local_qz{0}, local_qw{1};
    double local_vx{0}, local_vy{0}, local_vz{0}, x{0}, y{0}, z{0}, vx{0}, vy{0}, vz{0};
    bool usable{true};
    bool fcu_connected{true};
    bool requires_calibrated_imu{false}, mavros_inertial_valid{false};
    std::optional<double> calibrated_imu_rx_s, calibrated_imu_monotonic_s;
    struct { double x() const {return 0;} double y() const {return 0;} double z() const {return 0;} } mavros_world_acceleration;
    std::optional<uint64_t> vrpn_raw_stamp_ns;
    std::optional<double> vrpn_raw_rx_s;
    bool vrpn_pending_clock_reset{false};
    struct MocapRejection {
        enum class Kind { Invalid, PositionJump, AttitudeJump };
        Kind kind{Kind::Invalid};
        unsigned count{0};
        double first_rx_s{0}, last_rx_s{0}, measured{0}, limit{0}, x{0}, y{0}, z{0};
    } mocap_rejection;
    double current_monotonic_s{0.0};
    std::optional<double> last_fcu_connected_rx_s, last_fcu_connected_rx_monotonic_s;
    uint64_t fcu_disconnect_count{0};
    struct LocalPv {
        std::array<double, 3> position{0, 0, 0};
        std::array<double, 3> velocity{0, 0, 0};
        double rx_s{0.0};
        uint64_t pair_stamp_ns{0};
        uint64_t clock_generation{0};
        double pair_receipt_monotonic_s{0.0};
    };
    std::optional<LocalPv> paired_local_pv;
    uint64_t local_pv_generation{0};
    uint64_t local_pose_epoch{0};
    static constexpr size_t kAcceptedPoseStampCapacity = 32;
    std::array<uint64_t, kAcceptedPoseStampCapacity> accepted_local_pose_stamps_ns{};
    size_t accepted_local_pose_stamp_head{0}, accepted_local_pose_stamp_count{0};
    bool paired_local_pv_awaiting_fresh_pose{false};
    bool fcu_disconnected_for_pv{false};
    std::optional<uint64_t> last_paired_local_pv_stamp_ns;
    std::optional<uint64_t> min_paired_local_pv_stamp_ns;
    bool local_pose_invalid{false}, vrpn_pose_invalid{false};
    uint64_t local_pose_invalid_count{0}, vrpn_pose_invalid_count{0};
    uint64_t local_clock_reset_count{0}, vrpn_clock_reset_count{0};
    uint64_t local_stamp_anomaly_count{0}, vrpn_stamp_anomaly_count{0};
    std::optional<double> last_valid_local_rx_s, last_valid_vrpn_rx_s;
    std::optional<double> last_valid_local_rx_monotonic_s, last_valid_vrpn_rx_monotonic_s;
    std::optional<uint64_t> last_valid_local_stamp_ns, last_valid_vrpn_stamp_ns;
    struct PoseEpochCandidate {
        static constexpr size_t kMinFrames = 3;
        static constexpr size_t kRecentStampCapacity = 128;
        std::array<uint64_t, kRecentStampCapacity> recent_stamps{};
        size_t recent_head{0};
        size_t recent_count{0};
        uint64_t epoch_first_ns{0}, retired_first_ns{0}, retired_last_ns{0};
        double reset_started_s{-1.0}, reset_confirmed_s{-1.0};
        std::array<uint64_t, kMinFrames> stamp_ns{};
        std::array<double, kMinFrames> rx_s{};
        size_t count{0};
        bool forward_jump{false};
    };
    PoseEpochCandidate local_epoch_candidate, vrpn_epoch_candidate;
    struct PoseSample {
        uint64_t seq{0}, stamp_ns{0};
        double stamp_s{0}, rx_s{0}, monotonic_rx_s{0};
        bool received_monotonic{false};
        bool has_header_stamp{false};
        bool clock_reset{false};
        double x{0}, y{0}, z{0}, qx{0}, qy{0}, qz{0}, qw{1};
    };
    struct PoseRing {
        static constexpr size_t kCapacity = 64;
        std::array<PoseSample, kCapacity> samples{};
        size_t head{0}, count{0};
    };
    std::optional<PoseSample> optical_reacquisition;
    uint64_t local_pose_seq{0}, vrpn_pose_seq{0};
    PoseRing local_pose_ring, vrpn_pose_ring;
};
struct ControllerConfig {
    std::string pose_source{"simulation"};
    TrackingBackend tracking_backend{TrackingBackend::PX4_LOCAL};
    bool enable_yaw_control{false};
    struct Safety {
        std::optional<WorldBoundary> world_boundary;
        bool require_control_velocity_bounds{false};
        double pose_stale_timeout_s{2.0}, timeout_imu{1.5}, max_dt_imu{0.1};
        WorldControlBounds mocap_gross_bounds{-100.0, 100.0, -50.0, 50.0, -5.0, 10.0};
        double localization_delay_s{0.0};
        double max_aligned_position_error_m{0.70};
        double max_aligned_yaw_error_rad{45.0 * 3.14159265358979323846 / 180.0};
        int aligned_pose_error_persist_count{2};
        double aligned_pose_error_persist_s{0.500};
        double max_pairing_gap_s{0.100}, ground_alignment_max_lag_s{0.500}, max_dt_local_pos{0.2};
        double paired_local_pv_timeout_s{0.50};
        double max_velocity_xy{5}, max_velocity_z{2};
        double acc_saturation_xy{6}, acc_saturation_z{4.5}, emergency_acc_xy{10}, emergency_acc_z{8}, state_estimate_unusable_trip_delay{.15};
        double emergencyAccXy() const { return std::max(emergency_acc_xy, acc_saturation_xy); }
        double emergencyAccZ() const { return std::max(emergency_acc_z, acc_saturation_z); }
    } safety;
};
constexpr uint16_t kIgnoreAfxBit{64}, kIgnoreAfyBit{128}, kIgnoreAfzBit{256}, kForceBit{512};
struct Setpoint { double ax{0}, ay{0}, az{0}; uint16_t type_mask{0}; };
struct DroneController {
    SensorData sensor;
    ControllerConfig config;
    Setpoint setpoint;
    FlightState current_state{FlightState::Ready};
    double now{100.0};
    std::vector<FlightSignal> signals;
    unsigned warn_count{0};
    void emitFlightSignal(FlightSignal signal) { signals.push_back(signal); }
    FlightState flightState() const { return current_state; }
    const SensorData& getSensorData() const { return sensor; }
    const ControllerConfig& getConfig() const { return config; }
    const Setpoint& getSetpoint() const { return setpoint; }
    double getCurrentTime() const { return now; }
    template<class... Args> void logWarn(const char*, Args...) { ++warn_count; }
    template<class... Args> void logError(const char*, Args...) const {}
};
namespace event_type {
constexpr uint32_t ALTCTL_READY=16, OFFBOARD_READY=17, ARM_READY=18, ALTITUDE_REACHED=10;
constexpr uint32_t TAKEOFF_TIMEOUT=15, REFERENCE_TRAJECTORY_FINISHED=19, TOUCHDOWN=13;
constexpr uint32_t SAFE_TIMEOUT_UAV_STATE_ESTIMATE = 27, SAFE_TIMEOUT_STATE = 23;
constexpr uint32_t SAFE_TIMEOUT_LOCAL_POS=20, SAFE_TIMEOUT_LOCAL_VELOCITY=21, SAFE_TIMEOUT_IMU=22;
constexpr uint32_t SAFE_UAV_STATE_ESTIMATE_UNUSABLE = 28, SAFE_GEOFENCE_VIOLATION = 40;
constexpr uint32_t SAFE_VELOCITY_XY_EXCEEDED = 41, SAFE_VELOCITY_Z_EXCEEDED = 42;
constexpr uint32_t SAFE_CONTROL_SATURATION_XY = 43, SAFE_CONTROL_SATURATION_Z = 44;
constexpr uint32_t SAFE_POSITION_JUMP = 47, SAFE_VRPN_POSITION_JUMP = 49;
constexpr uint32_t SAFE_TIMEOUT_VRPN_POSE = 50, SAFE_VRPN_POSE_INVALID = 51;
constexpr uint32_t SAFE_LOCAL_POSE_INVALID = 52, SAFE_MOCAP_GROSS_BOUNDS_VIOLATION = 53;
constexpr uint32_t SAFE_ALIGNED_POSE_ERROR_EXCEEDED = 54, SAFE_LOCAL_GROSS_BOUNDS_VIOLATION = 55;
}
namespace sensor_checks {
inline double livenessDeadline(const SensorData&, double, double receipt, double,
                               double interval, bool strict = false) {
    return strict ? controllerStrictDueAt(receipt, interval) : controllerDueAt(receipt, interval);
}
inline bool isPairedLocalPvFresh(const SensorData&, double, double) { return false; }
inline bool isControlStateActive(const SensorData& s) { return s.uav_state_estimate_stats.is_active; }
inline bool isControlStateUsableForControl(const SensorData& s) { return s.usable; }
inline bool isWorldPoseNew(const SensorData& s, TrackingBackend b) {
    return trackingUsesFusedEstimate(b) ? s.uav_state_estimate_stats.is_new : s.local_pos_stats.is_new;
}
inline double worldX(const SensorData& s, TrackingBackend b) {
    return trackingUsesFusedEstimate(b) ? s.x : s.local_x;
}
inline double worldY(const SensorData& s, TrackingBackend b) {
    return trackingUsesFusedEstimate(b) ? s.y : s.local_y;
}
inline double worldZ(const SensorData& s, TrackingBackend b) {
    return trackingUsesFusedEstimate(b) ? s.z : s.local_z;
}
inline double worldVx(const SensorData& s, TrackingBackend) { return s.local_vx; }
inline double worldVy(const SensorData& s, TrackingBackend) { return s.local_vy; }
inline double worldVz(const SensorData& s, TrackingBackend) { return s.local_vz; }
}
}
'''
TEST = r'''
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "px4_multirotor_controller/driver/pose_ingress.h"
#include "px4_multirotor_controller/uav/state_machine/health_monitor_state.h"
using namespace px4_multirotor_controller;
struct Fixture {
    DroneController controller;
    HealthMonitorState health{controller};
    const auto& getPositionDistance() const { return health.positionDistance(); }
    void pushLocal(double stamp_s, double x, double y, double z,
                   double qx = 0, double qy = 0, double qz = 0, double qw = 1) {
        const uint64_t ns = static_cast<uint64_t>(std::llround(stamp_s * 1e9));
        ingestLocalPoseSample(controller.sensor, static_cast<uint32_t>(ns / 1000000000ULL),
                              static_cast<uint32_t>(ns % 1000000000ULL), stamp_s,
                              x, y, z, qx, qy, qz, qw);
        controller.sensor.local_pos_stats.is_new = true;
    }
    void pushVrpn(double stamp_s, double x, double y, double z,
                  double qx = 0, double qy = 0, double qz = 0, double qw = 1) {
        const uint64_t ns = static_cast<uint64_t>(std::llround(stamp_s * 1e9));
        ingestVrpnPoseSample(controller.sensor, static_cast<uint32_t>(ns / 1000000000ULL),
                             static_cast<uint32_t>(ns % 1000000000ULL), stamp_s,
                             x, y, z, qx, qy, qz, qw);
        controller.sensor.vrpn_pose_stats.is_new = true;
    }
    void tick(double now_s) {
        controller.now = now_s;
        health.onTick();
        controller.sensor.vrpn_pose_stats.is_new = false;
        controller.sensor.local_pos_stats.is_new = false;
        controller.sensor.uav_state_estimate_stats.is_new = false;
        controller.sensor.imu_stats.is_new = false;
    }
};
void testAligned50MsAnd0MsPairingAndClosedThreshold() {
    Fixture f;
    f.controller.config.safety.localization_delay_s = 0.050;
    f.pushLocal(100.00, 0.0, 0.0, 1.0);
    f.pushLocal(100.04, 0.48, 0.0, 1.0);
    f.pushLocal(100.08, 0.96, 0.0, 1.0);
    f.pushVrpn(100.09, 0.48, 0.0, 1.0);
    f.tick(100.09);
    assert(f.getPositionDistance().available);
    assert(std::abs(f.getPositionDistance().metres - 0.0) < 1e-9);
    assert(!f.getPositionDistance().exceeded);
    assert(f.controller.signals.empty());

    // Gap > 100 ms in local history marks available=false without emitting a fault.
    f.pushLocal(100.25, 0.96, 0.0, 1.0);
    f.pushVrpn(100.20, 2.0, 0.0, 1.0);
    f.tick(100.26);
    assert(!f.getPositionDistance().available);
    assert(!f.getPositionDistance().exceeded);
    assert(f.controller.signals.empty());

    // With zero localization delay, equality at the 0.70 m ground admission limit is valid.
    Fixture f0;
    f0.controller.config.safety.localization_delay_s = 0.0;
    f0.pushLocal(100.00, 0.0, 0.0, 1.0);
    f0.pushVrpn(100.00, 0.70, 0.0, 1.0);
    f0.tick(100.00);
    assert(f0.getPositionDistance().available && !f0.getPositionDistance().exceeded);
    // 1st moderate frame (> 0.70 m, <= 1.40 m): flagged exceeded without premature trip.
    f0.pushLocal(100.05, 0.0, 0.0, 1.0);
    f0.pushVrpn(100.05, 0.701, 0.0, 1.0);
    f0.tick(100.05);
    assert(f0.getPositionDistance().exceeded);
    assert(f0.controller.signals.empty());
    // A second moderate frame cannot preempt in flight.
    f0.pushLocal(100.10, 0.0, 0.0, 1.0);
    f0.pushVrpn(100.10, 0.701, 0.0, 1.0);
    f0.tick(100.10);
    assert(f0.getPositionDistance().exceeded);
    assert(f0.controller.signals.empty());
    for (int i = 1; i <= 10; ++i) {
        const double t = 100.10 + i * 0.05;
        f0.pushLocal(t, 0.0, 0.0, 1.0);
        f0.pushVrpn(t, 0.701, 0.0, 1.0);
        f0.tick(t);
        if (i == 8) assert(f0.controller.signals.empty());  // 0.45 s <= 0.500 s persist window.
    }
    assert(!f0.controller.signals.empty() && f0.controller.signals.back() == FlightSignal::AlignedPoseError);
    // A single disagreement, even above twice the admission threshold, is diagnostic.
    Fixture fg;
    fg.pushLocal(100.00, 0.0, 0.0, 1.0);
    fg.pushVrpn(100.00, 1.41, 0.0, 1.0);
    fg.tick(100.00);
    assert(fg.getPositionDistance().exceeded && fg.controller.signals.empty());
    // Two 50 degree disagreements (> 45 deg default) are diagnostic while within the sustained-fault budget,
    // and with enable_yaw_control=false log throttled warning only (never emit AlignedPoseError).
    Fixture fy;
    const double yaw50 = 50.0 * 3.14159265358979323846 / 180.0;
    for (int i = 0; i <= 50; ++i) {
        const double t = 100.00 + i * 0.05;
        fy.pushLocal(t, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        fy.pushVrpn(t, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw50 * 0.5), std::cos(yaw50 * 0.5));
        fy.tick(t);
    }
    assert(fy.getPositionDistance().yaw_exceeded && fy.controller.signals.empty());
    assert(fy.controller.warn_count >= 1U && fy.controller.warn_count <= 4U);
    // With enable_yaw_control=true, sustained > 45 deg mismatch emits AlignedPoseError.
    Fixture fye;
    fye.controller.config.enable_yaw_control = true;
    for (int i = 0; i <= 45; ++i) {
        const double t = 100.00 + i * 0.05;
        fye.pushLocal(t, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        fye.pushVrpn(t, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw50 * 0.5), std::cos(yaw50 * 0.5));
        fye.tick(t);
    }
    assert(fye.getPositionDistance().yaw_exceeded);
    assert(!fye.controller.signals.empty() && fye.controller.signals.back() == FlightSignal::AlignedPoseError);
}
void testPerAxisJumpDiagonalAndNormalizedQuatAndLocalJump() {
    Fixture f;
    f.controller.config.safety.max_aligned_position_error_m = 5.0;
    f.pushLocal(100.00, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    f.pushVrpn(100.00, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    f.tick(100.00);
    // Repeated valid non-unit quaternion (0,0,0,0.96) at 4 ms -> 0 rad angular jump.
    f.pushLocal(100.004, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    f.pushVrpn(100.004, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    f.tick(100.004);
    assert(f.controller.signals.empty());

    // Diagonal motion (0.70, 0.70, 0.70) at 0.033 s: hypot=1.212 > 1.198, max_axis=0.70 <= 1.198 -> OK.
    f.pushLocal(100.037, 0.70, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    f.pushVrpn(100.037, 0.70, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    f.tick(100.037);
    assert(f.controller.signals.empty());

    // An isolated local estimator correction is not corroborated physical runaway.
    f.pushLocal(100.070, 1.95, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    f.tick(100.070);
    assert(f.controller.signals.empty());
    assert(!f.health.isLocalPositionFaulted());
}
void testInvalidBurstAndBackendDoesNotReplaceCanonical() {
    Fixture f;
    f.controller.config.tracking_backend = TrackingBackend::DFBC;
    f.controller.sensor.x = -50.0;
    f.pushLocal(100.00, 10.5, 0.0, 1.0);
    f.pushVrpn(100.00, 10.0, 0.0, 1.0);
    f.tick(100.00);
    assert(std::abs(f.getPositionDistance().metres - 0.5) < 1e-9);
    assert(!f.getPositionDistance().exceeded);
    f.controller.sensor.x = 50.0;
    f.controller.sensor.uav_state_estimate_stats.is_new = true;
    f.tick(100.01);
    assert(std::abs(f.getPositionDistance().metres - 0.5) < 1e-9);

    // A recovered one-frame reflection coalesced before the turn is quarantined.
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    assert(ingestVrpnPoseSample(f.controller.sensor, 100, 15000000, 100.015,
                                qnan, qnan, qnan, qnan, qnan, qnan, qnan) ==
           PoseIngressResult::RejectedInvalid);
    f.pushVrpn(100.018, 10.0, 0.0, 1.0);
    f.tick(100.02);
    assert(f.controller.signals.empty());
}
void testClockResetConsolidatedToIngressFlag() {
    Fixture f;
    f.controller.config.safety.localization_delay_s = 0.0;
    auto pushRawVrpn = [&](uint64_t stamp_ns, double rx_s, bool has_stamp, bool clock_reset) {
        SensorData::PoseSample s{};
        s.seq = ++f.controller.sensor.vrpn_pose_seq;
        s.x = 0.0; s.y = 0.0; s.z = 1.0; s.qw = 1.0;
        s.stamp_ns = stamp_ns;
        s.stamp_s = static_cast<double>(stamp_ns) * 1e-9;
        s.rx_s = rx_s;
        s.monotonic_rx_s = rx_s;
        s.received_monotonic = true;
        s.has_header_stamp = has_stamp;
        s.clock_reset = clock_reset;
        pushPoseSample(f.controller.sensor.vrpn_pose_ring, s);
    };

    f.pushLocal(100.00, 0.0, 0.0, 1.0);
    f.pushVrpn(100.00, 0.0, 0.0, 1.0);
    f.tick(100.00);
    assert(f.getPositionDistance().available);

    // (1) Unflagged large backward rollback (-2.0 s, clock_reset=false) must NOT heuristically reset
    // prev_valid/last_pairing_stamp_ns: increments stamp_anomaly_count and keeps timeline anchored at 100.00 s.
    pushRawVrpn(98000000000ULL, 100.02, true, false);
    f.tick(100.02);
    assert(f.health.mocapStampAnomalyCount() == 1U);
    // A subsequent 99.00 s frame (would have been accepted if old heuristic re-anchored prev_valid to 98.00 s!)
    // is STILL rejected as regressed because prev_valid stayed at 100.00 s!
    pushRawVrpn(99000000000ULL, 100.03, true, false);
    f.tick(100.03);
    assert(f.health.mocapStampAnomalyCount() == 2U);
    // And a normal 100.04 s frame pairs cleanly on the uninterrupted 100.00 s timeline!
    f.pushLocal(100.04, 0.0, 0.0, 1.0);
    f.pushVrpn(100.04, 0.0, 0.0, 1.0);
    f.tick(100.04);
    assert(f.getPositionDistance().available);
    assert(f.health.mocapStampAnomalyCount() == 2U);

    // (2) Unflagged large forward jump (+120 s within 20 ms rx, clock_reset=false) must NOT trigger heuristic reset_pairing()
    // on local_tracker_ (no local_history_ wipe) or vrpn_tracker_.
    pushRawVrpn(220000000000ULL, 100.06, true, false);
    f.tick(100.06);
    assert(f.health.mocapStampAnomalyCount() == 2U);

    // (3) Explicit ingress clock_reset=true cleanly resets pairing without anomaly increment and re-anchors at 50.00 s.
    pushRawVrpn(50000000000ULL, 100.08, true, true);
    f.tick(100.08);
    assert(!f.getPositionDistance().available);
    assert(f.health.mocapStampAnomalyCount() == 2U);
    // Next sample at 50.02 s (> 50.00 s) pairs cleanly on the re-anchored timeline!
    SensorData::PoseSample loc_reset{};
    loc_reset.seq = ++f.controller.sensor.local_pose_seq;
    loc_reset.x = 0.0; loc_reset.y = 0.0; loc_reset.z = 1.0; loc_reset.qw = 1.0;
    loc_reset.stamp_ns = 50020000000ULL;
    loc_reset.stamp_s = 50.02;
    loc_reset.rx_s = 100.10;
    loc_reset.monotonic_rx_s = 100.10;
    loc_reset.received_monotonic = true;
    loc_reset.has_header_stamp = true;
    loc_reset.clock_reset = true;
    pushPoseSample(f.controller.sensor.local_pose_ring, loc_reset);
    pushRawVrpn(50020000000ULL, 100.10, true, false);
    f.tick(100.10);
    assert(f.getPositionDistance().available);
    assert(f.health.mocapStampAnomalyCount() == 2U);

    // (4) Stamp-domain transition (stamped -> unstamped) resets pairing and increments anomaly count.
    pushRawVrpn(0ULL, 100.12, false, false);
    f.tick(100.12);
    assert(!f.getPositionDistance().available);
    assert(f.health.mocapStampAnomalyCount() == 3U);
}
void testGroundAlignmentMaxLagPreservesPairingGap() {
    auto refresh = [](Fixture& f, double t) {
        f.controller.sensor.local_velocity_stats.last_message_time.sec = static_cast<uint32_t>(t);
        f.controller.sensor.local_velocity_stats.last_message_time.nsec =
            static_cast<uint32_t>(std::llround((t - std::floor(t)) * 1e9));
        f.controller.sensor.imu_stats.last_message_time =
            f.controller.sensor.local_velocity_stats.last_message_time;
        f.controller.sensor.last_fcu_connected_rx_s = t;
    };
    auto seed = [&](Fixture& f) {
        f.controller.config.pose_source = "physical";
        f.controller.config.safety.localization_delay_s = 0.050;
        for (int i = 0; i <= 4; ++i) {
            const double t = 100.0 + i * 0.05;
            refresh(f, t);
            f.pushLocal(t, 0.0, 0.0, 1.0);
            f.pushVrpn(t, 0.0, 0.0, 1.0);
            f.tick(t);
        }
        assert(f.getPositionDistance().available);
        assert(f.health.isAlignedPoseConsistentAndFresh());
    };

    // Optical lag of 0.15 s, 0.45 s, and 0.50 s remains admissible; 0.55 s is rejected.
    Fixture lag_f;
    seed(lag_f);
    for (int i = 1; i <= 11; ++i) {
        const double t = 100.20 + i * 0.05;
        refresh(lag_f, t);
        lag_f.pushLocal(t, 0.0, 0.0, 1.0);
        lag_f.tick(t);
        if (i == 3 || i == 9 || i == 10) assert(lag_f.health.isAlignedPoseConsistentAndFresh());
    }
    assert(!lag_f.health.isAlignedPoseConsistentAndFresh());

    // Uncovered leading optical tail: i=1 (100.25) pairs at local_target=100.20 (delay=0.05 s),
    // so uncovered_s hits 0.15 s at i=4, 0.45 s at i=10, 0.50 s at i=11 (allowed), and 0.55 s at i=12 (rejected).
    Fixture lead_f;
    seed(lead_f);
    for (int i = 1; i <= 12; ++i) {
        const double t = 100.20 + i * 0.05;
        refresh(lead_f, t);
        lead_f.pushVrpn(t, 0.0, 0.0, 1.0);
        lead_f.tick(t);
        if (i == 4 || i == 10 || i == 11) assert(lead_f.health.isAlignedPoseConsistentAndFresh());
    }
    assert(!lead_f.health.isAlignedPoseConsistentAndFresh());

    // Linear interpolation gap in local_history_ still strictly enforces max_pairing_gap_s = 0.100 s.
    Fixture gap_f;
    seed(gap_f);
    refresh(gap_f, 100.32);
    gap_f.pushLocal(100.32, 0.0, 0.0, 1.0);  // 0.12 s > 0.100 s (and < 0.500 s).
    gap_f.pushVrpn(100.31, 0.0, 0.0, 1.0);   // targets 100.26 inside [100.20, 100.32].
    gap_f.tick(100.32);
    assert(!gap_f.getPositionDistance().available);

    // 120 Hz optical lead (> 32 queued samples) and 500 Hz shedding (> 128 queued samples)
    // retain the last verified aligned bracket through 0.40 s and reject past 0.500 s.
    for (int rate_hz : {120, 500}) {
        const int origin = rate_hz / 20;  // 0.050 s localization_delay_s.
        const int ok_steps = (rate_hz * 2) / 5;  // 0.400 s.
        const int fail_steps = (rate_hz * 11) / 20;  // 0.550 s.
        Fixture hf;
        seed(hf);
        for (int i = 1; i <= origin + fail_steps; ++i) {
            const double t = 100.20 + static_cast<double>(i) / static_cast<double>(rate_hz);
            refresh(hf, t);
            hf.pushVrpn(t, 0.0, 0.0, 1.0);
            hf.tick(t);
            if (i <= origin + ok_steps) assert(hf.health.isAlignedPoseConsistentAndFresh());
        }
        assert(!hf.health.isAlignedPoseConsistentAndFresh());
    }
}
int main() {
    testAligned50MsAnd0MsPairingAndClosedThreshold();
    testPerAxisJumpDiagonalAndNormalizedQuatAndLocalJump();
    testInvalidBurstAndBackendDoesNotReplaceCanonical();
    testClockResetConsolidatedToIngressFlag();
    testGroundAlignmentMaxLagPreservesPairingGap();
    std::cout << "5 production HealthMonitor aligned/jump/invalid/clock-reset/ground-lag cases passed\n";
}
'''



class PositionDistanceTest(unittest.TestCase):
    def test_production_monitor_distance_facts(self):
        compiler = shutil.which(os.environ.get("CXX", "g++"))
        self.assertIsNotNone(compiler, "A C++17 compiler is required; do not silently skip")
        with tempfile.TemporaryDirectory(prefix="position-distance-") as directory:
            root = Path(directory)
            (root / "support.h").write_text(SUPPORT)
            for name in [
                "px4_multirotor_controller/common/types.h",
                "px4_multirotor_controller/common/sensor_checks.h",
                "px4_multirotor_controller/drone_controller.h",
            ]:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('#pragma once\n#include "support.h"\n')
            (root / "test.cpp").write_text(TEST)
            binary = root / "position-distance-test"
            subprocess.run([
                compiler, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                *shlex.split(os.environ.get("CXXFLAGS", "")),
                "-I" + str(root), "-I" + str(PACKAGE / "include"),
                str(PACKAGE / "src/uav/state_machine/health_monitor_state.cpp"),
                str(root / "test.cpp"), "-o", str(binary),
            ], check=True, timeout=60)
            subprocess.run([str(binary)], check=True, timeout=30)

    def test_single_calculation_owner_and_no_legacy_predicate(self):
        for directory in [PACKAGE / "src", PACKAGE / "include"]:
            for path in directory.rglob("*"):
                if path.suffix not in {".cpp", ".h"}:
                    continue
                source = path.read_text()
                self.assertNotIn("vrpnLocalPositionDiff", source, str(path))
                self.assertNotIn("isVrpnPoseConsistent", source, str(path))
        health_interface = PACKAGE / "include/px4_multirotor_controller/uav/state_machine/health_monitor_state.h"
        self.assertNotIn("kPositionDistanceLimitMetres", health_interface.read_text())
        self_check = (PACKAGE / "src/uav/state_machine/self_check_state.cpp").read_text()
        self.assertIn("controller_.getPositionDistance()", self_check)
        self.assertIn("distance.metres", self_check)
        health_src = (PACKAGE / "src/uav/state_machine/health_monitor_state.cpp").read_text()
        for legacy_const in ("kClockBackstepResetNs", "kClockForwardResetNs", "kMaxRealTimeForClockResetS"):
            self.assertNotIn(legacy_const, health_src)

    def test_profiles_use_only_namespaced_canonical_pose(self):
        import yaml
        for name in ["px4_local_1m.yaml", "dfbc_local_1m.yaml", "uav_nmpc.yaml"]:
            text = (PACKAGE / "config" / name).read_text()
            data = yaml.safe_load(text)
            self.assertEqual(data.get("pose_source"), "", name)
            self.assertEqual(data.get("position_jump_threshold"), 1.5, name)
            self.assertEqual(data.get("safety", {}).get("max_aligned_yaw_error_deg"), 45.0, name)
            self.assertEqual(data.get("acc_saturation_xy"), 6.0, name)
            self.assertEqual(data.get("acc_saturation_z"), 4.5, name)
            self.assertEqual(data.get("safety", {}).get("emergency_acc_xy"), 10.0, name)
            self.assertEqual(data.get("safety", {}).get("emergency_acc_z"), 8.0, name)
            self.assertEqual(data.get("ground_altitude_m"), 0.18, name)
            self.assertEqual(data.get("safety", {}).get("paired_local_pv_timeout_s"), 0.50, name)
            self.assertNotIn("vrpn_pose_topic", data, name)
            self.assertNotIn("/vrpn_client_node/", text, name)
        dfbc_cfg = yaml.safe_load((PACKAGE / "config" / "dfbc_local_1m.yaml").read_text())["dfbc"]
        self.assertEqual(dfbc_cfg.get("position_natural_frequency"), [2.4, 2.4, 2.2])
        self.assertEqual(dfbc_cfg.get("velocity_integral_gain"), [2.0, 2.0, 0.5])
        self.assertEqual(dfbc_cfg.get("velocity_integral_limit"), [2.5, 2.5, 1.5])


if __name__ == "__main__":
    unittest.main()
