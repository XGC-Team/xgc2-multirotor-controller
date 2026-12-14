#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include "px4_multirotor_controller/common/time.h"
#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"
#include "px4_multirotor_controller/uav/mpc_trajectory_buffer.h"

namespace px4_multirotor_controller {

struct TrajectoryLifterConfig {
    double planning_period{0.1};
};

inline bool positionTargetIgnored(uint16_t mask, uint16_t bit) {
    return (mask & bit) != 0U;
}

/// World-frame PV/PVA lift. The current ingress uses local receipt time as
/// planning_time, not the planner's effective time. This is a segment lift,
/// not a cross-plan continuity, freshness, or delay-compensation guarantee.
/// Ignored derivatives do not contribute to active fields; ignored output
/// axes stay ignored. Incoming type_mask is kept when nonzero.
inline Setpoint liftWorldLocalAtElapsed(const MpcTrajectoryState& sample, double tau,
                               uint16_t default_mask, bool enable_yaw) {
    Setpoint sp;
    if (!sample.is_valid) {
        return sp;
    }

    uint16_t mask = sample.type_mask != 0U ? sample.type_mask : default_mask;
    if (!enable_yaw) {
        mask |= kIgnoreYawBit | kIgnoreYawRateBit;
    } else if (sample.type_mask == 0U) {
        mask &= static_cast<uint16_t>(~kIgnoreYawBit);
    }

    tau = std::max(0.0, tau);
    const double vx = positionTargetIgnored(mask, kIgnoreVxBit) ? 0.0 : sample.velocity_k.x();
    const double vy = positionTargetIgnored(mask, kIgnoreVyBit) ? 0.0 : sample.velocity_k.y();
    const double vz = positionTargetIgnored(mask, kIgnoreVzBit) ? 0.0 : sample.velocity_k.z();
    const double ax = positionTargetIgnored(mask, kIgnoreAfxBit) ? 0.0 : sample.acceleration_k.x();
    const double ay = positionTargetIgnored(mask, kIgnoreAfyBit) ? 0.0 : sample.acceleration_k.y();
    const double az = positionTargetIgnored(mask, kIgnoreAfzBit) ? 0.0 : sample.acceleration_k.z();

    if (!positionTargetIgnored(mask, kIgnorePxBit)) {
        sp.x = sample.position_k.x() + vx * tau + 0.5 * ax * tau * tau;
    }
    if (!positionTargetIgnored(mask, kIgnorePyBit)) {
        sp.y = sample.position_k.y() + vy * tau + 0.5 * ay * tau * tau;
    }
    if (!positionTargetIgnored(mask, kIgnorePzBit)) {
        sp.z = sample.position_k.z() + vz * tau + 0.5 * az * tau * tau;
    }
    if (!positionTargetIgnored(mask, kIgnoreVxBit)) {
        sp.vx = vx + ax * tau;
    }
    if (!positionTargetIgnored(mask, kIgnoreVyBit)) {
        sp.vy = vy + ay * tau;
    }
    if (!positionTargetIgnored(mask, kIgnoreVzBit)) {
        sp.vz = vz + az * tau;
    }
    if (!positionTargetIgnored(mask, kIgnoreAfxBit)) {
        sp.ax = ax;
    }
    if (!positionTargetIgnored(mask, kIgnoreAfyBit)) {
        sp.ay = ay;
    }
    if (!positionTargetIgnored(mask, kIgnoreAfzBit)) {
        sp.az = az;
    }

    sp.qx = sample.qx;
    sp.qy = sample.qy;
    sp.qz = sample.qz;
    sp.qw = sample.qw;
    sp.yaw_rate = sample.yaw_rate;
    sp.type_mask = mask;
    sp.coordinate_frame = sample.coordinate_frame == 0U ? 1U : sample.coordinate_frame;
    return sp;
}

inline Setpoint liftWorldLocal(const MpcTrajectoryState& sample, const Time& now,
                               uint16_t default_mask, bool enable_yaw) {
    const double tau = sample.planning_time.isZero() || now.isZero() ? 0.0 :
                       (now - sample.planning_time).toSec();
    return liftWorldLocalAtElapsed(sample, tau, default_mask, enable_yaw);
}

inline bool passThroughReferenceReady(const MpcTrajectoryState& sample) {
    if (!sample.is_valid) {
        return false;
    }
    if (!sample.position_k.allFinite() || !sample.velocity_k.allFinite() ||
        !sample.acceleration_k.allFinite()) {
        return false;
    }
    return true;
}

/// Initial-ready target is aligned to the hover pose. Ignored position axes
/// are not part of the check (SCE 3523 ignores \(p_x,p_y\)).
inline bool passThroughPlanMatchesHover(const MpcTrajectoryState& sample, double hover_x,
                                        double hover_y, double hover_z, double xy_tol,
                                        double z_tol) {
    if (!sample.is_valid) {
        return false;
    }
    const uint16_t mask = sample.type_mask;
    const bool use_x = !positionTargetIgnored(mask, kIgnorePxBit);
    const bool use_y = !positionTargetIgnored(mask, kIgnorePyBit);
    const bool use_z = !positionTargetIgnored(mask, kIgnorePzBit);
    if (!use_x && !use_y && !use_z) {
        return true;
    }
    if (use_x && use_y) {
        const double dx = sample.position_k.x() - hover_x;
        const double dy = sample.position_k.y() - hover_y;
        if ((dx * dx + dy * dy) > xy_tol * xy_tol) {
            return false;
        }
    } else if (use_x && std::abs(sample.position_k.x() - hover_x) > xy_tol) {
        return false;
    } else if (use_y && std::abs(sample.position_k.y() - hover_y) > xy_tol) {
        return false;
    }
    if (use_z && std::abs(sample.position_k.z() - hover_z) > z_tol) {
        return false;
    }
    return true;
}

/// Hover→Custom1 needs an initial target near hover. After takeover the plan
/// may recede; reference timestamps never gate tracking.
inline bool passThroughMayTakeSetpoint(const MpcTrajectoryState& sample, double hover_x,
                                       double hover_y, double hover_z, double xy_tol, double z_tol,
                                       bool tracking_armed) {
    if (!passThroughReferenceReady(sample)) {
        return false;
    }
    if (tracking_armed) {
        return true;
    }
    return passThroughPlanMatchesHover(sample, hover_x, hover_y, hover_z, xy_tol, z_tol);
}

// SMC accepts only MAVROS frame 1 (local ENU after the MAVROS conversion).
// Frame 0 is not rewritten to 1 on this path.
inline bool smcCoordinateFrameIsWorld(uint8_t coordinate_frame) {
    return coordinate_frame == 1U;
}

// SMC needs every world position, velocity and acceleration component.
// An ignored axis is unavailable; it is not the number zero. FORCE means the
// acceleration field is a force. Yaw bits are irrelevant because SMC yaw is off.
inline bool smcMaskSuppliesWorldPva(uint16_t type_mask) {
    constexpr uint16_t kPvaIgnoreBits = kIgnorePxBit | kIgnorePyBit | kIgnorePzBit | kIgnoreVxBit |
                                        kIgnoreVyBit | kIgnoreVzBit | kIgnoreAfxBit |
                                        kIgnoreAfyBit | kIgnoreAfzBit;
    return (type_mask & kForceBit) == 0U && (type_mask & kPvaIgnoreBits) == 0U;
}

// Wire mask 0 has no ignore bits, so every position, velocity and acceleration
// axis is present. SMC does not replace it with local_type_mask.
inline bool smcWorldPvaAvailable(uint16_t type_mask, uint8_t coordinate_frame) {
    return smcCoordinateFrameIsWorld(coordinate_frame) && smcMaskSuppliesWorldPva(type_mask);
}

// Header effective time for streaming DFBC, SMC, paired PVA backends (PVA_SMC/PVA_PD),
// and PX4_LOCAL zero-order hold. Legacy PX4_LOCAL keeps the arrival stamp.
inline bool usesStageEffectiveTime(TrackingBackend backend, Px4LocalLiftMode lift_mode) {
    return backend == TrackingBackend::SMC || backend == TrackingBackend::DFBC ||
           usesPairedPvaTracking(backend) ||
           (backend == TrackingBackend::PX4_LOCAL &&
            lift_mode == Px4LocalLiftMode::ZeroOrderHold);
}

// The scheduled mission start uses a 3.5 s lead. A planner may renew a longer
// schedule inside this window. A lone far-future packet cannot authorize motion.
constexpr double kMaxPlannerStagingLeadS = 5.0;

// One ingress for the ROS producer and the module (driver/trajectory_ingress.h).
struct PositionTargetIngress {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
    double yaw{0.0};
    double yaw_rate{0.0};
    uint16_t type_mask{0};
    uint8_t coordinate_frame{1};
    Time header_stamp{};
    Time receipt_time{};
    std::optional<double> steady_receipt_s;
    double delivery_delay_s{0.0};
};

inline MpcTrajectoryState ingestPositionTarget(const PositionTargetIngress& in,
                                               TrackingBackend backend,
                                               Px4LocalLiftMode lift_mode) {
    MpcTrajectoryState traj;
    traj.position_k = in.position;
    traj.velocity_k = in.velocity;
    traj.acceleration_k = in.acceleration;
    const Eigen::Quaterniond yaw_quat = yawToQuaternion(in.yaw);
    traj.qx = yaw_quat.x();
    traj.qy = yaw_quat.y();
    traj.qz = yaw_quat.z();
    traj.qw = yaw_quat.w();
    traj.yaw_rate = in.yaw_rate;
    traj.type_mask = in.type_mask;
    // PX4_LOCAL keeps its historical frame-0 alias; geometric and paired PVA tracking require frame 1.
    const bool strict_world_frame = backend == TrackingBackend::SMC ||
                                    backend == TrackingBackend::DFBC ||
                                    usesPairedPvaTracking(backend);
    traj.coordinate_frame = (strict_world_frame || in.coordinate_frame != 0U)
                                ? in.coordinate_frame
                                : 1U;
    traj.new_data_received = false;
    if (usesStageEffectiveTime(backend, lift_mode)) {
        const int64_t offset_ns = static_cast<int64_t>(in.header_stamp.toNSec()) -
                                  static_cast<int64_t>(in.receipt_time.toNSec());
        traj.scheduled_lead_s = static_cast<double>(offset_ns) * 1e-9;
    }
    if (in.steady_receipt_s && (usesStageEffectiveTime(backend, lift_mode) ||
        (backend == TrackingBackend::PX4_LOCAL && lift_mode == Px4LocalLiftMode::Legacy))) {
        traj.receipt_wall_minus_steady_s = in.receipt_time.toSec() - *in.steady_receipt_s;
        traj.steady_stage_start_s = *in.steady_receipt_s + traj.scheduled_lead_s;
        traj.anchor_steady_on_activation = traj.scheduled_lead_s > 0;
    }
    if (usesStageEffectiveTime(backend, lift_mode)) {
        const bool finite = in.position.allFinite() && in.velocity.allFinite() &&
                            in.acceleration.allFinite() && std::isfinite(in.yaw) &&
                            std::isfinite(in.yaw_rate);
        traj.planning_time = in.header_stamp;
        traj.is_valid = finite && !in.header_stamp.isZero();
        if (backend == TrackingBackend::SMC || backend == TrackingBackend::DFBC ||
            usesPairedPvaTracking(backend)) {
            traj.is_valid =
                traj.is_valid && smcWorldPvaAvailable(in.type_mask, in.coordinate_frame);
        }
        return traj;
    }
    traj.planning_time = in.receipt_time;
    traj.is_valid = true;
    return traj;
}

// Legacy promotes on arrival. Effective-time backends wait until the header (or steady)
// activation time and promote every due queued segment in chronological order.
inline bool promoteTrajectorySample(MpcTrajectoryBuffer& buffer, const Time& now,
                                    TrackingBackend backend, Px4LocalLiftMode lift_mode,
                                    std::optional<double> steady_now_s = std::nullopt) {
    bool promoted_any = false;
    while (buffer.hasPending()) {
        const auto& pending = buffer.pending();
        bool use_header = true;
        if (usesStageEffectiveTime(backend, lift_mode)) {
            if (pending.planning_time.isZero()) break;
            if (steady_now_s && pending.steady_stage_start_s) {
                // A future header owns activation while its original wall epoch is intact.
                // The steady projection also bounds activation across a physical clock step.
                use_header = pending.anchor_steady_on_activation &&
                    std::abs(now.toSec() - *steady_now_s - pending.receipt_wall_minus_steady_s) < 0.1;
                if (!use_header && Time(*steady_now_s) < Time(*pending.steady_stage_start_s)) break;
            }
            if (use_header && now < pending.planning_time) break;
        }
        const std::optional<double> old_steady = pending.steady_stage_start_s;
        if (!buffer.promotePending(pending.planning_time)) break;
        auto& active = buffer.active();
        if (active.anchor_steady_on_activation && steady_now_s && use_header) {
            const double anchored = *steady_now_s - (now - active.planning_time).toSec();
            const double anchored_offset_s = now.toSec() - *steady_now_s;
            if (old_steady) {
                buffer.shiftPendingSteadyStarts(anchored - *old_steady, anchored_offset_s);
            }
            active.steady_stage_start_s = anchored;
            active.receipt_wall_minus_steady_s = anchored_offset_s;
        }
        active.anchor_steady_on_activation = false;
        promoted_any = true;
    }
    return promoted_any;
}

// Receipt can precede the next controller tick at an activation boundary.
// Promote any due segments first, then enqueue future effective-time segments in order
// without overwriting an unconsumed earlier future segment.
inline bool cacheTrajectorySample(MpcTrajectoryBuffer& buffer, const MpcTrajectoryState& sample,
                                  const Time& receipt, const ControllerConfig& config,
                                  std::optional<double> steady_receipt_s = std::nullopt) {
    if (usesStageEffectiveTime(config.tracking_backend, config.px4_local_lift)) {
        promoteTrajectorySample(buffer, receipt, config.tracking_backend, config.px4_local_lift,
                                steady_receipt_s);
        return buffer.enqueuePending(sample);
    }
    buffer.cachePending(sample);
    return true;
}

struct EffectiveSegmentLift {
    bool success{false};
    Setpoint setpoint{};
};

inline int64_t segmentPeriodNs(double planning_period) {
    if (!std::isfinite(planning_period) || planning_period <= 0.0) {
        return -1;
    }
    return std::llround(planning_period * 1e9);
}

// True on [header, header + planning_period]. Shared by SMC and zero-order hold.
inline bool stageWindowOpen(const MpcTrajectoryState& sample, const Time& now,
                            double planning_period) {
    if (!passThroughReferenceReady(sample) || sample.planning_time.isZero() || now.isZero() ||
        now < sample.planning_time) {
        return false;
    }
    const int64_t period_ns = segmentPeriodNs(planning_period);
    const int64_t tau_ns = (now - sample.planning_time).toNSec();
    return period_ns >= 0 && tau_ns >= 0 && tau_ns <= period_ns;
}

// Brake a previously accepted world-frame segment after its nominal end. Its position
// is the integral of the velocity spline, with zero endpoint velocity and acceleration.
inline Setpoint brakeWorldSegment(Setpoint lifted, double planning_period, double grace_horizon,
                                  double elapsed_s) {
    const double G = grace_horizon - planning_period;
    if (G <= 0.0) return lifted;
    const double u = std::clamp(elapsed_s, 0.0, G);
    const double s = std::clamp(u / G, 0.0, 1.0);
    const double r = 1.0 - s;
    const double r2 = r * r;
    const double s2 = s * s;
    const double s3 = s2 * s;
    const double s4 = s3 * s;
    const double pos_v_coeff = G * (s - s3 + 0.5 * s4);
    const double pos_a_coeff = G * G * (0.5 * s2 - (2.0 / 3.0) * s3 + 0.25 * s4);
    const double vel_v_coeff = r2 * (1.0 + 2.0 * s);
    const double vel_a_coeff = G * r2 * s;
    const double acc_v_coeff = -(6.0 / G) * s * r;
    const double acc_a_coeff = r * (1.0 - 3.0 * s);
    const double v1x = lifted.vx, v1y = lifted.vy, v1z = lifted.vz;
    const double a1x = lifted.ax, a1y = lifted.ay, a1z = lifted.az;
    const auto brake_axis = [&](double& p, double& v, double& a, uint16_t p_bit, uint16_t v_bit,
                                uint16_t a_bit, double v1, double a1) {
        if (!positionTargetIgnored(lifted.type_mask, p_bit))
            p += pos_v_coeff * v1 + pos_a_coeff * a1;
        if (!positionTargetIgnored(lifted.type_mask, v_bit))
            v = vel_v_coeff * v1 + vel_a_coeff * a1;
        if (!positionTargetIgnored(lifted.type_mask, a_bit))
            a = acc_v_coeff * v1 + acc_a_coeff * a1;
    };
    brake_axis(lifted.x, lifted.vx, lifted.ax, kIgnorePxBit, kIgnoreVxBit, kIgnoreAfxBit, v1x, a1x);
    brake_axis(lifted.y, lifted.vy, lifted.ay, kIgnorePyBit, kIgnoreVyBit, kIgnoreAfyBit, v1y, a1y);
    brake_axis(lifted.z, lifted.vz, lifted.az, kIgnorePzBit, kIgnoreVzBit, kIgnoreAfzBit, v1z, a1z);
    if (!positionTargetIgnored(lifted.type_mask, kIgnoreYawRateBit))
        lifted.yaw_rate *= vel_v_coeff;
    return lifted;
}

inline bool legacyUsesWorldAcceleration(const MpcTrajectoryState& sample, uint16_t default_mask) {
    const uint16_t mask = sample.type_mask != 0U ? sample.type_mask : default_mask;
    return sample.coordinate_frame == 1U && (mask & kForceBit) == 0U;
}

// Legacy PX4_LOCAL is lifted only inside its receipt-based nominal segment.
// SMC integrates inside the window and fails outside it. Zero-order hold uses
// the same window and the same segment, and outputs the stage-1 sample.
inline EffectiveSegmentLift liftForBackend(const MpcTrajectoryState& sample, const Time& now,
                                           double planning_period, uint16_t default_mask,
                                           bool enable_yaw, TrackingBackend backend,
                                           Px4LocalLiftMode px4_local_lift) {
    EffectiveSegmentLift out;
    if (backend == TrackingBackend::SMC || backend == TrackingBackend::DFBC) {
        if (!stageWindowOpen(sample, now, planning_period) ||
            !smcWorldPvaAvailable(sample.type_mask, sample.coordinate_frame)) {
            return out;
        }
        // A wire mask of 0 must stay 0 here. liftWorldLocal would otherwise
        // fill it from local_type_mask, which SMC does not use.
        out.setpoint =
            liftWorldLocal(sample, now, 0, backend == TrackingBackend::DFBC && enable_yaw);
        out.success = true;
        return out;
    }
    if (px4_local_lift == Px4LocalLiftMode::ZeroOrderHold) {
        if (!stageWindowOpen(sample, now, planning_period)) {
            return out;
        }
        out.setpoint = liftWorldLocal(sample, sample.planning_time, default_mask, enable_yaw);
        out.success = true;
        return out;
    }
    if (!stageWindowOpen(sample, now, planning_period)) {
        return out;
    }
    // Body/force references carry valid wire commands, but cannot be integrated
    // as inertial acceleration in the local world. Pass the original fields through.
    const bool world_acceleration = legacyUsesWorldAcceleration(sample, default_mask);
    out.setpoint = liftWorldLocal(sample, world_acceleration ? now : sample.planning_time,
                                  default_mask, enable_yaw);
    out.success = true;
    return out;
}

class TrajectoryLifter {
   public:
    explicit inline TrajectoryLifter(
        const TrajectoryLifterConfig& config = TrajectoryLifterConfig{})
        : config_(config) {}

    inline Setpoint lift(const MpcTrajectoryState& mpc_traj, const Time& current_time,
                         uint16_t default_mask = kDefaultPvaLocalTypeMask,
                         bool enable_yaw = false) const {
        return liftWorldLocal(mpc_traj, current_time, default_mask, enable_yaw);
    }

    inline const TrajectoryLifterConfig& config() const {
        return config_;
    }

   private:
    TrajectoryLifterConfig config_;
};

}  // namespace px4_multirotor_controller
