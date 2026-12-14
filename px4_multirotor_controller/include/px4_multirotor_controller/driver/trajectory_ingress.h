#pragma once

#include <cmath>
#include <cstdint>

#include "px4_multirotor_controller/common/time.h"
#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/control/trajectory_bounds.h"
#include "px4_multirotor_controller/control/trajectory_lifter.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {

// The part of the planner setpoint and hover thrust inputs that decides whether and how a sample is
// used. The ROS input producer and the module call these, so both treat a sample the same way; each
// edge only maps its own message to the arguments and decides what to log.

enum class PlannerSetpointResult {
    kNotUsed,                // the tracking backend takes no planner setpoint
    kRejectedEffectiveTime,  // unusable timestamp, duplicate, expired stage or excessive lead
    kRejectedCoordinateFrame,  // unrecognized PX4_LOCAL wire frame
    kRejectedSmcFrame,       // SMC needs world frame 1 and every P/V/A axis, with FORCE clear
    kRejectedOutOfBounds,    // non-finite or out-of-bounds reference (outside control_bounds or absurd v/a)
    kCached,                 // cached as the next trajectory segment
};

// A PositionTarget from a planner (alg/setpoint_raw/local), received at ingress.receipt_time.
inline PlannerSetpointResult ingestPlannerSetpoint(DroneController& controller,
                                                   const PositionTargetIngress& ingress) {
    const ControllerConfig config = controller.getConfig();
    const bool streaming_dfbc =
        config.tracking_backend == TrackingBackend::DFBC &&
        config.dfbc.reference_source == DfbcReferenceSource::PLANNER_SETPOINT;
    if (config.tracking_backend != TrackingBackend::PX4_LOCAL &&
        config.tracking_backend != TrackingBackend::SMC &&
        !usesPairedPvaTracking(config.tracking_backend) && !streaming_dfbc) {
        return PlannerSetpointResult::kNotUsed;
    }
    PositionTargetIngress fields = ingress;
    const bool px4 = config.tracking_backend == TrackingBackend::PX4_LOCAL;
    if (px4 && ingress.coordinate_frame != 0U && ingress.coordinate_frame != 1U &&
        ingress.coordinate_frame != 7U && ingress.coordinate_frame != 8U &&
        ingress.coordinate_frame != 9U)
        return PlannerSetpointResult::kRejectedCoordinateFrame;
    if (px4 && fields.type_mask == 0U) {
        fields.type_mask = config.local_type_mask;
        if (config.enable_yaw_control) fields.type_mask &= static_cast<uint16_t>(~kIgnoreYawBit);
    }
    // Canonicalize unused wire fields before validating or caching. The lifter and
    // ingress then evaluate precisely the same derivatives, including partial masks.
    for (int i = 0; i < 3; ++i) {
        if (fields.type_mask & (kIgnorePxBit << i)) fields.position[i] = 0.0;
        if (fields.type_mask & (kIgnoreVxBit << i)) fields.velocity[i] = 0.0;
        if (fields.type_mask & (kIgnoreAfxBit << i)) fields.acceleration[i] = 0.0;
    }
    if (fields.type_mask & kIgnoreYawBit) fields.yaw = 0.0;
    if (fields.type_mask & kIgnoreYawRateBit) fields.yaw_rate = 0.0;
    MpcTrajectoryState trajectory =
        ingestPositionTarget(fields, config.tracking_backend, config.px4_local_lift);
    if (usesPairedPvaTracking(config.tracking_backend) &&
        !smcWorldPvaAvailable(ingress.type_mask, ingress.coordinate_frame)) {
        return PlannerSetpointResult::kRejectedSmcFrame;
    }
    if (usesStageEffectiveTime(config.tracking_backend, config.px4_local_lift) &&
        !trajectory.is_valid) {
        return (config.tracking_backend == TrackingBackend::SMC ||
                usesPairedPvaTracking(config.tracking_backend)) &&
                       !smcWorldPvaAvailable(ingress.type_mask, ingress.coordinate_frame)
                   ? PlannerSetpointResult::kRejectedSmcFrame
                   : PlannerSetpointResult::kRejectedEffectiveTime;
    }
    constexpr double kMaxSaneReferenceVelocityMps = 50.0;
    constexpr double kMaxSaneReferenceAccelerationMps2 = 100.0;
    if (!fields.position.allFinite() || !fields.velocity.allFinite() ||
        !fields.acceleration.allFinite() || !std::isfinite(fields.yaw) ||
        !std::isfinite(fields.yaw_rate) || fields.velocity.norm() > kMaxSaneReferenceVelocityMps ||
        (!(fields.type_mask & kForceBit) && fields.acceleration.norm() > kMaxSaneReferenceAccelerationMps2))
        return PlannerSetpointResult::kRejectedOutOfBounds;

    const bool integrates_segment =
        !(px4 && (config.px4_local_lift == Px4LocalLiftMode::ZeroOrderHold ||
                  !legacyUsesWorldAcceleration(trajectory, config.local_type_mask))) &&
        !(config.tracking_backend == TrackingBackend::PVA_PD && config.pd.hold_reference);
    const auto inside = [&](double tau) {
        const auto out = liftWorldLocalAtElapsed(trajectory, tau, fields.type_mask,
                                                 config.enable_yaw_control);
        return Eigen::Vector3d(out.vx, out.vy, out.vz).norm() <= kMaxSaneReferenceVelocityMps &&
               (!config.safety.world_boundary ||
                !outsideCommandBounds(out, *config.safety.world_boundary, controller.getSensorData()));
    };
    if (!inside(0.0)) return PlannerSetpointResult::kRejectedOutOfBounds;
    if (integrates_segment && config.planning_period > 0.0) {
        if (!inside(config.planning_period)) return PlannerSetpointResult::kRejectedOutOfBounds;
        // Position extrema of a constant-acceleration segment can be between its ends.
        if (config.safety.world_boundary && config.safety.world_boundary->control_bounds) {
            for (int axis = 0; axis < 3; ++axis) {
                if (fields.acceleration[axis] == 0.0) continue;
                const double extremum = -fields.velocity[axis] / fields.acceleration[axis];
                if (extremum > 0.0 && extremum < config.planning_period && !inside(extremum))
                    return PlannerSetpointResult::kRejectedOutOfBounds;
            }
        }
    }
    const bool uses_effective_time =
        usesStageEffectiveTime(config.tracking_backend, config.px4_local_lift);
    const auto& exit_fence = controller.custom1ExitFence();
    if (exit_fence.active) {
        if (ingress.steady_receipt_s && exit_fence.steady_time_s) {
            // Check pre-exit receipt before steady-time projection; defer pre-exit stage
            // check until after projection so receiver-only forward wall steps recover
            // the admitted source steady epoch cleanly.
            const bool pre_exit_receipt = uses_effective_time
                                              ? (*ingress.steady_receipt_s < *exit_fence.steady_time_s)
                                              : (*ingress.steady_receipt_s <= *exit_fence.steady_time_s);
            if (pre_exit_receipt) {
                return PlannerSetpointResult::kRejectedEffectiveTime;
            }
        } else {
            const double dispatch = ingress.receipt_time.toSec() + ingress.delivery_delay_s;
            const bool rewound = !ingress.steady_receipt_s && ingress.delivery_delay_s >= 0.0 &&
                dispatch < exit_fence.domain_time.toSec() - config.planning_period &&
                std::abs(trajectory.scheduled_lead_s) <= config.planning_period;
            if (rewound) {
                controller.clearCustom1ExitFence();
            } else {
                const bool pre_exit_receipt = uses_effective_time
                                                  ? (ingress.receipt_time < exit_fence.domain_time)
                                                  : (ingress.receipt_time <= exit_fence.domain_time);
                const bool pre_exit_stage =
                    uses_effective_time && ingress.header_stamp <= exit_fence.domain_time;
                if (pre_exit_receipt || pre_exit_stage) {
                    return PlannerSetpointResult::kRejectedEffectiveTime;
                }
            }
        }
    }
    if (uses_effective_time) {
        auto& buffer = controller.mpcTrajectoryBuffer();
        // Promote any already-due pending segments before projecting or ordering
        // the incoming stage so activation-time steady re-anchoring updates `previous` first.
        promoteTrajectorySample(buffer, ingress.receipt_time, config.tracking_backend,
                                config.px4_local_lift, ingress.steady_receipt_s);
        const auto& previous = buffer.hasPending() ? buffer.latestPending() : buffer.active();
        if (trajectory.steady_stage_start_s && previous.is_valid && previous.steady_stage_start_s) {
            const double projected = *previous.steady_stage_start_s +
                (static_cast<int64_t>(ingress.header_stamp.toNSec()) -
                 static_cast<int64_t>(previous.planning_time.toNSec())) * 1e-9;
            const double clock_change = trajectory.receipt_wall_minus_steady_s -
                                        previous.receipt_wall_minus_steady_s;
            // Keep the admitted source epoch across receiver-only corrections. Re-anchor
            // only when the receiver and source exhibit the same jump to a present stage.
            const bool shared_step = std::abs(clock_change) > config.planning_period &&
                std::abs(trajectory.scheduled_lead_s) <= config.planning_period &&
                std::abs(projected - *trajectory.steady_stage_start_s - clock_change) <=
                    config.planning_period;
            if (!shared_step) {
                if (ingress.header_stamp <= previous.planning_time ||
                    (buffer.active().is_valid && buffer.active().steady_stage_start_s &&
                     projected <= *buffer.active().steady_stage_start_s))
                    return PlannerSetpointResult::kRejectedEffectiveTime;
                trajectory.steady_stage_start_s = projected;
                trajectory.anchor_steady_on_activation = false;
            }
            trajectory.scheduled_lead_s = *trajectory.steady_stage_start_s - *ingress.steady_receipt_s;
        } else if (previous.is_valid && ingress.header_stamp <= previous.planning_time) {
            // In simulation the ROS clock is the source and receipt clock. Only an
            // observed rewind of that clock can open a new ordering epoch.
            const double previous_receipt = previous.planning_time.toSec() - previous.scheduled_lead_s;
            const double dispatch = ingress.receipt_time.toSec() + ingress.delivery_delay_s;
            const bool rewound = !ingress.steady_receipt_s && ingress.delivery_delay_s >= 0.0 &&
                dispatch < previous_receipt - config.planning_period &&
                std::abs(trajectory.scheduled_lead_s) <= config.planning_period;
            if (!rewound) return PlannerSetpointResult::kRejectedEffectiveTime;
        }
        if (exit_fence.active && ingress.steady_receipt_s && exit_fence.steady_time_s &&
            trajectory.steady_stage_start_s) {
            if (*trajectory.steady_stage_start_s <= *exit_fence.steady_time_s) {
                return PlannerSetpointResult::kRejectedEffectiveTime;
            }
            if (!exit_fence.domain_time.isZero()) {
                // If wall time stepped backward across Custom1 exit, delayed pre-exit
                // packets can look like future staged setpoints on the stepped clock
                // (e.g. a -4 s step maps exit-10 ms to +3.99 s inside the 5 s window).
                // Reject ambiguous future stages whose header could belong to the old
                // exit epoch while preserving ordinary 3.5 s prestaging (no backward
                // step, or outside the pre-exit ambiguity window), receiver-only steps
                // after a new epoch is active, and immediate present-time recovery.
                const double old_epoch_offset_s =
                    (static_cast<int64_t>(ingress.header_stamp.toNSec()) -
                     static_cast<int64_t>(exit_fence.domain_time.toNSec())) * 1e-9;
                const double steady_stage_offset_s =
                    *trajectory.steady_stage_start_s - *exit_fence.steady_time_s;
                const double epoch_step_since_exit_s =
                    old_epoch_offset_s - steady_stage_offset_s;
                const double planning_period_s =
                    config.planning_period > 0.0 ? config.planning_period : 0.1;
                const double present_lead_tol_s = planning_period_s * 1.25;
                const double backward_step_tol_s = std::min(0.1, planning_period_s);
                const double steady_since_exit_s =
                    *ingress.steady_receipt_s - *exit_fence.steady_time_s;
                if (epoch_step_since_exit_s < -backward_step_tol_s &&
                    trajectory.scheduled_lead_s > present_lead_tol_s + 1e-6 &&
                    steady_since_exit_s <= 2.0 * kMaxPlannerStagingLeadS &&
                    old_epoch_offset_s >= -kMaxPlannerStagingLeadS &&
                    old_epoch_offset_s <= kMaxPlannerStagingLeadS) {
                    return PlannerSetpointResult::kRejectedEffectiveTime;
                }
            }
        }
        if ((config.planning_period > 0.0 &&
             trajectory.scheduled_lead_s < -config.planning_period - 1e-9) ||
            (trajectory.steady_stage_start_s && *trajectory.steady_stage_start_s <= 0.0) ||
            trajectory.scheduled_lead_s > kMaxPlannerStagingLeadS)
            return PlannerSetpointResult::kRejectedEffectiveTime;
    }

    // A delayed ROS owner must not grant a fresh lease to a reference that expired
    // in its callback queue. Scheduled stages keep their original effective time.
    const bool bounded_stage = usesPairedPvaTracking(config.tracking_backend) ||
        (px4 && config.px4_local_lift == Px4LocalLiftMode::Legacy);
    if (bounded_stage && ingress.delivery_delay_s > 0.0 &&
        ingress.delivery_delay_s - trajectory.scheduled_lead_s >
            config.planning_period * std::max(1.0, config.safety.paired_pva_reference_grace_periods))
        return PlannerSetpointResult::kRejectedEffectiveTime;
    if (!cacheTrajectorySample(controller.mpcTrajectoryBuffer(), trajectory, ingress.receipt_time,
                               config, ingress.steady_receipt_s)) {
        return PlannerSetpointResult::kRejectedEffectiveTime;
    }
    return PlannerSetpointResult::kCached;
}

// A hover thrust estimate. stamp_sec is the message stamp (zero when unstamped, then the receipt
// time stands in). Returns true when the estimate is usable.
inline bool ingestHoverThrust(SensorData& sensor, double hover_thrust, uint32_t flags,
                              double stamp_sec, double receipt_sec) {
    if (!std::isfinite(hover_thrust) || hover_thrust <= 0.0 || hover_thrust >= 1.0) {
        sensor.hover_thrust_estimate_available = false;
        sensor.hover_thrust_estimate_flags = flags;
        return false;
    }
    sensor.hover_thrust_estimate = hover_thrust;
    sensor.hover_thrust_estimate_stamp = stamp_sec != 0.0 ? stamp_sec : receipt_sec;
    sensor.hover_thrust_estimate_available = true;
    sensor.hover_thrust_estimate_flags = flags;
    return true;
}

}  // namespace px4_multirotor_controller
