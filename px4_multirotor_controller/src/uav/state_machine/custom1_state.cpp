#include "px4_multirotor_controller/uav/state_machine/custom1_state.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/common/time.h"
#include "px4_multirotor_controller/control/trajectory_bounds.h"
#include "px4_multirotor_controller/drone_controller.h"
#include "px4_multirotor_controller/nmpc/uav_nmpc_solver.h"
#include "px4_multirotor_controller/tracking/pva_smc.h"

namespace px4_multirotor_controller {

namespace {
// Limit requested acceleration independently of tracking residual, including
// the feedforward-only path. The FCU still receives position and velocity.
void limitCommandAcceleration(Setpoint& out, const ControllerConfig& config) {
    const double xy = std::hypot(out.ax, out.ay);
    const double xy_limit = config.safety.acc_saturation_xy;
    if (xy_limit > 0.0 && xy > xy_limit) {
        const double scale = std::nextafter(xy_limit, 0.0) / xy;
        out.ax *= scale;
        out.ay *= scale;
    }
    if (config.safety.acc_saturation_z > 0.0)
        out.az = std::clamp(out.az, -config.safety.acc_saturation_z, config.safety.acc_saturation_z);
}
}  // namespace

Custom1State::Custom1State(DroneController& controller) : controller_(controller) {}

double Custom1State::plannerNow(double domain_now_s) const {
    return use_steady_planner_clock_ ? controller_.getSensorData().current_monotonic_s : domain_now_s;
}

double Custom1State::plannerWake(double planner_due_s, double domain_now_s) const {
    if (!use_steady_planner_clock_) return planner_due_s;
    return controllerDueAt(domain_now_s, std::max(0.0, planner_due_s - plannerNow(domain_now_s)));
}

void Custom1State::syncPlannerClockDomain(double current_time) {
    if (tracking_armed_) return;
    const auto& config = controller_.getConfig();
    const auto& buffer = controller_.mpcTrajectoryBuffer();
    const auto has_steady_stamp = [](const MpcTrajectoryState& stage) {
        return stage.steady_stage_start_s.has_value() || stage.anchor_steady_on_activation;
    };
    const double mono = controller_.getSensorData().current_monotonic_s;
    if (!use_steady_planner_clock_ && mono > 0.0 &&
        (has_steady_stamp(buffer.active()) || (buffer.hasPending() && has_steady_stamp(buffer.pending())))) {
        const double elapsed_s = std::max(0.0, current_time - acquisition_start_s_);
        use_steady_planner_clock_ = true;
        acquisition_start_s_ = mono - elapsed_s;
        last_publish_time_ = 0.0;
    }
    if (admitted_pending_time_.isZero() && usesPairedPvaTracking(config.tracking_backend) &&
        buffer.hasPending() && buffer.pending().scheduled_lead_s > 0.0 &&
        buffer.pending().scheduled_lead_s <= kMaxPlannerStagingLeadS) {
        admitted_pending_time_ = buffer.pending().planning_time;
    }
}

MpcTrajectoryState Custom1State::activeStage() const {
    auto stage = controller_.mpcTrajectoryBuffer().active();
    if (use_steady_planner_clock_) {
        if (stage.steady_stage_start_s && *stage.steady_stage_start_s > 0.0)
            stage.planning_time = Time(*stage.steady_stage_start_s);
        else
            stage.is_valid = false;
    }
    return stage;
}

double Custom1State::acquisitionDeadline(const ControllerConfig& config) const {
    double start = acquisition_start_s_;
    const auto& buffer = controller_.mpcTrajectoryBuffer();
    const auto& stage = buffer.hasPending() ? buffer.pending() : buffer.active();
    if (!admitted_pending_time_.isZero() && stage.planning_time == admitted_pending_time_) {
        const double activation = use_steady_planner_clock_ && stage.steady_stage_start_s ?
            *stage.steady_stage_start_s : stage.planning_time.toSecAtOrAfter();
        start = std::max(start, std::min(activation, acquisition_start_s_ + kMaxPlannerStagingLeadS));
    }
    return controllerDueAt(start, std::max(2.0, 4.0 * config.safety.max_paired_pva_dropout_s));
}

std::optional<double> Custom1State::nextWake() const {
    const auto config = controller_.getConfig();
    const double now_sec = controller_.getCurrentTime();
    const Time now(now_sec);
    const auto& buffer = controller_.mpcTrajectoryBuffer();
    const auto& sample = buffer.active();
    std::optional<double> due;
    const auto include = [&](std::optional<double> candidate) {
        due = earlierDeadline(due, candidate);
    };
    const auto publish_due = [&] {
        return plannerWake(controllerDueAt(last_publish_time_, controller_.custom1PublishPeriod()), now_sec);
    };
    const auto synchronous_due = [&](double period) {
        period = std::max(1.0e-3, period);
        if (last_publish_time_ <= 0.0)
            return now_sec > 0.0 ? now_sec : controllerDueAt(now_sec, period);
        return controllerDueAt(last_publish_time_, period);
    };

    const auto& sensor = controller_.getSensorData();
    const bool pair_fresh = sensor_checks::isPairedLocalPvFresh(
        sensor, now_sec, config.safety.paired_local_pv_timeout_s);
    const bool effective_time = usesStageEffectiveTime(config.tracking_backend,
                                                       config.px4_local_lift);
    if (buffer.hasPending() && effective_time) {
        const auto& pending = buffer.pending();
        if (use_steady_planner_clock_ && pending.steady_stage_start_s &&
            (!pending.anchor_steady_on_activation ||
             std::abs(now_sec - plannerNow(now_sec) - pending.receipt_wall_minus_steady_s) >= 0.1))
            include(plannerWake(*pending.steady_stage_start_s, now_sec));
        else
            include(pending.planning_time.toSecAtOrAfter());
    }
    const bool bounded_grace = usesPairedPvaTracking(config.tracking_backend) ||
        (config.tracking_backend == TrackingBackend::PX4_LOCAL &&
         config.px4_local_lift == Px4LocalLiftMode::Legacy);
    if (sample.is_valid && !sample.planning_time.isZero() && (effective_time || bounded_grace)) {
        const double active_horizon =
            bounded_grace && tracking_armed_ &&
                    (usesPairedPvaTracking(config.tracking_backend) ||
                     legacyUsesWorldAcceleration(sample, config.local_type_mask))
                ? config.planning_period *
                      std::max(1.0, config.safety.paired_pva_reference_grace_periods)
                : config.planning_period;
        const auto period_ns = segmentPeriodNs(active_horizon);
        if (period_ns >= 0) {
            const auto stage = activeStage();
            if (stage.is_valid) {
                const Time expires = stage.planning_time + Duration().fromNSec(period_ns + 1);
                if (Time(plannerNow(now_sec)) < expires)
                    include(plannerWake(expires.toSecAtOrAfter(), now_sec));
            }
        }
    }

    if (usesPairedPvaTracking(config.tracking_backend)) {
        include(publish_due());
        if (tracking_armed_ && pair_fresh && sensor.paired_local_pv.has_value()) {
            if (sensor.current_monotonic_s > 0.0 &&
                sensor.paired_local_pv->pair_receipt_monotonic_s > 0.0) {
                const double age_mono =
                    sensor.current_monotonic_s - sensor.paired_local_pv->pair_receipt_monotonic_s;
                const double remaining =
                    std::max(0.0, config.safety.paired_local_pv_timeout_s - age_mono);
                include(controllerStrictDueAt(now_sec, remaining));
            } else {
                include(controllerStrictDueAt(sensor.paired_local_pv->rx_s,
                                              config.safety.paired_local_pv_timeout_s));
            }
        }
        if (reference_dropout_since_ >= 0.0 && !reference_finish_event_posted_) {
            include(plannerWake(controllerDueAt(reference_dropout_since_,
                                                config.safety.max_paired_pva_dropout_s), now_sec));
        }
        if (!tracking_armed_) {
            include(trajectory_wait_log_timer_.dueAt(1.0));
            if (!reference_finish_event_posted_) {
                include(plannerWake(acquisitionDeadline(config), now_sec));
            }
        }
        return due;
    }
    if (config.tracking_backend == TrackingBackend::PX4_LOCAL) {
        include(publish_due());
        if (config.px4_local_lift == Px4LocalLiftMode::Legacy) {
            if (reference_dropout_since_ >= 0.0 && !reference_finish_event_posted_)
                include(plannerWake(controllerDueAt(reference_dropout_since_, config.safety.max_paired_pva_dropout_s), now_sec));
            if (!tracking_armed_ && !reference_finish_event_posted_)
                include(plannerWake(acquisitionDeadline(config), now_sec));
        }
        return due;
    }
    if (config.tracking_backend == TrackingBackend::SMC) {
        const bool ready = stageWindowOpen(sample, now, config.planning_period) &&
                           smcWorldPvaAvailable(sample.type_mask, sample.coordinate_frame) &&
                           passThroughMayTakeSetpoint(sample, hover_x_, hover_y_, hover_z_,
                                                      config.nmpc.plan_hover_xy_tol,
                                                      config.nmpc.plan_hover_z_tol, tracking_armed_);
        if (ready && sync_strategy_entered_)
            include(synchronous_due(config.nmpc.control_period));
        else
            include(publish_due());
        if (!ready && !tracking_armed_ && !tracking_position_held_)
            include(trajectory_wait_log_timer_.dueAt(1.0));
        return due;
    }
    if (config.tracking_backend == TrackingBackend::DFBC) {
        const bool streaming = config.dfbc.reference_source == DfbcReferenceSource::PLANNER_SETPOINT;
        const bool ready = streaming
            ? stageWindowOpen(sample, now, config.planning_period) &&
                  smcWorldPvaAvailable(sample.type_mask, sample.coordinate_frame) &&
                  passThroughMayTakeSetpoint(sample, hover_x_, hover_y_, hover_z_,
                                             config.nmpc.plan_hover_xy_tol,
                                             config.nmpc.plan_hover_z_tol, tracking_armed_)
            : controller_.activeTrajectoryCache().valid();
        if (ready) {
            include(synchronous_due(dfbc_strategy_.period()));
            if (!streaming)
                include(controller_.activeTrajectoryCache().nextTimeRemainingAtMost(
                    now, std::max(1.0e-3, dfbc_strategy_.period()) + 1.0e-6));
        } else {
            include(publish_due());
            if (!streaming) include(nmpc_wait_log_timer_.dueAt(1.0));
        }
        return due;
    }

    if (request_in_flight_)
        include(controllerStrictDueAt(request_deadline_, 0.0));
    if (!controller_.activeTrajectoryCache().valid()) {
        include(publish_due());
        include(nmpc_wait_log_timer_.dueAt(1.0));
        return due;
    }
    const double span = config.nmpc.prediction_horizon /
                        static_cast<double>(UavNmpcSolver::horizonSteps()) *
                        static_cast<double>(UavNmpcSolver::horizonSteps() + 1);
    include(controller_.activeTrajectoryCache().nextTimeRemainingAtMost(now, span + 1.0e-6));
    if (last_success_time_ > 0.0 && config.nmpc.result_timeout > 0.0) {
        const double stale = controllerStrictDueAt(last_success_time_, config.nmpc.result_timeout);
        if (now_sec < stale) {
            include(stale);
        } else {
            include(publish_due());
            include(controller_.nmpcStaleOutputLogTimer().dueAt(1.0));
        }
    }
    if (!request_in_flight_) {
        include(last_request_time_ <= 0.0
                    ? (now_sec > 0.0 ? now_sec : controllerDueAt(now_sec, config.nmpc.control_period))
                    : controllerDueAt(last_request_time_, config.nmpc.control_period));
    }
    return due;
}

void Custom1State::onEnter() {
    const auto& config = controller_.getConfig();
    controller_.clearCustom1Request();
    controller_.clearHandoffHoverPosition();
    command_time_ = controller_.getCurrentTime();
    admitted_pending_time_ = Time{};
    const auto& buffer = controller_.mpcTrajectoryBuffer();
    const auto has_steady_stamp = [](const MpcTrajectoryState& stage) {
        return stage.steady_stage_start_s.has_value() || stage.anchor_steady_on_activation;
    };
    use_steady_planner_clock_ = controller_.getSensorData().current_monotonic_s > 0.0 &&
        (has_steady_stamp(buffer.active()) || (buffer.hasPending() && has_steady_stamp(buffer.pending())));
    acquisition_start_s_ = plannerNow(command_time_);
    if (usesPairedPvaTracking(config.tracking_backend) && buffer.hasPending() &&
        buffer.pending().scheduled_lead_s > 0.0 &&
        buffer.pending().scheduled_lead_s <= kMaxPlannerStagingLeadS)
        admitted_pending_time_ = buffer.pending().planning_time;
    hover_x_ = sensor_checks::worldX(controller_.getSensorData(), config.tracking_backend);
    hover_y_ = sensor_checks::worldY(controller_.getSensorData(), config.tracking_backend);
    hover_z_ = sensor_checks::worldZ(controller_.getSensorData(), config.tracking_backend);
    tracking_armed_ = false;
    control_generation_ = controller_.nmpcResultBuffer().beginGeneration();
    request_sequence_ = controller_.nmpcResultBuffer().lastRequestSequence();
    in_flight_sequence_ = 0;
    consumed_result_sequence_ = request_sequence_;
    request_in_flight_ = false;
    last_request_time_ = 0.0;
    request_deadline_ = 0.0;
    last_success_time_ = 0.0;
    last_publish_time_ = 0.0;
    consecutive_failures_ = 0;
    reference_finish_event_posted_ = false;
    sync_strategy_entered_ = false;
    tracking_position_held_ = false;
    tracking_frozen_hover_ = Setpoint{};
    braking_endpoint_.reset();
    emitted_stage_revision_.reset();
    paired_pv_seen_ = sensor_checks::isPairedLocalPvFresh(
        controller_.getSensorData(), command_time_, config.safety.paired_local_pv_timeout_s);
    paired_feedback_used_ = false;
    reference_dropout_since_ = -1.0;
    last_valid_ref_expiry_s_ = -1.0;
    yaw_target_latched_ = false;
    yaw_braking_for_dropout_ = false;
    controller_.nmpcStaleOutputLogTimer().reset();

    if (config.tracking_backend == TrackingBackend::NMPC) {
        controller_.resetYawSmoother();
        controller_.logInfo("[Custom1State] Custom1 latched (nmpc); holding hover until reference");
        controller_.activeTrajectoryCache().clear();
        controller_.emitFlightEffect(FlightReferenceActivation{command_time_});
        return;
    }
    if (config.tracking_backend == TrackingBackend::DFBC) {
        controller_.resetYawSmoother();
        controller_.logInfo("[Custom1State] Custom1 latched (dfbc); holding hover until reference");
        controller_.activeTrajectoryCache().clear();
        dfbc_strategy_.configure(config);
        if (config.dfbc.reference_source == DfbcReferenceSource::PLANNER_SETPOINT) {
            controller_.mpcTrajectoryBuffer() = MpcTrajectoryBuffer{};
            return;
        }
        controller_.emitFlightEffect(FlightReferenceActivation{command_time_});
        return;
    }
    if (config.tracking_backend == TrackingBackend::SMC) {
        controller_.resetYawSmoother();
        controller_.logInfo(
            "[Custom1State] Custom1 latched (smc); holding hover until effective PVA");
        smc_strategy_.configure(config);
        return;
    }
    if (usesPairedPvaTracking(config.tracking_backend)) {
        controller_.custom1PublishPeriod() = 0.01;
        controller_.logInfo(
            "[Custom1State] Custom1 latched for paired PVA tracking; holding hover until aligned "
            "effective PVA and fresh local_pv");
        holdTrackingPosition(command_time_);
        return;
    }

    controller_.custom1PublishPeriod() = kPx4LocalSetpointPublishInterval;
    controller_.logInfo(
        "[Custom1State] Custom1 latched (px4_local); holding hover until world PV/PVA");
    px4_local_raw_strategy_.configure(config);
    px4_local_raw_strategy_.enter(controller_.getSensorData(), Time(command_time_));
    return;
}

void Custom1State::onTick() {
    const double current_time = controller_.getCurrentTime();
    const auto backend = controller_.getConfig().tracking_backend;
    if (backend == TrackingBackend::NMPC) {
        handleNmpcEventMode(current_time);
        return;
    }
    if (backend == TrackingBackend::DFBC) {
        handleSynchronousAttitudeRateMode(current_time);
        return;
    }
    if (backend == TrackingBackend::SMC) {
        handleSmcMode(current_time);
        return;
    }
    if (usesPairedPvaTracking(backend)) {
        handlePairedPvaTracking(current_time);
        return;
    }
    handlePx4LocalPassThrough(current_time);
    return;
}

void Custom1State::handlePairedPvaTracking(double current_time) {
    syncPlannerClockDomain(current_time);
    const auto config = controller_.getConfig();
    const double stage_now_s = plannerNow(current_time);
    const Time now(stage_now_s);
    auto& buffer = controller_.mpcTrajectoryBuffer();
    promoteTrajectorySample(buffer, Time(current_time), config.tracking_backend,
                            config.px4_local_lift, stage_now_s);
    // Ingress may have promoted the active stage before this turn.
    const bool frame_switched = emitted_stage_revision_ != buffer.activeRevision();
    const auto reference = activeStage();
    const auto& sensor = controller_.getSensorData();
    const bool pair_fresh = sensor_checks::isPairedLocalPvFresh(
        sensor, current_time, config.safety.paired_local_pv_timeout_s);
    if (pair_fresh) paired_pv_seen_ = true;
    const double grace_periods = std::max(1.0, config.safety.paired_pva_reference_grace_periods);
    const double grace_horizon = config.planning_period * grace_periods;
    const bool nominal_open = stageWindowOpen(reference, now, config.planning_period);
    const bool grace_open = stageWindowOpen(reference, now, grace_horizon);
    const bool pva_frame_and_mask_ok =
        smcWorldPvaAvailable(reference.type_mask, reference.coordinate_frame);
    // Only initial takeover needs to match hover. A returning, admissible planner
    // frame cannot be classified as expired based on its distance from a hold.
    const bool aligned = passThroughMayTakeSetpoint(
        reference, hover_x_, hover_y_, hover_z_, config.nmpc.plan_hover_xy_tol,
        config.nmpc.plan_hover_z_tol, tracking_armed_);

    // Check delayed-turn / post-deadline dropout escalation BEFORE accepting recovery (F-01 / R2).
    if (tracking_armed_) {
        if (reference_dropout_since_ >= 0.0 &&
            (stage_now_s - reference_dropout_since_) >= config.safety.max_paired_pva_dropout_s) {
            postReferenceFinished(current_time,
                                  "paired PVA dropout deadline elapsed before recovery");
            return;
        }
        if (reference_dropout_since_ < 0.0) {
            if (last_valid_ref_expiry_s_ >= 0.0) {
                const double ref_resume_s =
                    (nominal_open || grace_open) ? reference.planning_time.toSec() : stage_now_s;
                if (ref_resume_s > last_valid_ref_expiry_s_ &&
                    (ref_resume_s - last_valid_ref_expiry_s_) >=
                        config.safety.max_paired_pva_dropout_s) {
                    reference_dropout_since_ = last_valid_ref_expiry_s_;
                    postReferenceFinished(
                        current_time,
                        "paired PVA reference gap exceeded dropout limit across delayed turn");
                    return;
                }
            }
        }
    }

    const auto handle_armed_dropout = [&](const char* warn_msg, const char* finish_msg, bool expired = false) {
        if (reference_dropout_since_ < 0.0) {
            // Invalid input cannot advance or shorten the last admissible stage's horizon.
            reference_dropout_since_ = last_valid_ref_expiry_s_ >= 0.0 ?
                last_valid_ref_expiry_s_ : stage_now_s;
            if ((stage_now_s - reference_dropout_since_) >=
                config.safety.max_paired_pva_dropout_s) {
                postReferenceFinished(current_time, finish_msg);
                return;
            }
            controller_.logWarn("%s", warn_msg);
            holdTrackingPosition(current_time, expired);
            return;
        }
        if ((stage_now_s - reference_dropout_since_) >=
            config.safety.max_paired_pva_dropout_s) {
            postReferenceFinished(current_time, finish_msg);
            return;
        }
        if (!tracking_position_held_ || shouldPublish(current_time)) {
            holdTrackingPosition(current_time, expired);
        }
    };

    if ((!nominal_open && !grace_open) || !aligned || !pva_frame_and_mask_ok ||
        (!tracking_armed_ && !paired_pv_seen_)) {
        if (tracking_armed_) {
            handle_armed_dropout(
                "[Custom1State] Paired PVA reference is unavailable beyond grace window; "
                "holding zero-velocity hover",
                "paired PVA reference dropout exceeded limit", !grace_open);
            return;
        }
        if (stage_now_s >= acquisitionDeadline(config)) {
            postReferenceFinished(current_time,
                                  "paired PVA initial acquisition timed out before takeover");
            return;
        }
        if (shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
            controller_.logWarn(
                "[Custom1State] Waiting for aligned effective PVA reference");
        }
        if (shouldPublish(current_time)) {
            holdTrackingPosition(current_time);
        }
        return;
    }

    const bool just_armed_or_recovered =
        !tracking_armed_ || reference_dropout_since_ >= 0.0 || yaw_braking_for_dropout_;
    const bool feedback_changed = pair_fresh != paired_feedback_used_;
    if (!feedback_changed && !frame_switched && !just_armed_or_recovered && !shouldPublish(current_time)) {
        return;
    }
    const bool pd = config.tracking_backend == TrackingBackend::PVA_PD;
    Setpoint lifted;
    if (nominal_open) {
        const Time reference_time = pd && config.pd.hold_reference ? reference.planning_time : now;
        lifted = liftWorldLocal(reference, reference_time, config.local_type_mask,
                                config.enable_yaw_control);
    } else {
        // Bounded 2-3 period jitter grace: C^1 Hermite velocity spline braking to v(G)=0, a(G)=0
        // with continuous entry acceleration a(0)=a_1 and strictly bounded position displacement.
        const int64_t period_ns = std::max<int64_t>(0, segmentPeriodNs(config.planning_period));
        const Time stage_end = reference.planning_time + Duration().fromNSec(period_ns);
        const Time eval_end = pd && config.pd.hold_reference ? reference.planning_time : stage_end;
        lifted = liftWorldLocal(reference, eval_end, config.local_type_mask,
                                config.enable_yaw_control);
        lifted = brakeWorldSegment(lifted, config.planning_period, grace_horizon,
                                   (now - stage_end).toSec());
    }
    if (config.safety.world_boundary && outsideCommandBounds(lifted, *config.safety.world_boundary, sensor)) {
        if (tracking_armed_) {
            handle_armed_dropout(
                "[Custom1State] Paired PVA lifted command exceeded control bounds; "
                "holding bounded zero-velocity hover",
                "paired PVA lifted command remained outside control bounds");
        } else if (!tracking_position_held_ || shouldPublish(current_time)) {
            holdTrackingPosition(current_time);
        }
        return;
    }
    // The FCU continues closing its onboard position/velocity loops on the world PVA
    // reference. Missing synchronized feedback removes only the companion correction.
    // Its absence says nothing about planner liveness or proximity to a neighbour.
    Setpoint out = lifted;
    if (pair_fresh)
        out = pd ? pvaPdSetpoint(lifted, *sensor.paired_local_pv, config)
                 : pvaSmcSetpoint(lifted, *sensor.paired_local_pv, config);
    if (!nominal_open && pair_fresh) {
        // The onboard position loop remains enabled throughout hold. Fade only
        // the companion correction, which otherwise persists at zero reference velocity.
        const double fraction = std::clamp((grace_horizon - (now - reference.planning_time).toSec()) /
                                           (grace_horizon - config.planning_period), 0.0, 1.0);
        const double weight = fraction * fraction * (3.0 - 2.0 * fraction);
        out.ax = lifted.ax + weight * (out.ax - lifted.ax);
        out.ay = lifted.ay + weight * (out.ay - lifted.ay);
        out.az = lifted.az + weight * (out.az - lifted.az);
    }
    if (feedback_changed) {
        if (pair_fresh) controller_.logInfo("[Custom1State] Fresh paired PVA feedback available");
        else controller_.logWarn("[Custom1State] Paired feedback expired; using bounded planner feedforward");
    }
    paired_feedback_used_ = pair_fresh;
    const bool out_finite =
        std::isfinite(out.x) && std::isfinite(out.y) && std::isfinite(out.z) &&
        std::isfinite(out.vx) && std::isfinite(out.vy) && std::isfinite(out.vz) &&
        std::isfinite(out.ax) && std::isfinite(out.ay) && std::isfinite(out.az);
    if (!out_finite) {
        if (tracking_armed_) {
            handle_armed_dropout(
                "[Custom1State] Paired PVA output non-finite; holding zero-velocity hover",
                "paired PVA output remained non-finite");
        } else if (!tracking_position_held_ || shouldPublish(current_time)) {
            holdTrackingPosition(current_time);
        }
        return;
    }

    limitCommandAcceleration(out, config);
    if (config.enable_yaw_control) {
        if (!positionTargetIgnored(lifted.type_mask, kIgnoreYawBit)) {
            double target_yaw = 0.0;
            if (tryQuaternionToYaw(lifted.qx, lifted.qy, lifted.qz, lifted.qw, target_yaw)) {
                const bool fresh_retarget = !yaw_target_latched_ || just_armed_or_recovered;
                controller_.trackAndApplyYaw(out, target_yaw, current_time, fresh_retarget);
                yaw_target_latched_ = true;
                yaw_braking_for_dropout_ = false;
            } else {
                controller_.brakeAndApplyYaw(out, current_time, !yaw_braking_for_dropout_);
                yaw_target_latched_ = false;
                yaw_braking_for_dropout_ = true;
            }
        } else {
            controller_.resetYawSmoother();
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = false;
        }
    } else {
        controller_.resetYawSmoother();
        yaw_target_latched_ = false;
        yaw_braking_for_dropout_ = false;
    }

    if (frame_switched) {
        rememberBrakingEndpoint(reference, config, grace_horizon);
        emitted_stage_revision_ = buffer.activeRevision();
    }
    if (!tracking_armed_) {
        tracking_armed_ = true;
        controller_.logInfo(
            "[Custom1State] Paired PVA takeover after aligned reference");
    }
    const int64_t grace_period_ns = std::max<int64_t>(0, segmentPeriodNs(grace_horizon));
    last_valid_ref_expiry_s_ =
        (reference.planning_time + Duration().fromNSec(grace_period_ns)).toSec();
    reference_dropout_since_ = -1.0;
    tracking_position_held_ = false;
    controller_.getSetpoint() = out;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = stage_now_s;
}

void Custom1State::handlePx4LocalPassThrough(
                                             double current_time) {
    syncPlannerClockDomain(current_time);
    const auto& config = controller_.getConfig();
    auto& buffer = controller_.mpcTrajectoryBuffer();
    const double stage_now_s = plannerNow(current_time);
    promoteTrajectorySample(buffer, Time(current_time), TrackingBackend::PX4_LOCAL,
                            config.px4_local_lift, stage_now_s);
    const auto sample = activeStage();
    const bool legacy = config.px4_local_lift == Px4LocalLiftMode::Legacy;
    const Time now(stage_now_s);
    const double grace_horizon = config.planning_period *
                                 std::max(1.0, config.safety.paired_pva_reference_grace_periods);
    auto lifted = liftForBackend(sample, now, config.planning_period, config.local_type_mask,
                                 config.enable_yaw_control, TrackingBackend::PX4_LOCAL,
                                 config.px4_local_lift);
    if (legacy && !lifted.success && legacyUsesWorldAcceleration(sample, config.local_type_mask) &&
        stageWindowOpen(sample, now, grace_horizon)) {
        const Time stage_end = sample.planning_time +
                               Duration().fromNSec(segmentPeriodNs(config.planning_period));
        auto end = liftWorldLocal(sample, stage_end, config.local_type_mask, config.enable_yaw_control);
        lifted.setpoint = brakeWorldSegment(end, config.planning_period, grace_horizon,
                                            (now - stage_end).toSec());
        limitCommandAcceleration(lifted.setpoint, config);
        lifted.success = true;
    }
    const bool recovering = legacy && tracking_armed_ && reference_dropout_since_ >= 0.0;
    const bool aligned = passThroughMayTakeSetpoint(
        sample, hover_x_, hover_y_, hover_z_, config.nmpc.plan_hover_xy_tol,
        config.nmpc.plan_hover_z_tol, tracking_armed_);
    if (legacy && tracking_armed_) {
        // Count missed time from the previous actual expiry, including a delayed owner turn
        // in which a new reference has already replaced the expired segment.
        const double resume_s = lifted.success ? sample.planning_time.toSec() : stage_now_s;
        if ((recovering && stage_now_s >= controllerDueAt(reference_dropout_since_, config.safety.max_paired_pva_dropout_s)) ||
            (last_valid_ref_expiry_s_ >= 0.0 &&
             resume_s >= controllerDueAt(last_valid_ref_expiry_s_, config.safety.max_paired_pva_dropout_s))) {
            holdTrackingPosition(current_time, true);
            postReferenceFinished(current_time, "PX4 local reference dropout exceeded limit");
            return;
        }
    }
    if (lifted.success && legacy &&
        config.safety.world_boundary &&
        outsideCommandBounds(lifted.setpoint, *config.safety.world_boundary, controller_.getSensorData()))
        lifted.success = false;
    if (!aligned || !lifted.success) {
        if (legacy && tracking_armed_) {
            if (!recovering)
                reference_dropout_since_ = last_valid_ref_expiry_s_ >= 0.0 ?
                    last_valid_ref_expiry_s_ : stage_now_s;
            if (!tracking_position_held_ || shouldPublish(current_time))
                holdTrackingPosition(current_time, !stageWindowOpen(sample, now, grace_horizon));
        } else if (legacy && stage_now_s >= acquisitionDeadline(config)) {
            holdTrackingPosition(current_time);
            postReferenceFinished(current_time, "PX4 local initial reference acquisition timed out");
        } else if (shouldPublish(current_time)) {
            if (legacy) holdTrackingPosition(current_time);
            else publishCurrentHoverSetpoint(current_time);
        }
        return;
    }

    const bool just_armed_or_recovered = !tracking_armed_ || recovering || yaw_braking_for_dropout_;
    if (!tracking_armed_) {
        tracking_armed_ = true;
        controller_.logInfo("[Custom1State] px4_local takeover after aligned reference");
    }
    if (legacy) {
        // Body/force commands stop extrapolating at one period. The planner
        // liveness deadline stays the same even when the safe output is a hold.
        last_valid_ref_expiry_s_ = (sample.planning_time +
            Duration().fromNSec(segmentPeriodNs(grace_horizon))).toSec();
        reference_dropout_since_ = -1.0;
    }
    if (!shouldPublish(current_time)) return;
    if (legacy && emitted_stage_revision_ != buffer.activeRevision()) {
        rememberBrakingEndpoint(sample, config, grace_horizon);
        emitted_stage_revision_ = buffer.activeRevision();
    }
    tracking_position_held_ = false;
    Setpoint out = lifted.setpoint;
    const bool owns_world_yaw_angle =
        config.enable_yaw_control && out.coordinate_frame == 1U &&
        !positionTargetIgnored(out.type_mask, kIgnoreYawBit) &&
        positionTargetIgnored(out.type_mask, kIgnoreYawRateBit);
    if (owns_world_yaw_angle) {
        double target_yaw = 0.0;
        if (tryQuaternionToYaw(out.qx, out.qy, out.qz, out.qw, target_yaw)) {
            const bool fresh_retarget = !yaw_target_latched_ || just_armed_or_recovered;
            controller_.trackAndApplyYaw(out, target_yaw, current_time, fresh_retarget);
            yaw_target_latched_ = true;
            yaw_braking_for_dropout_ = false;
        } else {
            controller_.brakeAndApplyYaw(out, current_time, !yaw_braking_for_dropout_);
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = true;
        }
    } else {
        controller_.resetYawSmoother();
        yaw_target_latched_ = false;
        yaw_braking_for_dropout_ = false;
    }
    controller_.getSetpoint() = out;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = stage_now_s;
}

void Custom1State::handleSmcMode(double current_time) {
    const ControllerConfig config = controller_.getConfig();
    const Time now(current_time);
    if (!sync_strategy_entered_) {
        sync_strategy_entered_ = smc_strategy_.enter(controller_.getSensorData(), now);
    }

    auto& buffer = controller_.mpcTrajectoryBuffer();
    promoteTrajectorySample(buffer, now, TrackingBackend::SMC, config.px4_local_lift);
    const MpcTrajectoryState& sample = buffer.active();
    const auto lifted = liftForBackend(sample, now, config.planning_period, config.local_type_mask,
                                       false, TrackingBackend::SMC, config.px4_local_lift);
    if (!lifted.success || !passThroughMayTakeSetpoint(
                               sample, hover_x_, hover_y_, hover_z_, config.nmpc.plan_hover_xy_tol,
                               config.nmpc.plan_hover_z_tol, tracking_armed_)) {
        if (tracking_armed_ && !tracking_position_held_) {
            if (shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
                controller_.logWarn(
                    "[Custom1State] SMC reference is outside its effective window; holding "
                    "position");
            }
            holdTrackingPosition(current_time);
            return;
        }
        if (tracking_position_held_) {
            if (shouldPublish(current_time)) {
                controller_.getSetpoint() = tracking_frozen_hover_;
                controller_.emitFlightEffect(FlightSetpoint{current_time});
                last_publish_time_ = current_time;
            }
            return;
        }
        if (!tracking_armed_ && shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
            controller_.logWarn(
                "[Custom1State] Waiting for an effective world-frame PVA before SMC tracking");
        }
        if (shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }

    if (!tracking_armed_) {
        tracking_armed_ = true;
        controller_.logInfo("[Custom1State] smc takeover after aligned reference");
    }
    if (!sync_strategy_entered_ ||
        !shouldRunSynchronousStrategy(current_time, config.nmpc.control_period)) {
        if (!sync_strategy_entered_ && shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }

    UavReferencePoint reference;
    reference.position << lifted.setpoint.x, lifted.setpoint.y, lifted.setpoint.z;
    reference.velocity << lifted.setpoint.vx, lifted.setpoint.vy, lifted.setpoint.vz;
    reference.acceleration << lifted.setpoint.ax, lifted.setpoint.ay, lifted.setpoint.az;

    TrackingStrategyInput input;
    input.sensor = controller_.getSensorData();
    input.reference = reference;
    input.now = now;
    input.stamp = sample.planning_time;
    input.type_mask = lifted.setpoint.type_mask;
    TrackingStrategyResult result;
    smc_strategy_.configure(config);
    if (!smc_strategy_.update(input, result) ||
        result.output_kind != TrackingStrategyResult::OutputKind::LocalSetpoint) {
        ++consecutive_failures_;
        if (shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
            controller_.logWarn("[Custom1State] SMC tracking update failed: %s",
                                result.message.c_str());
        }
        holdTrackingPosition(current_time);
        return;
    }

    consecutive_failures_ = 0;
    last_success_time_ = current_time;
    tracking_position_held_ = false;
    controller_.getSetpoint() = result.local_setpoint;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::handleNmpcEventMode(double current_time) {
    if (!controller_.nmpcResultBuffer().isGenerationActive(control_generation_)) {
        control_generation_ = controller_.nmpcResultBuffer().beginGeneration();
        request_sequence_ = controller_.nmpcResultBuffer().lastRequestSequence();
        consumed_result_sequence_ = request_sequence_;
        request_in_flight_ = false;
        in_flight_sequence_ = 0;
        last_request_time_ = 0.0;
    }

    consumeNmpcResult(current_time);

    if (request_in_flight_ && current_time > request_deadline_) {
        ++consecutive_failures_;
        request_in_flight_ = false;
        publishBackupSetpoint(current_time);
    }

    if (!controller_.activeTrajectoryCache().valid()) {
        tracking_armed_ = false;
        if (shouldRunEvery(nmpc_wait_log_timer_, 1.0, true)) {
            controller_.logWarn(
                "[Custom1State] Waiting for finite UAV reference trajectory before NMPC solve");
        }
        if (shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }
    tracking_armed_ = true;

    if (referenceWillFinishBeforeNextHorizon(current_time)) {
        postReferenceFinished(current_time,
                              "reference horizon reached planned trajectory end");
        return;
    }

    const double result_timeout = controller_.getConfig().nmpc.result_timeout;
    if (last_success_time_ > 0.0 && result_timeout > 0.0 &&
        current_time - last_success_time_ > result_timeout) {
        if (shouldRunEvery(controller_.nmpcStaleOutputLogTimer(), 1.0, true)) {
            controller_.logWarn(
                "[Custom1State] NMPC attitude-rate output stale for %.3f s; "
                "publishing backup local setpoint",
                current_time - last_success_time_);
        }
        if (shouldPublish(current_time)) {
            publishBackupSetpoint(current_time);
        }
    }

    if (shouldDispatchNmpc(current_time)) {
        dispatchNmpcRequest(current_time);
    }
}

void Custom1State::handleSynchronousAttitudeRateMode(
                                                     double current_time) {
    const ControllerConfig config = controller_.getConfig();
    const Time now(current_time);

    dfbc_strategy_.configure(config);
    if (!sync_strategy_entered_) {
        sync_strategy_entered_ = dfbc_strategy_.enter(controller_.getSensorData(), now);
    }

    UavReferencePoint reference;
    const bool streaming = config.dfbc.reference_source == DfbcReferenceSource::PLANNER_SETPOINT;
    if (streaming) {
        auto& buffer = controller_.mpcTrajectoryBuffer();
        promoteTrajectorySample(buffer, now, TrackingBackend::DFBC, config.px4_local_lift);
        const auto& sample = buffer.active();
        const auto lifted =
            liftForBackend(sample, now, config.planning_period, config.local_type_mask,
                           config.enable_yaw_control, TrackingBackend::DFBC, config.px4_local_lift);
        if (!lifted.success ||
            !passThroughMayTakeSetpoint(sample, hover_x_, hover_y_, hover_z_,
                                        config.nmpc.plan_hover_xy_tol, config.nmpc.plan_hover_z_tol,
                                        tracking_armed_)) {
            if (tracking_armed_ || tracking_position_held_) {
                if (shouldPublish(current_time))
                    holdTrackingPosition(current_time);
            } else if (shouldPublish(current_time)) {
                publishCurrentHoverSetpoint(current_time);
            }
            return;
        }
        tracking_armed_ = true;
        const auto& point = lifted.setpoint;
        reference.position << point.x, point.y, point.z;
        reference.velocity << point.vx, point.vy, point.vz;
        reference.acceleration << point.ax, point.ay, point.az;
        reference.yaw = quaternionToYaw(point.qx, point.qy, point.qz, point.qw);
        reference.yaw_rate =
            positionTargetIgnored(point.type_mask, kIgnoreYawRateBit) ? 0.0 : point.yaw_rate;
    } else {
        if (!controller_.activeTrajectoryCache().valid()) {
            tracking_armed_ = false;
            if (shouldRunEvery(nmpc_wait_log_timer_, 1.0, true)) {
                controller_.logWarn(
                    "[Custom1State] Waiting for finite UAV reference trajectory before synchronous "
                    "tracking");
            }
            if (shouldPublish(current_time))
                publishCurrentHoverSetpoint(current_time);
            return;
        }
        tracking_armed_ = true;
        if (referenceWillFinishBeforeNextSynchronousUpdate(current_time)) {
            postReferenceFinished(current_time,
                                  "reference horizon reached planned trajectory end");
            return;
        }
    }

    if (!shouldRunSynchronousStrategy(current_time, dfbc_strategy_.period())) {
        return;
    }

    if (!streaming && !controller_.activeTrajectoryCache().sample(now, reference)) {
        publishCurrentHoverSetpoint(current_time);
        return;
    }

    if (!sync_strategy_entered_) {
        publishCurrentHoverSetpoint(current_time);
        return;
    }

    TrackingStrategyInput input;
    input.sensor = controller_.getSensorData();
    input.reference = reference;
    input.now = now;
    TrackingStrategyResult result;
    if (!dfbc_strategy_.update(input, result)) {
        ++consecutive_failures_;
        if (shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
            controller_.logWarn("[Custom1State] synchronous tracking update failed: %s",
                                result.message.c_str());
        }
        if (streaming)
            holdTrackingPosition(current_time);
        else
            publishBackupSetpoint(current_time);
        return;
    }

    consecutive_failures_ = 0;
    last_success_time_ = current_time;
    if (streaming)
        tracking_position_held_ = false;
    controller_.getAttitudeRateTarget() = result.attitude_rate_target;
    controller_.emitFlightEffect(FlightAttitude{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::consumeNmpcResult(double current_time) {
    NmpcSolveResult result;
    if (!controller_.nmpcResultBuffer().consumeNewerThan(consumed_result_sequence_, result)) {
        return;
    }
    if (result.control_generation != control_generation_ || result.sequence != in_flight_sequence_)
        return;
    consumed_result_sequence_ = result.sequence;

    if (request_in_flight_ && result.sequence == in_flight_sequence_) {
        request_in_flight_ = false;
    }

    // The buffer and actual output consumer use the same timestamp policy,
    // regardless of whether the solver deadline has elapsed.
    if (!std::isfinite(current_time) || current_time < 0.0 ||
        !NmpcResultBuffer::isResultTimestampFresh(result.stamp, Time(current_time),
                                                  controller_.getConfig().nmpc.result_timeout)) {
        return;
    }

    if (result.sequence != in_flight_sequence_ && result.sequence < request_sequence_) {
        return;
    }

    if (!result.success) {
        if (result.solver_status == nmpc_solver_status::kReferenceSamplingFailed) {
            if (referenceWillFinishBeforeNextHorizon(current_time)) {
                postReferenceFinished(current_time,
                                      "reference horizon reached planned trajectory end");
            } else {
                ++consecutive_failures_;
                publishBackupSetpoint(current_time);
            }
            return;
        }
        ++consecutive_failures_;
        if (last_success_time_ > 0.0 &&
            current_time - last_success_time_ <= controller_.getConfig().nmpc.result_timeout) {
            controller_.emitFlightEffect(FlightAttitude{current_time});
            last_publish_time_ = current_time;
            return;
        }
        publishBackupSetpoint(current_time);
        return;
    }

    consecutive_failures_ = 0;
    last_success_time_ = current_time;
    controller_.getAttitudeRateTarget() = result.target;
    controller_.emitFlightEffect(FlightAttitude{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::dispatchNmpcRequest(double current_time) {
    request_sequence_ = controller_.nmpcResultBuffer().reserveRequestSequence();
    in_flight_sequence_ = request_sequence_;
    request_in_flight_ = true;
    const double period = controller_.getConfig().nmpc.control_period;
    if (last_request_time_ <= 0.0) {
        last_request_time_ = current_time;
    } else {
        last_request_time_ += period;
        if (current_time - last_request_time_ > period) {
            last_request_time_ = current_time;
        }
    }
    request_deadline_ = current_time + controller_.getConfig().nmpc.solve_timeout;

    controller_.emitFlightEffect(
        FlightNmpcRequest{current_time, request_sequence_, control_generation_});
}

void Custom1State::publishBackupSetpoint(double current_time) {
    UavReferencePoint reference;
    Setpoint backup;
    if (controller_.activeTrajectoryCache().sample(Time(current_time), reference)) {
        backup.x = reference.position.x();
        backup.y = reference.position.y();
        backup.z = reference.position.z();
        backup.vx = reference.velocity.x();
        backup.vy = reference.velocity.y();
        backup.vz = reference.velocity.z();
        backup.type_mask = kHoverPositionVelocityTypeMask;
    } else {
        publishCurrentHoverSetpoint(current_time);
        return;
    }
    backup.coordinate_frame = 1;
    controller_.getSetpoint() = backup;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
}

Setpoint Custom1State::measurementHoverSetpoint() const {
    const auto& sensor = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    Setpoint backup;
    backup.x = sensor_checks::worldX(sensor, backend);
    backup.y = sensor_checks::worldY(sensor, backend);
    backup.z = sensor_checks::worldZ(sensor, backend);
    backup.vx = 0.0;
    backup.vy = 0.0;
    backup.vz = 0.0;
    backup.ax = 0.0;
    backup.ay = 0.0;
    backup.az = 0.0;
    backup.qx = sensor_checks::worldQx(sensor, backend);
    backup.qy = sensor_checks::worldQy(sensor, backend);
    backup.qz = sensor_checks::worldQz(sensor, backend);
    backup.qw = sensor_checks::worldQw(sensor, backend);
    backup.yaw_rate = 0.0;
    backup.type_mask = kHoverPositionVelocityTypeMask;
    backup.coordinate_frame = 1;
    return backup;
}

void Custom1State::rememberBrakingEndpoint(const MpcTrajectoryState& stage,
                                          const ControllerConfig& config, double grace_horizon) {
    braking_endpoint_.reset();
    if (!legacyUsesWorldAcceleration(stage, config.local_type_mask)) return;
    const double t = config.tracking_backend == TrackingBackend::PVA_PD && config.pd.hold_reference
                         ? 0.0 : config.planning_period;
    const auto end = brakeWorldSegment(liftWorldLocalAtElapsed(stage, t, config.local_type_mask,
                                                               config.enable_yaw_control),
                                       config.planning_period, grace_horizon, grace_horizon);
    if (!config.safety.world_boundary || !outsideCommandBounds(end, *config.safety.world_boundary, controller_.getSensorData()))
        braking_endpoint_ = end;
}

void Custom1State::holdTrackingPosition(double current_time, bool at_braking_endpoint) {
    if (!tracking_position_held_) {
        tracking_frozen_hover_ = measurementHoverSetpoint();
        if (at_braking_endpoint && braking_endpoint_) {
            const auto& end = *braking_endpoint_;
            if (!(end.type_mask & kIgnorePxBit)) tracking_frozen_hover_.x = end.x;
            if (!(end.type_mask & kIgnorePyBit)) tracking_frozen_hover_.y = end.y;
            if (!(end.type_mask & kIgnorePzBit)) tracking_frozen_hover_.z = end.z;
        }
        const auto& safety = controller_.getConfig().safety;
        if (safety.world_boundary && safety.world_boundary->control_bounds) {
            const auto& cb = *safety.world_boundary->control_bounds;
            tracking_frozen_hover_.x = std::clamp(tracking_frozen_hover_.x, cb.x_min, cb.x_max);
            tracking_frozen_hover_.y = std::clamp(tracking_frozen_hover_.y, cb.y_min, cb.y_max);
            tracking_frozen_hover_.z = std::clamp(tracking_frozen_hover_.z, cb.z_min, cb.z_max);
        }
        tracking_position_held_ = true;
    }
    Setpoint out = tracking_frozen_hover_;
    const auto backend = controller_.getConfig().tracking_backend;
    if (usesPairedPvaTracking(backend) || backend == TrackingBackend::PX4_LOCAL) {
        if (tracking_armed_) {
            controller_.brakeAndApplyYaw(out, current_time, !yaw_braking_for_dropout_);
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = true;
        } else {
            controller_.updateHoverYaw(out, current_time, false);
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = false;
        }
    }
    controller_.getSetpoint() = out;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = plannerNow(current_time);
}

void Custom1State::publishCurrentHoverSetpoint(
                                               double current_time) {
    Setpoint out = measurementHoverSetpoint();
    const auto backend = controller_.getConfig().tracking_backend;
    if (usesPairedPvaTracking(backend) || backend == TrackingBackend::PX4_LOCAL) {
        if (tracking_armed_) {
            controller_.brakeAndApplyYaw(out, current_time, !yaw_braking_for_dropout_);
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = true;
        } else {
            controller_.updateHoverYaw(out, current_time, false);
            yaw_target_latched_ = false;
            yaw_braking_for_dropout_ = false;
        }
    }
    controller_.getSetpoint() = out;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = plannerNow(current_time);
}

void Custom1State::postReferenceFinished(double current_time,
                                         const char* reason) {
    if (reference_finish_event_posted_) {
        if (shouldPublish(current_time)) {
            if (tracking_position_held_) {
                holdTrackingPosition(current_time);
            } else {
                publishCurrentHoverSetpoint(current_time);
            }
        }
        return;
    }

    reference_finish_event_posted_ = true;
    request_in_flight_ = false;
    if (tracking_position_held_ || (tracking_armed_ && braking_endpoint_)) {
        holdTrackingPosition(current_time, true);
        // Carry the exact frozen hold anchor into HoverState on escalation (W1-5).
        controller_.setHandoffHoverPosition(Eigen::Vector3d(
            tracking_frozen_hover_.x, tracking_frozen_hover_.y, tracking_frozen_hover_.z));
    } else {
        publishCurrentHoverSetpoint(current_time);
    }
    tracking_armed_ = false;

    controller_.emitFlightSignal(FlightSignal::ReferenceFinished);
    controller_.logInfo("[Custom1State] %s; switching to Hover", reason);
}

bool Custom1State::referenceWillFinishBeforeNextHorizon(double current_time) const {
    double remaining = 0.0;
    if (!controller_.activeTrajectoryCache().finiteTimeRemaining(Time(current_time), remaining)) {
        return false;
    }

    const double stage_dt = controller_.getConfig().nmpc.prediction_horizon /
                            static_cast<double>(UavNmpcSolver::horizonSteps());
    const double horizon_sample_span =
        stage_dt * static_cast<double>(UavNmpcSolver::horizonSteps() + 1);
    return remaining <= horizon_sample_span + 1.0e-6;
}

bool Custom1State::referenceWillFinishBeforeNextSynchronousUpdate(double current_time) const {
    double remaining = 0.0;
    if (!controller_.activeTrajectoryCache().finiteTimeRemaining(Time(current_time), remaining)) {
        return false;
    }

    const double period = std::max(1.0e-3, dfbc_strategy_.period());
    return remaining <= period + 1.0e-6;
}

bool Custom1State::shouldDispatchNmpc(double current_time) const {
    if (request_in_flight_) {
        return false;
    }
    const double period = controller_.getConfig().nmpc.control_period;
    return last_request_time_ <= 0.0 || current_time - last_request_time_ >= period;
}

bool Custom1State::shouldRunSynchronousStrategy(double current_time, double configured_period) const {
    const double period = std::max(1.0e-3, configured_period);
    return last_publish_time_ <= 0.0 || current_time - last_publish_time_ >= period;
}

bool Custom1State::shouldPublish(double current_time) const {
    return plannerNow(current_time) - last_publish_time_ >= controller_.custom1PublishPeriod();
}

void Custom1State::onExit() {
    controller_.nmpcResultBuffer().invalidateGeneration(control_generation_);
    nmpc_wait_log_timer_.stop();
    trajectory_wait_log_timer_.stop();
    tracking_armed_ = false;
    const auto backend = controller_.getConfig().tracking_backend;
    if (backend == TrackingBackend::NMPC) {
        controller_.logInfo("[Custom1State] Exiting UAV NMPC Attitude-Rate Tracking Mode");
    } else if (backend == TrackingBackend::DFBC) {
        controller_.logInfo("[Custom1State] Exiting UAV DFBC Attitude-Rate Tracking Mode");
        dfbc_strategy_.exit();
        sync_strategy_entered_ = false;
    } else if (backend == TrackingBackend::SMC) {
        controller_.logInfo("[Custom1State] Exiting UAV SMC acceleration tracking");
        smc_strategy_.exit();
        sync_strategy_entered_ = false;
    } else if (usesPairedPvaTracking(backend)) {
        controller_.logInfo("[Custom1State] Exiting paired PVA tracking");
    } else {
        controller_.logInfo("[Custom1State] Exiting PX4 local pass-through");
        px4_local_raw_strategy_.exit();
        sync_strategy_entered_ = false;
    }
    request_in_flight_ = false;
    return;
}

}  // namespace px4_multirotor_controller
