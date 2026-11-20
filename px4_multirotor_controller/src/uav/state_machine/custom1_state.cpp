#include "px4_multirotor_controller/uav/state_machine/custom1_state.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/common/time.h"
#include "px4_multirotor_controller/drone_controller.h"
#include "px4_multirotor_controller/nmpc/uav_nmpc_solver.h"
#include "px4_multirotor_controller/tracking/pva_smc.h"

namespace px4_multirotor_controller {

Custom1State::Custom1State(DroneController& controller) : controller_(controller) {}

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
        return controllerDueAt(last_publish_time_, controller_.custom1PublishPeriod());
    };
    const auto synchronous_due = [&](double period) {
        period = std::max(1.0e-3, period);
        if (last_publish_time_ <= 0.0)
            return now_sec > 0.0 ? now_sec : controllerDueAt(now_sec, period);
        return controllerDueAt(last_publish_time_, period);
    };

    const bool pair_available = controller_.getSensorData().paired_local_pv.has_value();
    const bool effective_time = usesStageEffectiveTime(config.tracking_backend,
                                                       config.px4_local_lift);
    if (buffer.hasPending() && effective_time &&
        (!usesPairedPvaTracking(config.tracking_backend) || pair_available)) {
        include(buffer.pending().planning_time.toSecAtOrAfter());
    }
    if (sample.is_valid && effective_time && !usesPairedPvaTracking(config.tracking_backend)) {
        const auto period_ns = segmentPeriodNs(config.planning_period);
        if (period_ns >= 0) {
            const Time expires = sample.planning_time + Duration().fromNSec(period_ns + 1);
            if (now < expires) include(expires.toSecAtOrAfter());
        }
    }

    if (usesPairedPvaTracking(config.tracking_backend)) {
        if (sample.is_valid && pair_available) include(publish_due());
        return due;
    }
    if (config.tracking_backend == TrackingBackend::PX4_LOCAL) {
        include(publish_due());
        if (!passThroughMayTakeSetpoint(sample, hover_x_, hover_y_, hover_z_,
                                       config.nmpc.plan_hover_xy_tol, config.nmpc.plan_hover_z_tol,
                                       tracking_armed_))
            include(trajectory_wait_log_timer_.dueAt(1.0));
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
    command_time_ = controller_.getCurrentTime();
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
    controller_.nmpcStaleOutputLogTimer().reset();

    if (config.tracking_backend == TrackingBackend::NMPC) {
        controller_.logInfo("[Custom1State] Custom1 latched (nmpc); holding hover until reference");
        controller_.activeTrajectoryCache().clear();
        controller_.emitFlightEffect(FlightReferenceActivation{command_time_});
        return;
    }
    if (config.tracking_backend == TrackingBackend::DFBC) {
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
        controller_.logInfo(
            "[Custom1State] Custom1 latched (smc); holding hover until effective PVA");
        smc_strategy_.configure(config);
        return;
    }
    if (usesPairedPvaTracking(config.tracking_backend)) {
        controller_.custom1PublishPeriod() = 0.01;
        controller_.logInfo("[Custom1State] Custom1 latched for paired PVA tracking");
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
    const auto config = controller_.getConfig();
    const Time now(current_time);
    auto& buffer = controller_.mpcTrajectoryBuffer();
    const bool frame_switched = promoteTrajectorySample(
        buffer, now, config.tracking_backend, config.px4_local_lift);
    const auto& reference = buffer.active();
    const auto& paired = controller_.getSensorData().paired_local_pv;
    if (!reference.is_valid || !paired || (!frame_switched && !shouldPublish(current_time)))
        return;
    const bool pd = config.tracking_backend == TrackingBackend::PVA_PD;
    const Time reference_time = pd && config.pd.hold_reference ? reference.planning_time : now;
    const Setpoint lifted = liftWorldLocal(reference, reference_time, config.local_type_mask,
                                           config.enable_yaw_control);
    controller_.getSetpoint() = pd ? pvaPdSetpoint(lifted, *paired, config)
                                   : pvaSmcSetpoint(lifted, *paired, config);
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::handlePx4LocalPassThrough(
                                             double current_time) {
    const auto& config = controller_.getConfig();
    auto& buffer = controller_.mpcTrajectoryBuffer();
    promoteTrajectorySample(buffer, Time(current_time), TrackingBackend::PX4_LOCAL,
                            config.px4_local_lift);
    const auto& sample = buffer.active();
    const auto lifted = liftForBackend(sample, Time(current_time), config.planning_period,
                                       config.local_type_mask, config.enable_yaw_control,
                                       TrackingBackend::PX4_LOCAL, config.px4_local_lift);
    if (!passThroughMayTakeSetpoint(sample, hover_x_, hover_y_, hover_z_,
                                    config.nmpc.plan_hover_xy_tol, config.nmpc.plan_hover_z_tol,
                                    tracking_armed_)) {
        tracking_armed_ = false;
        if (shouldRunEvery(trajectory_wait_log_timer_, 1.0, true)) {
            controller_.logWarn(
                "[Custom1State] Waiting for finite world-frame PV/PVA before taking setpoint");
        }
        if (shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }
    if (!lifted.success) {
        if (shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }

    if (!tracking_armed_) {
        tracking_armed_ = true;
        controller_.logInfo("[Custom1State] px4_local takeover after aligned reference");
    }
    if (!shouldPublish(current_time)) {
        return;
    }
    controller_.getSetpoint() = lifted.setpoint;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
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

void Custom1State::holdTrackingPosition(double current_time) {
    if (!tracking_position_held_) {
        tracking_frozen_hover_ = measurementHoverSetpoint();
        tracking_position_held_ = true;
    }
    controller_.getSetpoint() = tracking_frozen_hover_;
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::publishCurrentHoverSetpoint(
                                               double current_time) {
    controller_.getSetpoint() = measurementHoverSetpoint();
    controller_.emitFlightEffect(FlightSetpoint{current_time});
    last_publish_time_ = current_time;
}

void Custom1State::postReferenceFinished(double current_time,
                                         const char* reason) {
    if (reference_finish_event_posted_) {
        if (shouldPublish(current_time)) {
            publishCurrentHoverSetpoint(current_time);
        }
        return;
    }

    reference_finish_event_posted_ = true;
    request_in_flight_ = false;
    tracking_armed_ = false;
    publishCurrentHoverSetpoint(current_time);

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
    return current_time - last_publish_time_ >= controller_.custom1PublishPeriod();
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
