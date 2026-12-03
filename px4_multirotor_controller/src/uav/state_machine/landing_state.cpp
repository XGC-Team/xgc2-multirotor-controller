#include "px4_multirotor_controller/uav/state_machine/landing_state.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {

LandingState::LandingState(DroneController& controller) : controller_(controller) {}

std::optional<double> LandingState::nextWake() const {
    auto due = earlierDeadline(controller_.intervalDeadline(last_setpoint_s_, SETPOINT_PUBLISH_INTERVAL),
                               controller_.intervalDeadline(last_log_s_, 1.0));
    if (!timeout_reported_)
        due = earlierDeadline(due, controller_.intervalDeadline(entry_s_, max_landing_duration_));
    return due;
}

void LandingState::onEnter() {
    controller_.clearCustom1Request();
    controller_.clearHandoffHoverPosition();
    controller_.resetYawSmoother();
    controller_.logInfo("[LandingState] Entering Landing State");

    const auto& sensor_data = controller_.getSensorData();
    initial_altitude_ =
        sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend);

    const double slowest_descent_rate = std::max(
        std::min(std::abs(LANDING_VZ_HIGH_ALTITUDE), std::abs(LANDING_VZ_LOW_ALTITUDE)), 1e-3);
    const double positive_initial_altitude =
        std::isfinite(initial_altitude_) ? std::max(initial_altitude_, 0.0) : 0.0;
    max_landing_duration_ =
        (positive_initial_altitude / slowest_descent_rate) + LANDING_TIME_MARGIN;
    max_landing_duration_ = std::isfinite(max_landing_duration_)
                                ? std::min(max_landing_duration_, LANDING_TIMEOUT)
                                : LANDING_TIMEOUT;

    configureLandingSetpoint();

    controller_.logInfo("[LandingState] Initial altitude: %.2f m, max duration: %.1f s",
                        initial_altitude_, max_landing_duration_);

    emitLandingSetpoint();
    entry_s_ = last_setpoint_s_ = last_log_s_ = controller_.intervalTime();

    touchdown_event_posted_ = false;
    timeout_reported_ = false;
    disarm_requested_ = false;
    confirmed_landed_frames_ = 0;
    exit_reason_ = ExitReason::UNKNOWN;
    return;
}

double LandingState::getDescentVelocity(double altitude) {
    if (!std::isfinite(altitude)) {
        return LANDING_VZ_HIGH_ALTITUDE;
    }
    return altitude > LANDING_ALTITUDE_THRESHOLD ? LANDING_VZ_HIGH_ALTITUDE
                                                 : LANDING_VZ_LOW_ALTITUDE;
}

void LandingState::configureLandingSetpoint() {
    const auto& sensor_data = controller_.getSensorData();
    landing_setpoint_.coordinate_frame = 1;
    landing_setpoint_.type_mask = LANDING_VELOCITY_TYPE_MASK;
    landing_setpoint_.x = 0.0;
    landing_setpoint_.y = 0.0;
    landing_setpoint_.z = 0.0;
    landing_setpoint_.vx = 0.0;
    landing_setpoint_.vy = 0.0;
    landing_setpoint_.vz =
        localPositionHealthy()
            ? getDescentVelocity(
                  sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend))
            : LANDING_VZ_HIGH_ALTITUDE;
    landing_setpoint_.ax = 0.0;
    landing_setpoint_.ay = 0.0;
    landing_setpoint_.az = 0.0;
    landing_setpoint_.qx = 0.0;
    landing_setpoint_.qy = 0.0;
    landing_setpoint_.qz = 0.0;
    landing_setpoint_.qw = 1.0;
    landing_setpoint_.yaw_rate = 0.0;
}

void LandingState::emitLandingSetpoint() {
    controller_.getSetpoint() = landing_setpoint_;
    controller_.emitFlightEffect(FlightSetpoint{controller_.getCurrentTime()});
}

void LandingState::onTick() {
    updateDescentVelocityIfNeeded();
    publishSetpointIfDue();
    logStatusIfDue();
    reportTimeoutIfNeeded();
    updateTouchdownConfirmation();
    postTouchdownOnce();
    return;
}

void LandingState::updateDescentVelocityIfNeeded() {
    const auto& sensor_data = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    if (!localPositionHealthy()) {
        landing_setpoint_.vz = LANDING_VZ_HIGH_ALTITUDE;
        return;
    }
    if (sensor_checks::isWorldPoseNew(sensor_data, backend)) {
        landing_setpoint_.vz = getDescentVelocity(sensor_checks::worldZ(sensor_data, backend));
    }
}

void LandingState::publishSetpointIfDue() {
    if (controller_.intervalTime() >= controllerDueAt(last_setpoint_s_, SETPOINT_PUBLISH_INTERVAL)) {
        last_setpoint_s_ = controller_.intervalTime();
        emitLandingSetpoint();
    }
}

void LandingState::logStatusIfDue() {
    if (controller_.intervalTime() < controllerDueAt(last_log_s_, 1.0)) {
        return;
    }

    const auto& sensor_data = controller_.getSensorData();
    controller_.logInfo(
        "[LandingState] Altitude: %.2f m, Descent rate: %.2f m/s, landed "
        "frames: %d/%d, disarm requested: %s",
        sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend),
        landing_setpoint_.vz, confirmed_landed_frames_, CONSECUTIVE_SETTLED_FRAMES,
        disarm_requested_ ? "yes (awaiting telemetry)" : "no");
    last_log_s_ = controller_.intervalTime();
}

void LandingState::reportTimeoutIfNeeded() {
    if (timeout_reported_) {
        return;
    }
    const double elapsed_time = controller_.intervalTime() - entry_s_;
    if (elapsed_time < max_landing_duration_) {
        return;
    }
    timeout_reported_ = true;
    controller_.logWarn(
        "[LandingState] Landing timeout after %.1f s; NOT confirmed landed/disarmed. "
        "Keeping Landing output; operator intervention required. No automatic force-disarm.",
        elapsed_time);
}

bool LandingState::localPositionHealthy() const {
    if (controller_.isLocalPositionFaulted()) {
        return false;
    }
    const auto& sensor = controller_.getSensorData();
    if (!std::isfinite(sensor.local_x) || !std::isfinite(sensor.local_y) ||
        !std::isfinite(sensor.local_z)) {
        return false;
    }
    const auto backend = controller_.getConfig().tracking_backend;
    return std::isfinite(sensor_checks::worldZ(sensor, backend));
}

bool LandingState::landingFeedbackActive() const {
    if (!localPositionHealthy()) {
        return false;
    }
    const auto& sensor = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    const bool active =
        trackingUsesFusedEstimate(backend)
            ? sensor_checks::isControlStateActive(sensor)
            : sensor.local_pos_stats.is_active && sensor.local_velocity_stats.is_active;
    return active && std::isfinite(sensor_checks::worldZ(sensor, backend)) &&
           std::isfinite(sensor_checks::worldVz(sensor, backend));
}

void LandingState::updateTouchdownConfirmation() {
    if (touchdown_event_posted_) {
        return;
    }

    const auto& sensor_data = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    if (!landingFeedbackActive()) {
        confirmed_landed_frames_ = 0;
        return;
    }
    const bool sensor_updated = sensor_checks::isWorldPoseNew(sensor_data, backend);
    if (!sensor_updated) {
        return;
    }

    const double configured_ground_altitude = controller_.getConfig().ground_altitude_m;
    const double ground_altitude =
        (std::isfinite(configured_ground_altitude) && configured_ground_altitude > 0.0)
            ? configured_ground_altitude
            : DEFAULT_GROUND_ALTITUDE;
    const bool velocity_settled =
        std::abs(sensor_checks::worldVz(sensor_data, backend)) <= TOUCHDOWN_VELOCITY_THRESHOLD;
    const bool altitude_settled = sensor_checks::worldZ(sensor_data, backend) <= ground_altitude;
    if (!velocity_settled || !altitude_settled) {
        confirmed_landed_frames_ = 0;
        return;
    }

    if (confirmed_landed_frames_ < CONSECUTIVE_SETTLED_FRAMES) {
        ++confirmed_landed_frames_;
    }
}

void LandingState::postTouchdownOnce() {
    if (touchdown_event_posted_ || confirmed_landed_frames_ < CONSECUTIVE_SETTLED_FRAMES) {
        return;
    }

    const auto& sensor = controller_.getSensorData();
    if (!landingFeedbackActive() || !sensor.state_stats.is_active ||
        !sensor_checks::isFcuConnected(sensor)) {
        return;
    }
    if (!sensor_checks::isFcuArmed(sensor)) {
        // A cached or inactive armed=false is not a new FCU acknowledgement.
        if (!sensor.state_stats.is_new) {
            return;
        }
        touchdown_event_posted_ = true;
        exit_reason_ = ExitReason::TOUCHDOWN;
        controller_.emitFlightSignal(FlightSignal::Touchdown);
        return;
    }
    if (!disarm_requested_) {
        controller_.emitFlightEffect(FlightArmRequest{controller_.getCurrentTime(), false, ArmIntentSource::LandingTouchdown});
        disarm_requested_ = true;
        controller_.logInfo(
            "[LandingState] Normal disarm requested; waiting for fresh FCU armed=false");
    }
}

void LandingState::onExit() {
    controller_.logInfo("[LandingState] Exiting Landing State");

    if (exit_reason_ == ExitReason::TOUCHDOWN) {
        controller_.logInfo("[LandingState] Landing complete: fresh FCU disarm confirmed");
    } else {
        controller_.logWarn(
            "[LandingState] Exited without confirmed touchdown/disarm; "
            "no automatic force-disarm issued");
    }
    return;
}

}  // namespace px4_multirotor_controller
