#include "px4_multirotor_controller/uav/state_machine/takeoff_ascending_state.h"

#include <chrono>
#include <cmath>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {

TakeoffAscendingState::TakeoffAscendingState(DroneController& controller) : controller_(controller) {}

std::optional<double> TakeoffAscendingState::nextWake() const {
    return earlierDeadline(setpoint_publish_timer_.dueAt(SETPOINT_PUBLISH_INTERVAL),
                           status_log_timer_.dueAt(1.0));
}

std::optional<double> TakeoffAscendingState::timeoutAfterEntry() const {
    return timeout_event_posted_ ? std::nullopt : std::optional<double>{ASCENDING_TIMEOUT};
}

void TakeoffAscendingState::onEnter() {
    controller_.logInfo("[TakeoffAscendingState] Starting ascent");

    altitude_reached_event_posted_ = false;
    timeout_event_posted_ = false;
    confirmed_settled_frames_ = 0;

    controller_.emitFlightEffect(FlightSetpoint{controller_.getCurrentTime()});
    setpoint_publish_timer_.start();
    status_log_timer_.start();
    return;
}

void TakeoffAscendingState::onTick() {
    publishSetpointIfDue();
    logStatusIfDue();
    if (postTimeoutIfNeeded()) {
        return;
    }
    updateAltitudeConfirmation();
    postAltitudeReachedOnce();
    return;
}

void TakeoffAscendingState::onEvent(FlightCommand command) {
    if (command == FlightCommand::Track) {
        controller_.logWarn(
            "[TakeoffAscendingState] Ignoring Track command during ascent; reach Hover at "
            "intended takeoff target altitude before requesting Custom1");
    }
    return;
}

void TakeoffAscendingState::publishSetpointIfDue() {
    if (shouldRunEvery(setpoint_publish_timer_, SETPOINT_PUBLISH_INTERVAL, true)) {
        controller_.emitFlightEffect(FlightSetpoint{controller_.getCurrentTime()});
    }
}

void TakeoffAscendingState::logStatusIfDue() {
    if (status_log_timer_.elapsed().count() < 1.0) {
        return;
    }

    const auto& sensor_data = controller_.getSensorData();
    const auto& setpoint = controller_.getSetpoint();
    controller_.logInfo(
        "[TakeoffAscendingState] Altitude: %.2f m (target: %.2f m, vz: "
        "%.2f m/s, settled frames: %d/%d)",
        sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend), setpoint.z,
        sensor_checks::worldVz(sensor_data, controller_.getConfig().tracking_backend),
        confirmed_settled_frames_, CONSECUTIVE_SETTLED_FRAMES);
    status_log_timer_.reset();
}

bool TakeoffAscendingState::postTimeoutIfNeeded() {
    if (timeout_event_posted_) {
        return true;
    }

    const double elapsed_time =
        std::chrono::duration<double>(controller_.flightElapsed()).count();
    if (elapsed_time <= ASCENDING_TIMEOUT) {
        return false;
    }

    controller_.logWarn("[TakeoffAscendingState] Ascending timeout after %.1f seconds",
                        elapsed_time);
    timeout_event_posted_ = true;
    controller_.emitFlightSignal(FlightSignal::TakeoffTimeout);
    return true;
}

void TakeoffAscendingState::updateAltitudeConfirmation() {
    if (altitude_reached_event_posted_ || timeout_event_posted_) {
        return;
    }

    const auto& sensor_data = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    const bool sensor_updated = sensor_checks::isWorldPoseNew(sensor_data, backend);
    if (!sensor_updated) {
        return;
    }

    const auto& setpoint = controller_.getSetpoint();
    // Two-sided: an overshoot apex (> 0.10 m above target with vz ~ 0) must not confirm early;
    // once settled within the band, postAltitudeReachedOnce() hands off exact setpoint.{x,y,z}.
    const bool altitude_ok =
        std::abs(sensor_checks::worldZ(sensor_data, backend) - setpoint.z) <= ALTITUDE_THRESHOLD;
    const bool velocity_ok =
        std::abs(sensor_checks::worldVz(sensor_data, backend)) < VELOCITY_THRESHOLD;
    if (!altitude_ok || !velocity_ok) {
        confirmed_settled_frames_ = 0;
        return;
    }

    if (confirmed_settled_frames_ < CONSECUTIVE_SETTLED_FRAMES) {
        ++confirmed_settled_frames_;
    }
}

void TakeoffAscendingState::postAltitudeReachedOnce() {
    if (altitude_reached_event_posted_ || confirmed_settled_frames_ < CONSECUTIVE_SETTLED_FRAMES) {
        return;
    }

    const auto& sensor_data = controller_.getSensorData();
    const auto& setpoint = controller_.getSetpoint();
    if (std::isfinite(setpoint.x) && std::isfinite(setpoint.y) && std::isfinite(setpoint.z)) {
        controller_.setHandoffHoverPosition(
            Eigen::Vector3d(setpoint.x, setpoint.y, setpoint.z));
    } else {
        controller_.clearHandoffHoverPosition();
    }
    controller_.logInfo(
        "[TakeoffAscendingState] Target altitude reached: %.2f m (target: %.2f m, %.1f s "
        "elapsed)",
        sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend), setpoint.z,
        std::chrono::duration<double>(controller_.flightElapsed()).count());
    altitude_reached_event_posted_ = true;
    controller_.emitFlightSignal(FlightSignal::AltitudeReached);
}

void TakeoffAscendingState::onExit() {
    const auto& sensor_data = controller_.getSensorData();
    const double elapsed_time =
        std::chrono::duration<double>(controller_.flightElapsed()).count();
    controller_.logInfo(
        "[TakeoffAscendingState] Exiting (altitude: %.2f m, settled frames: "
        "%d/%d, elapsed: %.2f s)",
        sensor_checks::worldZ(sensor_data, controller_.getConfig().tracking_backend),
        confirmed_settled_frames_, CONSECUTIVE_SETTLED_FRAMES, elapsed_time);
    status_log_timer_.stop();
    setpoint_publish_timer_.stop();
    return;
}

}  // namespace px4_multirotor_controller
