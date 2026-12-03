#include "px4_multirotor_controller/uav/state_machine/hover_state.h"

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {

HoverState::HoverState(DroneController& controller) : controller_(controller) {}

std::optional<double> HoverState::nextWake() const {
    return controller_.intervalDeadline(last_setpoint_s_, SETPOINT_PUBLISH_INTERVAL);
}

void HoverState::onEnter() {
    controller_.logInfo("[HoverState] Entering Hover State");
    controller_.clearCustom1Request();

    configureHoverSetpoint();
    controller_.emitFlightEffect(FlightSetpoint{controller_.getCurrentTime()});
    last_setpoint_s_ = controller_.intervalTime();
    return;
}

void HoverState::configureHoverSetpoint() {
    const auto& sensor_data = controller_.getSensorData();
    const auto& config = controller_.getConfig();
    Setpoint& setpoint = controller_.getSetpoint();

    const auto backend = config.tracking_backend;
    if (const auto handoff = controller_.consumeHandoffHoverPosition(); handoff.has_value()) {
        setpoint.x = handoff->x();
        setpoint.y = handoff->y();
        setpoint.z = handoff->z();
    } else {
        setpoint.x = sensor_checks::worldX(sensor_data, backend);
        setpoint.y = sensor_checks::worldY(sensor_data, backend);
        setpoint.z = sensor_checks::worldZ(sensor_data, backend);
    }
    setpoint.vx = 0.0;
    setpoint.vy = 0.0;
    setpoint.vz = 0.0;
    setpoint.ax = 0.0;
    setpoint.ay = 0.0;
    setpoint.az = 0.0;
    setpoint.yaw_rate = 0.0;
    setpoint.coordinate_frame = 1;
    setpoint.type_mask = HOVER_POSITION_VELOCITY_TYPE_MASK;

    controller_.updateHoverYaw(setpoint, controller_.getCurrentTime(), true);
    if (config.enable_yaw_control) {
        controller_.logInfo(
            "[HoverState] Yaw control enabled: smooth alignment toward %.3f rad",
            config.yaw_smoother.hover_target_yaw_rad);
    } else {
        controller_.logInfo("[HoverState] Yaw control disabled: ignoring yaw");
    }

    controller_.logInfo("[HoverState] Holding position (%.2f, %.2f, %.2f)", setpoint.x, setpoint.y,
                        setpoint.z);
}

void HoverState::onTick() {
    publishSetpointIfDue();
    return;
}

void HoverState::onEvent(FlightCommand command) {
    if (command == FlightCommand::Hover) {
        controller_.clearCustom1Request();
        return;
    }
    if (command == FlightCommand::Track) {
        controller_.requestCustom1Tracking();
    }
    return;
}

void HoverState::publishSetpointIfDue() {
    if (controller_.intervalTime() >= controllerDueAt(last_setpoint_s_, SETPOINT_PUBLISH_INTERVAL)) {
        last_setpoint_s_ = controller_.intervalTime();
        const double now = controller_.getCurrentTime();
        Setpoint& setpoint = controller_.getSetpoint();
        setpoint.coordinate_frame = 1;
        controller_.updateHoverYaw(setpoint, now, false);
        controller_.emitFlightEffect(FlightSetpoint{now});
    }
}

void HoverState::onExit() {
    controller_.logInfo("[HoverState] Exiting Hover State");
    return;
}

}  // namespace px4_multirotor_controller
