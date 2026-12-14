#include "px4_multirotor_controller/drone_controller.h"
#include "px4_multirotor_controller/common/core_log.h"

#include "px4_multirotor_controller/common/controller_clock.h"


#include <chrono>
#include <cmath>
#include <stdexcept>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/control/trajectory_lifter.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"
#include "px4_multirotor_controller/uav/flight_state.h"

namespace px4_multirotor_controller {

DroneController::DroneController(const SensorData& sensor_data) : sensor_data_(sensor_data) {
    logInfo("[DroneController] Initializing...");
    flight_ = std::make_unique<FlightRuntime>(*this);
    logInfo("[DroneController] Initialized");
}

DroneController::~DroneController() = default;

bool DroneController::update(const Time& current_time) {
    flight_effects_.clear();
    current_time_exact_ = current_time;
    current_time_ = current_time.toSec();
    ControllerClock::set(current_time_);
    return flight_->update();
}

bool DroneController::update(double current_time) {
    flight_effects_.clear();
    current_time_ = current_time;
    current_time_exact_ =
        (std::isfinite(current_time) && current_time >= 0.0) ? Time(current_time) : Time{};
    ControllerClock::set(current_time_);
    return flight_->update();
}

std::optional<double> DroneController::nextWake() const { return flight_->nextWake(); }
std::optional<uint64_t> DroneController::nextWakeNs() const { return flight_->nextWakeNs(); }

bool DroneController::postCommand(FlightCommand command, double receipt_sec) {
    // State decisions have always used the turn clock; preserve command order.
    (void)receipt_sec;
    return flight_->postCommand(command);
}

void DroneController::emitFlightSignal(FlightSignal signal) { flight_->emitSignal(signal); }

void DroneController::onFreshImu() { flight_->onFreshImu(); }

std::chrono::steady_clock::duration DroneController::flightElapsed() const {
    return flight_->elapsed();
}

const HealthMonitorState::PositionDistance& DroneController::getPositionDistance() const {
    return flight_->positionDistance();
}

const HealthMonitorState::SafetyTriggerEvidence& DroneController::getLastSafetyTrigger() const {
    return flight_->lastSafetyTrigger();
}

bool DroneController::isLocalPositionFaulted() const {
    return flight_->isLocalPositionFaulted();
}

uint64_t DroneController::getMocapStampAnomalyCount() const {
    return flight_->mocapStampAnomalyCount();
}

uint64_t DroneController::getLocalStampAnomalyCount() const {
    return flight_->localStampAnomalyCount();
}

const std::vector<uint32_t>& DroneController::flightDiagnosticEvents() const {
    return flight_->diagnosticEvents();
}

FlightState DroneController::flightState() const { return flight_->flightState(); }

std::string DroneController::flightStateName() const {
    switch (flightState()) {
        case FlightState::SelfCheck: return "SelfCheck";
        case FlightState::Ready: return "Ready";
        case FlightState::TakeoffInit: return "TakeoffInit";
        case FlightState::TakeoffOffboardRequest: return "TakeoffOffboardRequest";
        case FlightState::TakeoffArmRequest: return "TakeoffArmRequest";
        case FlightState::TakeoffAscending: return "TakeoffAscending";
        case FlightState::Hover: return "Hover";
        case FlightState::Landing: return "Landing";
        case FlightState::Custom1: return "Custom1";
    }
    return {};
}

ControllerConfig DroneController::getConfig() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
}

void DroneController::setConfig(const ControllerConfig& config) {
    bool reset_yaw = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        reset_yaw = (config.enable_yaw_control != config_.enable_yaw_control) ||
                    (config.tracking_backend != config_.tracking_backend);
        config_ = config;
    }
    if (reset_yaw) {
        yaw_smoother_.reset();
    }
}

void DroneController::syncYawEpoch(const ControllerConfig& config) {
    if (!yaw_epoch_initialized_) {
        yaw_epoch_local_clock_reset_ = sensor_data_.local_clock_reset_count;
        yaw_epoch_fcu_disconnect_ = sensor_data_.fcu_disconnect_count;
        yaw_epoch_feedback_source_ = sensor_data_.feedback_source;
        yaw_epoch_backend_ = config.tracking_backend;
        yaw_epoch_initialized_ = true;
        return;
    }
    if (sensor_data_.local_clock_reset_count != yaw_epoch_local_clock_reset_ ||
        sensor_data_.fcu_disconnect_count != yaw_epoch_fcu_disconnect_ ||
        sensor_data_.feedback_source != yaw_epoch_feedback_source_ ||
        config.tracking_backend != yaw_epoch_backend_) {
        yaw_smoother_.reset();
        yaw_epoch_local_clock_reset_ = sensor_data_.local_clock_reset_count;
        yaw_epoch_fcu_disconnect_ = sensor_data_.fcu_disconnect_count;
        yaw_epoch_feedback_source_ = sensor_data_.feedback_source;
        yaw_epoch_backend_ = config.tracking_backend;
    }
}

bool DroneController::extractTrustedWorldYaw(double& yaw_rad) const {
    const auto config = getConfig();
    const auto backend = config.tracking_backend;
    if (trackingUsesFusedEstimate(backend) &&
        sensor_data_.feedback_source == FeedbackSource::RIGID_ESTIMATE) {
        if (!sensor_checks::isStateEstimateUsableForControl(sensor_data_)) {
            return false;
        }
    } else {
        if (isLocalPositionFaulted()) return false;
    }
    const double qx = sensor_checks::worldQx(sensor_data_, backend);
    const double qy = sensor_checks::worldQy(sensor_data_, backend);
    const double qz = sensor_checks::worldQz(sensor_data_, backend);
    const double qw = sensor_checks::worldQw(sensor_data_, backend);
    if (!std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)) {
        return false;
    }
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.05) {
        return false;
    }
    return tryQuaternionToYaw(qx, qy, qz, qw, yaw_rad);
}

void DroneController::updateHoverYaw(Setpoint& setpoint, double domain_time, bool fresh_entry) {
    const double now = intervalTime(domain_time);
    const auto config = getConfig();
    syncYawEpoch(config);
    if (!config.enable_yaw_control) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    const double target = config.yaw_smoother.hover_target_yaw_rad;
    double measured_yaw = 0.0;
    if (!std::isfinite(target) || !extractTrustedWorldYaw(measured_yaw)) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    if (yaw_smoother_.active()) {
        const bool retarget = fresh_entry || !yaw_smoother_.hasGoal() ||
                              std::abs(wrapPi(target - yaw_smoother_.liftedGoal())) > 1.0e-12;
        const bool ok = retarget ? yaw_smoother_.setFreshTarget(target, now, config.yaw_smoother)
                                 : yaw_smoother_.advance(now, config.yaw_smoother);
        if (!ok) {
            yaw_smoother_.reset();
        }
    }
    if (!yaw_smoother_.active()) {
        if (yaw_smoother_.seed(measured_yaw, now)) {
            yaw_smoother_.setFreshTarget(target, now, config.yaw_smoother);
        }
    }
    yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
}

void DroneController::trackAndApplyYaw(Setpoint& setpoint, double target_yaw_rad, double domain_time,
                                       bool fresh_retarget) {
    const double now = intervalTime(domain_time);
    const auto config = getConfig();
    syncYawEpoch(config);
    if (!config.enable_yaw_control) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    double measured_yaw = 0.0;
    if (!std::isfinite(target_yaw_rad) || !extractTrustedWorldYaw(measured_yaw)) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    if (yaw_smoother_.active()) {
        const bool ok =
            fresh_retarget
                ? yaw_smoother_.setFreshTarget(target_yaw_rad, now, config.yaw_smoother)
                : yaw_smoother_.updateContinuousTarget(target_yaw_rad, now, config.yaw_smoother);
        if (!ok) {
            yaw_smoother_.reset();
        }
    }
    if (!yaw_smoother_.active()) {
        if (yaw_smoother_.seed(measured_yaw, now)) {
            yaw_smoother_.setFreshTarget(target_yaw_rad, now, config.yaw_smoother);
        }
    }
    yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
}

void DroneController::brakeAndApplyYaw(Setpoint& setpoint, double domain_time, bool begin_brake) {
    const double now = intervalTime(domain_time);
    const auto config = getConfig();
    syncYawEpoch(config);
    if (!config.enable_yaw_control) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    double measured_yaw = 0.0;
    if (!extractTrustedWorldYaw(measured_yaw)) {
        yaw_smoother_.reset();
        yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
        return;
    }
    if (yaw_smoother_.active()) {
        const bool ok = begin_brake ? yaw_smoother_.setBrakeToStop(now, config.yaw_smoother)
                                    : yaw_smoother_.advance(now, config.yaw_smoother);
        if (!ok) {
            yaw_smoother_.reset();
        }
    }
    if (!yaw_smoother_.active()) {
        if (yaw_smoother_.seed(measured_yaw, now)) {
            yaw_smoother_.setBrakeToStop(now, config.yaw_smoother);
        }
    }
    yaw_smoother_.applyToSetpoint(setpoint, config.yaw_smoother);
}

void DroneController::requestCustom1Tracking() {
    custom1_requested_ = true;
}

void DroneController::clearCustom1Request() {
    custom1_requested_ = false;
}

bool DroneController::custom1Requested() const {
    return custom1_requested_;
}

void DroneController::setHandoffHoverPosition(const Eigen::Vector3d& position) {
    if (position.allFinite()) {
        handoff_hover_position_ = position;
    } else {
        handoff_hover_position_.reset();
    }
}

std::optional<Eigen::Vector3d> DroneController::consumeHandoffHoverPosition() {
    auto out = handoff_hover_position_;
    handoff_hover_position_.reset();
    return out;
}

void DroneController::clearHandoffHoverPosition() {
    handoff_hover_position_.reset();
}

void DroneController::emitLogInfo(const char* message) const {
    PMC_LOG_INFO("%s", message);
}

void DroneController::emitLogWarn(const char* message) const {
    PMC_LOG_WARN("%s", message);
}

void DroneController::emitLogError(const char* message) const {
    PMC_LOG_ERROR("%s", message);
}

}  // namespace px4_multirotor_controller
