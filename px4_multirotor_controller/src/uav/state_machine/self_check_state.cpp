#include "px4_multirotor_controller/uav/state_machine/self_check_state.h"

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {

SelfCheckState::SelfCheckState(DroneController& controller) : controller_(controller) {}

std::optional<double> SelfCheckState::nextWake() const {
    return status_log_timer_.dueAt(LOG_INTERVAL);
}

void SelfCheckState::onEnter() {
    controller_.logInfo("[SelfCheckState] Entering SelfCheck State");
    controller_.clearCustom1Request();
    controller_.clearHandoffHoverPosition();
    controller_.resetYawSmoother();

    // 启动日志计时器
    status_log_timer_.start();
    return;
}

void SelfCheckState::onTick() {
    // 每2秒打印一次传感器状态
    if (status_log_timer_.elapsed().count() >= LOG_INTERVAL) {
        const auto& sensor_data = controller_.getSensorData();
        const bool vrpn_pose_active =
            sensor_data.vrpn_pose_stats.is_active && !sensor_data.vrpn_pose_invalid;
        const bool local_pose_active =
            sensor_data.local_pos_stats.is_active && !sensor_data.local_pose_invalid;
        const auto& distance = controller_.getPositionDistance();
        const bool yaw_blocking = controller_.getConfig().enable_yaw_control && distance.yaw_exceeded;
        const char* consistency =
            !distance.available ? "WAIT"
                                : ((distance.exceeded || yaw_blocking) ? "OVER" : "OK");
        const double yaw_deg = distance.yaw_error_rad * 180.0 / 3.14159265358979323846;

        if (trackingUsesFusedEstimate(controller_.getConfig().tracking_backend) &&
            sensor_data.feedback_source == FeedbackSource::RIGID_ESTIMATE) {
            controller_.logInfo(
                "[SelfCheckState] Checking sensors... "
                "ControlState:%s(state_estimator est=%u flags=0x%08x) State:%s LocalPos:%s Pose:%s "
                "PoseConsistency:%s Diff:%.3fm YawDiff:%.1fdeg FCU:%s(%s)",
                sensor_checks::isControlStateUsableForControl(sensor_data) ? "OK" : "X",
                static_cast<unsigned>(sensor_data.uav_state_estimator_state),
                static_cast<unsigned>(sensor_data.uav_state_estimator_flags),
                sensor_data.state_stats.is_active ? "OK" : "X",
                sensor_data.local_pose_invalid ? "INVALID" : (local_pose_active ? "OK" : "X"),
                sensor_data.vrpn_pose_invalid ? "INVALID" : (vrpn_pose_active ? "OK" : "X"),
                consistency, distance.metres, yaw_deg, sensor_data.fcu_connected ? "OK" : "X",
                sensor_data.fcu_mode.c_str());
        } else {
            controller_.logInfo(
                "[SelfCheckState] Checking sensors... LocalPos:%s Velocity:%s "
                "IMU:%s State:%s Pose:%s PoseConsistency:%s Diff:%.3fm YawDiff:%.1fdeg FCU:%s(%s)",
                sensor_data.local_pose_invalid ? "INVALID" : (local_pose_active ? "OK" : "X"),
                sensor_data.local_velocity_stats.is_active ? "OK" : "X",
                sensor_data.imu_stats.is_active ? "OK" : "X",
                sensor_data.state_stats.is_active ? "OK" : "X",
                sensor_data.vrpn_pose_invalid ? "INVALID" : (vrpn_pose_active ? "OK" : "X"),
                consistency, distance.metres, yaw_deg, sensor_data.fcu_connected ? "OK" : "X",
                sensor_data.fcu_mode.c_str());
        }

        status_log_timer_.reset();
    }
    return;
}

void SelfCheckState::onExit() {
    controller_.logInfo("[SelfCheckState] Exiting SelfCheck State");
    status_log_timer_.stop();
    return;
}

}  // namespace px4_multirotor_controller
