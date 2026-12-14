#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/common/controller_clock.h"
#include "px4_multirotor_controller/control/yaw_reference_smoother.h"
#include "px4_multirotor_controller/driver/command_input.h"
#include "px4_multirotor_controller/uav/active_trajectory_cache.h"
#include "px4_multirotor_controller/uav/flight_effect.h"
#include "px4_multirotor_controller/uav/mpc_trajectory_buffer.h"
#include "px4_multirotor_controller/uav/nmpc_result_buffer.h"
#include "px4_multirotor_controller/uav/state_machine/health_monitor_state.h"

namespace px4_multirotor_controller {

class FlightRuntime;

// 无人机控制器核心
// 业务逻辑层，管理状态机和控制策略，不依赖ROS
class DroneController {
   public:
    // 构造函数：接受 SensorData 常量引用（只读，避免拷贝）
    explicit DroneController(const SensorData& sensor_data);
    ~DroneController();

    // 主更新循环（由ROS节点在每个控制周期调用）
    // current_time: 当前时间戳（秒或精确 Time），用于频率控制
    bool update(const Time& current_time);
    bool update(double current_time);
    std::optional<double> nextWake() const;
    std::optional<uint64_t> nextWakeNs() const;

    bool postCommand(FlightCommand command, double receipt_sec);
    void onFreshImu();
    void emitFlightEffect(FlightEffect effect) {
        flight_effects_.push_back(std::move(effect));
    }
    const std::vector<FlightEffect>& flightEffects() const { return flight_effects_; }
    void stripPreemptedLeafEffects(size_t start_index, bool safety_preempted) {
        if (start_index >= flight_effects_.size()) {
            return;
        }
        auto it = flight_effects_.begin() + static_cast<std::ptrdiff_t>(start_index);
        flight_effects_.erase(
            std::remove_if(it, flight_effects_.end(),
                           [safety_preempted](const FlightEffect& effect) {
                               if (const auto* arm = std::get_if<FlightArmRequest>(&effect)) {
                                   return arm->arm;
                               }
                               if (std::holds_alternative<FlightModeRequest>(effect) ||
                                   std::holds_alternative<FlightReferenceActivation>(effect)) {
                                   return true;
                               }
                               if (safety_preempted &&
                                   (std::holds_alternative<FlightSetpoint>(effect) ||
                                    std::holds_alternative<FlightAttitude>(effect) ||
                                    std::holds_alternative<FlightNmpcRequest>(effect))) {
                                   return true;
                               }
                               return false;
                           }),
            flight_effects_.end());
    }

    void revokeGroundArm() { ground_arm_epoch_->generation.fetch_add(1); }
    // Called on the input owner before replacing the previous FCU status. Preserve
    // the OFFBOARD exit even when a reconnect or mode re-entry precedes the next turn.
    void observeGroundFcuStatus(bool connected, bool armed, const std::string& mode) {
        if (!connected || (sensor_data_.fcu_mode == "OFFBOARD" && mode != "OFFBOARD")) {
            if (!armed || !connected) ++offboard_session_;
            revokeGroundArm();
        }
    }
    uint64_t offboardSession() const { return offboard_session_; }
    uint64_t groundArmGeneration() const { return ground_arm_epoch_->generation.load(); }
    void authorizeGroundArmEffects(size_t first, uint64_t generation,
                                   GroundArmAuthorization::Clock::time_point expires) {
        for (size_t i = first; i < flight_effects_.size(); ++i) {
            auto* request = std::get_if<FlightArmRequest>(&flight_effects_[i]);
            if (request && request->arm)
                request->authorization = {ground_arm_epoch_, generation, expires};
        }
    }
    void discardGroundArmEffects(size_t first) {
        flight_effects_.erase(std::remove_if(flight_effects_.begin() + first, flight_effects_.end(),
            [](const FlightEffect& effect) {
                const auto* request = std::get_if<FlightArmRequest>(&effect);
                return request && request->arm;
            }), flight_effects_.end());
    }
    FlightState flightState() const;
    std::string flightStateName() const;

    // 数据访问接口（供State对象使用）
    const SensorData& getSensorData() const {
        return sensor_data_;
    }

    const HealthMonitorState::PositionDistance& getPositionDistance() const;
    const HealthMonitorState::SafetyTriggerEvidence& getLastSafetyTrigger() const;
    bool isLocalPositionFaulted() const;
    uint64_t getMocapStampAnomalyCount() const;
    uint64_t getLocalStampAnomalyCount() const;

    void emitFlightSignal(FlightSignal signal);
    std::chrono::steady_clock::duration flightElapsed() const;
    const std::vector<uint32_t>& flightDiagnosticEvents() const;
    ControllerTimer& nmpcStaleOutputLogTimer() { return nmpc_stale_output_log_timer_; }
    double& custom1PublishPeriod() { return custom1_publish_period_; }

    Setpoint& getSetpoint() {
        return setpoint_;
    }
    const Setpoint& getSetpoint() const {
        return setpoint_;
    }

    AttitudeRateTarget& getAttitudeRateTarget() {
        return attitude_rate_target_;
    }
    const AttitudeRateTarget& getAttitudeRateTarget() const {
        return attitude_rate_target_;
    }

    // MPC轨迹状态访问接口（供 Custom1State 使用）
    // 独立于状态机内部的 setpoint，用于连续轨迹生成
    struct Custom1ExitFence {
        Time domain_time{};
        std::optional<double> steady_time_s;
        bool active{false};
    };
    void recordCustom1Exit(const Time& domain_time,
                           std::optional<double> steady_time_s = std::nullopt) {
        custom1_exit_fence_.domain_time = domain_time;
        custom1_exit_fence_.steady_time_s = steady_time_s;
        custom1_exit_fence_.active = true;
    }
    void clearCustom1ExitFence() {
        custom1_exit_fence_ = Custom1ExitFence{};
    }
    const Custom1ExitFence& custom1ExitFence() const {
        return custom1_exit_fence_;
    }

    MpcTrajectoryBuffer& mpcTrajectoryBuffer() {
        return mpc_trajectory_buffer_;
    }
    const MpcTrajectoryBuffer& mpcTrajectoryBuffer() const {
        return mpc_trajectory_buffer_;
    }
    ActiveTrajectoryCache& activeTrajectoryCache() {
        return active_trajectory_cache_;
    }
    const ActiveTrajectoryCache& activeTrajectoryCache() const {
        return active_trajectory_cache_;
    }
    NmpcResultBuffer& nmpcResultBuffer() {
        return nmpc_result_buffer_;
    }
    const NmpcResultBuffer& nmpcResultBuffer() const {
        return nmpc_result_buffer_;
    }

    // 获取当前时间（供State对象使用）
    double getCurrentTime() const {
        return current_time_;
    }
    Time getCurrentTimeExact() const {
        return current_time_exact_;
    }
    std::optional<Time> currentMonotonicTimeExact() const {
        if (sensor_data_.current_monotonic_time &&
            sensor_data_.current_monotonic_time->toSec() == sensor_data_.current_monotonic_s) {
            return sensor_data_.current_monotonic_time;
        }
        if (sensor_data_.current_monotonic_s > 0.0) {
            return Time(sensor_data_.current_monotonic_s);
        }
        return std::nullopt;
    }

    // Physical elapsed intervals follow the receipt clock. Simulated intervals
    // and externally visible timestamps continue to use the domain clock.
    double intervalTime(double domain_time) const {
        return sensor_data_.current_monotonic_s > 0.0 ? sensor_data_.current_monotonic_s : domain_time;
    }
    double intervalTime() const { return intervalTime(current_time_); }
    double intervalDeadline(double start, double interval) const {
        const double due = controllerDueAt(start, interval);
        if (sensor_data_.current_monotonic_s <= 0.0) return due;
        return controllerDueAt(current_time_, std::max(0.0, due - intervalTime()));
    }

    // 配置访问接口
    ControllerConfig getConfig() const;
    void setConfig(const ControllerConfig& config);

    // Owned world-frame yaw reference smoother lifecycle and update helpers.
    const YawReferenceSmoother& yawSmoother() const { return yaw_smoother_; }
    void resetYawSmoother() { yaw_smoother_.reset(); }
    bool extractTrustedWorldYaw(double& yaw_rad) const;
    void updateHoverYaw(Setpoint& setpoint, double now, bool fresh_entry);
    void trackAndApplyYaw(Setpoint& setpoint, double target_yaw_rad, double now,
                          bool fresh_retarget);
    void brakeAndApplyYaw(Setpoint& setpoint, double now, bool begin_brake);

    void requestCustom1Tracking();
    void clearCustom1Request();
    bool custom1Requested() const;
    void setHandoffHoverPosition(const Eigen::Vector3d& position);
    std::optional<Eigen::Vector3d> consumeHandoffHoverPosition();
    void clearHandoffHoverPosition();

    template <typename... Args>
    void logInfo(const char* format, Args... args) const {
        const auto buffer = formatLogMessage(format, args...);
        emitLogInfo(buffer.data());
    }
    template <typename... Args>
    void logWarn(const char* format, Args... args) const {
        const auto buffer = formatLogMessage(format, args...);
        emitLogWarn(buffer.data());
    }
    template <typename... Args>
    void logError(const char* format, Args... args) const {
        const auto buffer = formatLogMessage(format, args...);
        emitLogError(buffer.data());
    }

   private:
    template <typename... Args>
    static std::array<char, 1024> formatLogMessage(const char* format, Args... args) {
        std::array<char, 1024> buffer{};
        if constexpr (sizeof...(Args) == 0) {
            std::snprintf(buffer.data(), buffer.size(), "%s", format == nullptr ? "" : format);
        } else {
            std::snprintf(buffer.data(), buffer.size(), format, args...);
        }
        return buffer;
    }

    void emitLogInfo(const char* message) const;
    void emitLogWarn(const char* message) const;
    void emitLogError(const char* message) const;
    void syncYawEpoch(const ControllerConfig& config);

    uint64_t offboard_session_{0};  // Owned by sensor delivery and the flight state machine.
    std::shared_ptr<GroundArmEpoch> ground_arm_epoch_{std::make_shared<GroundArmEpoch>()};
    std::vector<FlightEffect> flight_effects_;

    // One owner for the typed flight value state and its ordered input turn.
    std::unique_ptr<FlightRuntime> flight_;
    ControllerTimer nmpc_stale_output_log_timer_;
    // This original Custom1 value survives leaving and re-entering the state.
    double custom1_publish_period_{kLocalSetpointPublishInterval};

    // 配置
    mutable std::mutex config_mutex_;
    ControllerConfig config_;

    // 数据（传感器数据为外部引用，只读）
    const SensorData& sensor_data_;  // 传感器数据常量引用（由ROS节点管理）
    Setpoint setpoint_;              // 状态机内部使用的 setpoint（状态间共享）
    AttitudeRateTarget attitude_rate_target_;  // 状态机输出的 body-rate + thrust
    MpcTrajectoryBuffer mpc_trajectory_buffer_;
    Custom1ExitFence custom1_exit_fence_;
    ActiveTrajectoryCache active_trajectory_cache_;
    NmpcResultBuffer nmpc_result_buffer_;
    double current_time_{0.0};  // 当前时间戳（秒）
    Time current_time_exact_{}; // 精确纳秒当前时间戳（避免 UTC 纪元下 double 舍入丢失 ~100 ns）
    bool custom1_requested_{false};
    std::optional<Eigen::Vector3d> handoff_hover_position_;
    YawReferenceSmoother yaw_smoother_;
    uint64_t yaw_epoch_local_clock_reset_{0};
    uint64_t yaw_epoch_fcu_disconnect_{0};
    FeedbackSource yaw_epoch_feedback_source_{FeedbackSource::MAVROS_LOCAL};
    TrackingBackend yaw_epoch_backend_{TrackingBackend::PX4_LOCAL};
    bool yaw_epoch_initialized_{false};
};

}  // namespace px4_multirotor_controller
