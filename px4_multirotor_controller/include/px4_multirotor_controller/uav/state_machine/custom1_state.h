#pragma once

#include "px4_multirotor_controller/uav/flight_signal.h"

#include "px4_multirotor_controller/common/controller_clock.h"
#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/control/trajectory_lifter.h"
#include "px4_multirotor_controller/state_machine/timing.h"
#include "px4_multirotor_controller/tracking/dfbc_attitude_rate_strategy.h"
#include "px4_multirotor_controller/tracking/px4_local_raw_strategy.h"
#include "px4_multirotor_controller/tracking/smc_acceleration_strategy.h"

namespace px4_multirotor_controller {

class DroneController;

class Custom1State {
   public:
    explicit Custom1State(DroneController& controller);


    void onEnter();
    void onTick();
    void onExit();
    std::optional<double> nextWake() const;
    std::optional<uint64_t> nextWakeNs() const;

   private:
    DroneController& controller_;

    bool has_published_{false};
    uint64_t last_publish_ns_{0};
    uint64_t publish_anchor_ns_{0};
    uint64_t publish_tick_count_{0};
    uint64_t publish_period_ns_{0};
    // W12 px4_local Custom1: 30 Hz PositionTarget so T27 lift is not 1:1 with
    // the planner. Hover / takeoff / land share kLocalSetpointPublishInterval.
    // Not Adapter remote 10 Hz. Not nmpc/dfbc AttitudeTarget 100 Hz.
    static constexpr double kPx4LocalSetpointPublishInterval = kLocalSetpointPublishInterval;
    double command_time_{0.0};
    Time admitted_pending_time_{};
    double acquisition_start_s_{0.0};
    bool use_steady_planner_clock_{false};
    double plannerNow(double domain_now_s) const;
    Time plannerNowTime(const Time& domain_now) const;
    Time plannerStageTime(const Time& domain_now) const;
    double plannerWake(double planner_due_s, double domain_now_s) const;
    uint64_t plannerWakeNs(uint64_t planner_due_ns, const Time& domain_now) const;
    uint64_t publishDueNs(const Time& domain_now) const;
    uint64_t synchronousDueNs(const Time& domain_now, double period) const;
    void syncPlannerClockDomain(double current_time);
    MpcTrajectoryState activeStage() const;
    double hover_x_{0.0};
    double hover_y_{0.0};
    double hover_z_{0.0};
    bool tracking_armed_{false};

    uint64_t request_sequence_{0};
    uint64_t control_generation_{0};
    uint64_t in_flight_sequence_{0};
    uint64_t consumed_result_sequence_{0};
    bool request_in_flight_{false};
    double last_request_time_{0.0};
    double request_deadline_{0.0};
    double last_success_time_{0.0};
    uint32_t consecutive_failures_{0};
    bool reference_finish_event_posted_{false};
    ControllerTimer nmpc_wait_log_timer_;
    ControllerTimer trajectory_wait_log_timer_;
    DfbcAttitudeRateStrategy dfbc_strategy_;
    SmcAccelerationStrategy smc_strategy_;
    Px4LocalRawStrategy px4_local_raw_strategy_;
    bool sync_strategy_entered_{false};
    // Acceleration tracking has failed. Later hover publishes reuse tracking_frozen_hover_.
    bool tracking_position_held_{false};
    Setpoint tracking_frozen_hover_{};
    std::optional<Setpoint> braking_endpoint_;
    std::optional<uint64_t> emitted_stage_revision_;
    double reference_dropout_since_{-1.0};
    double last_valid_ref_expiry_s_{-1.0};
    bool paired_pv_seen_{false};
    bool paired_feedback_used_{false};
    bool yaw_target_latched_{false};
    bool yaw_braking_for_dropout_{false};

    double acquisitionDeadline(const ControllerConfig& config) const;
    void handleNmpcEventMode(const Time& domain_now, double current_time);
    void handleSynchronousAttitudeRateMode(const Time& domain_now, double current_time);
    void handleSmcMode(const Time& domain_now, double current_time);
    void handlePairedPvaTracking(const Time& domain_now, double current_time);
    void handlePx4LocalPassThrough(const Time& domain_now, double current_time);
    void consumeNmpcResult(const Time& domain_now, double current_time);
    void dispatchNmpcRequest(double current_time);
    void publishBackupSetpoint(const Time& domain_now, double current_time);
    Setpoint measurementHoverSetpoint() const;
    void publishCurrentHoverSetpoint(const Time& domain_now, double current_time);
    void holdTrackingPosition(const Time& domain_now, double current_time,
                              bool at_braking_endpoint = false);
    void rememberBrakingEndpoint(const MpcTrajectoryState& stage, const ControllerConfig& config,
                                 double grace_horizon);
    void postReferenceFinished(const Time& domain_now, double current_time,
                               const char* reason);
    bool referenceWillFinishBeforeNextHorizon(const Time& domain_now) const;
    bool referenceWillFinishBeforeNextSynchronousUpdate(const Time& domain_now) const;
    bool shouldDispatchNmpc(double current_time) const;
    bool shouldRunSynchronousStrategy(const Time& domain_now, double period) const;
    bool shouldPublish(const Time& domain_now) const;
    void resetPublishSchedule();
    void advancePublishSchedule(uint64_t now_ns, double period, bool reanchor = false);
};

}  // namespace px4_multirotor_controller
