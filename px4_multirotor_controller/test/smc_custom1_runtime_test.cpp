#include "ground_input_fixture.h"

#include <gtest/gtest.h>

#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/PositionTarget.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <atomic>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include "px4_multirotor_controller/output/control_output_consumer.h"
#include "px4_multirotor_controller/input/trajectory_input_producer.h"

#include <xgc2_math/control/smc_tracking_controller.hpp>

#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "px4_multirotor_controller/control/trajectory_lifter.h"
#include "px4_multirotor_controller/control/yaw_reference_smoother.h"
#include "px4_multirotor_controller/driver/controller_config.h"
#include "px4_multirotor_controller/driver/controller_driver.h"
#include "px4_multirotor_controller/driver/pose_ingress.h"
#include "px4_multirotor_controller/driver/trajectory_ingress.h"
#include "px4_multirotor_controller/drone_controller.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"

namespace px4_multirotor_controller {
namespace {

struct PublishedCommand {
    bool attitude{false};
    bool position{false};
    AttitudeRateTarget attitude_cmd{};
    Setpoint position_cmd{};
};

// Same decision as ControlOutputConsumer and the module: an attitude event is a
// body-rate command only while the target is valid. A position event is the
// setpoint that replaces it.
PublishedCommand publishedCommand(DroneController& controller) {
    PublishedCommand out;
    for (const auto& event : controller.flightEffects()) {
        if (std::holds_alternative<FlightAttitude>(event)) {
            out.attitude = true;
            out.attitude_cmd = controller.getAttitudeRateTarget();
        }
        if (std::holds_alternative<FlightSetpoint>(event)) {
            out.position = true;
            out.position_cmd = controller.getSetpoint();
        }
    }
    return out;
}

Eigen::Vector3d expectedSmcAcceleration(const ControllerConfig& config, const SensorData& sensor,
                                          const Eigen::Vector3d& reference_position,
                                          const Eigen::Vector3d& reference_velocity,
                                          const Eigen::Vector3d& reference_acceleration) {
    xgc2_math::control::SmcTrackingConfig smc_config;
    smc_config.k1 = config.smc.k1;
    smc_config.k2 = config.smc.k2;
    smc_config.boundary_layer = config.smc.boundary_layer;
    const Eigen::Vector3d measured(sensor.local_x, sensor.local_y, sensor.local_z);
    const Eigen::Vector3d velocity(sensor.local_vx, sensor.local_vy, sensor.local_vz);
    const auto smc = xgc2_math::control::computeSmcTracking(
        smc_config, measured, velocity, reference_position, reference_velocity,
        reference_acceleration);
    EXPECT_TRUE(smc.success);
    EXPECT_TRUE(smc.acceleration.isApprox(reference_acceleration + smc.feedback));
    return smc.acceleration;
}

void expectAccelerationSetpoint(const PublishedCommand& command, const Eigen::Vector3d& acceleration) {
    EXPECT_FALSE(command.attitude);
    ASSERT_TRUE(command.position);
    EXPECT_NEAR(command.position_cmd.ax, acceleration.x(), 1e-9);
    EXPECT_NEAR(command.position_cmd.ay, acceleration.y(), 1e-9);
    EXPECT_NEAR(command.position_cmd.az, acceleration.z(), 1e-9);
    EXPECT_EQ(command.position_cmd.type_mask, kSmcAccelerationTypeMask);
    EXPECT_EQ(command.position_cmd.type_mask & kForceBit, 0u);
    EXPECT_EQ(command.position_cmd.coordinate_frame, 1);
}

class SmcCustom1RuntimeTest : public ::testing::Test {
   protected:
    void SetUp() override {
        sensor_.local_pos_stats.is_active = true;
        sensor_.local_velocity_stats.is_active = true;
        sensor_.imu_stats.is_active = true;
        sensor_.state_stats.is_active = true;
        sensor_.uav_state_estimate_stats.is_active = true;
        sensor_.vrpn_pose_stats.is_active = true;
        sensor_.uav_state_estimator_state = state_estimate::STATE_RUNNING;
        sensor_.uav_state_estimator_flags = 0;
        sensor_.fcu_connected = true;
        sensor_.qw = 1.0;
        sensor_.z = sensor_.local_z = sensor_.vrpn_z = 1.0;
        sensor_.hover_thrust_estimate = 0.5;
        sensor_.hover_thrust_estimate_available = true;
        sensor_.local_pos_stats.is_new = true;
        sensor_.vrpn_pose_stats.is_new = true;
        sensor_.uav_state_estimate_stats.is_new = true;
    }

    void start(TrackingBackend backend, Px4LocalLiftMode lift = Px4LocalLiftMode::Legacy,
               bool hold_pd_reference = false) {
        controller_ = std::make_unique<DroneController>(sensor_);
        ControllerConfig config;
        config.tracking_backend = backend;
        config.takeoff_altitude = 1.0;
        config.px4_local_lift = lift;
        config.nmpc.hover_thrust_enabled = true;
        config.planning_period = 0.1;
        config.pd.hold_reference = hold_pd_reference;
        config.pd.kp = Eigen::Vector3d::Constant(4.0);
        config.pd.kd = Eigen::Vector3d::Constant(3.6);
        controller_->setConfig(config);
        config_ = controller_->getConfig();
        tick();
    }

    void touch() {
        test::receiveGroundBackendInputs(sensor_, now_);
        sensor_.hover_thrust_estimate_stamp = now_;
        sensor_.uav_state_estimate_stamp = now_;
    }

    void tick() {
        now_ += 0.01;
        touch();
        controller_->update(now_);
    }

    void at(double t) {
        now_ = t;
        touch();
        controller_->update(now_);
    }

    uint32_t state() {
        return static_cast<uint32_t>(controller_->flightState());
    }

    void request(uint32_t event_id) {
        if (event_id == event_type::ALTCTL_READY) {
            sensor_.fcu_mode = "ALTCTL";
            for (int i = 0; i < 2; ++i) { sensor_.state_stats.is_new = true; tick(); }
            return;
        }
        if (event_id == event_type::OFFBOARD_READY) {
            sensor_.fcu_mode = "OFFBOARD";
            sensor_.state_stats.is_new = true; tick(); return;
        }
        if (event_id == event_type::ARM_READY) {
            sensor_.fcu_armed = true;
            sensor_.state_stats.is_new = true; tick(); return;
        }
        if (event_id == event_type::ALTITUDE_REACHED) {
            sensor_.local_z = sensor_.vrpn_z = sensor_.z = controller_->getSetpoint().z;
            for (int i = 0; i < 5; ++i) {
                sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = true;
                sensor_.uav_state_estimate_stats.is_new = true;
                tick();
            }
            return;
        }
        const auto command = event_id == event_type::TAKEOFF_REQUESTED ? FlightCommand::Takeoff
            : event_id == event_type::HOVER_REQUESTED ? FlightCommand::Hover
            : event_id == event_type::LANDING_REQUESTED ? FlightCommand::Land : FlightCommand::Track;
        ASSERT_TRUE(controller_->postCommand(command, now_));
        tick();
    }

    void enterHover() {
        ASSERT_EQ(state(), state_type::Ready);
        request(event_type::TAKEOFF_REQUESTED);
        ASSERT_EQ(state(), state_type::TakeoffInit);
        request(event_type::ALTCTL_READY);
        ASSERT_EQ(state(), state_type::TakeoffOffboardRequest);
        request(event_type::OFFBOARD_READY);
        ASSERT_EQ(state(), state_type::TakeoffArmRequest);
        sensor_.fcu_armed = true;
        request(event_type::ARM_READY);
        ASSERT_EQ(state(), state_type::TakeoffAscending);
        request(event_type::ALTITUDE_REACHED);
        ASSERT_EQ(state(), state_type::Hover);
    }

    void stagePairedStart(double t, double lead_s = 4.0) {
        const Eigen::Vector3d position(sensor_.local_x, sensor_.local_y, sensor_.local_z);
        sensor_.paired_local_pv = SensorData::LocalPv{position, Eigen::Vector3d::Zero(), t,
                                                      Time(t).toNSec(), sensor_.local_pv_generation};
        cache(Time(t + lead_s), Time(t), position, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    }

    void enterCustom1() {
        enterHover();
        if (usesPairedPvaTracking(config_.tracking_backend)) stagePairedStart(now_);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
    }

    PlannerSetpointResult offerStage(double origin, double effective, double receipt,
                                     double x, double vx, bool physical) {
        PositionTargetIngress input;
        input.header_stamp = Time(origin + effective);
        input.receipt_time = Time(origin + receipt);
        if (physical) input.steady_receipt_s = 50.0 + receipt;
        input.position = Eigen::Vector3d(x, 0, 1);
        input.velocity.x() = vx;
        input.type_mask = kDefaultPvaLocalTypeMask;
        return ingestPlannerSetpoint(*controller_, input);
    }

    void cache(const Time& header, const Time& receipt, const Eigen::Vector3d& position,
               const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration,
               uint16_t type_mask = 0) {
        PositionTargetIngress ingress;
        ingress.position = position;
        ingress.velocity = velocity;
        ingress.acceleration = acceleration;
        ingress.header_stamp = header;
        ingress.receipt_time = receipt;
        ingress.coordinate_frame = 1;
        ingress.type_mask = type_mask;
        const auto traj =
            ingestPositionTarget(ingress, config_.tracking_backend, config_.px4_local_lift);
        ASSERT_TRUE(traj.is_valid);
        cacheTrajectorySample(controller_->mpcTrajectoryBuffer(), traj, receipt, config_);
    }

    SensorData sensor_;
    ControllerConfig config_;
    std::unique_ptr<DroneController> controller_;
    double now_{100.0};
};

TEST_F(SmcCustom1RuntimeTest, Custom1PublishesWorldAccelerationWithoutHoverThrust) {
    start(TrackingBackend::SMC);
    ControllerConfig config = controller_->getConfig();
    config.nmpc.hover_thrust_enabled = false;
    controller_->setConfig(config);
    config_ = controller_->getConfig();
    sensor_.hover_thrust_estimate_available = false;
    sensor_.uav_state_estimate_stats = {};
    sensor_.uav_state_estimator_state = 0;
    sensor_.uav_state_estimator_flags = 0xffffffffu;
    sensor_.x = 99.0;
    enterCustom1();
    sensor_.local_x = 0.2;
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0), Time(t0 - 0.05), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);

    const auto expected = expectedSmcAcceleration(config_, sensor_, Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    const auto command = publishedCommand(*controller_);
    expectAccelerationSetpoint(command, expected);
    EXPECT_GT(std::abs(command.position_cmd.ax), 1e-3);
}

TEST_F(SmcCustom1RuntimeTest, UpdatedGainsAndPeriodApplyToTheNextDueControl) {
    start(TrackingBackend::SMC);
    enterCustom1();
    sensor_.local_x = 0.2;
    const double t0 = controller_->getCurrentTime();
    const Eigen::Vector3d position(0.0, 0.0, 1.0);
    cache(Time(t0), Time(t0 - 0.05), position, Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    ASSERT_TRUE(publishedCommand(*controller_).position);

    ControllerConfig changed = controller_->getConfig();
    changed.smc.k1 = 1.2;
    changed.nmpc.control_period = 0.05;
    controller_->setConfig(changed);
    at(t0 + 0.05);
    EXPECT_FALSE(publishedCommand(*controller_).position);
    at(t0 + 0.071);
    expectAccelerationSetpoint(publishedCommand(*controller_),
                               expectedSmcAcceleration(changed, sensor_, position,
                                                       Eigen::Vector3d::Zero(),
                                                       Eigen::Vector3d::Zero()));
}

TEST_F(SmcCustom1RuntimeTest, FutureSegmentDoesNotReplaceTheActiveOne) {
    start(TrackingBackend::SMC);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0), Time(t0 - 0.05), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    const auto on_first = publishedCommand(*controller_);
    const Eigen::Vector3d first_acceleration = expectedSmcAcceleration(
        config_, sensor_, Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());
    expectAccelerationSetpoint(on_first, first_acceleration);

    cache(Time(t0 + 0.08), Time(t0 + 0.02), Eigen::Vector3d(1.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.04);
    const auto still_first = publishedCommand(*controller_);
    expectAccelerationSetpoint(still_first, first_acceleration);

    at(t0 + 0.08);
    const auto on_second = publishedCommand(*controller_);
    const Eigen::Vector3d second_acceleration = expectedSmcAcceleration(
        config_, sensor_, Eigen::Vector3d(1.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());
    expectAccelerationSetpoint(on_second, second_acceleration);
    EXPECT_GT(std::abs(on_second.position_cmd.ax - still_first.position_cmd.ax), 1e-3);
}

TEST_F(SmcCustom1RuntimeTest, FutureSmcSegmentWakesAtItsRealEffectiveTime) {
    start(TrackingBackend::SMC);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    const double effective = t0 + 0.005;
    cache(Time(effective), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
          Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    at(t0 + 0.001);  // The input turn does not promote a future segment.
    EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
    const auto due = controller_->nextWake();
    ASSERT_TRUE(due);
    EXPECT_NEAR(*due, effective, 1e-8);
    at(*due);
    EXPECT_TRUE(controller_->mpcTrajectoryBuffer().active().is_valid);
    EXPECT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(effective));
}

TEST_F(SmcCustom1RuntimeTest, FuturePvaFrameWakesAndPublishesAtItsEffectiveTime) {
    start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    const double effective = t0 + 0.005;
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(effective), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
          Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    at(t0 + 0.001);
    EXPECT_FALSE(publishedCommand(*controller_).position);
    const auto due = controller_->nextWake();
    ASSERT_TRUE(due);
    EXPECT_NEAR(*due, effective, 1e-8);
    at(*due);
    ASSERT_TRUE(publishedCommand(*controller_).position);
    ASSERT_TRUE(controller_->nextWake());
    EXPECT_NEAR(*controller_->nextWake() - *due, 0.01, 1e-8);
}

TEST_F(SmcCustom1RuntimeTest, SteppedPdHoldsThePlannerSample) {
    start(TrackingBackend::PVA_PD, Px4LocalLiftMode::ZeroOrderHold, true);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
          Eigen::Vector3d(0.4, 0.0, 0.0), Eigen::Vector3d(0.2, 0.0, 0.0));
    at(t0 + 0.05);
    const auto command = publishedCommand(*controller_);
    ASSERT_TRUE(command.position);
    EXPECT_NEAR(command.position_cmd.x, 0.0, 1e-9);
    EXPECT_NEAR(command.position_cmd.vx, 0.4, 1e-9);
    EXPECT_NEAR(command.position_cmd.ax, 0.2 + 3.6 * 0.4, 1e-9);
}

TEST_F(SmcCustom1RuntimeTest, LiftedPdIntegratesTheSamePlannerSample) {
    start(TrackingBackend::PVA_PD, Px4LocalLiftMode::ZeroOrderHold);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
          Eigen::Vector3d(0.4, 0.0, 0.0), Eigen::Vector3d(0.2, 0.0, 0.0));
    at(t0 + 0.05);
    const auto command = publishedCommand(*controller_);
    ASSERT_TRUE(command.position);
    EXPECT_NEAR(command.position_cmd.x, 0.02025, 1e-9);
    EXPECT_NEAR(command.position_cmd.vx, 0.41, 1e-9);
    EXPECT_NEAR(command.position_cmd.ax, 0.2 + 4.0 * 0.02025 + 3.6 * 0.41, 1e-9);
}

TEST_F(SmcCustom1RuntimeTest, F01_PairedPvaDropoutZeroesVelocityAccelAndEscalatesToHover) {
    for (const auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend, Px4LocalLiftMode::ZeroOrderHold);
        enterCustom1();
        const double t0 = controller_->getCurrentTime();
        sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                      Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                      sensor_.local_pv_generation};
        cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
              Eigen::Vector3d(1.5, 0.0, 0.0), Eigen::Vector3d(1.2, 0.0, 0.0));
        at(t0 + 0.05);
        const auto active_cmd = publishedCommand(*controller_);
        ASSERT_TRUE(active_cmd.position);
        EXPECT_EQ(active_cmd.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
        EXPECT_GT(active_cmd.position_cmd.vx, 1.0);

        // Advance using independent nextWake() with ZERO new planner frames:
        // 1. During 1-2 missed periods (t0+0.1 .. t0+0.3 s), bounded grace smoothly tapers velocity
        //    without abrupt hover chop or unbounded runaway.
        // 2. Past the 3-period grace horizon (t0 + 0.3 s), zero (v, a) immediately, hold bounded
        //    hover, then escalate to Hover after max_paired_pva_dropout_s.
        const double grace_end =
            t0 + config_.planning_period * config_.safety.paired_pva_reference_grace_periods;
        bool saw_smooth_grace = false;
        bool saw_zeroed_hold = false;
        double t = t0 + 0.05;
        for (int step = 0; step < 160 && state() == state_type::Custom1; ++step) {
            const auto due = controller_->nextWake();
            ASSERT_TRUE(due);
            t = *due;
            sensor_.paired_local_pv->rx_s = t;
            at(t);
            const auto cmd = publishedCommand(*controller_);
            if (t > t0 + 0.1 + 1e-9 && t <= grace_end - 1e-6 && cmd.position) {
                saw_smooth_grace = true;
                EXPECT_EQ(cmd.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
                EXPECT_GE(cmd.position_cmd.vx, 0.0);
                EXPECT_LT(cmd.position_cmd.x, 1.0);  // strictly bounded braking, zero runaway
            }
            if (t > grace_end + 1e-9 && cmd.position) {
                saw_zeroed_hold = true;
                EXPECT_EQ(cmd.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.vx, 0.0);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.vy, 0.0);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.vz, 0.0);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.ax, 0.0);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.ay, 0.0);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.az, 0.0);
                // Nominal endpoint plus integrated braking displacement.
                EXPECT_NEAR(cmd.position_cmd.x, 0.156 + 0.162 + 0.004, 1e-9);
            }
        }
        EXPECT_TRUE(saw_smooth_grace);
        EXPECT_TRUE(saw_zeroed_hold);
        EXPECT_EQ(state(), state_type::Hover);
        EXPECT_LE(t - grace_end, config_.safety.max_paired_pva_dropout_s + 0.05);
    }
}

TEST_F(SmcCustom1RuntimeTest, F11a_ExpiredPairLeavesPlannerFeedforwardActiveUntilReferenceExpires) {
    for (auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend);
        enterCustom1();
        const double t0 = now_;
        const auto plan = [&](double t) {
            cache(Time(t), Time(t), Eigen::Vector3d(0.5 * (t - t0), 0, 1),
                  Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d::Zero());
        };
        plan(t0);
        at(t0 + 0.04);
        ASSERT_EQ(state(), state_type::Custom1);
        const auto initial = controller_->getSetpoint();
        ASSERT_GT(std::abs(initial.ax), 0.01);  // Valid paired feedback corrects velocity error.
        double last_plan = t0;
        ASSERT_DOUBLE_EQ(config_.safety.paired_local_pv_timeout_s, 0.50);
        for (int i = 0; i < 100; ++i) {
            if (i % 5 == 0) {
                last_plan = now_;
                plan(now_);
            }
            tick();
            ASSERT_EQ(state(), state_type::Custom1);
            if (now_ < t0 + config_.safety.paired_local_pv_timeout_s + 0.05) continue;
            const auto& cmd = controller_->getSetpoint();
            EXPECT_EQ(cmd.type_mask, kDefaultPvaLocalTypeMask);
            EXPECT_DOUBLE_EQ(cmd.vx, 0.5);
            EXPECT_DOUBLE_EQ(cmd.ax, 0.0);  // Never applies the stale pair's correction.
        }
        // Both streams are now silent. Reference expiry independently brakes, then holds.
        at(last_plan + 0.20);
        EXPECT_EQ(state(), state_type::Custom1);
        EXPECT_GT(controller_->getSetpoint().vx, 0.0);
        EXPECT_LT(controller_->getSetpoint().vx, 0.5);
        at(last_plan + 0.301);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
        at(last_plan + 0.81);
        EXPECT_EQ(state(), state_type::Hover);
    }
}

TEST_F(SmcCustom1RuntimeTest, F01_PairedPvaRefusesUnalignedInitialReference) {
    start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    // Rogue planner reference 5 m away from hover (0, 0, 1): must refuse takeover and hold hover.
    cache(Time(t0), Time(t0), Eigen::Vector3d(5.0, 0.0, 1.0),
          Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.5, 0.0, 0.0));
    at(t0 + 0.02);
    const auto cmd = publishedCommand(*controller_);
    ASSERT_TRUE(cmd.position);
    EXPECT_EQ(cmd.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
    EXPECT_NEAR(cmd.position_cmd.x, 0.0, 1e-9);
    EXPECT_DOUBLE_EQ(cmd.position_cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(cmd.position_cmd.ax, 0.0);
}

TEST_F(SmcCustom1RuntimeTest, BoundaryArrivalPreservesTheNowEffectivePendingSegment) {
    start(TrackingBackend::SMC);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    cache(Time(t0 + 0.1), Time(t0 + 0.05), Eigen::Vector3d(0.1, 0.0, 1.0),
          Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    // No controller tick at t0 + 0.1 has run when the next plan arrives.
    cache(Time(t0 + 0.2), Time(t0 + 0.1), Eigen::Vector3d(-0.1, 0.0, 1.0),
          Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    at(t0 + 0.12);
    expectAccelerationSetpoint(publishedCommand(*controller_), expectedSmcAcceleration(
        config_, sensor_, Eigen::Vector3d(0.1, 0.0, 1.0), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero()));
    EXPECT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0 + 0.1));
    EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 + 0.2));
}

TEST_F(SmcCustom1RuntimeTest, ExpiredSegmentReleasesAttitudeAndPublishesHover) {
    start(TrackingBackend::SMC);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0), Time(t0 - 0.05), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(0.4, 0.0, 0.0),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    EXPECT_EQ(publishedCommand(*controller_).position_cmd.type_mask, kSmcAccelerationTypeMask);

    at(t0 + 2.0);
    const auto command = publishedCommand(*controller_);
    EXPECT_FALSE(command.attitude);
    ASSERT_TRUE(command.position);
    EXPECT_NEAR(command.position_cmd.x, sensor_.local_x, 1e-12);
    EXPECT_NEAR(command.position_cmd.y, sensor_.local_y, 1e-12);
    EXPECT_NEAR(command.position_cmd.z, sensor_.local_z, 1e-12);
    EXPECT_DOUBLE_EQ(command.position_cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(command.position_cmd.vy, 0.0);
    EXPECT_DOUBLE_EQ(command.position_cmd.vz, 0.0);
    EXPECT_GT(std::abs(command.position_cmd.x - 0.8), 0.1);

    const double frozen_x = command.position_cmd.x;
    const double frozen_y = command.position_cmd.y;
    const double frozen_z = command.position_cmd.z;
    sensor_.local_x += 0.35;
    sensor_.local_y -= 0.2;
    sensor_.local_z += 0.15;
    at(t0 + 2.05);
    const auto held = publishedCommand(*controller_);
    EXPECT_FALSE(held.attitude);
    ASSERT_TRUE(held.position);
    EXPECT_NEAR(held.position_cmd.x, frozen_x, 1e-12);
    EXPECT_NEAR(held.position_cmd.y, frozen_y, 1e-12);
    EXPECT_NEAR(held.position_cmd.z, frozen_z, 1e-12);
    EXPECT_GT(std::abs(held.position_cmd.x - sensor_.local_x), 0.2);
}

TEST_F(SmcCustom1RuntimeTest, LegacyReceiptSegmentBrakesFreezesAndExitsOnIndependentWake) {
    start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    enterHover();
    const double t0 = now_;
    // Expired setpoint present when Track arrives: Custom1 enters safely and holds hover without
    // jumping to the stale segment, then tracks immediately once a fresh segment arrives.
    cache(Time(t0 + 50.0), Time(t0 - 50.0), Eigen::Vector3d(0, 0, 1),
          Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0.2, 0, 0));
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);
    at(t0 + 0.05);
    ASSERT_EQ(state(), state_type::Custom1);
    EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
    const double receipt = now_;
    cache(Time(receipt + 50.0), Time(receipt), Eigen::Vector3d(0, 0, 1),
          Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0.2, 0, 0));
    at(receipt + 0.05);
    ASSERT_TRUE(publishedCommand(*controller_).position);
    EXPECT_NEAR(controller_->getSetpoint().x, 0.05025, 1e-8);
    bool braked = false;
    bool held = false;
    for (int turn = 0; turn < 90 && state() == state_type::Custom1; ++turn) {
        const auto due = controller_->nextWake();
        ASSERT_TRUE(due);
        ASSERT_GT(*due, now_);
        at(*due);
        if (!publishedCommand(*controller_).position) continue;
        const auto& out = controller_->getSetpoint();
        if (now_ > receipt + 0.16 && now_ < receipt + 0.30) {
            braked = true;
            EXPECT_LT(out.vx, 1.0);
            EXPECT_GE(out.vx, 0.0);
            EXPECT_LT(out.x, 0.22);
            EXPECT_LE(std::hypot(out.ax, out.ay), config_.safety.acc_saturation_xy);
        }
        if (now_ > receipt + 0.30) {
            held = true;
            EXPECT_EQ(out.type_mask, kHoverPositionVelocityTypeMask);
            EXPECT_DOUBLE_EQ(out.vx, 0.0);
            EXPECT_DOUBLE_EQ(out.ax, 0.0);
            EXPECT_NEAR(out.x, 0.101 + 0.102 + 0.2 * 0.04 / 12.0, 1e-9);
            sensor_.local_x = 0.35;
        }
    }
    EXPECT_TRUE(braked);
    EXPECT_TRUE(held);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_NEAR(now_, receipt + 0.30 + config_.safety.max_paired_pva_dropout_s, 0.02);
}

TEST_F(SmcCustom1RuntimeTest, LegacyBodyAndForceHoldAtNominalEndButKeepFullPlannerGrace) {
    for (uint8_t frame : {8U, 1U}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
        enterHover();
        const double t0 = now_;
        PositionTargetIngress in;
        in.position = Eigen::Vector3d(0, 0, 1);
        in.velocity = Eigen::Vector3d(0.4, 0, 0);
        in.acceleration = Eigen::Vector3d(7, 0, 0);
        in.coordinate_frame = frame;
        in.type_mask = kDefaultPvaLocalTypeMask | (frame == 1U ? kForceBit : kIgnoreAfxBit);
        in.receipt_time = Time(t0);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        at(t0 + 0.05);
        ASSERT_EQ(state(), state_type::Custom1);
        const auto nominal = controller_->getSetpoint();
        EXPECT_EQ(nominal.coordinate_frame, frame);
        EXPECT_DOUBLE_EQ(nominal.x, 0.0);
        EXPECT_DOUBLE_EQ(nominal.vx, 0.4);
        EXPECT_DOUBLE_EQ(nominal.ax, frame == 1U ? 7.0 : 0.0);
        // Unused command fields can contain data. Only active acceleration
        // demand in m/s² participates in the command-side monitor.
        if (frame == 8U) controller_->getSetpoint().ax = 7.0;
        controller_->onFreshImu();
        at(t0 + 0.06);
        ASSERT_EQ(state(), state_type::Custom1);
        at(t0 + 0.101);
        EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0);
        at(t0 + 0.65);  // After one period plus the 0.5 s escalation timer.
        EXPECT_EQ(state(), state_type::Custom1);
        at(t0 + 0.81);  // Full three periods plus the escalation timer.
        EXPECT_EQ(state(), state_type::Hover);
    }
}

TEST_F(SmcCustom1RuntimeTest, AdmissibleReturningReferenceResumesBeforeDropoutDeadline) {
    for (auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC, TrackingBackend::PX4_LOCAL}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend);
        enterHover();
        const double t0 = now_;
        if (usesPairedPvaTracking(backend)) stagePairedStart(t0);
        cache(Time(t0), Time(t0), Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(0.4, 0, 0),
              Eigen::Vector3d::Zero());
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        tick();
        ASSERT_EQ(state(), state_type::Custom1);
        at(t0 + 0.31);
        ASSERT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        const double resume = t0 + 0.38;
        cache(Time(resume), Time(resume), Eigen::Vector3d(1.4, 0, 1), Eigen::Vector3d(0.4, 0, 0),
              Eigen::Vector3d::Zero());
        at(resume);
        EXPECT_EQ(state(), state_type::Custom1);
        EXPECT_DOUBLE_EQ(controller_->getSetpoint().x, 1.4);
        EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.4);
    }
}

TEST_F(SmcCustom1RuntimeTest, PhysicalPlannerWallStepsKeepLiveStagesAndRealSilenceExpires) {
    for (auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD, TrackingBackend::PX4_LOCAL}) {
        for (double wall_step : {-4.0, 4.0}) {
            SCOPED_TRACE(wall_step);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100.0;
            start(backend);
            enterHover();
            const double t0 = now_;
            const double steady_start = 50.0;
            const auto turn = [&](double wall, double elapsed) {
                sensor_.current_monotonic_s = steady_start + elapsed;
                at(t0 + wall);
            };
            const auto plan = [&](double wall, double elapsed, double x) {
                PositionTargetIngress in;
                in.position = Eigen::Vector3d(x, 0, 1);
                in.velocity = Eigen::Vector3d(0.5, 0, 0);
                in.type_mask = kDefaultPvaLocalTypeMask;
                in.header_stamp = in.receipt_time = Time(t0 + wall);
                in.steady_receipt_s = steady_start + elapsed;
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
            };
            sensor_.current_monotonic_s = steady_start;
            sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0, 0, 1),
                Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(), sensor_.local_pv_generation, steady_start};
            plan(0.0, 0.0, 0.0);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t0));
            turn(0.01, 0.01);
            turn(0.026, 0.026);
            ASSERT_EQ(state(), state_type::Custom1);

            // A step between planner packets must not expire, rewind or pause the active output.
            turn(wall_step + 0.07, 0.07);
            ASSERT_EQ(state(), state_type::Custom1);
            ASSERT_TRUE(publishedCommand(*controller_).position);
            EXPECT_NEAR(controller_->getSetpoint().x, 0.035, 1e-8);
            ASSERT_TRUE(controller_->nextWake());
            EXPECT_LE(*controller_->nextWake(), now_ + 0.034);

            plan(wall_step + 0.12, 0.12, 0.20);
            turn(wall_step + 0.12, 0.12);
            ASSERT_EQ(state(), state_type::Custom1);
            EXPECT_NEAR(controller_->getSetpoint().x, 0.20, 1e-8);
            turn(0.32, 0.32);  // Step back across the original wall epoch, during braking.
            ASSERT_EQ(state(), state_type::Custom1);
            EXPECT_NEAR(controller_->getSetpoint().vx, 0.25, 1e-8);
            turn(0.421, 0.421);
            EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
            EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
            turn(wall_step + 0.93, 0.93);
            EXPECT_EQ(state(), state_type::Hover);
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, PhysicalFuturePlannerHeaderWaitsForRosActivationThenUsesSteadyElapsed) {
    start(TrackingBackend::PVA_PD);
    enterHover();
    const double t0 = now_;
    sensor_.current_monotonic_s = 50.0;
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0, 0, 1),
        Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(), sensor_.local_pv_generation, 50.0};
    PositionTargetIngress in;
    in.position = Eigen::Vector3d(0, 0, 1);
    in.velocity = Eigen::Vector3d(0.4, 0, 0);
    in.header_stamp = Time(t0 + 0.50);
    in.receipt_time = Time(t0);
    in.steady_receipt_s = 50.0;
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t0));
    at(t0 + 0.02);
    ASSERT_EQ(state(), state_type::Custom1);
    sensor_.current_monotonic_s = 50.55;
    at(t0 + 0.49);  // Receipt age passed 0.5 s but the ROS header is still pending.
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
    sensor_.current_monotonic_s = 50.56;
    at(t0 + 0.50);
    ASSERT_EQ(state(), state_type::Custom1);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.4);
    sensor_.current_monotonic_s = 50.60;
    at(t0 - 1.0);
    EXPECT_NEAR(controller_->getSetpoint().x, 0.016, 1e-8);
}

TEST_F(SmcCustom1RuntimeTest, StagedFutureStartSurvivesAcquisitionTimeoutAndPairLoss) {
    start(TrackingBackend::PVA_PD);
    enterHover();
    const double event_time = now_ + 3.5;
    stagePairedStart(now_);
    cache(Time(event_time), Time(now_), Eigen::Vector3d(0, 0, 1),
          Eigen::Vector3d(0.3, 0, 0), Eigen::Vector3d::Zero());
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);
    sensor_.paired_local_pv.reset();
    at(event_time - 0.05);
    ASSERT_EQ(state(), state_type::Custom1);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0);
    at(event_time);
    EXPECT_EQ(state(), state_type::Custom1);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.3);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().ax, 0.0);
}

TEST_F(SmcCustom1RuntimeTest, DelayedLegacyTurnCannotReviveAnExpiredTrackingSession) {
    start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    enterHover();
    const double receipt = now_;
    cache(Time(receipt), Time(receipt), Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(0.3, 0, 0),
          Eigen::Vector3d::Zero());
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    tick();
    ASSERT_EQ(state(), state_type::Custom1);
    const double delayed = receipt + 0.9;
    cache(Time(delayed), Time(delayed), Eigen::Vector3d(0.4, 0, 1), Eigen::Vector3d(0.3, 0, 0),
          Eigen::Vector3d::Zero());
    at(delayed);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
    EXPECT_NEAR(controller_->getSetpoint().x, 0.06, 1e-12);
}

TEST_F(SmcCustom1RuntimeTest, PairedAdmissionUsesGrossToleranceAndTrackingErrorAloneNeverHolds) {
    for (auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend);
        enterHover();
        const auto ref = [&](double x) {
            cache(Time(now_), Time(now_), Eigen::Vector3d(x, 0, 1), Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero());
        };
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
        stagePairedStart(now_);
        // Unaligned initial setpoint (> 1.0 m away) stays in frozen hover before takeover.
        ref(1.1);
        tick();
        ASSERT_EQ(state(), state_type::Custom1);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        // Aligned initial setpoint (0.85 m <= 1.0 m) smoothly arms tracking.
        ref(0.85);
        tick();
        ASSERT_EQ(state(), state_type::Custom1);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kDefaultPvaLocalTypeMask);
        sensor_.paired_local_pv->rx_s = now_;
        ref(0.0);  // Establish normal in-flight tracking.
        tick();
        // A sustained, admissible planner target can cross the UAV's current position.
        // Neither a momentary nor a sustained tracking residual is a hold criterion.
        for (int i = 0; i < 43; ++i) {
            sensor_.paired_local_pv->rx_s = now_;
            const double crossing_x = (i < 20) ? 1.40 : -1.40;
            ref(crossing_x);
            tick();
            ASSERT_EQ(state(), state_type::Custom1);
            EXPECT_EQ(controller_->getSetpoint().type_mask, kDefaultPvaLocalTypeMask);
            EXPECT_NEAR(controller_->getSetpoint().x, crossing_x, 1e-8);
            EXPECT_LE(std::abs(controller_->getSetpoint().ax), config_.safety.acc_saturation_xy);
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, ZeroOrderHoldWaitsForHeaderAndDoesNotIntegrate) {
    start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold);
    enterHover();
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0 + 0.05), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(1.0, 0.0, 0.0),
          Eigen::Vector3d::Zero());
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);
    tick();
    const auto early = publishedCommand(*controller_);
    ASSERT_TRUE(early.position);
    EXPECT_NEAR(early.position_cmd.x, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(early.position_cmd.vx, 0.0);

    at(t0 + 0.08);
    const auto held = publishedCommand(*controller_);
    ASSERT_TRUE(held.position);
    EXPECT_NEAR(held.position_cmd.x, 0.0, 1e-9);
    EXPECT_NEAR(held.position_cmd.vx, 1.0, 1e-9);
    EXPECT_NEAR(held.position_cmd.z, 1.0, 1e-9);
}

TEST_F(SmcCustom1RuntimeTest, ZeroOrderHoldExpiryUsesExistingCadenceAndRecovers) {
    start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold);
    enterHover();
    const double t0 = controller_->getCurrentTime();
    cache(Time(t0 + 0.05), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0),
          Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero());
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    at(t0 + 0.08);
    auto valid = publishedCommand(*controller_);
    ASSERT_TRUE(valid.position);
    EXPECT_NEAR(valid.position_cmd.vx, 1.0, 1e-9);

    at(t0 + 0.151);  // Strictly after the original 100 ms reference window.
    auto expired = publishedCommand(*controller_);
    ASSERT_TRUE(expired.position);
    EXPECT_DOUBLE_EQ(expired.position_cmd.vx, 0.0);
    at(t0 + 0.152);  // An unrelated early wake must not publish again.
    EXPECT_FALSE(publishedCommand(*controller_).position);
    at(t0 + 0.17);
    EXPECT_FALSE(publishedCommand(*controller_).position);
    at(t0 + 0.185);
    ASSERT_TRUE(publishedCommand(*controller_).position);

    cache(Time(t0 + 0.20), Time(t0 + 0.187), Eigen::Vector3d(0.4, 0.0, 1.0),
          Eigen::Vector3d(0.2, 0.0, 0.0), Eigen::Vector3d::Zero());
    at(t0 + 0.202);
    EXPECT_FALSE(publishedCommand(*controller_).position);
    at(t0 + 0.219);
    const auto recovered = publishedCommand(*controller_);
    ASSERT_TRUE(recovered.position);
    EXPECT_NEAR(recovered.position_cmd.x, 0.4, 1e-9);
    EXPECT_NEAR(recovered.position_cmd.vx, 0.2, 1e-9);
}

TEST(StageEffectiveTime, ZeroOrderHoldAndSmcUseHeaderLegacyUsesReceipt) {
    PositionTargetIngress ingress;
    ingress.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    ingress.velocity = Eigen::Vector3d(1.0, 0.0, 0.0);
    ingress.header_stamp = Time(10.0);
    ingress.receipt_time = Time(9.5);

    const auto legacy =
        ingestPositionTarget(ingress, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    EXPECT_EQ(legacy.planning_time, Time(9.5));
    MpcTrajectoryBuffer legacy_buffer;
    legacy_buffer.cachePending(legacy);
    EXPECT_TRUE(promoteTrajectorySample(legacy_buffer, Time(9.7), TrackingBackend::PX4_LOCAL,
                                        Px4LocalLiftMode::Legacy));
    const auto legacy_lift =
        liftForBackend(legacy_buffer.active(), Time(9.55), 0.1, kDefaultPvaLocalTypeMask, false,
                       TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    ASSERT_TRUE(legacy_lift.success);
    EXPECT_NEAR(legacy_lift.setpoint.x, 0.05, 1e-9);

    const auto held =
        ingestPositionTarget(ingress, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold);
    const auto smc = ingestPositionTarget(ingress, TrackingBackend::SMC, Px4LocalLiftMode::Legacy);
    EXPECT_EQ(held.planning_time, Time(10.0));
    EXPECT_EQ(smc.planning_time, Time(10.0));

    MpcTrajectoryBuffer hold_buffer;
    hold_buffer.cachePending(held);
    EXPECT_FALSE(promoteTrajectorySample(hold_buffer, Time(9.7), TrackingBackend::PX4_LOCAL,
                                         Px4LocalLiftMode::ZeroOrderHold));
    EXPECT_TRUE(promoteTrajectorySample(hold_buffer, Time(10.05), TrackingBackend::PX4_LOCAL,
                                        Px4LocalLiftMode::ZeroOrderHold));
    const auto hold_lift =
        liftForBackend(hold_buffer.active(), Time(10.05), 0.1, kDefaultPvaLocalTypeMask, false,
                       TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold);
    ASSERT_TRUE(hold_lift.success);
    EXPECT_NEAR(hold_lift.setpoint.x, 0.0, 1e-12);
    EXPECT_NEAR(hold_lift.setpoint.vx, 1.0, 1e-12);

    const auto smc_lift = liftForBackend(smc, Time(10.05), 0.1, kDefaultPvaLocalTypeMask, false,
                                         TrackingBackend::SMC, Px4LocalLiftMode::Legacy);
    ASSERT_TRUE(smc_lift.success);
    EXPECT_NEAR(smc_lift.setpoint.x, 0.05, 1e-9);
    EXPECT_NEAR(smc_lift.setpoint.vx, 1.0, 1e-9);

    EXPECT_FALSE(liftForBackend(smc, Time(10.2), 0.1, kDefaultPvaLocalTypeMask, false,
                                TrackingBackend::SMC, Px4LocalLiftMode::Legacy)
                     .success);
    EXPECT_FALSE(liftForBackend(held, Time(10.2), 0.1, kDefaultPvaLocalTypeMask, false,
                                TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold)
                     .success);
    EXPECT_FALSE(liftForBackend(legacy, Time(10.2), 0.1, kDefaultPvaLocalTypeMask, false,
                               TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy)
                    .success);
}

PositionTargetIngress finiteWorldTarget(uint16_t type_mask, uint8_t coordinate_frame) {
    PositionTargetIngress ingress;
    ingress.position = Eigen::Vector3d(1.0, 2.0, 1.0);
    ingress.velocity = Eigen::Vector3d(0.3, 0.0, 0.0);
    ingress.acceleration = Eigen::Vector3d(0.2, 0.0, 0.0);
    ingress.header_stamp = Time(10.0);
    ingress.receipt_time = Time(9.5);
    ingress.type_mask = type_mask;
    ingress.coordinate_frame = coordinate_frame;
    return ingress;
}

TEST(SmcPositionTarget, UsesOnlyAvailableWorldPva) {
    const auto ignored = finiteWorldTarget(kIgnorePxBit, 1);
    EXPECT_FALSE(ingestPositionTarget(ignored, TrackingBackend::SMC, Px4LocalLiftMode::Legacy).is_valid);
    EXPECT_TRUE(ingestPositionTarget(ignored, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::ZeroOrderHold)
                    .is_valid);
    EXPECT_TRUE(
        ingestPositionTarget(ignored, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy).is_valid);

    const auto missing_accel = finiteWorldTarget(kIgnoreAfxBit, 1);
    EXPECT_FALSE(
        ingestPositionTarget(missing_accel, TrackingBackend::SMC, Px4LocalLiftMode::Legacy).is_valid);

    const auto force = finiteWorldTarget(static_cast<uint16_t>(kDefaultPvaLocalTypeMask | kForceBit), 1);
    EXPECT_FALSE(ingestPositionTarget(force, TrackingBackend::SMC, Px4LocalLiftMode::Legacy).is_valid);

    for (const uint8_t frame : {uint8_t{7}, uint8_t{8}, uint8_t{9}}) {
        const auto off_world = finiteWorldTarget(kDefaultPvaLocalTypeMask, frame);
        EXPECT_FALSE(
            ingestPositionTarget(off_world, TrackingBackend::SMC, Px4LocalLiftMode::Legacy).is_valid)
            << static_cast<unsigned>(frame);
    }

    const auto unset_frame = finiteWorldTarget(kDefaultPvaLocalTypeMask, 0);
    const auto unset_ingested =
        ingestPositionTarget(unset_frame, TrackingBackend::SMC, Px4LocalLiftMode::Legacy);
    EXPECT_FALSE(unset_ingested.is_valid);
    EXPECT_EQ(unset_ingested.coordinate_frame, 0);
    const auto legacy_unset =
        ingestPositionTarget(unset_frame, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    EXPECT_TRUE(legacy_unset.is_valid);
    EXPECT_EQ(legacy_unset.coordinate_frame, 1);

    const auto body = finiteWorldTarget(kDefaultPvaLocalTypeMask, 8);
    const auto legacy_body =
        ingestPositionTarget(body, TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    EXPECT_TRUE(legacy_body.is_valid);
    EXPECT_EQ(legacy_body.coordinate_frame, 8);
    EXPECT_TRUE(liftForBackend(legacy_body, Time(9.55), 0.1, kDefaultPvaLocalTypeMask, false,
                               TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy)
                    .success);

    MpcTrajectoryState partial;
    partial.position_k = Eigen::Vector3d(9.0, 8.0, 1.5);
    partial.velocity_k = Eigen::Vector3d(0.2, -0.1, 0.0);
    partial.acceleration_k = Eigen::Vector3d(3.0, 3.0, 3.0);
    partial.planning_time = Time(2.0);
    partial.type_mask = 3523;
    partial.coordinate_frame = 1;
    partial.is_valid = true;
    const Setpoint zeroed = liftWorldLocal(partial, Time(2.05), 3523, false);
    EXPECT_NEAR(zeroed.x, 0.0, 1e-12);
    EXPECT_FALSE(liftForBackend(partial, Time(2.05), 0.1, 3523, false, TrackingBackend::SMC,
                                Px4LocalLiftMode::Legacy)
                     .success);
    partial.type_mask = 0;
    const auto raw_mask = liftForBackend(partial, Time(2.05), 0.1, 3523, false, TrackingBackend::SMC,
                                         Px4LocalLiftMode::Legacy);
    ASSERT_TRUE(raw_mask.success);
    EXPECT_NEAR(raw_mask.setpoint.x, 9.0 + 0.2 * 0.05 + 0.5 * 3.0 * 0.05 * 0.05, 1e-9);
    EXPECT_NEAR(raw_mask.setpoint.ax, 3.0, 1e-12);

    MpcTrajectoryState forced = partial;
    forced.type_mask = static_cast<uint16_t>(kDefaultPvaLocalTypeMask | kForceBit);
    forced.coordinate_frame = 1;
    forced.is_valid = true;
    EXPECT_FALSE(liftForBackend(forced, Time(2.05), 0.1, kDefaultPvaLocalTypeMask, false,
                                TrackingBackend::SMC, Px4LocalLiftMode::Legacy)
                     .success);
    forced.coordinate_frame = 8;
    forced.type_mask = kDefaultPvaLocalTypeMask;
    EXPECT_FALSE(liftForBackend(forced, Time(2.05), 0.1, kDefaultPvaLocalTypeMask, false,
                                TrackingBackend::SMC, Px4LocalLiftMode::Legacy)
                     .success);
}

TEST_F(SmcCustom1RuntimeTest, IgnoredAxesDoNotBecomeAZeroReference) {
    start(TrackingBackend::SMC);
    ControllerConfig config = controller_->getConfig();
    config.local_type_mask = 3523;
    controller_->setConfig(config);
    config_ = controller_->getConfig();
    enterCustom1();
    sensor_.local_x = 0.2;
    const double t0 = controller_->getCurrentTime();
    const Eigen::Vector3d position(0.0, 0.0, 1.0);
    const Eigen::Vector3d velocity(0.2, -0.1, 0.0);
    const Eigen::Vector3d acceleration(3.0, 3.0, 3.0);
    cache(Time(t0), Time(t0 - 0.05), position, velocity, acceleration, 0);
    const double tau = 0.02;
    at(t0 + tau);
    const Eigen::Vector3d reference_position =
        position + velocity * tau + 0.5 * acceleration * tau * tau;
    const Eigen::Vector3d reference_velocity = velocity + acceleration * tau;
    expectAccelerationSetpoint(
        publishedCommand(*controller_),
        expectedSmcAcceleration(config_, sensor_, reference_position, reference_velocity,
                                acceleration));
}

TEST_F(SmcCustom1RuntimeTest, Stage4TenHertzPvaClosesThroughOnboardLiftAndSmc) {
    start(TrackingBackend::SMC);
    enterCustom1();
    sensor_.local_x = 0.2;
    const double t0 = controller_->getCurrentTime();
    const Eigen::Vector3d velocity(0.3, 0.0, 0.0);
    const Eigen::Vector3d acceleration(0.2, 0.0, 0.0);
    const auto segment = [&](int index, double when) {
        const Eigen::Vector3d position(0.4 * index, 0.0, 1.0);
        cache(Time(t0 + 0.1 * index), Time(when), position, velocity, acceleration,
              kDefaultPvaLocalTypeMask);
        at(t0 + 0.1 * index + 0.05);
        const double tau = 0.05;
        const Eigen::Vector3d reference_position =
            position + velocity * tau + 0.5 * acceleration * tau * tau;
        const Eigen::Vector3d reference_velocity = velocity + acceleration * tau;
        const auto lifted =
            liftForBackend(controller_->mpcTrajectoryBuffer().active(), Time(t0 + 0.1 * index + 0.05),
                           0.1, kDefaultPvaLocalTypeMask, false, TrackingBackend::SMC,
                           Px4LocalLiftMode::Legacy);
        ASSERT_TRUE(lifted.success);
        EXPECT_NEAR(lifted.setpoint.x, reference_position.x(), 1e-9);
        EXPECT_NEAR(lifted.setpoint.vx, reference_velocity.x(), 1e-9);
        EXPECT_NEAR(lifted.setpoint.ax, acceleration.x(), 1e-12);
        EXPECT_NEAR(lifted.setpoint.ay, 0.0, 1e-12);
        EXPECT_NEAR(lifted.setpoint.az, 0.0, 1e-12);
        const auto expected = expectedSmcAcceleration(config_, sensor_, reference_position,
                                                      reference_velocity, acceleration);
        expectAccelerationSetpoint(publishedCommand(*controller_), expected);
    };

    segment(0, t0 - 0.05);
    segment(1, t0 + 0.10);

    at(t0 + 0.21);
    const auto expired = publishedCommand(*controller_);
    EXPECT_FALSE(expired.attitude);
    ASSERT_TRUE(expired.position);
    EXPECT_NEAR(expired.position_cmd.x, sensor_.local_x, 1e-12);
    EXPECT_NEAR(expired.position_cmd.y, sensor_.y, 1e-12);
    EXPECT_NEAR(expired.position_cmd.z, sensor_.z, 1e-12);
    EXPECT_DOUBLE_EQ(expired.position_cmd.vx, 0.0);
    const double extrapolated = 0.4 + 0.3 * 0.11 + 0.5 * 0.2 * 0.11 * 0.11;
    EXPECT_GT(std::abs(expired.position_cmd.x - extrapolated), 0.05);

    segment(2, t0 + 0.21);
}

TEST_F(SmcCustom1RuntimeTest, ConsumerDropsBodyRateAndHoldsFrozenHover) {
    if (!ros::isInitialized()) {
        ros::init(ros::M_string(), "smc_release_consumer", ros::init_options::AnonymousName);
    }
    ASSERT_TRUE(ros::master::check()) << "ROS master is required to observe ControlOutputConsumer";
    ros::NodeHandle nh;
    mavros_msgs::PositionTarget received_setpoint;
    int setpoint_count = 0;
    int attitude_count = 0;
    ros::Subscriber setpoint_sub = nh.subscribe<mavros_msgs::PositionTarget>(
        "mavros/setpoint_raw/local", 10,
        [&](const mavros_msgs::PositionTarget::ConstPtr& msg) {
            received_setpoint = *msg;
            ++setpoint_count;
        });
    ros::Subscriber attitude_sub = nh.subscribe<mavros_msgs::AttitudeTarget>(
        "mavros/setpoint_raw/attitude", 10,
        [&](const mavros_msgs::AttitudeTarget::ConstPtr&) { ++attitude_count; });

    start(TrackingBackend::SMC);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    ControlOutputConsumer consumer(nh, *controller_, 10);
    const auto connected = [&]() {
        ros::spinOnce();
        return setpoint_sub.getNumPublishers() > 0 && attitude_sub.getNumPublishers() > 0;
    };
    const ros::WallTime connect_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (ros::WallTime::now() < connect_deadline && !connected()) {
        ros::WallDuration(0.01).sleep();
    }
    ASSERT_GT(setpoint_sub.getNumPublishers(), 0u);
    ASSERT_GT(attitude_sub.getNumPublishers(), 0u);

    sensor_.local_x = 0.2;
    cache(Time(t0), Time(t0 - 0.05), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    const auto tracking = publishedCommand(*controller_);
    const auto expected = expectedSmcAcceleration(config_, sensor_, Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    expectAccelerationSetpoint(tracking, expected);
    const auto publish_current_events = [&]() {
        for (const auto& event : controller_->flightEffects()) {
            if (std::holds_alternative<FlightSetpoint>(event) ||
                std::holds_alternative<FlightAttitude>(event)) {
                EXPECT_TRUE(consumer.handle(event));
            }
        }
    };
    publish_current_events();
    const ros::WallTime accel_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (ros::WallTime::now() < accel_deadline && setpoint_count < 1) {
        ros::spinOnce();
        ros::WallDuration(0.01).sleep();
    }
    ASSERT_GE(setpoint_count, 1);
    EXPECT_EQ(attitude_count, 0);
    EXPECT_EQ(received_setpoint.type_mask, kSmcAccelerationTypeMask);
    EXPECT_EQ(received_setpoint.coordinate_frame, 1);
    EXPECT_NEAR(received_setpoint.acceleration_or_force.x, expected.x(), 1e-9);
    EXPECT_NEAR(received_setpoint.acceleration_or_force.y, expected.y(), 1e-9);
    EXPECT_NEAR(received_setpoint.acceleration_or_force.z, expected.z(), 1e-9);

    at(t0 + 2.0);
    const auto released = publishedCommand(*controller_);
    ASSERT_TRUE(released.position);
    ASSERT_FALSE(released.attitude);
    const double frozen_x = released.position_cmd.x;
    const double frozen_y = released.position_cmd.y;
    const double frozen_z = released.position_cmd.z;

    const int before_hover = setpoint_count;
    publish_current_events();

    const ros::WallTime first_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (ros::WallTime::now() < first_deadline && setpoint_count == before_hover) {
        ros::spinOnce();
        ros::WallDuration(0.01).sleep();
    }
    ASSERT_GT(setpoint_count, before_hover);
    EXPECT_EQ(attitude_count, 0);
    EXPECT_NEAR(received_setpoint.position.x, frozen_x, 1e-12);
    EXPECT_NEAR(received_setpoint.position.y, frozen_y, 1e-12);
    EXPECT_NEAR(received_setpoint.position.z, frozen_z, 1e-12);
    EXPECT_DOUBLE_EQ(received_setpoint.velocity.x, 0.0);
    EXPECT_DOUBLE_EQ(received_setpoint.velocity.y, 0.0);
    EXPECT_DOUBLE_EQ(received_setpoint.velocity.z, 0.0);

    sensor_.local_x += 0.35;
    sensor_.local_y -= 0.2;
    sensor_.local_z += 0.15;
    sensor_.vrpn_x = sensor_.local_x;
    sensor_.vrpn_y = sensor_.local_y;
    sensor_.vrpn_z = sensor_.local_z;
    const int setpoints_before_drift = setpoint_count;
    at(t0 + 2.05);
    publish_current_events();
    const ros::WallTime drift_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (ros::WallTime::now() < drift_deadline && setpoint_count == setpoints_before_drift) {
        ros::spinOnce();
        ros::WallDuration(0.01).sleep();
    }
    ASSERT_GT(setpoint_count, setpoints_before_drift);
    EXPECT_EQ(attitude_count, 0);
    EXPECT_NEAR(received_setpoint.position.x, frozen_x, 1e-12);
    EXPECT_NEAR(received_setpoint.position.y, frozen_y, 1e-12);
    EXPECT_NEAR(received_setpoint.position.z, frozen_z, 1e-12);
    EXPECT_GT(std::abs(received_setpoint.position.x - sensor_.local_x), 0.2);
}

TEST_F(SmcCustom1RuntimeTest, IngestPlannerSetpointRejectsOutOfBoundsAndAbsurdReferences) {
    start(TrackingBackend::PVA_SMC);
    ControllerConfig config = controller_->getConfig();
    WorldBoundary wb;
    wb.control_bounds = WorldControlBounds{-5.0, 5.0, -5.0, 5.0, -0.5, 4.0};
    wb.control_velocity_bounds = WorldVelocityBounds{-3.0, 3.0, -3.0, 3.0, -1.5, 1.5};
    config.safety.world_boundary = wb;
    config.planning_period = 0.1;
    controller_->setConfig(config);

    PositionTargetIngress ok = finiteWorldTarget(kDefaultPvaLocalTypeMask, 1);
    ok.position = Eigen::Vector3d(1.0, 1.0, 1.5);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, ok), PlannerSetpointResult::kCached);

    PositionTargetIngress oob = ok;
    oob.position = Eigen::Vector3d(999.0, 0.0, 1.5);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, oob), PlannerSetpointResult::kRejectedOutOfBounds);

    // W1-2: control_velocity_bounds violation rejected even below 50 m/s.
    PositionTargetIngress vel_oob = ok;
    vel_oob.velocity = Eigen::Vector3d(3.5, 0.0, 0.0);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, vel_oob),
              PlannerSetpointResult::kRejectedOutOfBounds);

    // W1-2: segment starting inside fence but exiting control_bounds within planning_period T.
    PositionTargetIngress exit_seg = ok;
    exit_seg.position = Eigen::Vector3d(4.95, 0.0, 1.5);
    exit_seg.velocity = Eigen::Vector3d(2.0, 0.0, 0.0);
    exit_seg.acceleration = Eigen::Vector3d::Zero();
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, exit_seg),
              PlannerSetpointResult::kRejectedOutOfBounds);

    PositionTargetIngress fast_v = ok;
    fast_v.velocity = Eigen::Vector3d(80.0, 0.0, 0.0);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, fast_v), PlannerSetpointResult::kRejectedOutOfBounds);

    PositionTargetIngress huge_a = ok;
    huge_a.acceleration = Eigen::Vector3d(0.0, 150.0, 0.0);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, huge_a), PlannerSetpointResult::kRejectedOutOfBounds);
}

TEST_F(SmcCustom1RuntimeTest, QueuedPlannerAndUnstampedThrustDoNotRenewAfterBacklog) {
    if (!ros::isInitialized()) ros::init(ros::M_string(), "planner_queue", ros::init_options::AnonymousName);
    ASSERT_TRUE(ros::master::check());
    start(TrackingBackend::PX4_LOCAL);
    config_.hover_thrust.source = HoverThrustSource::EXTERNAL;
    config_.nmpc.hover_thrust_timeout = 1.0;
    controller_->setConfig(config_);
    sensor_.hover_thrust_estimate_available = false;
    struct PausedQueue : ros::CallbackQueue {
        std::atomic<unsigned> enqueued{0};
        void addCallback(const ros::CallbackInterfacePtr& callback, uint64_t owner) override {
            ros::CallbackQueue::addCallback(callback, owner);
            ++enqueued;
        }
    } queue;
    ros::NodeHandle nh("~planner_backlog");
    nh.setCallbackQueue(&queue);
    TrajectoryInputProducer producer(nh, *controller_, sensor_, 5);
    auto planner = nh.advertise<mavros_msgs::PositionTarget>("alg/setpoint_raw/local", 1);
    using Estimate = hover_thrust_estimator_msgs::HoverThrustEstimate;
    auto thrust = nh.advertise<Estimate>("hover_thrust/estimate_state", 1);
    const auto wait_for = [](auto ready) {
        const auto end = ros::WallTime::now() + ros::WallDuration(3.0);
        while (!ready() && ros::WallTime::now() < end) ros::WallDuration(0.005).sleep();
        return ready();
    };
    ASSERT_TRUE(wait_for([&] { return planner.getNumSubscribers() && thrust.getNumSubscribers(); }));
    mavros_msgs::PositionTarget stage;
    stage.coordinate_frame = 1;
    stage.type_mask = kDefaultPvaLocalTypeMask;
    stage.position.z = 1;
    Estimate estimate;
    estimate.hover_thrust = 0.5;
    const auto publish = [&] {
        const unsigned previous = queue.enqueued;
        planner.publish(stage);
        thrust.publish(estimate);
        return wait_for([&] { return queue.enqueued >= previous + 2; });
    };
    ASSERT_TRUE(publish());
    ros::WallDuration(3.1).sleep();
    queue.callAvailable();
    EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
    EXPECT_FALSE(sensor_.hover_thrust_estimate_available);
    ASSERT_TRUE(publish());
    queue.callAvailable();
    EXPECT_TRUE(controller_->mpcTrajectoryBuffer().hasPending());
    EXPECT_TRUE(sensor_.hover_thrust_estimate_available);
}

TEST_F(SmcCustom1RuntimeTest, IndependentSenderKeepsPublishingAcrossReceiverClockSteps) {
    for (const auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC}) {
        for (const double step : {-4.0, 4.0}) {
            SCOPED_TRACE(step);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100;
            start(backend);
            enterHover();
            const double start_s = now_;
            sensor_.current_monotonic_s = 50;
            sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0, 0, 1),
                Eigen::Vector3d::Zero(), now_, Time(now_).toNSec(), sensor_.local_pv_generation, 50};
            PositionTargetIngress in;
            in.position.z() = 1;
            in.velocity.x() = 0.5;
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.header_stamp = in.receipt_time = Time(start_s);
            in.steady_receipt_s = 50;
            ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
            sensor_.current_monotonic_s = 50.01;
            at(start_s + 0.01);
            sensor_.current_monotonic_s = 50.02;
            at(start_s + 0.02);
            ASSERT_EQ(state(), state_type::Custom1);
            for (int i = 1; i <= 9; ++i) {
                const double dt = 0.1 * i;
                in.header_stamp = Time(start_s + dt);
                in.receipt_time = Time(start_s + dt + step);
                in.steady_receipt_s = sensor_.current_monotonic_s = 50 + dt;
                in.position.x() = 0.05 * i;
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
                at(in.receipt_time.toSec());
                ASSERT_EQ(state(), state_type::Custom1);
                ASSERT_TRUE(publishedCommand(*controller_).position);
                EXPECT_NEAR(controller_->getSetpoint().x, in.position.x(), 1e-8);
                EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.5);
                EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedEffectiveTime);
            }
            sensor_.current_monotonic_s = 51.71;
            at(start_s + 1.71 + step);
            EXPECT_EQ(state(), state_type::Hover);
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, RepeatedFutureStageCannotDisplaceNewerPendingOrActiveStage) {
    for (auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC}) {
        for (bool physical : {false, true}) {
            SCOPED_TRACE(testing::Message() << static_cast<int>(backend) << " physical=" << physical);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100.0;
            start(backend);
            enterHover();
            const double t0 = now_;
            const auto turn = [&](double elapsed) {
                if (physical) sensor_.current_monotonic_s = 50.0 + elapsed;
                at(t0 + elapsed);
            };
            sensor_.current_monotonic_s = physical ? 50.0 : 0.0;
            sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0, 0, 1),
                Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(), sensor_.local_pv_generation,
                sensor_.current_monotonic_s};
            ASSERT_EQ(offerStage(t0, 0., 0., 0., 0., physical), PlannerSetpointResult::kCached);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t0));
            turn(0.01);
            turn(0.02);
            ASSERT_EQ(state(), state_type::Custom1);
            ASSERT_EQ(offerStage(t0, .090, .030, 0., .3, physical), PlannerSetpointResult::kCached);
            ASSERT_EQ(offerStage(t0, .100, .040, 0., .5, physical), PlannerSetpointResult::kCached);
            EXPECT_EQ(offerStage(t0, .090, .050, 0., .3, physical),
                      PlannerSetpointResult::kRejectedEffectiveTime);
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 + .100));
            turn(.105);
            ASSERT_TRUE(publishedCommand(*controller_).position);
            EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, .5);
            EXPECT_EQ(offerStage(t0, .090, .110, 0., .3, physical),
                      PlannerSetpointResult::kRejectedEffectiveTime);
            if (!physical) {
                EXPECT_EQ(offerStage(t0, -4., -4., 0., .2, false), PlannerSetpointResult::kCached);
            }
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, BrakingHoldUsesLastEmittedStageAcrossBothPromotionPaths) {
    for (auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC}) {
        for (bool callback_promotes : {false, true}) {
            SCOPED_TRACE(testing::Message() << static_cast<int>(backend) << " callback=" << callback_promotes);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100.0;
            start(backend);
            enterHover();
            const double t0 = now_;
            sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0, 0, 1),
                Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(), sensor_.local_pv_generation};
            ASSERT_EQ(offerStage(t0, 0., 0., 0., 0., false), PlannerSetpointResult::kCached);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t0));
            at(t0 + .01);
            at(t0 + .02);
            ASSERT_EQ(state(), state_type::Custom1);
            ASSERT_EQ(offerStage(t0, .100, .050, .10, 1., false), PlannerSetpointResult::kCached);
            if (callback_promotes) {
                ASSERT_EQ(offerStage(t0, .450, .102, .40, 0., false), PlannerSetpointResult::kCached);
                ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0 + .100));
            }
            at(t0 + .120);
            ASSERT_TRUE(publishedCommand(*controller_).position);
            EXPECT_NEAR(controller_->getSetpoint().x, .12, 1e-8);
            if (!callback_promotes) {
                ASSERT_EQ(offerStage(t0, .450, .125, .40, 0., false), PlannerSetpointResult::kCached);
            }

            sensor_.paired_local_pv->rx_s = t0 + .4;
            for (const double elapsed : {.400, .401}) {
                at(t0 + elapsed);
                ASSERT_EQ(state(), state_type::Custom1);
                const auto output = publishedCommand(*controller_);
                ASSERT_TRUE(output.position);
                EXPECT_NEAR(output.position_cmd.x, .30, 1e-8);
                EXPECT_NEAR(output.position_cmd.vx, 0., 1e-8);
                EXPECT_NEAR(output.position_cmd.ax, 0., 1e-8);
            }
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, AllBrakingBackendsEmitContinuousPvaAtThreePeriods) {
    for (const auto backend : {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC, TrackingBackend::PX4_LOCAL}) {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100;
        start(backend);
        enterHover();
        const double t0 = now_;
        if (usesPairedPvaTracking(backend)) stagePairedStart(t0);
        cache(Time(t0), Time(t0), Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(1, 0, 0),
              Eigen::Vector3d::Zero(), kDefaultPvaLocalTypeMask);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        at(t0 + 0.05);
        ASSERT_EQ(state(), state_type::Custom1);
        if (sensor_.paired_local_pv) sensor_.paired_local_pv->rx_s = t0 + 0.3;
        at(t0 + 0.3);
        ASSERT_TRUE(publishedCommand(*controller_).position);
        const auto end = controller_->getSetpoint();
        EXPECT_NEAR(end.x, 0.2, 1e-9);
        EXPECT_NEAR(end.vx, 0, 1e-9);
        EXPECT_NEAR(end.ax, 0, 1e-8);
        at(t0 + 0.301);
        ASSERT_TRUE(publishedCommand(*controller_).position);
        const auto held = controller_->getSetpoint();
        EXPECT_EQ(held.type_mask, kHoverPositionVelocityTypeMask);
        EXPECT_NEAR(held.x, end.x, 1e-9);
        EXPECT_NEAR(held.vx, end.vx, 1e-9);
        EXPECT_NEAR(held.ax, end.ax, 1e-8);
    }
}

TEST_F(SmcCustom1RuntimeTest, SilentHourOldStageCannotAuthorizeMotionAndNearStartCanBeRenewed) {
    start(TrackingBackend::PVA_PD);
    enterHover();
    const double t0 = now_;
    PositionTargetIngress in;
    in.position = Eigen::Vector3d(0, 0, 1);
    in.velocity.x() = 0.3;
    in.header_stamp = Time(t0 + 3600);
    in.receipt_time = Time(t0);
    sensor_.paired_local_pv = SensorData::LocalPv{in.position, Eigen::Vector3d::Zero(),
        now_, Time(now_).toNSec(), sensor_.local_pv_generation};
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedEffectiveTime);
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    EXPECT_EQ(state(), state_type::Custom1);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0);
    ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
    sensor_.paired_local_pv.reset();
    at(t0 + 3600);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0);
    in.receipt_time = Time(now_);
    in.header_stamp = Time(now_ + 3.5);
    sensor_.paired_local_pv = SensorData::LocalPv{in.position, Eigen::Vector3d::Zero(),
        now_, Time(now_).toNSec(), sensor_.local_pv_generation};
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);
    at(in.header_stamp.toSec());
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.3);
}

TEST_F(SmcCustom1RuntimeTest, LegacyValidatesOnlyEffectiveAxesInTheirWireFrameAndUnits) {
    start(TrackingBackend::PX4_LOCAL);
    auto cfg = config_;
    WorldBoundary wb;
    wb.control_bounds = WorldControlBounds{10, 12, -2, 2, 0, 3};
    wb.control_velocity_bounds = WorldVelocityBounds{-0.2, 0.2, -2, 2, -1, 1};
    cfg.safety.world_boundary = wb;
    cfg.local_type_mask = kIgnorePxBit | kIgnorePyBit | kIgnorePzBit |
                          kIgnoreAfxBit | kIgnoreAfyBit | kIgnoreAfzBit | kIgnoreYawBit | kIgnoreYawRateBit;
    controller_->setConfig(cfg);
    sensor_.local_x = 11;
    PositionTargetIngress in;
    in.receipt_time = Time(now_);
    in.position.setConstant(std::numeric_limits<double>::quiet_NaN());
    in.velocity.x() = 0.1;
    in.acceleration.setConstant(std::numeric_limits<double>::quiet_NaN());
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    in.velocity.x() = 1.0;
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedOutOfBounds);
    in.coordinate_frame = 8;
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedOutOfBounds);
    sensor_.local_qw = sensor_.local_qz = std::sqrt(0.5);  // body x points along world y
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    in.coordinate_frame = 7;
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedOutOfBounds);
    in.coordinate_frame = 42;
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedCoordinateFrame);
    ASSERT_TRUE(controller_->mpcTrajectoryBuffer().hasPending());
    EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().coordinate_frame, 8U);
    in.coordinate_frame = 1;
    in.position = Eigen::Vector3d(11, 0, 1);
    in.velocity.setZero();
    in.acceleration = Eigen::Vector3d(150, 0, 0);
    in.type_mask = kDefaultPvaLocalTypeMask | kForceBit;
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    in.type_mask &= static_cast<uint16_t>(~kForceBit);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kRejectedOutOfBounds);
}

TEST_F(SmcCustom1RuntimeTest, W1_1_PairedLocalPvRejectsRepeatedLateAndPostInvalidationPairs) {
    SensorData sd;
    sd.fcu_connected = true;
    ControllerDriver driver(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PVA_SMC;
    driver.controller().setConfig(cfg);
    driver.start(Time(100.0));

    ASSERT_EQ(ingestLocalPoseSample(sd, 100, 0, 100.0, 1.0, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedFresh);
    driver.ingestPairedLocalPv(Eigen::Vector3d(1.0, 0.0, 1.0), Eigen::Vector3d(0.1, 0.0, 0.0),
                               100.0, 100000000000ULL);
    ASSERT_TRUE(sd.paired_local_pv.has_value());
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->position.x(), 1.0);

    // Duplicate stamp rejected (never refreshes rx_s or overwrites state).
    driver.ingestPairedLocalPv(Eigen::Vector3d(9.0, 0.0, 1.0), Eigen::Vector3d(0.2, 0.0, 0.0),
                               100.2, 100000000000ULL);
    ASSERT_TRUE(sd.paired_local_pv.has_value());
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->position.x(), 1.0);
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->rx_s, 100.0);

    // Out-of-order earlier stamp rejected.
    driver.ingestPairedLocalPv(Eigen::Vector3d(8.0, 0.0, 1.0), Eigen::Vector3d(0.2, 0.0, 0.0),
                               100.25, 99990000000ULL);
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->position.x(), 1.0);

    // FCU disconnect invalidates and blocks pairs until BOTH reconnect and a fresh valid local_pose.
    sd.fcu_connected = false;
    driver.invalidatePairedLocalPv(true);
    EXPECT_FALSE(sd.paired_local_pv.has_value());
    driver.ingestPairedLocalPv(Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d::Zero(), 100.3,
                               100300000000ULL);
    EXPECT_FALSE(sd.paired_local_pv.has_value());

    // Reconnect alone (before a new valid local_pose arrives) still rejects pre-disconnect buffered pair.
    sd.fcu_connected = true;
    sd.fcu_disconnected_for_pv = false;
    driver.ingestPairedLocalPv(Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d::Zero(), 100.35,
                               100050000000ULL);
    EXPECT_FALSE(sd.paired_local_pv.has_value());

    // After fresh post-reconnect local_pose at t=100.40s, pre-reconnect stamp is rejected, new stamp accepted.
    ASSERT_EQ(ingestLocalPoseSample(sd, 100, 400000000U, 100.40, 2.0, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedFresh);
    driver.ingestPairedLocalPv(Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d::Zero(), 100.41,
                               100050000000ULL);
    EXPECT_FALSE(sd.paired_local_pv.has_value());
    driver.ingestPairedLocalPv(Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d(0.3, 0.0, 0.0),
                               100.41, 100400000000ULL);
    ASSERT_TRUE(sd.paired_local_pv.has_value());
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->position.x(), 2.0);

    driver.ingestNativeLocalVelocity(Eigen::Vector3d(0.3, 0, 0), 100400000000ULL, 100.40);
    driver.ingestNativeLocalVelocity(Eigen::Vector3d::Zero(), 49960000000ULL, 100.46);
    driver.ingestNativeLocalVelocity(Eigen::Vector3d::Zero(), 49980000000ULL, 100.48);
    driver.ingestNativeLocalVelocity(Eigen::Vector3d::Zero(), 50000000000ULL, 100.50);
    // Confirm the source clock restarted before retiring the old stamp watermark.
    ASSERT_EQ(ingestLocalPoseSample(sd, 49, 960000000U, 100.46, 2.1, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(ingestLocalPoseSample(sd, 49, 980000000U, 100.48, 2.1, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(ingestLocalPoseSample(sd, 50, 0U, 100.50, 2.1, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedClockReset);
    EXPECT_FALSE(sd.paired_local_pv.has_value());
    driver.ingestPairedLocalPv(Eigen::Vector3d(9.0, 0.0, 1.0), Eigen::Vector3d::Zero(), 100.51,
                               100450000000ULL);
    EXPECT_FALSE(sd.paired_local_pv.has_value());
    driver.ingestPairedLocalPv(Eigen::Vector3d(2.1, 0.0, 1.0), Eigen::Vector3d::Zero(), 100.52,
                               50000000000ULL);
    ASSERT_TRUE(sd.paired_local_pv.has_value());
    EXPECT_DOUBLE_EQ(sd.paired_local_pv->position.x(), 2.1);
    driver.stop();
}

TEST_F(SmcCustom1RuntimeTest, W1_5_W1_6_SmoothC1GraceBrakingAndUnarmedFrozenHoverTimeout) {
    // Part 1 (W1-6): Unarmed paired PVA freezes hover at entry (ignores drift) and times out to Hover.
    start(TrackingBackend::PVA_PD, Px4LocalLiftMode::ZeroOrderHold);
    enterCustom1();
    const double t_enter = controller_->getCurrentTime();
    const double frozen_x = controller_->getSetpoint().x;
    controller_->mpcTrajectoryBuffer() = MpcTrajectoryBuffer{};  // Withdraw the staged reference.
    sensor_.local_x += 0.45;  // Drift while waiting unarmed.
    at(t_enter + 0.05);
    const auto waiting_cmd = publishedCommand(*controller_);
    ASSERT_TRUE(waiting_cmd.position);
    EXPECT_EQ(waiting_cmd.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
    EXPECT_NEAR(waiting_cmd.position_cmd.x, frozen_x, 1e-12);
    EXPECT_GT(std::abs(waiting_cmd.position_cmd.x - sensor_.local_x), 0.3);

    double t = t_enter + 0.05;
    for (int step = 0; step < 1000 && state() == state_type::Custom1; ++step) {
        const auto due = controller_->nextWake();
        ASSERT_TRUE(due);
        t = *due;
        at(t);
    }
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_GE(t - t_enter, 5.95);
    EXPECT_LE(t - t_enter, 6.2);

    // Part 2 (W1-5 & W1-2): Smooth C^1 grace braking has continuous entry/exit acceleration and
    // clamps/holds hover if grace projection would leave control_bounds.
    sensor_ = SensorData{};
    SetUp();
    now_ = 200.0;
    start(TrackingBackend::PVA_PD, Px4LocalLiftMode::ZeroOrderHold);
    ControllerConfig cfg = controller_->getConfig();
    cfg.pd.kp = Eigen::Vector3d::Zero();
    cfg.pd.kd = Eigen::Vector3d::Zero();
    WorldBoundary wb;
    wb.control_bounds = WorldControlBounds{-5.0, 5.0, -5.0, 5.0, -0.5, 4.0};
    cfg.safety.world_boundary = wb;
    controller_->setConfig(cfg);
    config_ = controller_->getConfig();
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(1.0, 0.0, 0.0),
          Eigen::Vector3d(0.6, 0.0, 0.0));
    at(t0 + 0.05);
    ASSERT_TRUE(publishedCommand(*controller_).position);

    // Entry of grace window (u -> 0+): acceleration stays continuous with stage-end a1 = 0.6.
    sensor_.paired_local_pv->rx_s = t0 + 0.1001;
    at(t0 + 0.1001);
    const auto grace_entry = publishedCommand(*controller_);
    ASSERT_TRUE(grace_entry.position);
    EXPECT_NEAR(grace_entry.position_cmd.ax, 0.6, 0.03);

    // End of grace window (u -> G-): BOTH velocity and acceleration smoothly approach 0.
    sensor_.paired_local_pv->rx_s = t0 + 0.2999;
    at(t0 + 0.2999);
    const auto grace_exit = publishedCommand(*controller_);
    ASSERT_TRUE(grace_exit.position);
    EXPECT_NEAR(grace_exit.position_cmd.vx, 0.0, 0.01);
    EXPECT_NEAR(grace_exit.position_cmd.ax, 0.0, 0.03);

    // W1-2 runtime envelope: if grace projection would step past control_bounds (x_max = 5.0),
    // fallback holds zero-velocity hover instead of emitting out-of-bounds setpoint.
    sensor_.local_x = 4.92;
    sensor_.vrpn_x = 4.92;
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(4.92, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0 + 0.31, Time(t0 + 0.31).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(t0 + 0.31), Time(t0 + 0.31), Eigen::Vector3d(4.85, 0.0, 1.0),
          Eigen::Vector3d(1.4, 0.0, 0.0), Eigen::Vector3d::Zero());
    at(t0 + 0.35);
    ASSERT_EQ(publishedCommand(*controller_).position_cmd.type_mask, kDefaultPvaLocalTypeMask);
    sensor_.paired_local_pv->rx_s = t0 + 0.50;
    at(t0 + 0.50);
    const auto fenced = publishedCommand(*controller_);
    ASSERT_TRUE(fenced.position);
    EXPECT_EQ(fenced.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
    EXPECT_LE(fenced.position_cmd.x, 5.0);
    EXPECT_DOUBLE_EQ(fenced.position_cmd.vx, 0.0);
}

TEST(YawReferenceSmootherTest, MathUtilsNormalizationObservabilityAndExactProfileInvariants) {
    // Constant-work O(1) wrapPi / normalizeAngle on huge finite, nonfinite, and (-pi, pi] endpoints.
    EXPECT_DOUBLE_EQ(wrapPi(M_PI), M_PI);
    EXPECT_DOUBLE_EQ(wrapPi(-M_PI), M_PI);
    EXPECT_DOUBLE_EQ(wrapPi(std::numeric_limits<double>::quiet_NaN()), 0.0);
    EXPECT_DOUBLE_EQ(wrapPi(std::numeric_limits<double>::infinity()), 0.0);
    const double huge = wrapPi(1.0e18);
    EXPECT_TRUE(std::isfinite(huge));
    EXPECT_GT(huge, -M_PI);
    EXPECT_LE(huge, M_PI);

    // Non-unit 1.04x scaled 90 deg quaternion normalizes to exact 90.0 deg (not 94.31 deg).
    const Eigen::Quaterniond q90 = yawToQuaternion(M_PI_2);
    double extracted = 0.0;
    ASSERT_TRUE(tryQuaternionToYaw(1.04 * q90.x(), 1.04 * q90.y(), 1.04 * q90.z(), 1.04 * q90.w(),
                                   extracted));
    EXPECT_NEAR(extracted, M_PI_2, 1e-12);
    EXPECT_NEAR(quaternionToYaw(1.04 * q90.x(), 1.04 * q90.y(), 1.04 * q90.z(), 1.04 * q90.w()),
                M_PI_2, 1e-12);

    // Pitch +/-90 deg makes body-X horizontal projection collapse -> unobservable yaw rejected.
    const Eigen::Quaterniond q_pitch90(Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitY()));
    EXPECT_FALSE(tryQuaternionToYaw(q_pitch90.x(), q_pitch90.y(), q_pitch90.z(), q_pitch90.w(),
                                    extracted));
    EXPECT_FALSE(tryQuaternionToYaw(0.0, 0.0, 0.0, 0.0, extracted));

    ControllerConfig::YawSmootherParams cfg;
    cfg.max_rate_rad_s = 0.6;
    cfg.max_accel_rad_s2 = 1.0;
    cfg.max_step_dt_s = 0.5;
    const double expected_pi_duration = M_PI / cfg.max_rate_rad_s + cfg.max_rate_rad_s / cfg.max_accel_rad_s2;

    // 1. Rest-to-pi exact duration at 30 Hz and irregular jittered dt (13, 43, 27, 89 ms).
    for (const bool irregular : {false, true}) {
        YawReferenceSmoother sm;
        ASSERT_TRUE(sm.seed(0.0, 10.0));
        ASSERT_TRUE(sm.setFreshTarget(M_PI, 10.0, cfg));
        EXPECT_NEAR(sm.liftedGoal(), M_PI, 1e-12);  // v==0 antipodal tie-break -> +pi CCW
        // dt == 0 produces strictly zero advancement.
        ASSERT_TRUE(sm.advance(10.0, cfg));
        EXPECT_DOUBLE_EQ(sm.unwrappedAngle(), 0.0);
        EXPECT_DOUBLE_EQ(sm.rate(), 0.0);

        const std::array<double, 4> dts = {0.013, 0.043, 0.027, 0.089};
        double t = 10.0;
        double prev_x = sm.unwrappedAngle();
        double prev_v = sm.rate();
        size_t idx = 0;
        while (t - 10.0 < expected_pi_duration + 0.2) {
            const double dt = irregular ? dts[idx++ % dts.size()] : (1.0 / 30.0);
            t += dt;
            ASSERT_TRUE(sm.advance(t, cfg));
            EXPECT_LE(std::abs(sm.rate()), cfg.max_rate_rad_s + 1e-12);
            EXPECT_LE(std::abs(sm.rate() - prev_v), cfg.max_accel_rad_s2 * dt + 1e-11);
            EXPECT_LE(std::abs(sm.unwrappedAngle() - prev_x), cfg.max_rate_rad_s * dt + 1e-11);
            prev_x = sm.unwrappedAngle();
            prev_v = sm.rate();
        }
        EXPECT_NEAR(sm.unwrappedAngle(), M_PI, 1e-12);
        EXPECT_NEAR(sm.rate(), 0.0, 1e-12);
    }

    // 2. Antipodal tie-break preserves established turn sign (CW when v < 0).
    {
        YawReferenceSmoother sm;
        ASSERT_TRUE(sm.seed(0.0, 1.0));
        ASSERT_TRUE(sm.setFreshTarget(-1.0, 1.0, cfg));
        ASSERT_TRUE(sm.advance(1.2, cfg));
        ASSERT_LT(sm.rate(), -0.1);
        const double x_mid = sm.unwrappedAngle();
        ASSERT_TRUE(sm.setFreshTarget(wrapPi(x_mid + M_PI), 1.2, cfg));
        EXPECT_NEAR(sm.liftedGoal() - x_mid, -M_PI, 1e-9);
    }

    // 3. Goal inside stopping distance (v = +0.6, g = +0.005) brakes to s = 0.18 then returns to 0.005.
    {
        YawReferenceSmoother sm;
        ASSERT_TRUE(sm.seed(-0.5, 0.0));
        ASSERT_TRUE(sm.setFreshTarget(1.5, 0.0, cfg));
        // Reach steady v = +0.6 at x = 0.0 (accel 0.6 s in two <=0.5 s steps -> x = -0.32, coast 0.32/0.6 = 0.53333 s).
        ASSERT_TRUE(sm.advance(0.3, cfg));
        ASSERT_TRUE(sm.advance(0.6, cfg));
        EXPECT_NEAR(sm.rate(), 0.6, 1e-12);
        const double t_zero = 0.6 + (0.0 - sm.unwrappedAngle()) / 0.6;
        ASSERT_TRUE(sm.advance(0.9, cfg));
        ASSERT_TRUE(sm.advance(t_zero, cfg));
        ASSERT_NEAR(sm.unwrappedAngle(), 0.0, 1e-12);
        ASSERT_NEAR(sm.rate(), 0.6, 1e-12);

        ASSERT_TRUE(sm.setFreshTarget(0.005, t_zero, cfg));
        double max_x = sm.unwrappedAngle();
        double t = t_zero;
        for (int i = 0; i < 150; ++i) {
            const double dt = 0.02;
            const double prev_v = sm.rate();
            t += dt;
            ASSERT_TRUE(sm.advance(t, cfg));
            EXPECT_LE(std::abs(sm.rate()), cfg.max_rate_rad_s + 1e-12);
            EXPECT_LE(std::abs(sm.rate() - prev_v), cfg.max_accel_rad_s2 * dt + 1e-11);
            max_x = std::max(max_x, sm.unwrappedAngle());
        }
        EXPECT_NEAR(max_x, 0.18, 1e-4);
        EXPECT_NEAR(sm.unwrappedAngle(), 0.005, 1e-12);
        EXPECT_NEAR(sm.rate(), 0.0, 1e-12);
    }

    // 4. Opposite initial velocity (v = -0.6, g = +0.1) reverses smoothly and settles at +0.1.
    {
        YawReferenceSmoother sm;
        ASSERT_TRUE(sm.seed(0.5, 0.0));
        ASSERT_TRUE(sm.setFreshTarget(-1.5, 0.0, cfg));
        ASSERT_TRUE(sm.advance(0.3, cfg));
        ASSERT_TRUE(sm.advance(0.6, cfg));
        const double t_zero = 0.6 + (sm.unwrappedAngle() - 0.0) / 0.6;
        ASSERT_TRUE(sm.advance(0.9, cfg));
        ASSERT_TRUE(sm.advance(t_zero, cfg));
        ASSERT_NEAR(sm.rate(), -0.6, 1e-12);
        ASSERT_TRUE(sm.setFreshTarget(0.1, t_zero, cfg));
        double t = t_zero;
        for (int i = 0; i < 150; ++i) {
            const double dt = 0.02;
            const double prev_v = sm.rate();
            t += dt;
            ASSERT_TRUE(sm.advance(t, cfg));
            EXPECT_LE(std::abs(sm.rate() - prev_v), cfg.max_accel_rad_s2 * dt + 1e-11);
        }
        EXPECT_NEAR(sm.unwrappedAngle(), 0.1, 1e-12);
        EXPECT_NEAR(sm.rate(), 0.0, 1e-12);
    }

    // 5. Continuous winding across +/-pi wire wrap and explicit braking g = s.
    {
        YawReferenceSmoother sm;
        ASSERT_TRUE(sm.seed(2.9, 0.0));
        ASSERT_TRUE(sm.setFreshTarget(3.05, 0.0, cfg));
        ASSERT_TRUE(sm.updateContinuousTarget(-3.08, 0.05, cfg));  // +0.153 rad past +pi
        EXPECT_GT(sm.liftedGoal(), M_PI);
        ASSERT_TRUE(sm.advance(0.25, cfg));
        const double x_before_brake = sm.unwrappedAngle();
        const double v_before_brake = sm.rate();
        ASSERT_GT(v_before_brake, 0.0);
        const double expected_stop =
            x_before_brake + v_before_brake * std::abs(v_before_brake) / (2.0 * cfg.max_accel_rad_s2);
        ASSERT_TRUE(sm.setBrakeToStop(0.25, cfg));
        EXPECT_NEAR(sm.liftedGoal(), expected_stop, 1e-12);
        ASSERT_TRUE(sm.advance(0.25 + 0.5, cfg));
        EXPECT_NEAR(sm.unwrappedAngle(), expected_stop, 1e-12);
        EXPECT_NEAR(sm.rate(), 0.0, 1e-12);

        // Stale gap (> max_step_dt_s) and backward timestamp both rejected (no catch-up burst).
        EXPECT_FALSE(sm.advance(0.75 + 0.6, cfg));
        EXPECT_FALSE(sm.advance(0.5, cfg));
    }
}

TEST(YawReferenceSmootherTest, ConfigValidationAcceptsValidAndRejectsInvalidYawSmootherParams) {
    auto readFromMap = [](const std::map<std::string, ControllerParameterValue>& kv) {
        std::map<std::string, ControllerParameterValue> merged = kv;
        if (merged.find("world_boundary_json") == merged.end()) {
            merged["world_boundary_json"] = std::string("null");
        }
        ControllerParameters params([&](const std::string& key, ControllerParameterValue& out) {
            const auto it = merged.find(key);
            if (it == merged.end()) return false;
            out = it->second;
            return true;
        });
        return readControllerConfig(params);
    };

    const ControllerConfig defaults = readFromMap({});
    EXPECT_DOUBLE_EQ(defaults.yaw_smoother.max_rate_rad_s, 0.6);
    EXPECT_DOUBLE_EQ(defaults.yaw_smoother.max_accel_rad_s2, 1.0);
    EXPECT_DOUBLE_EQ(defaults.yaw_smoother.hover_target_yaw_rad, 0.0);
    EXPECT_FALSE(defaults.yaw_smoother.publish_yaw_rate);
    EXPECT_DOUBLE_EQ(defaults.yaw_smoother.max_step_dt_s, 0.5);

    const ControllerConfig custom = readFromMap({
        {"yaw_smoother/max_rate_rad_s", 0.45},
        {"yaw_smoother/max_accel_rad_s2", 0.8},
        {"yaw_smoother/hover_target_yaw_rad", 0.5},
        {"yaw_smoother/publish_yaw_rate", true},
        {"yaw_smoother/max_step_dt_s", 0.25},
    });
    EXPECT_DOUBLE_EQ(custom.yaw_smoother.max_rate_rad_s, 0.45);
    EXPECT_DOUBLE_EQ(custom.yaw_smoother.max_accel_rad_s2, 0.8);
    EXPECT_DOUBLE_EQ(custom.yaw_smoother.hover_target_yaw_rad, 0.5);
    EXPECT_TRUE(custom.yaw_smoother.publish_yaw_rate);
    EXPECT_DOUBLE_EQ(custom.yaw_smoother.max_step_dt_s, 0.25);

    EXPECT_THROW(readFromMap({{"yaw_smoother/max_rate_rad_s", 0.0}}), std::invalid_argument);
    EXPECT_THROW(readFromMap({{"yaw_smoother/max_accel_rad_s2", -0.5}}), std::invalid_argument);
    EXPECT_THROW(readFromMap({{"yaw_smoother/max_step_dt_s", 0.0}}), std::invalid_argument);
    EXPECT_THROW(
        readFromMap({{"yaw_smoother/hover_target_yaw_rad", std::numeric_limits<double>::quiet_NaN()}}),
        std::invalid_argument);
}

TEST_F(SmcCustom1RuntimeTest, YawSmoothHandoffDropoutRecoveryAndInhibitedStateInvariants) {
    start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
    ControllerConfig cfg = controller_->getConfig();
    cfg.enable_yaw_control = true;
    cfg.yaw_smoother.max_rate_rad_s = 0.6;
    cfg.yaw_smoother.max_accel_rad_s2 = 1.0;
    cfg.yaw_smoother.hover_target_yaw_rad = 0.0;
    cfg.yaw_smoother.publish_yaw_rate = false;
    controller_->setConfig(cfg);
    config_ = controller_->getConfig();

    // Start aircraft heading at +2.8 rad (~160 deg) during Takeoff -> Hover.
    const Eigen::Quaterniond q_init = yawToQuaternion(2.8);
    sensor_.local_qx = sensor_.vrpn_qx = q_init.x();
    sensor_.local_qy = sensor_.vrpn_qy = q_init.y();
    sensor_.local_qz = sensor_.vrpn_qz = q_init.z();
    sensor_.local_qw = sensor_.vrpn_qw = q_init.w();

    // Reach Hover via full takeoff sequence and confirm Takeoff masked both yaw bits.
    request(event_type::TAKEOFF_REQUESTED);
    ASSERT_EQ(state(), state_type::TakeoffInit);
    EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawRateBit, 0U);
    EXPECT_FALSE(controller_->yawSmoother().active());

    request(event_type::ALTCTL_READY);
    ASSERT_EQ(state(), state_type::TakeoffOffboardRequest);
    request(event_type::OFFBOARD_READY);
    ASSERT_EQ(state(), state_type::TakeoffArmRequest);
    sensor_.fcu_armed = true;
    request(event_type::ARM_READY);
    ASSERT_EQ(state(), state_type::TakeoffAscending);
    request(event_type::ALTITUDE_REACHED);
    ASSERT_EQ(state(), state_type::Hover);

    // On Hover entry: coordinate_frame==1, angle unmasked, yaw_rate masked, seeded at +2.8 rad.
    EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
    EXPECT_EQ(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawRateBit, 0U);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().yaw_rate, 0.0);
    EXPECT_NEAR(quaternionToYaw(controller_->getSetpoint().qx, controller_->getSetpoint().qy,
                                controller_->getSetpoint().qz, controller_->getSetpoint().qw),
                2.8, 1e-12);

    // Advance Hover for ~1.2 s so smoother is mid-turn (negative rate moving toward 0.0).
    double t = controller_->getCurrentTime();
    double prev_pub_t = t;
    double prev_yaw = 2.8;
    for (int i = 0; i < 36; ++i) {
        t += 1.0 / 30.0;
        at(t);
        const auto cmd = publishedCommand(*controller_);
        if (cmd.position) {
            const double y = quaternionToYaw(cmd.position_cmd.qx, cmd.position_cmd.qy,
                                             cmd.position_cmd.qz, cmd.position_cmd.qw);
            const double dt_pub = t - prev_pub_t;
            EXPECT_EQ(cmd.position_cmd.coordinate_frame, 1U);
            EXPECT_EQ(cmd.position_cmd.type_mask & kIgnoreYawBit, 0U);
            EXPECT_NE(cmd.position_cmd.type_mask & kIgnoreYawRateBit, 0U);
            EXPECT_LE(std::abs(wrapPi(y - prev_yaw)), 0.6 * dt_pub + 1e-4);
            prev_yaw = y;
            prev_pub_t = t;
        }
    }
    const double mid_turn_x = controller_->yawSmoother().unwrappedAngle();
    const double mid_turn_v = controller_->yawSmoother().rate();
    const double mid_turn_t = controller_->yawSmoother().lastTime();
    ASSERT_LT(mid_turn_x, 2.5);
    ASSERT_GT(mid_turn_x, 1.5);
    ASSERT_NEAR(mid_turn_v, -0.6, 1e-6);

    // The first stage is effective just after Track and before the following yaw target.
    stagePairedStart(t, 0.04);
    // Mid-turn Hover -> Custom1 enters immediately with valid paired feedback and a staged reference.
    t += 1.0 / 30.0;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t));
    at(t);
    ASSERT_EQ(state(), state_type::Custom1);
    const double x_on_enter = controller_->yawSmoother().unwrappedAngle();
    const double v_on_enter = controller_->yawSmoother().rate();
    // Single advance from mid_turn_t to t only (no double-advance at same timestamp).
    EXPECT_NEAR(x_on_enter - mid_turn_x, -0.6 * (t - mid_turn_t), 1e-6);
    EXPECT_NEAR(v_on_enter, -0.6, 1e-6);
    EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
    EXPECT_EQ(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);

    // Paired PVA nominal tracking with target yaw = -0.5 rad and publish_yaw_rate = true.
    cfg = controller_->getConfig();
    cfg.yaw_smoother.publish_yaw_rate = true;
    controller_->setConfig(cfg);
    t += 0.01;
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t, Time(t).toNSec(),
                                                  sensor_.local_pv_generation};
    PositionTargetIngress ref;
    ref.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    ref.yaw = -0.5;
    ref.type_mask = kIgnoreYawRateBit;
    ref.coordinate_frame = 1;
    ref.header_stamp = Time(t);
    ref.receipt_time = Time(t);
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, ref), PlannerSetpointResult::kCached);
    at(t);
    const auto track_cmd = publishedCommand(*controller_);
    ASSERT_TRUE(track_cmd.position);
    EXPECT_EQ(track_cmd.position_cmd.coordinate_frame, 1U);
    EXPECT_EQ(track_cmd.position_cmd.type_mask & kIgnoreYawBit, 0U);
    EXPECT_EQ(track_cmd.position_cmd.type_mask & kIgnoreYawRateBit, 0U);
    EXPECT_NEAR(track_cmd.position_cmd.yaw_rate, controller_->yawSmoother().rate(), 1e-12);
    EXPECT_NEAR(controller_->yawSmoother().unwrappedAngle(), x_on_enter - 0.6 * 0.01, 1e-5);

    // Expire beyond 3x planning_period (0.30 s) -> dropout engages smooth braking g = s!
    t += 0.35;
    sensor_.paired_local_pv->rx_s = t;
    at(t);
    const double brake_goal = controller_->yawSmoother().liftedGoal();
    const double rate_at_dropout = controller_->yawSmoother().rate();
    ASSERT_LT(rate_at_dropout, -0.1);
    for (int i = 0; i < 40; ++i) {
        t += 0.01;
        sensor_.paired_local_pv->rx_s = t;
        at(t);
    }
    EXPECT_NEAR(controller_->yawSmoother().liftedGoal(), brake_goal, 1e-12);
    EXPECT_GT(controller_->yawSmoother().rate(), rate_at_dropout);  // Braked toward 0.

    // Recover before max_paired_pva_dropout_s (0.50 s) -> smoothly retargets from retained state.
    ref.header_stamp = Time(t);
    ref.receipt_time = Time(t);
    ref.yaw = 0.25;
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, ref), PlannerSetpointResult::kCached);
    t += 0.01;
    sensor_.paired_local_pv->rx_s = t;
    at(t);
    EXPECT_NEAR(wrapPi(controller_->yawSmoother().liftedGoal()), 0.25, 1e-12);

    // Operator Hover keeps (x, v) continuous and retargets toward hover_target_yaw_rad (0.0).
    const double x_before_hover = controller_->yawSmoother().unwrappedAngle();
    t += 0.01;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t));
    at(t);
    ASSERT_EQ(state(), state_type::Hover);
    EXPECT_NEAR(wrapPi(controller_->yawSmoother().liftedGoal()), 0.0, 1e-12);
    EXPECT_LE(std::abs(controller_->yawSmoother().unwrappedAngle() - x_before_hover), 0.6 * 0.01 + 1e-4);

    // C2 discontinuity: local clock reset re-seeds smoothly from current trusted heading (v = 0).
    sensor_.local_clock_reset_count += 1;
    t += 0.05;
    at(t);
    EXPECT_NEAR(controller_->yawSmoother().unwrappedAngle(), 2.8, 1e-9);
    EXPECT_DOUBLE_EQ(controller_->yawSmoother().rate(), 0.0);

    // Unobservable pitch 90 deg in Hover -> masks BOTH yaw bits (never fabricates yaw = 0).
    const Eigen::Quaterniond q_pitch90(Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitY()));
    sensor_.local_qx = q_pitch90.x();
    sensor_.local_qy = q_pitch90.y();
    sensor_.local_qz = q_pitch90.z();
    sensor_.local_qw = q_pitch90.w();
    t += 0.05;
    at(t);
    EXPECT_FALSE(controller_->yawSmoother().active());
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawRateBit, 0U);

    // Restore valid heading then Land -> Landing masks BOTH yaw bits and resets smoother.
    sensor_.local_qx = q_init.x();
    sensor_.local_qy = q_init.y();
    sensor_.local_qz = q_init.z();
    sensor_.local_qw = q_init.w();
    t += 0.05;
    at(t);
    EXPECT_TRUE(controller_->yawSmoother().active());
    t += 0.05;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Land, t));
    at(t);
    ASSERT_EQ(state(), state_type::Landing);
    EXPECT_FALSE(controller_->yawSmoother().active());
    EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawRateBit, 0U);
    EXPECT_DOUBLE_EQ(controller_->getSetpoint().yaw_rate, 0.0);
}

TEST_F(SmcCustom1RuntimeTest, AstraFixesL82FrozenHoverAnchorAndC3FrameYawOwnership) {
    // 1. Astra L82: repeated OOB packets in armed PVA_PD keep ONE frozen XYZ anchor (never reseed).
    start(TrackingBackend::PVA_PD, Px4LocalLiftMode::ZeroOrderHold);
    ControllerConfig cfg = controller_->getConfig();
    cfg.pd.kp = Eigen::Vector3d::Zero();
    cfg.pd.kd = Eigen::Vector3d::Zero();
    WorldBoundary wb;
    wb.control_bounds = WorldControlBounds{-5.0, 5.0, -5.0, 5.0, -0.5, 4.0};
    cfg.safety.world_boundary = wb;
    controller_->setConfig(cfg);
    enterCustom1();
    const double t0 = controller_->getCurrentTime();
    sensor_.local_x = sensor_.vrpn_x = 4.80;
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(4.80, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
                                                  sensor_.local_pv_generation};
    cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Zero());
    at(t0 + 0.02);
    ASSERT_EQ(publishedCommand(*controller_).position_cmd.type_mask, kDefaultPvaLocalTypeMask);

    // Inject an OOB-lifting active segment directly (velocity drives lifted x past 5.0).
    MpcTrajectoryState oob_seg;
    oob_seg.is_valid = true;
    oob_seg.coordinate_frame = 1;
    oob_seg.planning_time = Time(t0 + 0.02);
    oob_seg.position_k = Eigen::Vector3d(4.95, 0.0, 1.0);
    oob_seg.velocity_k = Eigen::Vector3d(2.0, 0.0, 0.0);
    controller_->mpcTrajectoryBuffer() = MpcTrajectoryBuffer{};
    controller_->mpcTrajectoryBuffer().cachePending(oob_seg);

    sensor_.local_x = sensor_.vrpn_x = 4.82;
    sensor_.paired_local_pv->rx_s = t0 + 0.06;
    at(t0 + 0.06);
    const auto hold1 = publishedCommand(*controller_);
    ASSERT_TRUE(hold1.position);
    EXPECT_EQ(hold1.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
    EXPECT_NEAR(hold1.position_cmd.x, 4.82, 1e-12);

    // Vehicle drifts to 4.94 and 4.99 across repeated OOB packets: frozen anchor MUST stay 4.82!
    sensor_.local_x = sensor_.vrpn_x = 4.94;
    sensor_.paired_local_pv->rx_s = t0 + 0.08;
    at(t0 + 0.08);
    const auto hold2 = publishedCommand(*controller_);
    ASSERT_TRUE(hold2.position);
    EXPECT_NEAR(hold2.position_cmd.x, 4.82, 1e-12);

    sensor_.local_x = sensor_.vrpn_x = 4.99;
    sensor_.paired_local_pv->rx_s = t0 + 0.10;
    at(t0 + 0.10);
    const auto hold3 = publishedCommand(*controller_);
    ASSERT_TRUE(hold3.position);
    EXPECT_NEAR(hold3.position_cmd.x, 4.82, 1e-12);

    // 2. C3: PVA_SMC rejects non-world frame (frame 8) at ingress without stamping frame 1.
    PositionTargetIngress body_ref;
    body_ref.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    body_ref.coordinate_frame = 8;
    body_ref.header_stamp = Time(t0 + 0.12);
    body_ref.receipt_time = Time(t0 + 0.12);
    EXPECT_EQ(ingestPlannerSetpoint(*controller_, body_ref),
              PlannerSetpointResult::kRejectedSmcFrame);

    // 3. C3: PX4_LOCAL preserves body frame 8 and rate-only yaw mask; Hover resets frame to 1.
    sensor_ = SensorData{};
    SetUp();
    now_ = 300.0;
    start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
    cfg = controller_->getConfig();
    cfg.enable_yaw_control = true;
    controller_->setConfig(cfg);
    enterHover();
    const double t1 = controller_->getCurrentTime();

    // Rate-only world target (IGNORE_YAW set, IGNORE_YAW_RATE clear): must NOT become yaw=0!
    PositionTargetIngress rate_only;
    rate_only.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    rate_only.coordinate_frame = 1;
    rate_only.type_mask = kIgnoreYawBit;
    rate_only.yaw_rate = 0.42;
    rate_only.receipt_time = Time(t1 + 0.01);
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, rate_only), PlannerSetpointResult::kCached);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t1 + 0.02));
    at(t1 + 0.02);
    ASSERT_EQ(state(), state_type::Custom1);
    at(t1 + 0.06);
    const auto rate_cmd = publishedCommand(*controller_);
    ASSERT_TRUE(rate_cmd.position);
    EXPECT_NE(rate_cmd.position_cmd.type_mask & kIgnoreYawBit, 0U);
    EXPECT_EQ(rate_cmd.position_cmd.type_mask & kIgnoreYawRateBit, 0U);
    EXPECT_DOUBLE_EQ(rate_cmd.position_cmd.yaw_rate, 0.42);
    EXPECT_FALSE(controller_->yawSmoother().active());

    // Body-frame target (frame 8) passes through frame 8 untouched; returning to Hover restores frame 1!
    PositionTargetIngress body_local = rate_only;
    body_local.coordinate_frame = 8;
    body_local.receipt_time = Time(t1 + 0.09);
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, body_local), PlannerSetpointResult::kCached);
    at(t1 + 0.10);
    const auto body_cmd = publishedCommand(*controller_);
    ASSERT_TRUE(body_cmd.position);
    EXPECT_EQ(body_cmd.position_cmd.coordinate_frame, 8U);

    ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t1 + 0.15));
    at(t1 + 0.15);
    ASSERT_EQ(state(), state_type::Hover);
    EXPECT_EQ(controller_->getSetpoint().coordinate_frame, 1U);
    EXPECT_EQ(controller_->getSetpoint().type_mask & kIgnoreYawBit, 0U);
    EXPECT_NE(controller_->getSetpoint().type_mask & kIgnoreYawRateBit, 0U);
}

TEST_F(SmcCustom1RuntimeTest, RegA_DelayedFirstSetpointAfterCustom1EntersAndTracksSmoothly) {
    // Regression test for Reg-A (C-01/C-02 removal): /command=custom1 arrives 160 ms or 500 ms
    // BEFORE the planner emits its first /alg/setpoint_raw/local (buffer is completely empty).
    // HoverState MUST NOT reject Track; Custom1State must hold safe frozen hover during the wait
    // and track smoothly once the first aligned PVA arrives (including physical steady-clock promotion).
    const auto refreshPairOnly = [&](double t, double mono = 0.0) {
        const Eigen::Vector3d pos(sensor_.local_x, sensor_.local_y, sensor_.local_z);
        sensor_.paired_local_pv = SensorData::LocalPv{pos, Eigen::Vector3d::Zero(), t,
                                                      Time(t).toNSec(), sensor_.local_pv_generation, mono};
    };
    for (const double delay_s : {0.16, 0.50}) {
        for (const auto backend :
             {TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD, TrackingBackend::PX4_LOCAL}) {
            SCOPED_TRACE(delay_s);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100.0;
            start(backend);
            enterHover();
            const double t_cmd = now_;
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            // No planner setpoint has ever arrived yet when Track (/command=custom1) fires!
            request(event_type::TRAJECTORY_TRACKING_REQUESTED);
            ASSERT_EQ(state(), state_type::Custom1);

            // Hold safe zero-velocity hover across the entire 160..500 ms planner startup latency.
            for (double dt = 0.02; dt < delay_s - 1e-6; dt += 0.02) {
                if (usesPairedPvaTracking(backend)) {
                    refreshPairOnly(t_cmd + dt);
                }
                at(t_cmd + dt);
                ASSERT_EQ(state(), state_type::Custom1);
                EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
                EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
                EXPECT_DOUBLE_EQ(controller_->getSetpoint().vy, 0.0);
                EXPECT_DOUBLE_EQ(controller_->getSetpoint().vz, 0.0);
            }

            // First planner setpoint finally arrives at t_cmd + delay_s!
            const double t_first = t_cmd + delay_s;
            if (usesPairedPvaTracking(backend)) {
                refreshPairOnly(t_first);
            }
            cache(Time(t_first), Time(t_first), Eigen::Vector3d(0.05, 0.0, 1.0),
                  Eigen::Vector3d(0.4, 0.0, 0.0), Eigen::Vector3d(0.2, 0.0, 0.0));
            at(t_first);
            ASSERT_EQ(state(), state_type::Custom1);
            if (usesPairedPvaTracking(backend)) {
                refreshPairOnly(t_first + 0.05);
            }
            at(t_first + 0.05);
            ASSERT_EQ(state(), state_type::Custom1);
            const auto out = publishedCommand(*controller_);
            ASSERT_TRUE(out.position);
            EXPECT_NE(out.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
            EXPECT_GT(out.position_cmd.x, 0.05);
            EXPECT_GT(out.position_cmd.vx, 0.35);
        }
    }

    // Physical monotonic clock promotion: Custom1 enters with empty buffer and steady clock
    // active, then receives its first steady-stamped setpoint 200 ms later across a +5 s wall jump.
    sensor_ = SensorData{};
    SetUp();
    now_ = 500.0;
    start(TrackingBackend::PVA_SMC);
    enterHover();
    sensor_.current_monotonic_s = 50.0;
    refreshPairOnly(now_, 50.0);
    ASSERT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
    ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);

    // Advance 200 ms in monotonic time while wall clock jumps +5.0 s.
    now_ += 5.20;
    sensor_.current_monotonic_s = 50.20;
    refreshPairOnly(now_, 50.20);
    PositionTargetIngress first_phys;
    first_phys.position = Eigen::Vector3d(0.02, 0.0, 1.0);
    first_phys.velocity = Eigen::Vector3d(0.5, 0.0, 0.0);
    first_phys.acceleration = Eigen::Vector3d(0.0, 0.0, 0.0);
    first_phys.type_mask = kDefaultPvaLocalTypeMask;
    first_phys.coordinate_frame = 1;
    first_phys.header_stamp = Time(now_);
    first_phys.receipt_time = Time(now_);
    first_phys.steady_receipt_s = 50.20;
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, first_phys), PlannerSetpointResult::kCached);
    at(now_);
    ASSERT_EQ(state(), state_type::Custom1);
    now_ += 0.04;
    sensor_.current_monotonic_s = 50.24;
    refreshPairOnly(now_, 50.24);
    at(now_);
    ASSERT_EQ(state(), state_type::Custom1);
    const auto phys_out = publishedCommand(*controller_);
    ASSERT_TRUE(phys_out.position);
    EXPECT_EQ(phys_out.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
    EXPECT_NEAR(phys_out.position_cmd.x, 0.04, 1e-6);
}

TEST_F(SmcCustom1RuntimeTest, AcquisitionDeadlineExceedsTimedStartLeadSixSeconds) {
    // Timed Start (acdd425f) uses a 3.2-3.5 s lead before the first setpoint arrives.
    // Custom1 acquisitionDeadline MUST be >= 6.0 s so empty-buffer Custom1 holds safe hover
    // across 3.5-5.5 s, tracks cleanly if a setpoint arrives at 3.6 s, and only exits after >= 6.0 s.
    for (const auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::PX4_LOCAL}) {
        SCOPED_TRACE(static_cast<int>(backend));
        sensor_ = SensorData{};
        SetUp();
        now_ = 200.0;
        start(backend);
        enterHover();
        const double t_enter = now_;
        if (usesPairedPvaTracking(backend)) {
            sensor_.paired_local_pv = SensorData::LocalPv{
                Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                t_enter, Time(t_enter).toNSec(), sensor_.local_pv_generation, 0.0};
        }
        ASSERT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
        ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        // Hold across 3.5 s and 5.5 s (well beyond old 2.0 s deadline and acdd425f 3.5 s lead).
        for (double dt = 0.5; dt <= 5.5 + 1e-6; dt += 0.5) {
            if (usesPairedPvaTracking(backend)) {
                sensor_.paired_local_pv = SensorData::LocalPv{
                    Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                    t_enter + dt, Time(t_enter + dt).toNSec(), sensor_.local_pv_generation, 0.0};
            }
            at(t_enter + dt);
            ASSERT_EQ(state(), state_type::Custom1) << "premature exit at dt=" << dt;
            EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        }

        // At 6.01 s (>= 6.0 s acquisitionDeadline) with still no setpoint, exits cleanly to Hover.
        at(t_enter + 6.01);
        EXPECT_EQ(state(), state_type::Hover);
    }

    // Also verify delayed first setpoint arriving at +3.6 s takes over smoothly without timing out.
    sensor_ = SensorData{};
    SetUp();
    now_ = 300.0;
    start(TrackingBackend::PVA_SMC);
    enterHover();
    const double t_enter = now_;
    sensor_.paired_local_pv = SensorData::LocalPv{
        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
        t_enter, Time(t_enter).toNSec(), sensor_.local_pv_generation, 0.0};
    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);
    for (double dt = 0.5; dt <= 3.5 + 1e-6; dt += 0.5) {
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
            t_enter + dt, Time(t_enter + dt).toNSec(), sensor_.local_pv_generation, 0.0};
        at(t_enter + dt);
        ASSERT_EQ(state(), state_type::Custom1);
    }
    const double t_first = t_enter + 3.6;
    sensor_.paired_local_pv = SensorData::LocalPv{
        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
        t_first, Time(t_first).toNSec(), sensor_.local_pv_generation, 0.0};
    cache(Time(t_first), Time(t_first), Eigen::Vector3d(0.05, 0.0, 1.0),
          Eigen::Vector3d(0.4, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0));
    at(t_first);
    EXPECT_EQ(state(), state_type::Custom1);
    EXPECT_EQ(controller_->getSetpoint().type_mask, kDefaultPvaLocalTypeMask);
    EXPECT_NEAR(controller_->getSetpoint().vx, 0.4, 1e-6);
}

}  // namespace
}  // namespace px4_multirotor_controller
