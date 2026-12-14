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
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 + .090));
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().latestPending().planning_time, Time(t0 + .100));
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

TEST_F(SmcCustom1RuntimeTest, FutureStampQueuePreventsSingleSlotOverwriteRace) {
    // Reproduce the Stage I 62.5 Hz (16 ms) control tick vs fast (~2 ms) 5 Hz DMPC publish race:
    // setpoint k (stamp = t_k) arrives, then setpoint k+1 (stamp = t_k + 0.200 s) arrives
    // before the 16 ms control tick at t_k + 0.008 s consumes period k.
    // Covers three arrival timings:
    //   0: pre-activation race (k arrives at t_k - 5 ms, k+1 arrives 2 ms later at t_k - 3 ms)
    //   1: sub-microsecond rosbag race (k arrives at t_k - 192 ms, k+1 arrives at t_k - 140 ns)
    //   2: boundary arrival race (k arrives at t_k, k+1 arrives 2 ms later at t_k + 2 ms)
    for (const auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD}) {
        for (const int race_case : {0, 1, 2}) {
            SCOPED_TRACE(testing::Message() << "backend=" << static_cast<int>(backend)
                                            << " race_case=" << race_case);
            sensor_ = SensorData{};
            SetUp();
            now_ = 100.0;
            start(backend, Px4LocalLiftMode::ZeroOrderHold);
            ControllerConfig cfg = controller_->getConfig();
            cfg.planning_period = 0.200;
            controller_->setConfig(cfg);
            config_ = controller_->getConfig();
            enterHover();

            const double t_prev = now_;
            const double t_k = t_prev + 0.200;
            const double t_k1 = t_k + 0.200;
            const auto update_pv = [&](double t, double x, double vx) {
                sensor_.local_x = sensor_.vrpn_x = x;
                sensor_.local_vx = vx;
                sensor_.paired_local_pv = SensorData::LocalPv{
                    Eigen::Vector3d(x, 0.0, 1.0), Eigen::Vector3d(vx, 0.0, 0.0), t,
                    Time(t).toNSec(), sensor_.local_pv_generation};
            };
            const auto make_ingress = [](const Time& stamp, const Time& receipt,
                                         double x, double vx, double ax) {
                PositionTargetIngress in;
                in.position = Eigen::Vector3d(x, 0.0, 1.0);
                in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
                in.acceleration = Eigen::Vector3d(ax, 0.0, 0.0);
                in.type_mask = kDefaultPvaLocalTypeMask;
                in.coordinate_frame = 1;
                in.header_stamp = stamp;
                in.receipt_time = receipt;
                return in;
            };

            // Segment k-1: x(tau) = 1.0 * tau, vx = 1.0, ax = 0.0 over [t_prev, t_k].
            update_pv(t_prev, 0.0, 1.0);
            ASSERT_EQ(ingestPlannerSetpoint(
                          *controller_, make_ingress(Time(t_prev), Time(t_prev), 0.0, 1.0, 0.0)),
                      PlannerSetpointResult::kCached);
            request(event_type::TRAJECTORY_TRACKING_REQUESTED);
            ASSERT_EQ(state(), state_type::Custom1);
            update_pv(t_prev + 0.008, 0.008, 1.0);
            at(t_prev + 0.008);
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t_prev));

            // Advance to last 16 ms tick before t_k (t_k - 0.008 s).
            const double x_pre = 0.200 - 0.008;
            update_pv(t_k - 0.008, x_pre, 1.0);
            at(t_k - 0.008);
            ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t_prev));

            // Segment k (stamp = t_k): x0 = 0.200, vx0 = 1.00, ax = 0.10 -> at +0.2s: x=0.402, v=1.02.
            // Segment k+1 (stamp = t_k + 0.200): x0 = 0.402, vx0 = 1.02, ax = 0.10.
            Time receipt_k;
            Time receipt_k1;
            if (race_case == 0) {
                receipt_k = Time(t_k - 0.005);
                receipt_k1 = Time(t_k - 0.003);  // 2 ms later, still before t_k and t_k + 0.008!
            } else if (race_case == 1) {
                receipt_k = Time(t_k - 0.192);
                receipt_k1 = Time().fromNSec(Time(t_k).toNSec() - 140ULL);  // exact -140 ns bag race
            } else {
                receipt_k = Time(t_k);
                receipt_k1 = Time(t_k + 0.002);  // 2 ms later, before 16 ms tick at t_k + 0.008
            }

            ASSERT_EQ(ingestPlannerSetpoint(
                          *controller_, make_ingress(Time(t_k), receipt_k, 0.200, 1.00, 0.10)),
                      PlannerSetpointResult::kCached);
            ASSERT_EQ(ingestPlannerSetpoint(
                          *controller_, make_ingress(Time(t_k1), receipt_k1, 0.402, 1.02, 0.10)),
                      PlannerSetpointResult::kCached);

            if (race_case != 2) {
                // Both k and k+1 sit queued in order; nextWake must still target t_k, not t_k+0.2.
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t_k));
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().latestPending().planning_time, Time(t_k1));
                const auto wake = controller_->nextWake();
                ASSERT_TRUE(wake);
                EXPECT_LE(*wake, t_k + 1e-6);
            } else {
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t_k));
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 1u);
                EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t_k1));
            }

            // Step 16 ms control ticks across segment k: t_k + 0.008 .. t_k + 0.192.
            for (int tick_idx = 0; tick_idx < 12; ++tick_idx) {
                const double tau = 0.008 + 0.016 * tick_idx;
                const double t = t_k + tau;
                const double ref_x = 0.200 + 1.00 * tau + 0.5 * 0.10 * tau * tau;
                const double ref_v = 1.00 + 0.10 * tau;
                update_pv(t, ref_x, ref_v);
                at(t);
                ASSERT_EQ(state(), state_type::Custom1);
                ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t_k));
                ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 1u);
                ASSERT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t_k1));
                const auto cmd = publishedCommand(*controller_);
                ASSERT_TRUE(cmd.position) << "missing publish at tick_idx=" << tick_idx;
                EXPECT_EQ(cmd.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
                EXPECT_NEAR(cmd.position_cmd.x, ref_x, 1e-8);
                EXPECT_NEAR(cmd.position_cmd.vx, ref_v, 1e-8);
                EXPECT_NEAR(cmd.position_cmd.ax, 0.10, 1e-6);  // ZERO spurious braking!
            }

            // Step 16 ms control ticks across segment k+1: t_k + 0.208 .. t_k + 0.392.
            for (int tick_idx = 0; tick_idx < 12; ++tick_idx) {
                const double tau = 0.008 + 0.016 * tick_idx;
                const double t = t_k1 + tau;
                const double ref_x = 0.402 + 1.02 * tau + 0.5 * 0.10 * tau * tau;
                const double ref_v = 1.02 + 0.10 * tau;
                update_pv(t, ref_x, ref_v);
                at(t);
                ASSERT_EQ(state(), state_type::Custom1);
                ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t_k1));
                EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
                const auto cmd = publishedCommand(*controller_);
                ASSERT_TRUE(cmd.position) << "missing publish on k+1 tick_idx=" << tick_idx;
                EXPECT_EQ(cmd.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
                EXPECT_NEAR(cmd.position_cmd.x, ref_x, 1e-8);
                EXPECT_NEAR(cmd.position_cmd.vx, ref_v, 1e-8);
                EXPECT_NEAR(cmd.position_cmd.ax, 0.10, 1e-6);  // ZERO spurious braking!
            }
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, FutureStampQueueSafetyInvariants) {
    const auto make_ingress = [](double stamp_s, double receipt_s, double x, double vx) {
        PositionTargetIngress in;
        in.position = Eigen::Vector3d(x, 0.0, 1.0);
        in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
        in.acceleration = Eigen::Vector3d::Zero();
        in.type_mask = kDefaultPvaLocalTypeMask;
        in.coordinate_frame = 1;
        in.header_stamp = Time(stamp_s);
        in.receipt_time = Time(receipt_s);
        return in;
    };

    // 1. Mode exit (Custom1 -> Hover) clears the pending queue and active stage cleanly.
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
            sensor_.local_pv_generation};
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0, t0, 0.0, 0.5)),
                  PlannerSetpointResult::kCached);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
        at(t0 + 0.02);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0));

        // Enqueue 3 strictly future stages before exiting to Hover.
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.20, t0 + 0.02, 0.10, 0.8)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.40, t0 + 0.02, 0.26, 0.8)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.60, t0 + 0.02, 0.42, 0.8)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 3u);

        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t0 + 0.04));
        at(t0 + 0.04);
        ASSERT_EQ(state(), state_type::Hover);
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 0u);
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);

        // Re-entering Custom1 without new setpoints must hold safe zero-velocity hover
        // across the old pre-exit timestamps (zero leaked motion from cleared queue).
        sensor_.paired_local_pv->rx_s = t0 + 0.06;
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t0 + 0.06));
        at(t0 + 0.06);
        ASSERT_EQ(state(), state_type::Custom1);
        for (const double dt : {0.22, 0.42, 0.62}) {
            sensor_.paired_local_pv->rx_s = t0 + dt;
            at(t0 + dt);
            ASSERT_EQ(state(), state_type::Custom1);
            EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
            EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
        }
    }

    // 2. Stale/expired setpoints still trigger the crash-isolation watchdog (Custom1 -> Hover).
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 200.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        cfg.safety.paired_pva_reference_grace_periods = 3.0;  // 0.60 s total grace (0.2 nom + 0.4 brake)
        cfg.safety.max_paired_pva_dropout_s = 0.40;           // 1.00 s total from last segment start
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
            sensor_.local_pv_generation};
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0, t0, 0.0, 0.5)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.20, t0 + 0.002, 0.10, 0.5)),
                  PlannerSetpointResult::kCached);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        // Consume both queued segments cleanly, then let the planner go silent.
        sensor_.paired_local_pv->rx_s = t0 + 0.016;
        at(t0 + 0.016);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0));
        sensor_.paired_local_pv->rx_s = t0 + 0.216;
        at(t0 + 0.216);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0 + 0.20));
        ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

        // Advance via nextWake() until watchdog escalates Custom1 -> Hover.
        const double last_start = t0 + 0.20;
        const double grace_end = last_start + 0.60;  // 3 * 0.20 s
        bool saw_braking = false;
        bool saw_frozen_hold = false;
        double t = t0 + 0.216;
        for (int step = 0; step < 200 && state() == state_type::Custom1; ++step) {
            const auto due = controller_->nextWake();
            ASSERT_TRUE(due);
            t = *due;
            sensor_.paired_local_pv->rx_s = t;
            at(t);
            const auto cmd = publishedCommand(*controller_);
            if (t > last_start + 0.20 + 1e-6 && t <= grace_end - 1e-6 && cmd.position) {
                saw_braking = true;
                EXPECT_LT(cmd.position_cmd.vx, 0.5);
                EXPECT_GE(cmd.position_cmd.vx, 0.0);
            }
            if (t > grace_end + 1e-6 && cmd.position) {
                saw_frozen_hold = true;
                EXPECT_EQ(cmd.position_cmd.type_mask, kHoverPositionVelocityTypeMask);
                EXPECT_DOUBLE_EQ(cmd.position_cmd.vx, 0.0);
            }
        }
        EXPECT_TRUE(saw_braking);
        EXPECT_TRUE(saw_frozen_hold);
        EXPECT_EQ(state(), state_type::Hover);
        EXPECT_NEAR(t - last_start, 1.00, 0.03);
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
    }

    // 3. Duplicate / superseded timestamps (stamp_new <= stamp_queued) overwrite/prune cleanly,
    //    and PVA_SMC ingress rejects duplicate/out-of-order replays while permitting rewind prune.
    {
        MpcTrajectoryBuffer buf;
        const auto mk = [](double stamp_s, double vx) {
            MpcTrajectoryState s;
            s.is_valid = true;
            s.coordinate_frame = 1;
            s.planning_time = Time(stamp_s);
            s.position_k = Eigen::Vector3d(0.0, 0.0, 1.0);
            s.velocity_k = Eigen::Vector3d(vx, 0.0, 0.0);
            return s;
        };
        ASSERT_TRUE(buf.enqueuePending(mk(10.2, 0.2)));
        ASSERT_TRUE(buf.enqueuePending(mk(10.4, 0.4)));
        ASSERT_TRUE(buf.enqueuePending(mk(10.6, 0.6)));
        ASSERT_EQ(buf.pendingCount(), 3u);

        // Duplicate timestamp == tail overwrites tail cleanly without duplicating.
        ASSERT_TRUE(buf.enqueuePending(mk(10.6, 0.9)));
        EXPECT_EQ(buf.pendingCount(), 3u);
        EXPECT_EQ(buf.pending().planning_time, Time(10.2));
        EXPECT_EQ(buf.latestPending().planning_time, Time(10.6));
        EXPECT_DOUBLE_EQ(buf.latestPending().velocity_k.x(), 0.9);

        // Superseded timestamp <= queued entries prunes all entries >= stamp_new.
        ASSERT_TRUE(buf.enqueuePending(mk(10.3, 0.7)));
        EXPECT_EQ(buf.pendingCount(), 2u);
        EXPECT_EQ(buf.pending().planning_time, Time(10.2));
        EXPECT_EQ(buf.latestPending().planning_time, Time(10.3));
        EXPECT_DOUBLE_EQ(buf.latestPending().velocity_k.x(), 0.7);

        // Earlier timestamp <= front prunes the entire queue and replaces cleanly.
        ASSERT_TRUE(buf.enqueuePending(mk(10.1, 0.1)));
        EXPECT_EQ(buf.pendingCount(), 1u);
        EXPECT_EQ(buf.pending().planning_time, Time(10.1));
        EXPECT_DOUBLE_EQ(buf.pending().velocity_k.x(), 0.1);

        // Through ingestPlannerSetpoint on PVA_SMC: duplicate/older stamps are rejected without
        // clobbering queued entries, while a sim clock rewind prunes the old epoch cleanly.
        sensor_ = SensorData{};
        SetUp();
        now_ = 300.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();
        const double t0 = now_;
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.20, t0, 0.0, 0.4)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.40, t0, 0.08, 0.5)),
                  PlannerSetpointResult::kCached);
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.40, t0 + 0.01, 0.08, 0.9)),
                  PlannerSetpointResult::kRejectedEffectiveTime);
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 + 0.20, t0 + 0.01, 0.0, 0.9)),
                  PlannerSetpointResult::kRejectedEffectiveTime);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);
        EXPECT_DOUBLE_EQ(controller_->mpcTrajectoryBuffer().pending().velocity_k.x(), 0.4);
        EXPECT_DOUBLE_EQ(controller_->mpcTrajectoryBuffer().latestPending().velocity_k.x(), 0.5);
        // Sim clock rewind (-4 s) opens a new epoch and prunes stale future-epoch entries.
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_ingress(t0 - 4.0, t0 - 4.0, 0.0, 0.2)),
                  PlannerSetpointResult::kCached);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 1u);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 - 4.0));
    }

    // 4. Queue capacity is strictly bounded (<= MpcTrajectoryBuffer::kMaxPending == 8).
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 400.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        static_assert(MpcTrajectoryBuffer::kMaxPending <= 8,
                      "pending queue capacity must remain strictly bounded");
        for (size_t i = 1; i <= 16; ++i) {
            const double stamp_s = t0 + 0.200 * static_cast<double>(i);
            const auto res = ingestPlannerSetpoint(
                *controller_, make_ingress(stamp_s, t0, 0.0, 0.1 * static_cast<double>(i)));
            if (i <= MpcTrajectoryBuffer::kMaxPending) {
                EXPECT_EQ(res, PlannerSetpointResult::kCached) << "i=" << i;
            } else {
                EXPECT_EQ(res, PlannerSetpointResult::kRejectedEffectiveTime) << "i=" << i;
            }
            EXPECT_LE(controller_->mpcTrajectoryBuffer().pendingCount(),
                      MpcTrajectoryBuffer::kMaxPending);
        }
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), MpcTrajectoryBuffer::kMaxPending);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 + 0.200));
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().latestPending().planning_time,
                  Time(t0 + 0.200 * static_cast<double>(MpcTrajectoryBuffer::kMaxPending)));

        // Promoting sequentially consumes all 8 contiguous queued segments in order.
        for (size_t i = 1; i <= MpcTrajectoryBuffer::kMaxPending; ++i) {
            const double stamp_s = t0 + 0.200 * static_cast<double>(i);
            EXPECT_TRUE(promoteTrajectorySample(controller_->mpcTrajectoryBuffer(), Time(stamp_s),
                                                TrackingBackend::PVA_SMC,
                                                Px4LocalLiftMode::ZeroOrderHold));
            EXPECT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(stamp_s));
            EXPECT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(),
                      MpcTrajectoryBuffer::kMaxPending - i);
        }
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
    }
}

TEST_F(SmcCustom1RuntimeTest, GridAlignedPublishCadenceEliminatesSimClockAliasing) {
    // 1. PVA_SMC (100 Hz / 10 ms) under xsim's discrete 8.0 ms (125 Hz) /clock at UTC epoch
    //    must average exact 100.0 Hz (not alias to 62.5 Hz / 16 ms).
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 1797136180.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        const auto refresh_pv = [&](double t) {
            sensor_.paired_local_pv = SensorData::LocalPv{
                Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t, Time(t).toNSec(),
                sensor_.local_pv_generation};
        };
        const auto feed_plan = [&](double stamp_s, double receipt_s) {
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = Time(stamp_s);
            in.receipt_time = Time(receipt_s);
            ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
        };
        refresh_pv(t0);
        feed_plan(t0, t0);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        int publishes = 0;
        double last_pub = t0;
        double max_dt = 0.0;
        double next_plan_s = t0 + 0.200;
        for (int step = 1; step <= 250; ++step) {  // 250 * 8 ms = 2.000 s
            const double t = t0 + 0.008 * static_cast<double>(step);
            refresh_pv(t);
            if (t + 0.008 >= next_plan_s) {
                feed_plan(next_plan_s, t);
                next_plan_s += 0.200;
            }
            at(t);
            ASSERT_EQ(state(), state_type::Custom1);
            if (publishedCommand(*controller_).position) {
                ++publishes;
                max_dt = std::max(max_dt, t - last_pub);
                last_pub = t;
            }
        }
        // 2.000 s at 100 Hz = ~200 publishes (old bug produced 125 = 62.5 Hz).
        EXPECT_GE(publishes, 198);
        EXPECT_LE(publishes, 205);
        EXPECT_LE(max_dt, 0.017);
    }

    // 2. Streaming DFBC (100 Hz / 10 ms) under xsim's discrete 8.0 ms /clock at UTC epoch
    //    must average exact 100.0 Hz (not alias to 62.5 Hz / 16 ms).
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 1797136180.0;
        start(TrackingBackend::DFBC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
        cfg.nmpc.control_period = 0.010;
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        int attitude_publishes = 0;
        for (int step = 1; step <= 250; ++step) {  // 2.000 s at 8 ms /clock
            const double t = t0 + 0.008 * static_cast<double>(step);
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = Time(t);
            in.receipt_time = Time(t);
            ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
            at(t);
            ASSERT_EQ(state(), state_type::Custom1);
            if (publishedCommand(*controller_).attitude) {
                ++attitude_publishes;
            }
        }
        EXPECT_GE(attitude_publishes, 198);
        EXPECT_LE(attitude_publishes, 202);
    }

    // 3. PX4_LOCAL (30 Hz / 33.33 ms) under 8.0 ms /clock averages 30.0 Hz (not 25.0 Hz).
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 1797136180.0;
        start(TrackingBackend::PX4_LOCAL, Px4LocalLiftMode::Legacy);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        cache(Time(t0), Time(t0), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
              Eigen::Vector3d::Zero());
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        int publishes = 0;
        for (int step = 1; step <= 250; ++step) {  // 2.000 s at 8 ms /clock
            const double t = t0 + 0.008 * static_cast<double>(step);
            if (step % 10 == 0) {
                cache(Time(t), Time(t), Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                      Eigen::Vector3d::Zero());
            }
            at(t);
            ASSERT_EQ(state(), state_type::Custom1);
            if (publishedCommand(*controller_).position) {
                ++publishes;
            }
        }
        // 2.000 s at 30 Hz = 60 publishes (old bug produced 50 = 25.0 Hz).
        EXPECT_GE(publishes, 59);
        EXPECT_LE(publishes, 61);
    }

    // 4. Physical wall-clock jitter (+0.25 ms late OS timer wakeups) stays drift-free at 100.0 Hz,
    //    and a 100 ms stall snaps without burst replay.
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        const double mono0 = 50.0;
        sensor_.current_monotonic_s = mono0;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t0, Time(t0).toNSec(),
            sensor_.local_pv_generation, mono0};
        PositionTargetIngress init;
        init.position = Eigen::Vector3d(0.0, 0.0, 1.0);
        init.type_mask = kDefaultPvaLocalTypeMask;
        init.coordinate_frame = 1;
        init.header_stamp = init.receipt_time = Time(t0);
        init.steady_receipt_s = mono0;
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, init), PlannerSetpointResult::kCached);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        // Drive via nextWake() + 0.25 ms OS latency for 2.0 s of monotonic time.
        double t = t0;
        double mono = mono0;
        double next_plan_offset = 0.200;
        int publishes = 0;
        for (int iter = 0; iter < 400 && (mono - mono0) < 2.0; ++iter) {
            const auto due = controller_->nextWake();
            ASSERT_TRUE(due);
            const double dt = std::max(0.0, *due - t) + 0.00025;  // +0.25 ms wakeup jitter
            t += dt;
            mono += dt;
            sensor_.current_monotonic_s = mono;
            sensor_.paired_local_pv = SensorData::LocalPv{
                Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t, Time(t).toNSec(),
                sensor_.local_pv_generation, mono};
            if (mono - mono0 >= next_plan_offset - 0.01) {
                PositionTargetIngress next = init;
                next.header_stamp = Time(t0 + next_plan_offset);
                next.receipt_time = Time(t);
                next.steady_receipt_s = mono;
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, next), PlannerSetpointResult::kCached);
                next_plan_offset += 0.200;
            }
            at(t);
            ASSERT_EQ(state(), state_type::Custom1);
            if (publishedCommand(*controller_).position) {
                ++publishes;
            }
        }
        EXPECT_GE(publishes, 198);
        EXPECT_LE(publishes, 205);

        // Simulate a 100 ms stall: post-stall tick publishes once, then does NOT burst-replay
        // missed ticks (no publish at +5 ms), and resumes clean 100 Hz cadence at +10.5 ms.
        t += 0.100;
        mono += 0.100;
        sensor_.current_monotonic_s = mono;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(), t, Time(t).toNSec(),
            sensor_.local_pv_generation, mono};
        at(t);
        ASSERT_TRUE(publishedCommand(*controller_).position);
        t += 0.005;
        mono += 0.005;
        sensor_.current_monotonic_s = mono;
        sensor_.paired_local_pv->rx_s = t;
        sensor_.paired_local_pv->pair_receipt_monotonic_s = mono;
        at(t);
        EXPECT_FALSE(publishedCommand(*controller_).position);
        t += 0.0055;
        mono += 0.0055;
        sensor_.current_monotonic_s = mono;
        sensor_.paired_local_pv->rx_s = t;
        sensor_.paired_local_pv->pair_receipt_monotonic_s = mono;
        at(t);
        EXPECT_TRUE(publishedCommand(*controller_).position);
    }
}

TEST_F(SmcCustom1RuntimeTest, SteadyProjectionPromotesDuePendingBeforeProjectingNext) {
    // P0 #1: Wall-to-steady drift of -60 ms before s1 activates (within the 100 ms use_header guard)
    // must keep exact 200 ms spacing between s1, s2, and s3 across BOTH arrival orderings.
    const auto make_phys = [](double header_s, double receipt_s, double steady_s, double x) {
        PositionTargetIngress in;
        in.position = Eigen::Vector3d(x, 0.0, 1.0);
        in.velocity = Eigen::Vector3d(0.5, 0.0, 0.0);
        in.acceleration = Eigen::Vector3d::Zero();
        in.type_mask = kDefaultPvaLocalTypeMask;
        in.coordinate_frame = 1;
        in.header_stamp = Time(header_s);
        in.receipt_time = Time(receipt_s);
        in.steady_receipt_s = steady_s;
        return in;
    };

    // Case A: s2 arrives AT s1's activation boundary before any tick promoted s1.
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 1000.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();

        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.200, 1000.000, 10.000, 0.0)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 1u);

        // Wall drifts -60 ms relative to steady (offset 990.000 -> 989.940); s2 arrives when s1 is due.
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.400, 1000.200, 10.260, 0.1)),
                  PlannerSetpointResult::kCached);
        const auto& buf = controller_->mpcTrajectoryBuffer();
        ASSERT_TRUE(buf.active().is_valid);
        ASSERT_TRUE(buf.active().steady_stage_start_s.has_value());
        EXPECT_NEAR(*buf.active().steady_stage_start_s, 10.260, 1e-9);
        EXPECT_NEAR(buf.active().receipt_wall_minus_steady_s, 989.940, 1e-9);
        ASSERT_EQ(buf.pendingCount(), 1u);
        ASSERT_TRUE(buf.pending().steady_stage_start_s.has_value());
        EXPECT_NEAR(*buf.pending().steady_stage_start_s, 10.460, 1e-9);
        EXPECT_NEAR(*buf.pending().steady_stage_start_s - *buf.active().steady_stage_start_s,
                    0.200, 1e-9);

        // s3 follows at exact +200 ms spacing from s2.
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.600, 1000.205, 10.265, 0.2)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(buf.pendingCount(), 2u);
        ASSERT_TRUE(buf.latestPending().steady_stage_start_s.has_value());
        EXPECT_NEAR(*buf.latestPending().steady_stage_start_s, 10.660, 1e-9);
    }

    // Case B: s2 arrives AFTER the -60 ms drift but BEFORE s1 activates, then s1 activates and shifts s2.
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 1000.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();

        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.200, 1000.000, 10.000, 0.0)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.400, 1000.100, 10.160, 0.1)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);

        // Activate s1 at (1000.200, 10.260): s2 shifts +60 ms and keeps exact offset 989.940 (no double shift).
        ASSERT_TRUE(promoteTrajectorySample(controller_->mpcTrajectoryBuffer(), Time(1000.200),
                                            TrackingBackend::PVA_SMC,
                                            Px4LocalLiftMode::ZeroOrderHold, 10.260));
        const auto& buf = controller_->mpcTrajectoryBuffer();
        ASSERT_TRUE(buf.active().steady_stage_start_s.has_value());
        ASSERT_TRUE(buf.pending().steady_stage_start_s.has_value());
        EXPECT_NEAR(*buf.active().steady_stage_start_s, 10.260, 1e-9);
        EXPECT_NEAR(*buf.pending().steady_stage_start_s, 10.460, 1e-9);
        EXPECT_NEAR(buf.pending().receipt_wall_minus_steady_s, 989.940, 1e-9);

        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_phys(1000.600, 1000.205, 10.265, 0.2)),
                  PlannerSetpointResult::kCached);
        ASSERT_TRUE(buf.latestPending().steady_stage_start_s.has_value());
        EXPECT_NEAR(*buf.latestPending().steady_stage_start_s, 10.660, 1e-9);
    }
}

TEST_F(SmcCustom1RuntimeTest, ExactNanosecondClockEliminatesUtcRoundingHoldsAndFiveMsJitter) {
    // Pick a UTC timestamp that demonstrably rounds downward through IEEE-754 double (~100 ns loss).
    const Time t_utc_round_down(1797136182U, 361395131U);
    ASSERT_LT(Time(t_utc_round_down.toSec()).toNSec(), t_utc_round_down.toNSec());

    // Subtest A: PX4_LOCAL Legacy same-tick planner setpoint via ControllerDriver::update(Time)
    // must NEVER trigger spurious tm=3520 zero-velocity hover holds at UTC epoch.
    {
        SensorData sd;
        sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
        sd.imu_stats.is_active = sd.state_stats.is_active = true;
        sd.vrpn_pose_stats.is_active = true;
        sd.fcu_connected = true;
        sd.fcu_mode = "ALTCTL";
        sd.local_z = sd.vrpn_z = sd.z = 1.0;
        sd.local_qw = sd.vrpn_qw = sd.qw = 1.0;
        ControllerDriver driver(sd);
        ControllerConfig cfg;
        cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
        cfg.px4_local_lift = Px4LocalLiftMode::Legacy;
        cfg.takeoff_altitude = 1.0;
        cfg.planning_period = 0.200;
        driver.controller().setConfig(cfg);
        Time t = t_utc_round_down - Duration(2.0);
        driver.start(t);

        const auto drive_step = [&](const Time& now_t) {
            const double sec = now_t.toSec();
            for (const auto s : {SensorStream::LocalPose, SensorStream::LocalVelocity,
                                 SensorStream::Imu, SensorStream::State, SensorStream::Pose}) {
                driver.statistics().observe(s, now_t);
            }
            test::receiveGroundBackendInputs(sd, sec);
            driver.update(now_t);
        };
        const auto advance_ms = [&](uint64_t ms) {
            t = Time().fromNSec(t.toNSec() + ms * 1000000ULL);
            drive_step(t);
        };

        drive_step(t);
        ASSERT_EQ(driver.controller().flightState(), FlightState::Ready);
        ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, t.toSec()));
        advance_ms(20);
        sd.fcu_mode = "ALTCTL";
        advance_ms(20);
        advance_ms(20);
        sd.fcu_mode = "OFFBOARD";
        advance_ms(20);
        sd.fcu_armed = true;
        advance_ms(20);
        for (int i = 0; i < 6; ++i) {
            sd.local_z = sd.vrpn_z = sd.z = driver.controller().getSetpoint().z;
            advance_ms(20);
        }
        ASSERT_EQ(driver.controller().flightState(), FlightState::Hover);
        ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Track, t.toSec()));
        advance_ms(20);
        ASSERT_EQ(driver.controller().flightState(), FlightState::Custom1);

        // Jump straight to t_utc_round_down and feed 50 same-tick setpoints at 40 ms spacing.
        t = t_utc_round_down;
        int valid_tracking_publishes = 0;
        int spurious_hover_holds = 0;
        for (int i = 0; i < 50; ++i) {
            const Time now_i = Time().fromNSec(t.toNSec() + static_cast<uint64_t>(i) * 40000000ULL);
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.velocity = Eigen::Vector3d(0.5, 0.0, 0.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = now_i;
            in.receipt_time = now_i;
            ASSERT_EQ(ingestPlannerSetpoint(driver.controller(), in), PlannerSetpointResult::kCached);
            drive_step(now_i);
            ASSERT_EQ(driver.controller().flightState(), FlightState::Custom1);
            const auto out = publishedCommand(driver.controller());
            ASSERT_TRUE(out.position) << "missing publish at step " << i;
            if (out.position_cmd.type_mask == kHoverPositionVelocityTypeMask) {
                ++spurious_hover_holds;
            } else {
                ++valid_tracking_publishes;
                EXPECT_DOUBLE_EQ(out.position_cmd.vx, 0.5);
            }
        }
        EXPECT_EQ(spurious_hover_holds, 0);
        EXPECT_EQ(valid_tracking_publishes, 50);
        driver.stop();
    }

    // Subtest B: Exact 5 ms clock at UTC epoch 1797136182.361395131 must produce EXACT 10.000000 ms
    // intervals (ZERO 5 ms / ZERO 15 ms jitter) for BOTH PVA_SMC and streaming DFBC, with exact nextWake.
    for (const auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::DFBC}) {
        SCOPED_TRACE(static_cast<int>(backend));
        SensorData sd;
        sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
        sd.imu_stats.is_active = sd.state_stats.is_active = true;
        sd.uav_state_estimate_stats.is_active = sd.vrpn_pose_stats.is_active = true;
        sd.uav_state_estimator_state = state_estimate::STATE_RUNNING;
        sd.fcu_connected = true;
        sd.fcu_mode = "ALTCTL";
        sd.local_z = sd.vrpn_z = sd.z = 1.0;
        sd.local_qw = sd.vrpn_qw = sd.qw = 1.0;
        sd.hover_thrust_estimate_available = true;
        sd.hover_thrust_estimate = 0.4;
        ControllerDriver driver(sd);
        ControllerConfig cfg;
        cfg.tracking_backend = backend;
        cfg.px4_local_lift = Px4LocalLiftMode::ZeroOrderHold;
        cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
        cfg.nmpc.control_period = 0.010;
        cfg.nmpc.hover_thrust_enabled = true;
        cfg.nmpc.enable_timing_log = false;
        cfg.takeoff_altitude = 1.0;
        cfg.planning_period = 0.200;
        driver.controller().setConfig(cfg);
        Time t = t_utc_round_down - Duration(2.0);
        driver.start(t);

        const auto drive_step = [&](const Time& now_t) {
            const double sec = now_t.toSec();
            for (const auto s : {SensorStream::Estimate, SensorStream::LocalPose,
                                 SensorStream::LocalVelocity, SensorStream::Imu,
                                 SensorStream::State, SensorStream::Pose}) {
                driver.statistics().observe(s, now_t);
            }
            test::receiveGroundBackendInputs(sd, sec);
            sd.hover_thrust_estimate_stamp = sec;
            sd.paired_local_pv = SensorData::LocalPv{
                Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                sec, now_t.toNSec(), sd.local_pv_generation, 0.0};
            driver.update(now_t);
        };
        const auto advance_ms = [&](uint64_t ms) {
            t = Time().fromNSec(t.toNSec() + ms * 1000000ULL);
            drive_step(t);
        };

        drive_step(t);
        ASSERT_EQ(driver.controller().flightState(), FlightState::Ready);
        ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, t.toSec()));
        advance_ms(20);
        sd.fcu_mode = "ALTCTL";
        advance_ms(20);
        advance_ms(20);
        sd.fcu_mode = "OFFBOARD";
        advance_ms(20);
        sd.fcu_armed = true;
        advance_ms(20);
        for (int i = 0; i < 6; ++i) {
            sd.local_z = sd.vrpn_z = sd.z = driver.controller().getSetpoint().z;
            advance_ms(20);
        }
        ASSERT_EQ(driver.controller().flightState(), FlightState::Hover);
        ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Track, t.toSec()));
        advance_ms(20);
        ASSERT_EQ(driver.controller().flightState(), FlightState::Custom1);

        // Start 5 ms clock run at exact UTC timestamp t_utc_round_down.
        const uint64_t t0_ns = t_utc_round_down.toNSec();
        PositionTargetIngress init_plan;
        init_plan.position = Eigen::Vector3d(0.0, 0.0, 1.0);
        init_plan.type_mask = kDefaultPvaLocalTypeMask;
        init_plan.coordinate_frame = 1;
        init_plan.header_stamp = t_utc_round_down;
        init_plan.receipt_time = t_utc_round_down;
        ASSERT_EQ(ingestPlannerSetpoint(driver.controller(), init_plan),
                  PlannerSetpointResult::kCached);
        drive_step(t_utc_round_down);
        ASSERT_EQ(driver.controller().flightState(), FlightState::Custom1);

        std::vector<uint64_t> pub_times_ns;
        const auto initial_out = publishedCommand(driver.controller());
        if (backend == TrackingBackend::DFBC ? initial_out.attitude : initial_out.position) {
            pub_times_ns.push_back(t0_ns);
        }
        ASSERT_EQ(pub_times_ns.size(), 1u);
        const auto first_wake = driver.nextWake(false);
        ASSERT_TRUE(first_wake);
        EXPECT_EQ(*first_wake, t0_ns + 10000000ULL);

        uint64_t next_plan_ns = t0_ns + 200000000ULL;
        for (uint64_t step = 1; step <= 400; ++step) {  // 400 * 5 ms = 2.000 s
            const uint64_t now_ns = t0_ns + step * 5000000ULL;
            const Time now_t = Time().fromNSec(now_ns);
            if (now_ns == next_plan_ns) {
                PositionTargetIngress next_plan = init_plan;
                next_plan.header_stamp = now_t;
                next_plan.receipt_time = now_t;
                ASSERT_EQ(ingestPlannerSetpoint(driver.controller(), next_plan),
                          PlannerSetpointResult::kCached);
                next_plan_ns += 200000000ULL;
            }
            drive_step(now_t);
            ASSERT_EQ(driver.controller().flightState(), FlightState::Custom1);
            const auto out = publishedCommand(driver.controller());
            const bool published = (backend == TrackingBackend::DFBC) ? out.attitude : out.position;
            if (published) {
                pub_times_ns.push_back(now_ns);
            }
        }
        // Expect exact 201 publishes (t0 + 200 * 10 ms), EVERY interval == 10,000,000 ns!
        ASSERT_EQ(pub_times_ns.size(), 201u);
        int exact_10ms = 0;
        int non_10ms = 0;
        for (size_t i = 1; i < pub_times_ns.size(); ++i) {
            const uint64_t dt_ns = pub_times_ns[i] - pub_times_ns[i - 1];
            if (dt_ns == 10000000ULL) {
                ++exact_10ms;
            } else {
                ++non_10ms;
            }
        }
        EXPECT_EQ(exact_10ms, 200);
        EXPECT_EQ(non_10ms, 0);
        driver.stop();
    }
}

TEST_F(SmcCustom1RuntimeTest, EffectiveTimeBackendsRejectOlderDuplicatesWithoutPruningPending) {
    // P1 #3: Monotonic/replay rejection must protect DFBC, SMC, and PX4_LOCAL ZeroOrderHold
    // so an older/duplicate packet NEVER prunes newer queued future stages.
    for (const auto backend :
         {TrackingBackend::DFBC, TrackingBackend::SMC, TrackingBackend::PX4_LOCAL}) {
        SCOPED_TRACE(static_cast<int>(backend));
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();

        const auto make_stage = [](double header_s, double receipt_s, double vx) {
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = Time(header_s);
            in.receipt_time = Time(receipt_s);
            return in;
        };

        const double t0 = now_;
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 + 0.20, t0, 0.2)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 + 0.40, t0 + 0.002, 0.4)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);

        // Exact duplicate, older future stage, and expired past stage must ALL be rejected
        // while keeping both queued future stages intact.
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 + 0.40, t0 + 0.010, 0.9)),
                  PlannerSetpointResult::kRejectedEffectiveTime);
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 + 0.20, t0 + 0.010, 0.8)),
                  PlannerSetpointResult::kRejectedEffectiveTime);
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 - 0.50, t0 + 0.010, 0.7)),
                  PlannerSetpointResult::kRejectedEffectiveTime);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 2u);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 + 0.20));
        EXPECT_DOUBLE_EQ(controller_->mpcTrajectoryBuffer().pending().velocity_k.x(), 0.2);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().latestPending().planning_time, Time(t0 + 0.40));
        EXPECT_DOUBLE_EQ(controller_->mpcTrajectoryBuffer().latestPending().velocity_k.x(), 0.4);

        // Genuine simulation clock rewind prunes stale future queue and opens the new epoch cleanly.
        EXPECT_EQ(ingestPlannerSetpoint(*controller_, make_stage(t0 - 4.0, t0 - 4.0, 0.1)),
                  PlannerSetpointResult::kCached);
        ASSERT_EQ(controller_->mpcTrajectoryBuffer().pendingCount(), 1u);
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().pending().planning_time, Time(t0 - 4.0));
        ASSERT_TRUE(promoteTrajectorySample(controller_->mpcTrajectoryBuffer(), Time(t0 - 4.0),
                                            backend, Px4LocalLiftMode::ZeroOrderHold));
        EXPECT_EQ(controller_->mpcTrajectoryBuffer().active().planning_time, Time(t0 - 4.0));
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
    }
}

TEST_F(SmcCustom1RuntimeTest, ProductDefaultDropoutWatchdogAndPostExitDelayedCallbackSafety) {
    // P1 #4: (a) Verify product default max_paired_pva_dropout_s = 0.50 s (1.10 s total at 5 Hz
    // with 3-period braking grace), both with single active segment and with queued future segment.
    for (bool queue_next : {false, true}) {
        SCOPED_TRACE(queue_next);
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        ASSERT_DOUBLE_EQ(cfg.safety.max_paired_pva_dropout_s, 0.50);
        ASSERT_DOUBLE_EQ(cfg.safety.paired_pva_reference_grace_periods, 3.0);
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
            t0, Time(t0).toNSec(), sensor_.local_pv_generation, 0.0};
        PositionTargetIngress s0;
        s0.position = Eigen::Vector3d(0.0, 0.0, 1.0);
        s0.velocity = Eigen::Vector3d(0.5, 0.0, 0.0);
        s0.type_mask = kDefaultPvaLocalTypeMask;
        s0.coordinate_frame = 1;
        s0.header_stamp = s0.receipt_time = Time(t0);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, s0), PlannerSetpointResult::kCached);
        if (queue_next) {
            PositionTargetIngress s1 = s0;
            s1.position = Eigen::Vector3d(0.1, 0.0, 1.0);
            s1.header_stamp = Time(t0 + 0.200);
            s1.receipt_time = Time(t0 + 0.002);
            ASSERT_EQ(ingestPlannerSetpoint(*controller_, s1), PlannerSetpointResult::kCached);
        }
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        const double last_seg_start = queue_next ? (t0 + 0.200) : t0;
        const double expected_exit_s = last_seg_start + 3.0 * 0.200 + 0.500;  // 1.100 s after last start
        double t = now_;
        while (t < expected_exit_s - 0.015) {
            t += 0.010;
            sensor_.paired_local_pv->rx_s = t;
            at(t);
            ASSERT_EQ(state(), state_type::Custom1) << "premature exit at t=" << t;
        }
        // Strictly past 1.10 s from last effective segment start -> escalates Custom1 -> Hover.
        sensor_.paired_local_pv->rx_s = expected_exit_s + 0.005;
        at(expected_exit_s + 0.005);
        EXPECT_EQ(state(), state_type::Hover);
    }

    // P1 #4: (b) Delayed planner callbacks arriving AFTER Custom1State::onExit() while in Hover
    // must be ignored in Hover and must NEVER bypass initial alignment/expiry gates on re-entry.
    {
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(TrackingBackend::PVA_SMC, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        sensor_.paired_local_pv = SensorData::LocalPv{
            Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
            t0, Time(t0).toNSec(), sensor_.local_pv_generation, 0.0};
        PositionTargetIngress seg;
        seg.position = Eigen::Vector3d(0.0, 0.0, 1.0);
        seg.velocity = Eigen::Vector3d(0.4, 0.0, 0.0);
        seg.type_mask = kDefaultPvaLocalTypeMask;
        seg.coordinate_frame = 1;
        seg.header_stamp = seg.receipt_time = Time(t0);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, seg), PlannerSetpointResult::kCached);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        // Exit Custom1 -> Hover; buffer must be completely cleared.
        request(event_type::HOVER_REQUESTED);
        ASSERT_EQ(state(), state_type::Hover);
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
        EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

        // Post-exit misaligned callback arrives while in Hover (far away at x = 4.0 m).
        PositionTargetIngress delayed_misaligned = seg;
        delayed_misaligned.position = Eigen::Vector3d(4.0, 0.0, 1.0);
        delayed_misaligned.header_stamp = Time(now_ + 0.05);
        delayed_misaligned.receipt_time = Time(now_ + 0.005);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, delayed_misaligned),
                  PlannerSetpointResult::kCached);
        at(now_ + 0.02);
        ASSERT_EQ(state(), state_type::Hover);

        // Re-entering Custom1 must NOT jump to x=4.0 m: initial alignment gate holds safe hover.
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
        sensor_.paired_local_pv->rx_s = now_ + 0.06;
        at(now_ + 0.06);
        ASSERT_EQ(state(), state_type::Custom1);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        EXPECT_NEAR(controller_->getSetpoint().x, 0.0, 1e-6);

        // Exit again, inject a post-exit setpoint while in Hover, then let it expire before re-entering Custom1.
        request(event_type::HOVER_REQUESTED);
        ASSERT_EQ(state(), state_type::Hover);
        PositionTargetIngress delayed_expiring = seg;
        delayed_expiring.position = Eigen::Vector3d(0.0, 0.0, 1.0);
        delayed_expiring.header_stamp = delayed_expiring.receipt_time = Time(now_ + 0.005);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, delayed_expiring),
                  PlannerSetpointResult::kCached);
        // Wait 0.70 s (> 3 * 0.20 s grace) in Hover, then re-enter Custom1.
        at(now_ + 0.70);
        ASSERT_EQ(state(), state_type::Hover);
        sensor_.paired_local_pv->rx_s = now_;
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
        at(now_ + 0.02);
        EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
        EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);
    }
}

TEST_F(SmcCustom1RuntimeTest, DfbcUnchangedConfigPreservesAccelerationFilterState) {
    // Q4(b): Calling handleSynchronousAttitudeRateMode() on every tick with unchanged config
    // must NOT reset DfbcGeometricController's acceleration correction LPF when tau > 0.
    start(TrackingBackend::DFBC, Px4LocalLiftMode::ZeroOrderHold);
    ControllerConfig cfg = controller_->getConfig();
    cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
    cfg.dfbc.acceleration_correction_enabled = true;
    cfg.dfbc.acceleration_correction_gain = Eigen::Vector3d(0.5, 0.5, 0.0);
    cfg.dfbc.acceleration_correction_limit = Eigen::Vector3d(3.0, 3.0, 0.0);
    cfg.dfbc.acceleration_correction_filter_tau = 0.05;  // alpha = dt/(tau+dt) = 0.01/0.06 = 1/6
    cfg.nmpc.control_period = 0.010;
    cfg.nmpc.hover_thrust_enabled = true;
    cfg.planning_period = 0.200;
    controller_->setConfig(cfg);
    config_ = controller_->getConfig();
    enterHover();

    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);

    // Feed aligned reference at x=0.4 m while drone stays at x=0.0 m with zero measured acceleration.
    // Constant nominal accel error -> filtered correction must grow across ticks instead of resetting!
    std::vector<double> pitch_rates;
    for (int i = 0; i < 8; ++i) {
        const double t = now_ + 0.010;
        PositionTargetIngress in;
        in.position = Eigen::Vector3d(0.4, 0.0, 1.0);
        in.type_mask = kDefaultPvaLocalTypeMask;
        in.coordinate_frame = 1;
        in.header_stamp = in.receipt_time = Time(t);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
        sensor_.ax = sensor_.ay = sensor_.az = 0.0;
        sensor_.uav_state_estimate_stamp = t;
        at(t);
        ASSERT_EQ(state(), state_type::Custom1);
        const auto out = publishedCommand(*controller_);
        ASSERT_TRUE(out.attitude);
        pitch_rates.push_back(out.attitude_cmd.body_rate_y);
    }
    ASSERT_EQ(pitch_rates.size(), 8u);
    // If configure() reset the LPF every tick, pitch_rates[0] == pitch_rates[1] == ... == pitch_rates[7]!
    EXPECT_GT(std::abs(pitch_rates[1]), std::abs(pitch_rates[0]) + 1e-4);
    EXPECT_GT(std::abs(pitch_rates[5]), std::abs(pitch_rates[1]) + 1e-4);

    // Real runtime config update must still take effect cleanly.
    cfg.dfbc.acceleration_correction_enabled = false;
    controller_->setConfig(cfg);
    const double t_next = now_ + 0.010;
    PositionTargetIngress in;
    in.position = Eigen::Vector3d(0.4, 0.0, 1.0);
    in.type_mask = kDefaultPvaLocalTypeMask;
    in.coordinate_frame = 1;
    in.header_stamp = in.receipt_time = Time(t_next);
    ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
    sensor_.uav_state_estimate_stamp = t_next;
    at(t_next);
    const auto out_disabled = publishedCommand(*controller_);
    ASSERT_TRUE(out_disabled.attitude);
    EXPECT_LT(std::abs(out_disabled.attitude_cmd.body_rate_y), std::abs(pitch_rates[7]) - 1e-4);
}

TEST_F(SmcCustom1RuntimeTest,
       ClockRewindResetsPublishScheduleAndPhysicalEffectiveBackendsSurviveBackwardSteps) {
    // Subtest A: Simulation /clock rewind (100 -> 96 s) must reset Custom1State's publish
    // schedule immediately so output resumes on the very first rewound tick and keeps exact
    // 10 ms cadence (zero 4 s stall waiting to catch 100.010 s).
    for (const auto backend : {TrackingBackend::DFBC, TrackingBackend::SMC,
                               TrackingBackend::PVA_SMC, TrackingBackend::PX4_LOCAL}) {
        SCOPED_TRACE(static_cast<int>(backend));
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
        cfg.dfbc.position_natural_frequency = Eigen::Vector3d(2.4, 2.4, 2.2);
        cfg.dfbc.velocity_integral_gain = Eigen::Vector3d(2.0, 2.0, 0.5);
        cfg.dfbc.velocity_integral_limit = Eigen::Vector3d(2.5, 2.5, 1.5);
        cfg.nmpc.control_period = 0.010;
        cfg.nmpc.hover_thrust_enabled = true;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double t0 = now_;
        const auto send_ref = [&](double stamp_s, double receipt_s, double vx) {
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = Time(stamp_s);
            in.receipt_time = Time(receipt_s);
            return ingestPlannerSetpoint(*controller_, in);
        };
        const auto refresh_sim = [&](double t) {
            sensor_.hover_thrust_estimate_stamp = t;
            if (usesPairedPvaTracking(backend)) {
                sensor_.paired_local_pv = SensorData::LocalPv{
                    Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                    t, Time(t).toNSec(), sensor_.local_pv_generation, 0.0};
            }
        };

        refresh_sim(t0);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);

        // Publish normally at t0 + 0.01, +0.02, +0.05 so last_publish_ns_ is anchored at >100 s.
        for (const double dt : {0.01, 0.02, 0.05}) {
            const double t = t0 + dt;
            refresh_sim(t);
            ASSERT_EQ(send_ref(t, t, 0.5), PlannerSetpointResult::kCached);
            at(t);
            ASSERT_EQ(state(), state_type::Custom1);
        }
        const auto pre_out = publishedCommand(*controller_);
        ASSERT_TRUE(backend == TrackingBackend::DFBC ? pre_out.attitude : pre_out.position);
        if (backend == TrackingBackend::DFBC) {
            EXPECT_GT(pre_out.attitude_cmd.body_rate_y, 0.1);
        }

        // Rewind sim clock backwards by -4.0 s (e.g., 100.xx -> 96.000 s).
        // For DFBC, send an exact zero-error hover reference immediately after rewind to prove
        // the prior epoch's accumulated velocity integral was cleared by resetState() (omega_cmd == 0).
        const double t_rewind = t0 - 4.0;
        refresh_sim(t_rewind);
        const double rewind_vx = (backend == TrackingBackend::DFBC) ? 0.0 : 0.3;
        ASSERT_EQ(send_ref(t_rewind, t_rewind, rewind_vx), PlannerSetpointResult::kCached);
        at(t_rewind);
        ASSERT_EQ(state(), state_type::Custom1);
        const auto rewind_out = publishedCommand(*controller_);
        ASSERT_TRUE(backend == TrackingBackend::DFBC ? rewind_out.attitude : rewind_out.position)
            << "stalled after sim clock rewind";
        if (backend == TrackingBackend::DFBC) {
            EXPECT_NEAR(rewind_out.attitude_cmd.body_rate_x, 0.0, 1e-12);
            EXPECT_NEAR(rewind_out.attitude_cmd.body_rate_y, 0.0, 1e-12);
            EXPECT_NEAR(rewind_out.attitude_cmd.body_rate_z, 0.0, 1e-12);
        }
        if (backend == TrackingBackend::PVA_SMC || backend == TrackingBackend::PX4_LOCAL) {
            EXPECT_DOUBLE_EQ(rewind_out.position_cmd.vx, 0.3);
        }

        // Next wake must be immediately at +10 ms (or +33.333 ms for PX4_LOCAL), NEVER stuck at 100 s!
        const auto wake_ns = controller_->nextWakeNs();
        ASSERT_TRUE(wake_ns);
        const uint64_t expected_period_ns =
            (backend == TrackingBackend::PX4_LOCAL) ? 33333333ULL : 10000000ULL;
        EXPECT_LE(*wake_ns, Time(t_rewind).toNSec() + expected_period_ns + 1000ULL);

        // Verify immediate 10 ms output cadence continues cleanly in the rewound epoch.
        if (backend != TrackingBackend::PX4_LOCAL) {
            for (int k = 1; k <= 5; ++k) {
                const double tk = t_rewind + 0.010 * static_cast<double>(k);
                refresh_sim(tk);
                at(tk);
                ASSERT_EQ(state(), state_type::Custom1);
                const auto out = publishedCommand(*controller_);
                ASSERT_TRUE(backend == TrackingBackend::DFBC ? out.attitude : out.position)
                    << "missed 10 ms publish k=" << k << " after rewind";
            }
        }
    }

    // Subtest B: Physical DFBC, SMC, and PX4_LOCAL ZeroOrderHold must survive BOTH shared and
    // receiver-only backward (-4.0 s) wall-clock steps seamlessly via steady-stage projection.
    for (const auto backend :
         {TrackingBackend::DFBC, TrackingBackend::SMC, TrackingBackend::PX4_LOCAL}) {
        for (bool shared_step : {true, false}) {
            SCOPED_TRACE(testing::Message()
                         << "backend=" << static_cast<int>(backend)
                         << " shared_step=" << shared_step);
            sensor_ = SensorData{};
            SetUp();
            now_ = 1000.0;
            start(backend, Px4LocalLiftMode::ZeroOrderHold);
            ControllerConfig cfg = controller_->getConfig();
            cfg.planning_period = 0.200;
            cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
            cfg.nmpc.control_period = 0.010;
            cfg.nmpc.hover_thrust_enabled = true;
            controller_->setConfig(cfg);
            config_ = controller_->getConfig();
            enterHover();

            const double wall0 = now_;
            const double mono0 = 50.0;
            sensor_.current_monotonic_s = mono0;
            sensor_.hover_thrust_estimate_stamp = wall0;
            request(event_type::TRAJECTORY_TRACKING_REQUESTED);
            ASSERT_EQ(state(), state_type::Custom1);

            const auto step_phys = [&](double dt, double wall_step, double header_step, double vx) {
                const double wall = wall0 + dt + wall_step;
                const double header = wall0 + dt + header_step;
                const double mono = mono0 + dt;
                sensor_.current_monotonic_s = mono;
                sensor_.hover_thrust_estimate_stamp = wall;
                PositionTargetIngress in;
                in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
                in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
                in.type_mask = kDefaultPvaLocalTypeMask;
                in.coordinate_frame = 1;
                in.header_stamp = Time(header);
                in.receipt_time = Time(wall);
                in.steady_receipt_s = mono;
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
                at(wall);
                ASSERT_EQ(state(), state_type::Custom1);
            };

            step_phys(0.01, 0.0, 0.0, 0.4);
            step_phys(0.05, 0.0, 0.0, 0.4);
            const auto before_step = publishedCommand(*controller_);
            ASSERT_TRUE(backend == TrackingBackend::DFBC ? before_step.attitude : before_step.position);

            // Backward -4.0 s wall-clock step (either shared host+planner step or receiver-only step).
            const double header_shift = shared_step ? -4.0 : 0.0;
            step_phys(0.09, -4.0, header_shift, 0.6);
            const auto after_step = publishedCommand(*controller_);
            ASSERT_TRUE(backend == TrackingBackend::DFBC ? after_step.attitude : after_step.position);
            if (backend == TrackingBackend::PX4_LOCAL) {
                EXPECT_DOUBLE_EQ(after_step.position_cmd.vx, 0.6);
            }
            // Subsequent step continues cleanly on the steady clock.
            step_phys(0.13, -4.0, header_shift, 0.7);
            const auto after_step2 = publishedCommand(*controller_);
            ASSERT_TRUE(backend == TrackingBackend::DFBC ? after_step2.attitude
                                                         : after_step2.position);
            if (backend == TrackingBackend::PX4_LOCAL) {
                EXPECT_DOUBLE_EQ(after_step2.position_cmd.vx, 0.7);
            }
        }
    }
}

TEST_F(SmcCustom1RuntimeTest,
       PostExitFenceBlocksOldMissionDelayedCallbacksWhileAllowingPrestaging) {
    // Verify pre-exit delayed callback fence across BOTH simulation and physical steady clock
    // for PVA_SMC, DFBC, and PX4_LOCAL Legacy:
    //  1. Pre-exit receipt delayed callback (aligned, even with future header) -> REJECTED;
    //  2. Post-exit receipt with pre-exit header_stamp (aligned, inside window) -> REJECTED;
    //  3. Legitimate post-exit prestaging while in Hover -> ACCEPTED & tracks cleanly on re-entry;
    //  4. Sim clock rewind after onExit() lifts the old-epoch exit fence cleanly.
    for (const auto backend :
         {TrackingBackend::PVA_SMC, TrackingBackend::DFBC, TrackingBackend::PX4_LOCAL}) {
        for (bool physical : {false, true}) {
            SCOPED_TRACE(testing::Message()
                         << "backend=" << static_cast<int>(backend)
                         << " physical=" << physical);
            sensor_ = SensorData{};
            SetUp();
            now_ = 200.0;
            const auto lift_mode = (backend == TrackingBackend::PX4_LOCAL)
                                       ? Px4LocalLiftMode::Legacy
                                       : Px4LocalLiftMode::ZeroOrderHold;
            start(backend, lift_mode);
            ControllerConfig cfg = controller_->getConfig();
            cfg.planning_period = 0.200;
            cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
            cfg.nmpc.control_period = 0.010;
            cfg.nmpc.hover_thrust_enabled = true;
            controller_->setConfig(cfg);
            config_ = controller_->getConfig();
            enterHover();

            const double t0 = now_;
            const double mono_offset = 150.0;
            const auto sync_sensors = [&](double t) {
                sensor_.hover_thrust_estimate_stamp = t;
                if (physical) {
                    sensor_.current_monotonic_s = t - mono_offset;
                }
                if (usesPairedPvaTracking(backend)) {
                    sensor_.paired_local_pv = SensorData::LocalPv{
                        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                        t, Time(t).toNSec(), sensor_.local_pv_generation,
                        physical ? (t - mono_offset) : 0.0};
                }
            };
            const auto make_aligned = [&](double header_s, double receipt_s, double vx) {
                PositionTargetIngress in;
                in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
                in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
                in.type_mask = kDefaultPvaLocalTypeMask;
                in.coordinate_frame = 1;
                in.header_stamp = Time(header_s);
                in.receipt_time = Time(receipt_s);
                if (physical) {
                    in.steady_receipt_s = receipt_s - mono_offset;
                }
                return in;
            };

            sync_sensors(t0);
            if (backend != TrackingBackend::DFBC) {
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_aligned(t0, t0, 0.4)),
                          PlannerSetpointResult::kCached);
            }
            request(event_type::TRAJECTORY_TRACKING_REQUESTED);
            ASSERT_EQ(state(), state_type::Custom1);
            sync_sensors(now_ + 0.02);
            if (backend == TrackingBackend::DFBC) {
                ASSERT_EQ(ingestPlannerSetpoint(*controller_,
                                                make_aligned(now_ + 0.02, now_ + 0.02, 0.4)),
                          PlannerSetpointResult::kCached);
            }
            at(now_ + 0.02);
            ASSERT_EQ(state(), state_type::Custom1);

            // Exit Custom1 -> Hover; records the exit fence at t_exit.
            sync_sensors(now_ + 0.02);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_ + 0.02));
            at(now_ + 0.02);
            ASSERT_EQ(state(), state_type::Hover);
            const double t_exit = now_;
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            // 1. Old-mission delayed callback received BEFORE exit (aligned pose, future stamp!)
            //    must be REJECTED and cannot repopulate the buffer.
            EXPECT_EQ(ingestPlannerSetpoint(
                          *controller_, make_aligned(t_exit + 0.050, t_exit - 0.002, 0.9)),
                      PlannerSetpointResult::kRejectedEffectiveTime);
            EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            // 2. Old-mission delayed callback arriving slightly AFTER exit with a pre-exit
            //    header_stamp (aligned pose, still inside 200 ms window) must be REJECTED for
            //    effective-time backends.
            if (usesStageEffectiveTime(backend, lift_mode)) {
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_, make_aligned(t_exit - 0.010, t_exit + 0.005, 0.8)),
                          PlannerSetpointResult::kRejectedEffectiveTime);
                EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());
            }

            // Re-entering Custom1 right now (with no legitimate post-exit setpoint) must hold
            // safe zero-velocity hover (zero motion commanded from blocked callbacks).
            sync_sensors(t_exit + 0.010);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_exit + 0.010));
            at(t_exit + 0.010);
            ASSERT_EQ(state(), state_type::Custom1);
            sync_sensors(t_exit + 0.055);
            at(t_exit + 0.055);
            ASSERT_EQ(state(), state_type::Custom1);
            EXPECT_EQ(controller_->getSetpoint().type_mask, kHoverPositionVelocityTypeMask);
            EXPECT_DOUBLE_EQ(controller_->getSetpoint().vx, 0.0);

            // Exit to Hover again at t_exit2 and verify legitimate post-exit prestaging works!
            sync_sensors(t_exit + 0.070);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit + 0.070));
            at(t_exit + 0.070);
            ASSERT_EQ(state(), state_type::Hover);
            const double t_exit2 = now_;

            if (backend != TrackingBackend::DFBC) {
                // Prestage a brand-new Mission 2 setpoint strictly after t_exit2 while in Hover.
                const double t_pre = t_exit2 + 0.010;
                const double t_eff = (lift_mode == Px4LocalLiftMode::Legacy) ? t_pre : (t_exit2 + 0.050);
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_aligned(t_eff, t_pre, 0.6)),
                          PlannerSetpointResult::kCached);
                EXPECT_TRUE(controller_->mpcTrajectoryBuffer().hasPending());
                sync_sensors(t_pre + 0.010);
                at(t_pre + 0.010);
                ASSERT_EQ(state(), state_type::Hover);

                // Re-enter Custom1 and confirm Mission 2 tracks smoothly!
                sync_sensors(t_exit2 + 0.060);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_exit2 + 0.060));
                at(t_exit2 + 0.060);
                ASSERT_EQ(state(), state_type::Custom1);
                sync_sensors(t_exit2 + 0.095);
                at(t_exit2 + 0.095);
                ASSERT_EQ(state(), state_type::Custom1);
                const auto out = publishedCommand(*controller_);
                ASSERT_TRUE(out.position);
                EXPECT_EQ(out.position_cmd.type_mask, kDefaultPvaLocalTypeMask);
                EXPECT_DOUBLE_EQ(out.position_cmd.vx, 0.6);
            } else {
                // Streaming DFBC clears buffer on onEnter(), then accepts fresh post-exit refs.
                sync_sensors(t_exit2 + 0.020);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_exit2 + 0.020));
                at(t_exit2 + 0.020);
                ASSERT_EQ(state(), state_type::Custom1);
                const double t_new = t_exit2 + 0.030;
                sync_sensors(t_new);
                ASSERT_EQ(ingestPlannerSetpoint(*controller_, make_aligned(t_new, t_new, 0.6)),
                          PlannerSetpointResult::kCached);
                at(t_new);
                ASSERT_TRUE(publishedCommand(*controller_).attitude);
            }

            // 4. Simulation /clock rewind after onExit() lifts the old-epoch fence cleanly.
            if (!physical) {
                sync_sensors(now_ + 0.020);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_ + 0.020));
                at(now_ + 0.020);
                ASSERT_EQ(state(), state_type::Hover);
                const double t_rewound = now_ - 10.0;
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_, make_aligned(t_rewound, t_rewound, 0.2)),
                          PlannerSetpointResult::kCached);
            }
        }
    }

    // 5. Combined physical exit -> re-entry -> receiver-only forward (+4.0 s) wall step:
    //    after exiting Custom1 at (wall=100, steady=50) and re-entering with (100.1 / 50.1),
    //    a receiver-only +4.0 s wall jump at (receipt=104.3, steady=50.3, header=100.3) has
    //    raw steady estimate 46.3 <= 50.0, which MUST be projected to 50.3 BEFORE the exit
    //    stage fence runs so continuous tracking survives the forward wall step.
    for (const auto backend : {TrackingBackend::PVA_SMC, TrackingBackend::DFBC,
                               TrackingBackend::SMC, TrackingBackend::PX4_LOCAL}) {
        SCOPED_TRACE(static_cast<int>(backend));
        sensor_ = SensorData{};
        SetUp();
        now_ = 100.0;
        start(backend, Px4LocalLiftMode::ZeroOrderHold);
        ControllerConfig cfg = controller_->getConfig();
        cfg.planning_period = 0.200;
        cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
        cfg.nmpc.control_period = 0.010;
        cfg.nmpc.hover_thrust_enabled = true;
        controller_->setConfig(cfg);
        config_ = controller_->getConfig();
        enterHover();

        const double wall_exit_base = now_;
        const double mono_exit_base = 50.0;
        const auto sync_phys = [&](double wall_s, double mono_s) {
            sensor_.current_monotonic_s = mono_s;
            sensor_.hover_thrust_estimate_stamp = wall_s;
            if (usesPairedPvaTracking(backend)) {
                sensor_.paired_local_pv = SensorData::LocalPv{
                    Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                    wall_s, Time(wall_s).toNSec(), sensor_.local_pv_generation, mono_s};
            }
        };
        const auto make_phys = [&](double header_s, double receipt_s, double steady_s, double vx) {
            PositionTargetIngress in;
            in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
            in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
            in.type_mask = kDefaultPvaLocalTypeMask;
            in.coordinate_frame = 1;
            in.header_stamp = Time(header_s);
            in.receipt_time = Time(receipt_s);
            in.steady_receipt_s = steady_s;
            return in;
        };

        // Enter Custom1 then exit at (wall_exit_base, mono_exit_base) to arm exit fence.
        sync_phys(wall_exit_base, mono_exit_base);
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
        const double t_exit_wall = now_ + 0.02;
        const double t_exit_mono = mono_exit_base + 0.02;
        sync_phys(t_exit_wall, t_exit_mono);
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit_wall));
        at(t_exit_wall);
        ASSERT_EQ(state(), state_type::Hover);

        // Re-enter Custom1 and establish Mission 2 at +0.10 s (wall = exit+0.10, steady = exit+0.10).
        const double t_re_wall = t_exit_wall + 0.10;
        const double t_re_mono = t_exit_mono + 0.10;
        sync_phys(t_re_wall, t_re_mono);
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_re_wall));
        at(t_re_wall);
        ASSERT_EQ(state(), state_type::Custom1);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_,
                                        make_phys(t_re_wall, t_re_wall, t_re_mono, 0.4)),
                  PlannerSetpointResult::kCached);
        at(t_re_wall);
        ASSERT_EQ(state(), state_type::Custom1);

        // Receiver-only +4.0 s forward wall step: receipt = exit+0.30+4.0, steady = exit+0.30,
        // sender header = exit+0.30 -> raw steady = exit+0.30 - 4.0 < exit_mono, projected = exit+0.30!
        const double t_step_header = t_exit_wall + 0.30;
        const double t_step_receipt = t_step_header + 4.0;
        const double t_step_mono = t_exit_mono + 0.30;
        sync_phys(t_step_receipt, t_step_mono);
        ASSERT_EQ(ingestPlannerSetpoint(
                      *controller_, make_phys(t_step_header, t_step_receipt, t_step_mono, 0.7)),
                  PlannerSetpointResult::kCached);
        at(t_step_receipt);
        ASSERT_EQ(state(), state_type::Custom1);
        const auto out = publishedCommand(*controller_);
        ASSERT_TRUE(backend == TrackingBackend::DFBC ? out.attitude : out.position);
        if (backend == TrackingBackend::PVA_SMC || backend == TrackingBackend::PX4_LOCAL) {
            EXPECT_DOUBLE_EQ(out.position_cmd.vx, 0.7);
        }
    }
}

TEST_F(SmcCustom1RuntimeTest, DfbcOptionAIntegralConfigLifecycleAndFallbackReset) {
    // 1. readControllerConfig parses valid velocity_integral_gain/limit and rejects invalid values.
    {
        std::map<std::string, ControllerParameterValue> kv;
        kv["world_boundary_json"] = std::string("null");
        kv["tracking_backend"] = std::string("dfbc");
        kv["dfbc/position_natural_frequency"] = std::vector<double>{2.4, 2.4, 2.2};
        kv["dfbc/velocity_integral_gain"] = std::vector<double>{2.0, 2.0, 0.5};
        kv["dfbc/velocity_integral_limit"] = std::vector<double>{2.5, 2.5, 1.5};
        ControllerParameters params(
            [&](const std::string& key, ControllerParameterValue& out) {
                auto it = kv.find(key);
                if (it == kv.end() || it->second.index() != out.index()) return false;
                out = it->second;
                return true;
            },
            [](bool, const std::string&) {});
        const ControllerConfig parsed = readControllerConfig(params);
        EXPECT_TRUE(parsed.dfbc.position_natural_frequency.isApprox(Eigen::Vector3d(2.4, 2.4, 2.2)));
        EXPECT_TRUE(parsed.dfbc.velocity_integral_gain.isApprox(Eigen::Vector3d(2.0, 2.0, 0.5)));
        EXPECT_TRUE(parsed.dfbc.velocity_integral_limit.isApprox(Eigen::Vector3d(2.5, 2.5, 1.5)));

        kv["dfbc/velocity_integral_gain"] = std::vector<double>{-1.0, 2.0, 0.5};
        kv["dfbc/velocity_integral_limit"] =
            std::vector<double>{std::numeric_limits<double>::quiet_NaN(), 2.5, 1.5};
        const ControllerConfig fallback = readControllerConfig(params);
        EXPECT_TRUE(fallback.dfbc.velocity_integral_gain.isZero(0.0));
        EXPECT_TRUE(fallback.dfbc.velocity_integral_limit.isZero(0.0));
    }

    // 2. End-to-end streaming DFBC with Option A: integral accumulates across unchanged-config
    //    ticks, resets cleanly on stale-stream fallback hold, and resets cleanly on onExit().
    start(TrackingBackend::DFBC, Px4LocalLiftMode::ZeroOrderHold);
    ControllerConfig cfg = controller_->getConfig();
    cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
    cfg.dfbc.position_natural_frequency = Eigen::Vector3d(2.4, 2.4, 2.2);
    cfg.dfbc.position_damping_ratio = Eigen::Vector3d(0.9, 0.9, 1.0);
    cfg.dfbc.velocity_integral_gain = Eigen::Vector3d(2.0, 2.0, 0.5);
    cfg.dfbc.velocity_integral_limit = Eigen::Vector3d(2.5, 2.5, 1.5);
    cfg.dfbc.acceleration_correction_enabled = false;
    cfg.safety.acc_saturation_xy = 6.0;
    cfg.safety.acc_saturation_z = 4.5;
    cfg.nmpc.control_period = 0.010;
    cfg.nmpc.hover_thrust_enabled = true;
    cfg.planning_period = 0.200;
    controller_->setConfig(cfg);
    config_ = controller_->getConfig();
    enterHover();

    request(event_type::TRAJECTORY_TRACKING_REQUESTED);
    ASSERT_EQ(state(), state_type::Custom1);

    auto feed_and_tick = [&](double t, double ref_x, PublishedCommand& out) {
        PositionTargetIngress in;
        in.position = Eigen::Vector3d(ref_x, 0.0, 1.0);
        in.type_mask = kDefaultPvaLocalTypeMask;
        in.coordinate_frame = 1;
        in.header_stamp = in.receipt_time = Time(t);
        ASSERT_EQ(ingestPlannerSetpoint(*controller_, in), PlannerSetpointResult::kCached);
        sensor_.uav_state_estimate_stamp = t;
        sensor_.hover_thrust_estimate_stamp = t;
        at(t);
        ASSERT_EQ(state(), state_type::Custom1);
        out = publishedCommand(*controller_);
    };

    std::vector<double> pitch_rates;
    for (int i = 0; i < 6; ++i) {
        PublishedCommand out;
        feed_and_tick(now_ + 0.010, 0.3, out);
        ASSERT_TRUE(out.attitude);
        pitch_rates.push_back(out.attitude_cmd.body_rate_y);
    }
    // Integral accumulates across unchanged-config ticks.
    EXPECT_GT(pitch_rates[1], pitch_rates[0] + 1e-3);
    EXPECT_GT(pitch_rates[5], pitch_rates[1] + 5e-3);

    // Let planner stream go stale (> planning_period = 0.200 s) -> fallback hold resets DFBC state!
    const double t_stale = now_ + 0.250;
    sensor_.uav_state_estimate_stamp = t_stale;
    sensor_.hover_thrust_estimate_stamp = t_stale;
    at(t_stale);
    ASSERT_EQ(state(), state_type::Custom1);
    const auto hold_out = publishedCommand(*controller_);
    ASSERT_TRUE(hold_out.position);
    EXPECT_FALSE(hold_out.attitude);

    // Resume fresh stream at x=0.3 -> first attitude-rate output MUST match fresh tick-0 (zero integral)!
    PublishedCommand resumed;
    feed_and_tick(now_ + 0.010, 0.3, resumed);
    ASSERT_TRUE(resumed.attitude);
    EXPECT_NEAR(resumed.attitude_cmd.body_rate_y, pitch_rates[0], 1e-9);

    // Accumulate again, exit Custom1 -> Hover -> re-enter Custom1 -> must also restart at zero integral!
    PublishedCommand resumed2;
    feed_and_tick(now_ + 0.010, 0.3, resumed2);
    ASSERT_TRUE(resumed2.attitude);
    EXPECT_GT(resumed2.attitude_cmd.body_rate_y, pitch_rates[0] + 1e-3);

    ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_ + 0.010));
    at(now_ + 0.010);
    ASSERT_EQ(state(), state_type::Hover);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_ + 0.020));
    at(now_ + 0.020);
    ASSERT_EQ(state(), state_type::Custom1);

    PublishedCommand reentered;
    feed_and_tick(now_ + 0.010, 0.3, reentered);
    ASSERT_TRUE(reentered.attitude);
    EXPECT_NEAR(reentered.attitude_cmd.body_rate_y, pitch_rates[0], 1e-9);
}

TEST_F(SmcCustom1RuntimeTest,
       BackwardWallStepAcrossExitRejectsOldPacketAndPreservesPrestaging) {
    // Physical hardware clock-step guard (#1981) across all 5 effective-time backends
    // (PVA_SMC, PVA_PD, DFBC, SMC, PX4_LOCAL ZeroOrderHold):
    //   1. Exit Custom1 at (wall, steady), then both clocks step backward -4.0 s.
    //      A delayed pre-exit packet (H = exit - 10 ms) AND a pre-exit future-staged
    //      packet (H = exit + 190 ms) arriving before any new-epoch stage MUST be
    //      rejected instead of occupying the 5 s staging window and rejecting 20 fresh
    //      5 Hz stages.
    //   2. Re-enter Custom1 and feed 20 fresh 5 Hz stages (including t_{k+1} staged
    //      +200 ms ahead with +10 ms Chrony skew, plus interleaved delayed pre-exit
    //      packets H = exit - 5 ms and H = exit + 190 ms): interleaved pre-exit
    //      packets MUST be rejected while ALL 20 fresh stages are accepted and tracked.
    //   3. Ordinary 3.5 s prestaging with NO backward step (exact 0 s and -5 ms normal
    //      Chrony slew) MUST remain accepted and activate cleanly on schedule.
    //   4. Post-backward-step 3.5 s prestaging recovers cleanly once outside the
    //      pre-exit ambiguity window (after overlap clears on -4 s step, immediately
    //      on -100 s step, and 1 h later on -3600 s step).
    //   5. Receiver-only -4.0 s backward step during an established Mission 2 stream
    //      MUST continue accepting both present-time and +3.5 s staged sender packets.
    const std::array<TrackingBackend, 5> backends = {
        TrackingBackend::PVA_SMC, TrackingBackend::PVA_PD, TrackingBackend::DFBC,
        TrackingBackend::SMC, TrackingBackend::PX4_LOCAL};

    for (const auto backend : backends) {
        // Test both small wall time (100 s) and real Unix epoch (1.797e9 s) on PVA_SMC
        // to prove exact nanosecond subtraction has zero double ULP drift.
        const std::vector<double> wall_bases =
            (backend == TrackingBackend::PVA_SMC)
                ? std::vector<double>{100.0, 1797000100.0}
                : std::vector<double>{100.0};
        for (const double wall_base : wall_bases) {
            SCOPED_TRACE(testing::Message()
                         << "backend=" << static_cast<int>(backend)
                         << " wall_base=" << wall_base);
            sensor_ = SensorData{};
            SetUp();
            now_ = wall_base;
            start(backend, Px4LocalLiftMode::ZeroOrderHold);
            ControllerConfig cfg = controller_->getConfig();
            cfg.planning_period = 0.200;
            cfg.dfbc.reference_source = DfbcReferenceSource::PLANNER_SETPOINT;
            cfg.nmpc.control_period = 0.010;
            cfg.nmpc.hover_thrust_enabled = true;
            controller_->setConfig(cfg);
            config_ = controller_->getConfig();
            enterHover();

            const auto sync_phys = [&](double wall_s, double mono_s) {
                sensor_.current_monotonic_s = mono_s;
                sensor_.hover_thrust_estimate_stamp = wall_s;
                sensor_.uav_state_estimate_stamp = wall_s;
                if (usesPairedPvaTracking(backend)) {
                    sensor_.paired_local_pv = SensorData::LocalPv{
                        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero(),
                        wall_s, Time(wall_s).toNSec(), sensor_.local_pv_generation, mono_s};
                }
            };
            const auto make_phys = [&](double header_s, double receipt_s, double steady_s,
                                       double vx) {
                PositionTargetIngress in;
                in.position = Eigen::Vector3d(0.0, 0.0, 1.0);
                in.velocity = Eigen::Vector3d(vx, 0.0, 0.0);
                in.type_mask = kDefaultPvaLocalTypeMask;
                in.coordinate_frame = 1;
                in.header_stamp = Time(header_s);
                in.receipt_time = Time(receipt_s);
                in.steady_receipt_s = steady_s;
                return in;
            };

            // Arm Custom1 exit fence at (t_exit_wall, t_exit_mono = 50.0).
            const double t_enter_wall = now_;
            const double t_enter_mono = 49.98;
            sync_phys(t_enter_wall, t_enter_mono);
            request(event_type::TRAJECTORY_TRACKING_REQUESTED);
            ASSERT_EQ(state(), state_type::Custom1);

            const double t_exit_wall = now_ + 0.02;
            const double t_exit_mono = 50.0;
            sync_phys(t_exit_wall, t_exit_mono);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit_wall));
            at(t_exit_wall);
            ASSERT_EQ(state(), state_type::Hover);
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
            ASSERT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            // 1. Both clocks step backward -4.0 s: (exit_wall - 4.0 + 0.005, 50.005).
            //    Delayed pre-exit packet (exit_wall - 0.010, vx = 0.9) and pre-exit
            //    future-staged k+1 packet (exit_wall + 0.190, vx = 0.85) MUST be rejected.
            const double stepped_wall_0 = t_exit_wall - 4.0 + 0.005;
            const double stepped_mono_0 = t_exit_mono + 0.005;
            sync_phys(stepped_wall_0, stepped_mono_0);
            EXPECT_EQ(ingestPlannerSetpoint(
                          *controller_,
                          make_phys(t_exit_wall - 0.010, stepped_wall_0, stepped_mono_0, 0.9)),
                      PlannerSetpointResult::kRejectedEffectiveTime);
            EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
            EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            EXPECT_EQ(ingestPlannerSetpoint(
                          *controller_,
                          make_phys(t_exit_wall + 0.190, stepped_wall_0, stepped_mono_0, 0.85)),
                      PlannerSetpointResult::kRejectedEffectiveTime);
            EXPECT_FALSE(controller_->mpcTrajectoryBuffer().active().is_valid);
            EXPECT_FALSE(controller_->mpcTrajectoryBuffer().hasPending());

            // 2. Re-enter Custom1 on the stepped clock and feed 20 fresh 5 Hz stages
            //    (period k + next period k+1 with +10 ms Chrony skew on stage 0), plus
            //    interleaved delayed pre-exit packets after stage 0 is active.
            const double t_reenter_wall = t_exit_wall - 4.0 + 0.008;
            const double t_reenter_mono = t_exit_mono + 0.008;
            sync_phys(t_reenter_wall, t_reenter_mono);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_reenter_wall));
            at(t_reenter_wall);
            ASSERT_EQ(state(), state_type::Custom1);

            const double fresh_wall_base = t_exit_wall - 4.0 + 0.010;
            const double fresh_mono_base = t_exit_mono + 0.010;
            for (int k = 0; k < 20; ++k) {
                const double t_wall = fresh_wall_base + k * 0.200;
                const double t_mono = fresh_mono_base + k * 0.200;
                const double fresh_vx = 0.25 + 0.01 * k;
                sync_phys(t_wall, t_mono);
                ASSERT_EQ(ingestPlannerSetpoint(
                              *controller_, make_phys(t_wall, t_wall, t_mono, fresh_vx)),
                          PlannerSetpointResult::kCached)
                    << "fresh stage k=" << k;
                // Advance tick 2 ms past stage boundary so double quantization at 1.797e9 s
                // (~238 ns ULP) does not tick ahead of the stage activation timestamp.
                sync_phys(t_wall + 0.002, t_mono + 0.002);
                at(t_wall + 0.002);
                ASSERT_EQ(state(), state_type::Custom1);
                const auto out = publishedCommand(*controller_);
                ASSERT_TRUE(backend == TrackingBackend::DFBC ? out.attitude : out.position)
                    << "fresh stage k=" << k;
                if (backend == TrackingBackend::PVA_SMC ||
                    backend == TrackingBackend::PVA_PD ||
                    backend == TrackingBackend::PX4_LOCAL) {
                    EXPECT_DOUBLE_EQ(out.position_cmd.vx, fresh_vx);
                }
                if (k == 0) {
                    // Interleaved delayed pre-exit packets arriving AFTER stage 0 established
                    // the new stepped epoch MUST still be rejected.
                    EXPECT_EQ(ingestPlannerSetpoint(
                                  *controller_,
                                  make_phys(t_exit_wall - 0.005, t_wall + 0.005,
                                            t_mono + 0.005, 0.9)),
                              PlannerSetpointResult::kRejectedEffectiveTime);
                    EXPECT_EQ(ingestPlannerSetpoint(
                                  *controller_,
                                  make_phys(t_exit_wall + 0.190, t_wall + 0.006,
                                            t_mono + 0.006, 0.85)),
                              PlannerSetpointResult::kRejectedEffectiveTime);
                    // Fresh t_{k+1} staged +0.200 s ahead with +10 ms sender Chrony skew
                    // (lead = +0.210 s <= 0.250 s) MUST be accepted cleanly.
                    if (backend != TrackingBackend::DFBC) {
                        const double t_next_stage = fresh_wall_base + 0.200;
                        // Receipt 10 ms early (skew) -> raw lead = 0.200 + 0.010 = 0.210 s.
                        EXPECT_EQ(ingestPlannerSetpoint(
                                      *controller_,
                                      make_phys(t_next_stage, t_wall - 0.010, t_mono + 0.008,
                                                0.26)),
                                  PlannerSetpointResult::kCached);
                        // Promote k=1 cleanly on the next period tick (+2 ms past boundary).
                        const double t1_wall = fresh_wall_base + 0.200 + 0.002;
                        const double t1_mono = fresh_mono_base + 0.200 + 0.002;
                        sync_phys(t1_wall, t1_mono);
                        at(t1_wall);
                        ASSERT_EQ(state(), state_type::Custom1);
                        const auto out1 = publishedCommand(*controller_);
                        ASSERT_TRUE(out1.position);
                        if (backend == TrackingBackend::PVA_SMC ||
                            backend == TrackingBackend::PVA_PD ||
                            backend == TrackingBackend::PX4_LOCAL) {
                            EXPECT_DOUBLE_EQ(out1.position_cmd.vx, 0.26);
                        }
                        ++k;
                    }
                }
            }

            // 3. Ordinary 3.5 s prestaging preserved when NO backward step occurred
            //    (exact 0.0 s offset and -5 ms normal Chrony slew).
            const double t_exit2_wall = fresh_wall_base + 20 * 0.200;
            const double t_exit2_mono = fresh_mono_base + 20 * 0.200;
            sync_phys(t_exit2_wall, t_exit2_mono);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit2_wall));
            at(t_exit2_wall);
            ASSERT_EQ(state(), state_type::Hover);

            if (backend != TrackingBackend::DFBC) {
                // Exact 0.0 s offset + 3.5 s prestaging.
                const double t_pre_wall = t_exit2_wall + 0.050;
                const double t_pre_mono = t_exit2_mono + 0.050;
                const double t_start_wall = t_pre_wall + 3.500;
                sync_phys(t_pre_wall, t_pre_mono);
                ASSERT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_start_wall, t_pre_wall, t_pre_mono, 0.55)),
                          PlannerSetpointResult::kCached);
                EXPECT_TRUE(controller_->mpcTrajectoryBuffer().hasPending());

                // -5 ms normal Chrony slew + renewal 3.5 s prestaging.
                const double t_pre2_wall = t_pre_wall + 0.195;  // -5 ms wall slew over 200 ms
                const double t_pre2_mono = t_pre_mono + 0.200;
                const double t_start2_wall = t_start_wall + 0.200;
                sync_phys(t_pre2_wall, t_pre2_mono);
                ASSERT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_start2_wall, t_pre2_wall, t_pre2_mono, 0.57)),
                          PlannerSetpointResult::kCached);

                // Enter Custom1 then tick past scheduled start time to verify clean activation.
                const double t_track_wall = t_start_wall + 0.005;
                const double t_track_mono = t_pre_mono + 3.505;
                sync_phys(t_track_wall, t_track_mono);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_track_wall));
                at(t_track_wall);
                ASSERT_EQ(state(), state_type::Custom1);
                const double t_act_wall = t_track_wall + 0.020;
                const double t_act_mono = t_track_mono + 0.020;
                sync_phys(t_act_wall, t_act_mono);
                at(t_act_wall);
                ASSERT_EQ(state(), state_type::Custom1);
                const auto out_pre = publishedCommand(*controller_);
                ASSERT_TRUE(out_pre.position);
                if (backend == TrackingBackend::PVA_SMC ||
                    backend == TrackingBackend::PVA_PD ||
                    backend == TrackingBackend::PX4_LOCAL) {
                    EXPECT_DOUBLE_EQ(out_pre.position_cmd.vx, 0.55);
                }

                // 4. Post-backward-step 3.5 s prestaging recovery checks:
                //    (a) After -4.0 s step, once wall advances past exit + 5 s (H = exit + 5.5 s).
                const double t_exit3_wall = t_act_wall + 0.100;
                const double t_exit3_mono = t_act_mono + 0.100;
                sync_phys(t_exit3_wall, t_exit3_mono);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit3_wall));
                at(t_exit3_wall);
                ASSERT_EQ(state(), state_type::Hover);

                // -4.0 s step, 6.0 s elapsed in Hover -> wall = exit3 + 2.0, H = exit3 + 5.5 > exit3 + 5.0
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_exit3_wall + 5.5, t_exit3_wall + 2.0,
                                        t_exit3_mono + 6.0, 0.42)),
                          PlannerSetpointResult::kCached);

                //    (b) Large -100.0 s backward step: immediate 3.5 s prestaging at
                //        exit3 - 100 + 0.05 -> H = exit3 - 96.45 (outside [-5, +5] band) succeeds!
                controller_->mpcTrajectoryBuffer().clear();
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_exit3_wall - 100.0 + 3.55,
                                        t_exit3_wall - 100.0 + 0.05, t_exit3_mono + 0.05, 0.43)),
                          PlannerSetpointResult::kCached);

                //    (c) Huge -3600.0 s backward step, 1 hour later: wall returns to exit3,
                //        steady = exit3_mono + 3600 -> H = exit3 + 3.5 succeeds!
                controller_->mpcTrajectoryBuffer().clear();
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_exit3_wall + 3.5, t_exit3_wall,
                                        t_exit3_mono + 3600.0, 0.44)),
                          PlannerSetpointResult::kCached);
                controller_->mpcTrajectoryBuffer().clear();
            }

            // 5. Receiver-only -4.0 s backward step during established Mission 2:
            //    after exit4 and fresh stage (exit4 + 0.10 / mono + 0.10), receiver wall jumps
            //    -4.0 s while sender continues on exit4 + 0.30 (and +3.5 s staged exit4 + 3.80).
            if (state() == state_type::Hover) {
                const double t_tmp_wall = now_ + 0.05;
                const double t_tmp_mono = sensor_.current_monotonic_s + 0.05;
                sync_phys(t_tmp_wall, t_tmp_mono);
                ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_tmp_wall));
                at(t_tmp_wall);
                ASSERT_EQ(state(), state_type::Custom1);
            }
            const double t_exit4_wall = now_ + 0.05;
            const double t_exit4_mono = sensor_.current_monotonic_s + 0.05;
            sync_phys(t_exit4_wall, t_exit4_mono);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, t_exit4_wall));
            at(t_exit4_wall);
            ASSERT_EQ(state(), state_type::Hover);

            const double t_m2_wall = t_exit4_wall + 0.10;
            const double t_m2_mono = t_exit4_mono + 0.10;
            sync_phys(t_m2_wall, t_m2_mono);
            ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, t_m2_wall));
            at(t_m2_wall);
            ASSERT_EQ(state(), state_type::Custom1);
            ASSERT_EQ(ingestPlannerSetpoint(
                          *controller_, make_phys(t_m2_wall, t_m2_wall, t_m2_mono, 0.31)),
                      PlannerSetpointResult::kCached);
            sync_phys(t_m2_wall + 0.002, t_m2_mono + 0.002);
            at(t_m2_wall + 0.002);
            ASSERT_EQ(state(), state_type::Custom1);

            // Receiver-only -4.0 s backward step at mono = exit4_mono + 0.30:
            // sender header = exit4_wall + 0.30, receiver wall = exit4_wall + 0.30 - 4.0.
            const double t_rx_step_header = t_exit4_wall + 0.30;
            const double t_rx_step_wall = t_rx_step_header - 4.0;
            const double t_rx_step_mono = t_exit4_mono + 0.30;
            sync_phys(t_rx_step_wall, t_rx_step_mono);
            ASSERT_EQ(ingestPlannerSetpoint(
                          *controller_,
                          make_phys(t_rx_step_header, t_rx_step_wall, t_rx_step_mono, 0.62)),
                      PlannerSetpointResult::kCached);
            sync_phys(t_rx_step_wall + 0.002, t_rx_step_mono + 0.002);
            at(t_rx_step_wall + 0.002);
            ASSERT_EQ(state(), state_type::Custom1);
            const auto out_rx = publishedCommand(*controller_);
            ASSERT_TRUE(backend == TrackingBackend::DFBC ? out_rx.attitude : out_rx.position);
            if (backend == TrackingBackend::PVA_SMC || backend == TrackingBackend::PVA_PD ||
                backend == TrackingBackend::PX4_LOCAL) {
                EXPECT_DOUBLE_EQ(out_rx.position_cmd.vx, 0.62);
            }
            if (backend != TrackingBackend::DFBC) {
                // Sender +3.5 s staged renewal across receiver-only -4.0 s step also survives!
                EXPECT_EQ(ingestPlannerSetpoint(
                              *controller_,
                              make_phys(t_rx_step_header + 3.5, t_rx_step_wall + 0.01,
                                        t_rx_step_mono + 0.01, 0.64)),
                          PlannerSetpointResult::kCached);
            }
        }
    }
}

}  // namespace
}  // namespace px4_multirotor_controller
