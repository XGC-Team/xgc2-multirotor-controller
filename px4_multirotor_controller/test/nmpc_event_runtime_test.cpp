#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/control/trajectory_lifter.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"
#include "px4_multirotor_controller/nmpc/uav_nmpc_solver.h"
#include "px4_multirotor_controller/tracking/dfbc_attitude_rate_strategy.h"
#include "px4_multirotor_controller/tracking/px4_local_raw_strategy.h"
#include "px4_multirotor_controller/uav/active_trajectory_cache.h"
#include "px4_multirotor_controller/uav/nmpc_result_buffer.h"
#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "xgc2_math/control.hpp"

namespace px4_multirotor_controller {
namespace {

reference::AnalyticReference makeAnalyticReference() {
    reference::AnalyticReference msg;
    msg.header.stamp = Time(10.0);
    msg.request_id = 1U;
    msg.trajectory_id = 2U;
    msg.revision = 3U;
    msg.analytic_type =
        reference::AnalyticReference::ANALYTIC_HEIGHT_CIRCLE;
    msg.start_time = Time(10.0);
    msg.duration = 60.0;
    msg.origin.position.z = 3.0;
    msg.origin.orientation.w = 1.0;
    msg.params = {3.0, 1.5, 3.0, 0.5, 0.5, 0.0, 0.0, 0.0};
    return msg;
}

reference::AnalyticReference makeAnalyticCurveReference(
    uint16_t analytic_type) {
    auto msg = makeAnalyticReference();
    msg.analytic_type = analytic_type;
    msg.duration = 6.0;
    msg.origin.position.x = 0.0;
    msg.origin.position.y = 0.0;
    msg.origin.position.z = 1.5;
    switch (analytic_type) {
        case reference::AnalyticReference::ANALYTIC_LINE:
            msg.params = {1.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            break;
        case reference::AnalyticReference::ANALYTIC_LEMNISCATE:
            msg.params = {1.0, 0.7, 1.0};
            break;
        case reference::AnalyticReference::ANALYTIC_HELIX_YZ:
            msg.params = {0.5, 0.6, 10.0};
            break;
        case reference::AnalyticReference::ANALYTIC_HELIX_XY:
            msg.params = {0.5, 0.6, 10.0};
            break;
        case reference::AnalyticReference::ANALYTIC_TORUS_KNOT:
            msg.params = {0.5, 0.25};
            break;
        default:
            break;
    }
    return msg;
}

reference::SampledReference makeSampledReference() {
    reference::SampledReference msg;
    msg.header.stamp = Time(20.0);
    msg.trajectory_id = 4U;
    msg.revision = 5U;
    msg.start_time = Time(20.0);
    msg.sample_dt = 0.1;
    for (int i = 0; i < 3; ++i) {
        reference::FlatReferencePoint point;
        point.t_from_start = 0.1 * static_cast<double>(i);
        point.position.x = point.t_from_start;
        point.position.z = 3.0;
        point.velocity.x = 1.0;
        point.acceleration.z = 0.0;
        point.yaw = 0.0;
        msg.points.push_back(point);
    }
    return msg;
}

xgc2_math::trajectory::FlatOutput3 makeHoverFlatReference(double yaw = 0.0) {
    xgc2_math::trajectory::FlatOutput3 flat;
    flat.position = Eigen::Vector3d(0.0, 0.0, 3.0);
    flat.velocity.setZero();
    flat.acceleration.setZero();
    flat.jerk.setZero();
    flat.snap.setZero();
    flat.yaw = yaw;
    return flat;
}

SensorData makeDfbcSensor() {
    SensorData sensor;
    sensor.z = 3.0;
    sensor.qw = 1.0;
    sensor.uav_state_estimate_stats.is_active = true;
    sensor.uav_state_estimator_state =
        state_estimate::STATE_RUNNING;
    sensor.hover_thrust_estimate = 0.3;
    sensor.hover_thrust_estimate_stamp = 10.0;
    sensor.hover_thrust_estimate_available = true;
    return sensor;
}

UavReferencePoint makeDfbcReference() {
    UavReferencePoint reference;
    reference.position = Eigen::Vector3d(0.0, 0.0, 3.0);
    reference.velocity.setZero();
    reference.acceleration.setZero();
    reference.jerk.setZero();
    reference.snap.setZero();
    reference.yaw = 0.0;
    return reference;
}

TEST(ActiveTrajectoryCache, AnalyticReferenceSamplesAndBuildsHorizon) {
    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateAnalytic(makeAnalyticReference(), Time(10.0)));
    EXPECT_EQ(cache.trajectoryId(), 2U);
    EXPECT_EQ(cache.revision(), 3U);

    UavReferencePoint sample;
    ASSERT_TRUE(cache.sample(Time(10.5), sample));
    EXPECT_TRUE(sample.position.array().isFinite().all());
    EXPECT_TRUE(sample.snap.array().isFinite().all());
    EXPECT_NEAR(sample.yaw, 0.0, 1e-12);
    EXPECT_NEAR(sample.yaw_rate, 0.0, 1e-12);
    EXPECT_NEAR(sample.yaw_accel, 0.0, 1e-12);

    std::vector<Se3Reference> horizon;
    ASSERT_TRUE(cache.sampleHorizon(Time(10.0), 0.1, 10, 9.8066, horizon));
    EXPECT_EQ(horizon.size(), 12U);
    EXPECT_TRUE(control::packState(horizon.front().state).array().isFinite().all());
    EXPECT_TRUE(control::packControl(horizon.front().control).array().isFinite().all());
}

TEST(ActiveTrajectoryCache, DoesNotExpireByReceiptAge) {
    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateAnalytic(makeAnalyticReference(), Time(1.0)));
    EXPECT_TRUE(cache.valid());

    UavReferencePoint sample;
    EXPECT_TRUE(cache.sample(Time(10.5), sample));
}

TEST(ActiveTrajectoryCache, AnalyticCurveReferencesSampleAndBuildHorizons) {
    const uint16_t analytic_types[] = {
        reference::AnalyticReference::ANALYTIC_LINE,
        reference::AnalyticReference::ANALYTIC_LEMNISCATE,
        reference::AnalyticReference::ANALYTIC_HELIX_YZ,
        reference::AnalyticReference::ANALYTIC_HELIX_XY,
        reference::AnalyticReference::ANALYTIC_TORUS_KNOT,
    };

    for (const auto analytic_type : analytic_types) {
        ActiveTrajectoryCache cache;
        ASSERT_TRUE(
            cache.updateAnalytic(makeAnalyticCurveReference(analytic_type), Time(10.0)))
            << "analytic_type=" << analytic_type;

        UavReferencePoint sample;
        ASSERT_TRUE(cache.sample(Time(10.5), sample)) << "analytic_type=" << analytic_type;
        EXPECT_TRUE(sample.position.array().isFinite().all()) << "analytic_type=" << analytic_type;
        EXPECT_TRUE(sample.snap.array().isFinite().all()) << "analytic_type=" << analytic_type;
        EXPECT_NEAR(sample.yaw, 0.0, 1e-12) << "analytic_type=" << analytic_type;
        EXPECT_NEAR(sample.yaw_rate, 0.0, 1e-12) << "analytic_type=" << analytic_type;
        EXPECT_NEAR(sample.yaw_accel, 0.0, 1e-12) << "analytic_type=" << analytic_type;

        std::vector<Se3Reference> horizon;
        ASSERT_TRUE(cache.sampleHorizon(Time(10.0), 0.1, 10, 9.8066, horizon))
            << "analytic_type=" << analytic_type;
        EXPECT_EQ(horizon.size(), 12U) << "analytic_type=" << analytic_type;
        EXPECT_TRUE(control::packState(horizon.front().state).array().isFinite().all())
            << "analytic_type=" << analytic_type;
        EXPECT_TRUE(control::packControl(horizon.front().control).array().isFinite().all())
            << "analytic_type=" << analytic_type;
    }
}

TEST(ActiveTrajectoryCache, ReportsFiniteReferenceEndBeforeHorizonSamplingFails) {
    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateAnalytic(makeAnalyticReference(), Time(10.0)));

    double remaining = 0.0;
    std::vector<Se3Reference> horizon;
    ASSERT_TRUE(cache.finiteTimeRemaining(Time(68.8), remaining));
    EXPECT_NEAR(remaining, 1.2, 1e-9);
    EXPECT_TRUE(cache.sampleHorizon(Time(68.8), 0.1, 10, 9.8066, horizon));

    ASSERT_TRUE(cache.finiteTimeRemaining(Time(68.95), remaining));
    EXPECT_NEAR(remaining, 1.05, 1e-9);
    EXPECT_FALSE(cache.sampleHorizon(Time(68.95), 0.1, 10, 9.8066, horizon));
}

TEST(ActiveTrajectoryCache, RemainingTimeDeadlineUsesTheActualFutureStart) {
    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateAnalytic(makeAnalyticReference(), Time(5.0)));
    const auto due = cache.nextTimeRemainingAtMost(Time(5.0), 1.1);
    ASSERT_TRUE(due);
    EXPECT_NEAR(*due, 68.9, 1e-8);
    double remaining = 0.0;
    ASSERT_TRUE(cache.finiteTimeRemaining(Time(*due - 0.000001), remaining));
    EXPECT_GT(remaining, 1.1);
    ASSERT_TRUE(cache.finiteTimeRemaining(Time(*due), remaining));
    EXPECT_LE(remaining, 1.1);
    EXPECT_DOUBLE_EQ(*cache.nextTimeRemainingAtMost(Time(69.0), 1.1), 69.0);
    EXPECT_DOUBLE_EQ(*cache.nextTimeRemainingAtMost(Time(5.0), 61.0), 5.0);
}

TEST(ActiveTrajectoryCache, SampledReferenceRequiresFiniteHighOrderSamples) {
    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateSampled(makeSampledReference(), Time(20.0)));
    UavReferencePoint sample;
    ASSERT_TRUE(cache.sample(Time(20.05), sample));
    EXPECT_NEAR(sample.position.x(), 0.05, 1e-9);
}

TEST(NmpcResultBuffer, KeepsNewestSequence) {
    NmpcResultBuffer buffer;
    const auto generation = buffer.beginGeneration();
    const auto first = buffer.reserveRequestSequence();
    const auto second = buffer.reserveRequestSequence();
    NmpcSolveResult newer;
    newer.control_generation = generation;
    newer.sequence = second;
    newer.success = true;
    newer.stamp = Time(1.0);
    ASSERT_TRUE(buffer.store(newer)) << "generation=" << generation << " active=" << buffer.activeGeneration() << " id=" << second << " last=" << buffer.lastRequestSequence();

    NmpcSolveResult older;
    older.sequence = first;
    older.control_generation = generation;
    older.success = false;
    older.stamp = Time(2.0);
    EXPECT_FALSE(buffer.store(older));

    NmpcSolveResult output;
    ASSERT_TRUE(buffer.consumeNewerThan(0, output));
    EXPECT_EQ(output.sequence, 2U);
    EXPECT_TRUE(output.success);
    EXPECT_TRUE(buffer.hasFreshSuccess(Time(1.05), 0.1));
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(1.2), 0.1));
}

TEST(SensorChecks, StateEstimatorSourceRequiresUsableEstimate) {
    SensorData sensor;
    sensor.uav_state_estimate_stats.is_active = true;
    sensor.uav_state_estimator_state =
        state_estimate::STATE_RUNNING;
    sensor.uav_state_estimator_flags = 0u;
    EXPECT_TRUE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_state =
        state_estimate::STATE_COASTING;
    EXPECT_TRUE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_flags = state_estimate::FLAG_FAULT;
    EXPECT_FALSE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_flags =
        state_estimate::FLAG_FILTER_DEGRADED |
        state_estimate::FLAG_VRPN_SUSPECTED |
        state_estimate::FLAG_POSE_TIME_ALIGNMENT_REJECTED |
        state_estimate::FLAG_INNOVATION_REJECTED;
    EXPECT_TRUE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_flags =
        state_estimate::FLAG_VRPN_FAULT;
    EXPECT_FALSE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_flags =
        state_estimate::FLAG_FILTER_IMU_ONLY;
    EXPECT_FALSE(sensor_checks::isStateEstimateUsableForControl(sensor));

    sensor.uav_state_estimator_flags = 0u;
    sensor.uav_state_estimator_state =
        state_estimate::STATE_SELF_CHECK;
    EXPECT_FALSE(sensor_checks::isStateEstimateUsableForControl(sensor));
}

TEST(SensorChecks, RawVrpnCannotBecomeControlState) {
    SensorData sensor;
    sensor.vrpn_pose_stats.is_active = true;
    sensor.state_stats.is_active = true;
    sensor.battery_stats.is_active = true;

    EXPECT_FALSE(sensor.uav_state_estimate_stats.is_active);
    EXPECT_FALSE(sensor_checks::isControlStateUsableForControl(sensor));
    EXPECT_FALSE(sensor_checks::areSensorsAllActive(sensor));
}

TEST(DfbcGeometricController, HoverReferenceOutputsGravityThrust) {
    xgc2_math::control::DfbcGeometricController controller;
    xgc2_math::control::DfbcGeometricInput input;
    input.current.position = Eigen::Vector3d(0.0, 0.0, 3.0);
    input.current.attitude = Eigen::Quaterniond::Identity();
    input.reference = makeHoverFlatReference();

    const auto output = controller.compute(input);
    ASSERT_TRUE(output.success);
    EXPECT_NEAR(output.specific_thrust, 9.8066, 1e-6);
    EXPECT_NEAR(output.thrust_direction_error.norm(), 0.0, 1e-12);
}

TEST(DfbcGeometricController, PureYawDifferenceDoesNotCreateTiltError) {
    xgc2_math::control::DfbcGeometricConfig config;
    config.enable_yaw_control = true;
    xgc2_math::control::DfbcGeometricController controller(config);
    xgc2_math::control::DfbcGeometricInput input;
    input.current.position = Eigen::Vector3d(0.0, 0.0, 3.0);
    input.current.attitude = Eigen::Quaterniond::Identity();
    input.reference = makeHoverFlatReference(M_PI_2);

    const auto output = controller.compute(input);
    ASSERT_TRUE(output.success);
    EXPECT_NEAR(output.thrust_direction_error.norm(), 0.0, 1e-12);
    EXPECT_GT(output.body_rate_command.z(), 0.0);
}

TEST(DfbcGeometricController, PositionErrorCommandsTiltTowardReference) {
    xgc2_math::control::DfbcGeometricController controller;
    xgc2_math::control::DfbcGeometricInput input;
    input.current.position = Eigen::Vector3d::Zero();
    input.current.attitude = Eigen::Quaterniond::Identity();
    input.reference = makeHoverFlatReference();
    input.reference.position.x() = 1.0;

    const auto output = controller.compute(input);
    ASSERT_TRUE(output.success);
    EXPECT_GT(output.thrust_direction_error.y(), 0.0);
    EXPECT_GT(output.body_rate_command.y(), 0.0);
}

TEST(DfbcGeometricController, AccelerationCorrectionAddsFilteredAccelerationDeficit) {
    xgc2_math::control::DfbcGeometricConfig config;
    config.acceleration_correction_enabled = true;
    config.acceleration_correction_gain = Eigen::Vector3d(0.5, 0.0, 0.0);
    config.acceleration_correction_limit = Eigen::Vector3d(2.0, 0.0, 0.0);
    config.acceleration_correction_filter_tau = 0.0;
    xgc2_math::control::DfbcGeometricController controller(config);
    xgc2_math::control::DfbcGeometricInput input;
    input.current.attitude = Eigen::Quaterniond::Identity();
    input.reference = makeHoverFlatReference();
    input.reference.acceleration.x() = 1.0;
    input.has_measured_acceleration = true;
    input.measured_acceleration = Eigen::Vector3d::Zero();
    input.dt = 0.01;

    const auto output = controller.compute(input);
    ASSERT_TRUE(output.success);
    ASSERT_TRUE(output.acceleration_correction_active);
    EXPECT_NEAR(output.nominal_acceleration.x(), 1.0, 1e-12);
    EXPECT_NEAR(output.acceleration_error.x(), 1.0, 1e-12);
    EXPECT_NEAR(output.acceleration_correction.x(), 0.5, 1e-12);
    EXPECT_NEAR(output.corrected_acceleration.x(), 1.5, 1e-12);
}

TEST(DfbcAttitudeRateStrategy, DisablesYawAndClampsBodyRates) {
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::DFBC;
    config.enable_yaw_control = false;
    config.nmpc.hover_thrust_enabled = true;
    config.nmpc.max_roll_pitch_body_rate = 0.2;
    config.nmpc.max_yaw_body_rate = 0.1;
    config.dfbc.tilt_gain = 20.0;

    DfbcAttitudeRateStrategy strategy;
    strategy.configure(config);
    const Time now(10.0);
    ASSERT_TRUE(strategy.enter(makeDfbcSensor(), now));

    TrackingStrategyInput input;
    input.sensor = makeDfbcSensor();
    input.now = now;
    input.reference = makeDfbcReference();
    input.reference.position.x() = 10.0;
    input.reference.yaw = M_PI_2;

    TrackingStrategyResult result;
    ASSERT_TRUE(strategy.update(input, result)) << result.message;
    EXPECT_NEAR(result.attitude_rate_target.body_rate_z, 0.0, 1e-12);
    EXPECT_LE(std::abs(result.attitude_rate_target.body_rate_x), 0.2 + 1e-12);
    EXPECT_LE(std::abs(result.attitude_rate_target.body_rate_y), 0.2 + 1e-12);
    EXPECT_GE(result.attitude_rate_target.thrust, config.nmpc.normalized_thrust_min);
    EXPECT_LE(result.attitude_rate_target.thrust, config.nmpc.normalized_thrust_max);
}

TEST(DfbcAttitudeRateStrategy, AccumulatesIntegralWithRealElapsedDtAndSaturatesAcceleration) {
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::DFBC;
    config.enable_yaw_control = false;
    config.nmpc.hover_thrust_enabled = true;
    config.nmpc.control_period = 0.01;
    config.nmpc.enable_timing_log = false;
    config.dfbc.position_natural_frequency = Eigen::Vector3d(2.4, 2.4, 2.2);
    config.dfbc.position_damping_ratio = Eigen::Vector3d(0.9, 0.9, 1.0);
    config.dfbc.velocity_integral_gain = Eigen::Vector3d(2.0, 2.0, 0.5);
    config.dfbc.velocity_integral_limit = Eigen::Vector3d(2.5, 2.5, 1.5);
    config.safety.acc_saturation_xy = 6.0;
    config.safety.acc_saturation_z = 4.5;

    DfbcAttitudeRateStrategy strategy;
    strategy.configure(config);
    SensorData sensor = makeDfbcSensor();
    ASSERT_TRUE(strategy.enter(sensor, Time(10.0)));

    auto run_at = [&](double t, double ref_x, TrackingStrategyResult& out) {
        TrackingStrategyInput in;
        in.sensor = sensor;
        in.sensor.hover_thrust_estimate_stamp = t;
        in.now = Time(t);
        in.reference = makeDfbcReference();
        in.reference.position.x() = ref_x;
        ASSERT_TRUE(strategy.update(in, out)) << out.message;
    };

    // Tick 0: first update passes dt = 0.0 (no integral jump on tick 0).
    TrackingStrategyResult r0, r1_20ms, r_gap, r_reset;
    run_at(10.00, 0.3, r0);
    // Tick 1 after 20 ms real elapsed time (double nominal 10 ms period) accumulates integral.
    run_at(10.02, 0.3, r1_20ms);
    EXPECT_GT(r1_20ms.attitude_rate_target.body_rate_y, r0.attitude_rate_target.body_rate_y + 1e-3);

    // Compare against a fresh 10 ms step to prove actual elapsed dt (20 ms > 10 ms) is used.
    DfbcAttitudeRateStrategy ref_10ms;
    ref_10ms.configure(config);
    ASSERT_TRUE(ref_10ms.enter(sensor, Time(10.0)));
    TrackingStrategyInput in10;
    in10.sensor = sensor;
    in10.reference = makeDfbcReference();
    in10.reference.position.x() = 0.3;
    TrackingStrategyResult ref0, ref1;
    in10.now = Time(10.00);
    in10.sensor.hover_thrust_estimate_stamp = 10.00;
    ASSERT_TRUE(ref_10ms.update(in10, ref0));
    in10.now = Time(10.01);
    in10.sensor.hover_thrust_estimate_stamp = 10.01;
    ASSERT_TRUE(ref_10ms.update(in10, ref1));
    EXPECT_DOUBLE_EQ(r0.attitude_rate_target.body_rate_y, ref0.attitude_rate_target.body_rate_y);
    EXPECT_GT(r1_20ms.attitude_rate_target.body_rate_y, ref1.attitude_rate_target.body_rate_y + 1e-3);

    // Time gap > 0.2 s skips integration cleanly (integral unchanged vs r1_20ms).
    run_at(10.50, 0.3, r_gap);
    EXPECT_NEAR(r_gap.attitude_rate_target.body_rate_y,
                r1_20ms.attitude_rate_target.body_rate_y, 1e-12);

    // resetState() zeroes integral while keeping entered_ == true.
    strategy.resetState();
    run_at(10.51, 0.3, r_reset);
    EXPECT_NEAR(r_reset.attitude_rate_target.body_rate_y,
                r0.attitude_rate_target.body_rate_y, 1e-12);

    // Horizontal acceleration saturation (6.0 m/s^2) caps thrust and prevents outward windup.
    TrackingStrategyResult r_sat, r_after_sat;
    run_at(10.52, 5.0, r_sat);  // nominal accel_x = 28.8 m/s^2 >> 6.0 m/s^2
    const double expected_sat_thrust =
        sensor.hover_thrust_estimate *
        (std::hypot(config.safety.acc_saturation_xy, config.nmpc.gravity) / config.nmpc.gravity);
    EXPECT_NEAR(r_sat.attitude_rate_target.thrust, expected_sat_thrust, 1e-6);
    // Returning to zero error immediately afterwards should have ~0 pitch rate (no windup!).
    run_at(10.53, 0.0, r_after_sat);
    EXPECT_NEAR(r_after_sat.attitude_rate_target.body_rate_y, 0.0, 1e-12);

    // Physical steady-clock dt immunity: +4.0 s wall-clock step still integrates exact 10 ms steady dt.
    strategy.resetState();
    TrackingStrategyInput phys_in;
    phys_in.sensor = sensor;
    phys_in.reference = makeDfbcReference();
    phys_in.reference.position.x() = 0.3;
    phys_in.now = Time(10.00);
    phys_in.sensor.hover_thrust_estimate_stamp = 10.00;
    phys_in.sensor.current_monotonic_s = 50.00;
    phys_in.sensor.current_monotonic_time = Time(50.00);
    TrackingStrategyResult phys0, phys1;
    ASSERT_TRUE(strategy.update(phys_in, phys0));
    phys_in.now = Time(14.01);  // +4.01 s wall jump
    phys_in.sensor.hover_thrust_estimate_stamp = 14.01;
    phys_in.sensor.current_monotonic_s = 50.01;  // exact 10 ms steady elapsed
    phys_in.sensor.current_monotonic_time = Time(50.01);
    ASSERT_TRUE(strategy.update(phys_in, phys1));
    EXPECT_NEAR(phys1.attitude_rate_target.body_rate_y, ref1.attitude_rate_target.body_rate_y, 1e-12);
}

TEST(Px4LocalRawStrategy, OutputsPositionVelocityAccelerationAndIgnoresYaw) {
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    config.nmpc.control_period = 0.01;

    Px4LocalRawStrategy strategy;
    strategy.configure(config);
    ASSERT_TRUE(strategy.enter(makeDfbcSensor(), Time(10.0)));

    TrackingStrategyInput input;
    input.sensor = makeDfbcSensor();
    input.now = Time(10.0);
    input.stamp = Time(10.0);
    input.reference = makeDfbcReference();
    input.reference.position = Eigen::Vector3d(1.0, 2.0, 3.0);
    input.reference.velocity = Eigen::Vector3d(0.4, 0.5, 0.6);
    input.reference.acceleration = Eigen::Vector3d(0.7, 0.8, 0.9);
    input.reference.yaw = 1.2;
    input.reference.yaw_rate = 0.3;

    TrackingStrategyResult result;
    ASSERT_TRUE(strategy.update(input, result)) << result.message;
    EXPECT_EQ(result.output_kind, TrackingStrategyResult::OutputKind::LocalSetpoint);
    EXPECT_NEAR(result.local_setpoint.x, 1.0, 1e-12);
    EXPECT_NEAR(result.local_setpoint.y, 2.0, 1e-12);
    EXPECT_NEAR(result.local_setpoint.z, 3.0, 1e-12);
    EXPECT_NEAR(result.local_setpoint.vx, 0.4, 1e-12);
    EXPECT_NEAR(result.local_setpoint.vy, 0.5, 1e-12);
    EXPECT_NEAR(result.local_setpoint.vz, 0.6, 1e-12);
    EXPECT_NEAR(result.local_setpoint.ax, 0.7, 1e-12);
    EXPECT_NEAR(result.local_setpoint.ay, 0.8, 1e-12);
    EXPECT_NEAR(result.local_setpoint.az, 0.9, 1e-12);
    EXPECT_EQ(result.local_setpoint.type_mask, kDefaultPvaLocalTypeMask);
    EXPECT_EQ(result.local_setpoint.coordinate_frame, 1);
    EXPECT_DOUBLE_EQ(strategy.period(), kLocalSetpointPublishInterval);
}

TEST(UavNmpcSolver, SolvesHoverEquilibrium) {
    UavNmpcSolver solver;
    ASSERT_TRUE(solver.initialize());

    Se3Reference hover;
    hover.state.position.z() = 3.0;
    hover.state.attitude = Eigen::Quaterniond::Identity();
    hover.control.body_z_specific_force = 9.8066;
    hover.control.angular_acceleration.setZero();

    Se3StateVector x0 = control::packState(hover.state);
    std::vector<Se3Reference> references(static_cast<size_t>(UavNmpcSolver::horizonSteps() + 2),
                                         hover);
    EXPECT_TRUE(solver.solve(x0, hover.control.body_z_specific_force,
                             hover.control.body_z_specific_force, Eigen::Vector3d::Zero(),
                             references))
        << "status=" << solver.status();
    EXPECT_NEAR(solver.optimalControl()(0), 9.8066, 1e-3);
    EXPECT_NEAR(solver.predictedBodyRate().norm(), 0.0, 1e-3);
}

TEST(UavNmpcSolver, ValidatesRuntimeAngularAccelerationWeights) {
    UavNmpcSolver solver;
    EXPECT_TRUE(solver.configureAngularAccelerationWeights(Eigen::Vector3d(0.04, 0.04, 2.25)));
    EXPECT_FALSE(solver.configureAngularAccelerationWeights(Eigen::Vector3d(0.0, 0.04, 2.25)));
    EXPECT_FALSE(solver.configureAngularAccelerationWeights(Eigen::Vector3d(0.04, -1.0, 2.25)));
    EXPECT_FALSE(solver.configureAngularAccelerationWeights(
        Eigen::Vector3d(0.04, 0.04, std::numeric_limits<double>::quiet_NaN())));
}

TEST(UavNmpcSolver, AppliesRuntimeSpecificThrustBounds) {
    UavNmpcSolver solver;
    ASSERT_TRUE(solver.configureInputBounds(8.0, 12.0, 3.0, 1.0, 15.0, 2.0));
    ASSERT_TRUE(solver.initialize());

    Se3Reference hover;
    hover.state.position.z() = 3.0;
    hover.state.attitude = Eigen::Quaterniond::Identity();
    hover.control.body_z_specific_force = 9.8066;
    hover.control.angular_acceleration.setZero();

    const Se3StateVector x0 = control::packState(hover.state);
    std::vector<Se3Reference> references(static_cast<size_t>(UavNmpcSolver::horizonSteps() + 2),
                                         hover);
    ASSERT_TRUE(solver.solve(x0, hover.control.body_z_specific_force,
                             hover.control.body_z_specific_force, Eigen::Vector3d::Zero(),
                             references))
        << "status=" << solver.status();
    EXPECT_GE(solver.optimalControl()(0), 8.0 - 1e-5);
    EXPECT_LE(solver.optimalControl()(0), 12.0 + 1e-5);
}

TEST(UavNmpcBridge, RecoversBodyRateFromReferenceAttitudeDelta) {
    const double dt = 0.02;
    const double yaw_rate = 0.7;
    const Eigen::Quaterniond q0 = yawToQuaternion(0.3);
    const Eigen::Quaterniond q1 = yawToQuaternion(0.3 + yaw_rate * dt);

    const Eigen::Vector3d body_rate = bodyRateFromRotationDelta(q0, q1, dt);
    EXPECT_NEAR(body_rate.x(), 0.0, 1e-12);
    EXPECT_NEAR(body_rate.y(), 0.0, 1e-12);
    EXPECT_NEAR(body_rate.z(), yaw_rate, 1e-12);
}

TEST(UavNmpcSolver, AnalyticReferenceSmallErrorsDoNotBangBodyRate) {
    UavNmpcSolver solver;
    ASSERT_TRUE(solver.initialize());

    ActiveTrajectoryCache cache;
    ASSERT_TRUE(cache.updateAnalytic(makeAnalyticReference(), Time(10.0)));

    constexpr double kStageDt = 0.1;
    constexpr double kSaturationGuard = 3.0;
    int near_saturation_count = 0;
    double max_body_rate = 0.0;
    for (int phase = 0; phase < 360; phase += 30) {
        const double t0 = static_cast<double>(phase) * M_PI / 180.0;
        std::vector<Se3Reference> references;
        ASSERT_TRUE(cache.sampleHorizon(Time(10.0 + t0), kStageDt,
                                        UavNmpcSolver::horizonSteps(), 9.8066, references));

        Se3StateVector x0 = control::packState(references.front().state);
        const double angle = static_cast<double>(phase) * M_PI / 180.0;
        x0(0) += 0.01 * std::cos(angle);
        x0(1) += 0.01 * std::sin(angle);
        x0(3) += 0.02 * -std::sin(angle);
        x0(4) += 0.02 * std::cos(angle);

        solver.resetWarmStart();
        EXPECT_TRUE(solver.solve(x0, references.front().control.body_z_specific_force,
                                 references.front().control.body_z_specific_force,
                                 Eigen::Vector3d::Zero(), references))
            << "phase=" << phase << " status=" << solver.status();
        const Se3ControlVector command = solver.optimalControl();
        const double body_rate = command.tail<3>().cwiseAbs().maxCoeff();
        max_body_rate = std::max(max_body_rate, body_rate);
        if (body_rate > kSaturationGuard) {
            ++near_saturation_count;
        }
    }

    EXPECT_LE(max_body_rate, kSaturationGuard);
    EXPECT_EQ(near_saturation_count, 0);
}

TEST(Px4LocalPassThrough, ProductControllerPublishesThirtyHertz) {
    EXPECT_DOUBLE_EQ(kLocalSetpointPublishHz, 30.0);
    EXPECT_DOUBLE_EQ(kLocalSetpointPublishInterval, 1.0 / 30.0);
}

TEST(Px4LocalPassThrough, LiftsPvaWithMeasuredStamp) {
    MpcTrajectoryState sample;
    sample.position_k = Eigen::Vector3d(1.0, 2.0, 3.0);
    sample.velocity_k = Eigen::Vector3d(0.4, 0.0, 0.0);
    sample.acceleration_k = Eigen::Vector3d(2.0, 0.0, 0.0);
    sample.planning_time = Time(1.0);
    sample.type_mask = 0;
    sample.is_valid = true;

    const Setpoint sp = liftWorldLocal(sample, Time(1.1), kDefaultPvaLocalTypeMask, false);
    EXPECT_NEAR(sp.x, 1.0 + 0.4 * 0.1 + 0.5 * 2.0 * 0.01, 1e-12);
    EXPECT_NEAR(sp.vx, 0.4 + 2.0 * 0.1, 1e-12);
    EXPECT_NEAR(sp.ax, 2.0, 1e-12);
    EXPECT_EQ(sp.type_mask, kDefaultPvaLocalTypeMask);
}

TEST(Px4LocalPassThrough, HonorsScePvMaskAndDoesNotFillAccel) {
    constexpr uint16_t kScePvMask = 3523;
    MpcTrajectoryState sample;
    sample.position_k = Eigen::Vector3d(9.0, 8.0, 1.5);
    sample.velocity_k = Eigen::Vector3d(0.2, -0.1, 0.0);
    sample.acceleration_k = Eigen::Vector3d(3.0, 3.0, 3.0);
    sample.planning_time = Time(2.0);
    sample.type_mask = kScePvMask;
    sample.is_valid = true;

    const Setpoint sp = liftWorldLocal(sample, Time(2.2), kDefaultPvaLocalTypeMask, false);
    EXPECT_NEAR(sp.x, 0.0, 1e-12);
    EXPECT_NEAR(sp.y, 0.0, 1e-12);
    EXPECT_NEAR(sp.z, 1.5, 1e-12);
    EXPECT_NEAR(sp.vx, 0.2, 1e-12);
    EXPECT_NEAR(sp.vy, -0.1, 1e-12);
    EXPECT_NEAR(sp.ax, 0.0, 1e-12);
    EXPECT_NEAR(sp.ay, 0.0, 1e-12);
    EXPECT_NEAR(sp.az, 0.0, 1e-12);
    EXPECT_EQ(sp.type_mask, kScePvMask);
}

TEST(Px4LocalPassThrough, DoesNotValidateAlgorithmTimestamp) {
    MpcTrajectoryState sample;
    sample.position_k = Eigen::Vector3d::Ones();
    sample.velocity_k = Eigen::Vector3d::Zero();
    sample.acceleration_k = Eigen::Vector3d::Zero();
    sample.planning_time = Time(1.0);
    sample.is_valid = true;
    EXPECT_TRUE(passThroughReferenceReady(sample));
    sample.planning_time = Time(1001.0);
    EXPECT_TRUE(passThroughReferenceReady(sample));
}

TEST(Px4LocalPassThrough, PlanMatchesHoverOnUsedPositionAxes) {
    MpcTrajectoryState sample;
    sample.position_k = Eigen::Vector3d(1.0, 2.0, 3.0);
    sample.is_valid = true;
    sample.type_mask = 0;
    EXPECT_TRUE(passThroughPlanMatchesHover(sample, 1.2, 2.1, 3.2, 1.0, 1.0));
    EXPECT_FALSE(passThroughPlanMatchesHover(sample, 10.0, 2.0, 3.0, 1.0, 1.0));
    EXPECT_TRUE(passThroughPlanMatchesHover(sample, 1.0, 2.0, 3.0, 1.0, 1.0));
    EXPECT_FALSE(passThroughPlanMatchesHover(sample, 2.1, 2.0, 3.0, 1.0, 1.0));
    sample.type_mask = 3523;
    EXPECT_TRUE(passThroughPlanMatchesHover(sample, 10.0, 20.0, 3.2, 1.0, 1.0));
}

TEST(Px4LocalPassThrough, TakeoverNeedsHoverMatchUntilArmed) {
    MpcTrajectoryState sample;
    sample.position_k = Eigen::Vector3d(1.0, 2.0, 3.0);
    sample.velocity_k = Eigen::Vector3d::Zero();
    sample.acceleration_k = Eigen::Vector3d::Zero();
    sample.planning_time = Time(1.0);
    sample.is_valid = true;
    sample.type_mask = 0;
    EXPECT_FALSE(passThroughMayTakeSetpoint(sample, 10.0, 2.0, 3.0, 1.0, 1.0, false));
    EXPECT_TRUE(passThroughMayTakeSetpoint(sample, 10.0, 2.0, 3.0, 1.0, 1.0, true));
    EXPECT_TRUE(passThroughMayTakeSetpoint(sample, 1.2, 2.1, 3.2, 1.0, 1.0, false));
    sample.planning_time = Time(1001.0);
    EXPECT_TRUE(passThroughMayTakeSetpoint(sample, 10.0, 2.0, 3.0, 1.0, 1.0, true));
}

TEST(SensorChecks, PassThroughReadyDoesNotNeedEstimator) {
    SensorData sensor;
    sensor.local_pos_stats.is_active = true;
    sensor.vrpn_pose_stats.is_active = true;
    sensor.local_velocity_stats.is_active = true;
    sensor.imu_stats.is_active = true;
    sensor.state_stats.is_active = true;
    sensor.fcu_connected = true;
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::NMPC));
}

TEST(SensorChecks, PassThroughReadyDoesNotNeedBattery) {
    SensorData sensor;
    sensor.local_pos_stats.is_active = true;
    sensor.vrpn_pose_stats.is_active = true;
    sensor.local_velocity_stats.is_active = true;
    sensor.imu_stats.is_active = true;
    sensor.state_stats.is_active = true;
    sensor.fcu_connected = true;
    sensor.battery_stats.is_active = false;
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
}

}  // namespace
}  // namespace px4_multirotor_controller
