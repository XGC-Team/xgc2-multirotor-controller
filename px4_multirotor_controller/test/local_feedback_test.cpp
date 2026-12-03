#include <gtest/gtest.h>

#include <limits>

#include "px4_multirotor_controller/common/control_feedback.h"
#include "px4_multirotor_controller/driver/body_inertial_input.h"
#include "px4_multirotor_controller/tracking/pva_smc.h"
#include "px4_multirotor_controller/tracking/smc_acceleration_strategy.h"

using namespace px4_multirotor_controller;

namespace {
void localReady(SensorData& sensor) {
    sensor.feedback_source = FeedbackSource::MAVROS_LOCAL;
    sensor.local_pos_stats.is_active = sensor.local_velocity_stats.is_active = true;
    sensor.vrpn_pose_stats.is_active = true;
    sensor.imu_stats.is_active = sensor.state_stats.is_active = true;
    sensor.fcu_connected = true;
    sensor.local_qw = 1.0;
    BodyInertialInput imu;
    imu.specific_force.z() = 9.8066;
    imu.stamp_sec = 100.0;
    ASSERT_TRUE(ingestBodyInertial(sensor, imu, 9.8066));
}
}  // namespace

TEST(LocalFeedback, BodySpecificForceBecomesWorldAccelerationWithoutRseMutation) {
    SensorData sensor;
    sensor.x = 91.0;
    sensor.qw = .37;
    sensor.uav_state_estimator_flags = 0x1234;
    sensor.uav_state_estimate_stamp = 77.0;
    sensor.uav_state_filter_inertial_stamp = 78.0;
    BodyInertialInput imu;
    imu.orientation = Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitY());
    imu.body_rate << .1, -.2, .3;
    const Eigen::Vector3d desired(1.0, 2.0, -3.0);
    imu.specific_force =
        imu.orientation.conjugate() * (desired + 9.8066 * Eigen::Vector3d::UnitZ());
    imu.stamp_sec = 100.0;
    ASSERT_TRUE(ingestBodyInertial(sensor, imu, 9.8066));
    EXPECT_LT((sensor.mavros_world_acceleration - desired).norm(), 1.e-12);
    EXPECT_EQ(sensor.mavros_body_rate, imu.body_rate);
    EXPECT_DOUBLE_EQ(sensor.mavros_imu_stamp, 100.0);
    EXPECT_DOUBLE_EQ(sensor.x, 91.0);
    EXPECT_DOUBLE_EQ(sensor.qw, .37);
    EXPECT_EQ(sensor.uav_state_estimator_flags, 0x1234U);
    EXPECT_DOUBLE_EQ(sensor.uav_state_estimate_stamp, 77.0);
    EXPECT_DOUBLE_EQ(sensor.uav_state_filter_inertial_stamp, 78.0);
    imu.orientation.coeffs().setZero();
    EXPECT_FALSE(ingestBodyInertial(sensor, imu, 9.8066));
    EXPECT_FALSE(sensor.mavros_inertial_valid);
}

TEST(LocalFeedback, HybridPvaMatchesV1BoundaryAndAddsFeedbackOnce) {
    ControllerConfig config;
    config.smc.k1 = .4;
    config.smc.k2 = .4;
    config.smc.boundary_layer = .15;
    Setpoint reference;
    reference.x = 1.0;
    reference.y = -2.0;
    reference.z = 1.5;
    reference.ax = .3;
    reference.ay = -.2;
    reference.az = .5;
    SensorData::LocalPv paired{Eigen::Vector3d(1.0 + 1e-10, -1.75, 1.05),
                                Eigen::Vector3d(0.0, .1, -.2)};
    const auto command = pvaSmcSetpoint(reference, paired, config);
    EXPECT_DOUBLE_EQ(command.x, reference.x);
    EXPECT_DOUBLE_EQ(command.y, reference.y);
    EXPECT_DOUBLE_EQ(command.z, reference.z);
    EXPECT_DOUBLE_EQ(command.ax, .3);       // v1 signBeta dead zone
    EXPECT_DOUBLE_EQ(command.ay, -.2 - .4);
    EXPECT_DOUBLE_EQ(command.az, .5 + .4);
    EXPECT_EQ(command.type_mask, 3072U);
    EXPECT_EQ(command.coordinate_frame, 1U);
    config.enable_yaw_control = true;
    EXPECT_EQ(pvaSmcSetpoint(reference, paired, config).type_mask, 2048U);
}

TEST(LocalFeedback, HealthUsesSelectedSourceAndDoesNotInventRseHealth) {
    SensorData sensor;
    localReady(sensor);
    sensor.uav_state_estimator_flags = state_estimate::FLAG_FAULT;
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::NMPC));
    sensor.imu_stats.is_active = false;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    sensor.imu_stats.is_active = true;
    sensor.mavros_inertial_valid = false;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    // Existing local-setpoint / SMC contracts do not need numerical IMU or RSE.
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::SMC));
    sensor.feedback_source = FeedbackSource::RIGID_ESTIMATE;
    sensor.uav_state_estimate_stats.is_active = true;
    sensor.uav_state_estimator_state = state_estimate::STATE_RUNNING;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    sensor.uav_state_estimator_flags = 0;
    EXPECT_TRUE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));

    sensor.vrpn_pose_invalid = true;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
    sensor.vrpn_pose_invalid = false;
    sensor.local_pose_invalid = true;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::DFBC));
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
    sensor.local_pose_invalid = false;
    sensor.vrpn_pose_stats.is_active = false;
    EXPECT_FALSE(sensor_checks::areSensorsReady(sensor, TrackingBackend::PX4_LOCAL));
}

TEST(LocalFeedback, PositionVelocityAndQuaternionUseOneSelectedSource) {
    SensorData sensor;
    sensor.x = 1;
    sensor.vx = 2;
    sensor.qw = .3;
    sensor.qx = .4;
    sensor.local_x = 11;
    sensor.local_vx = 12;
    sensor.local_qw = .7;
    sensor.local_qx = .8;
    EXPECT_DOUBLE_EQ(sensor_checks::worldX(sensor, TrackingBackend::DFBC), 1);
    EXPECT_DOUBLE_EQ(sensor_checks::worldQw(sensor, TrackingBackend::DFBC), .3);
    sensor.feedback_source = FeedbackSource::MAVROS_LOCAL;
    EXPECT_DOUBLE_EQ(sensor_checks::worldX(sensor, TrackingBackend::DFBC), 11);
    EXPECT_DOUBLE_EQ(sensor_checks::worldVx(sensor, TrackingBackend::DFBC), 12);
    EXPECT_DOUBLE_EQ(sensor_checks::worldQw(sensor, TrackingBackend::DFBC), .7);
    EXPECT_DOUBLE_EQ(sensor_checks::worldQx(sensor, TrackingBackend::DFBC), .8);
    sensor.feedback_source = FeedbackSource::RIGID_ESTIMATE;
    EXPECT_DOUBLE_EQ(sensor_checks::worldQw(sensor, TrackingBackend::PX4_LOCAL), .7);
    EXPECT_DOUBLE_EQ(sensor_checks::worldQw(sensor, TrackingBackend::SMC), .7);
}

TEST(LocalFeedback, SharedDfbcNmpcMapperMatchesRigidStateExactly) {
    SensorData rigid, local;
    localReady(local);
    local.local_x = 1;
    local.local_y = 2;
    local.local_z = 3;
    local.local_vx = .1;
    local.local_vy = .2;
    local.local_vz = .3;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitZ()));
    local.local_qx = q.x();
    local.local_qy = q.y();
    local.local_qz = q.z();
    local.local_qw = q.w();
    local.mavros_body_rate << .4, .5, .6;
    rigid.x = 1;
    rigid.y = 2;
    rigid.z = 3;
    rigid.vx = .1;
    rigid.vy = .2;
    rigid.vz = .3;
    rigid.qx = q.x();
    rigid.qy = q.y();
    rigid.qz = q.z();
    rigid.qw = q.w();
    rigid.wx = .4;
    rigid.wy = .5;
    rigid.wz = .6;
    rigid.uav_state_estimate_stats.is_active = true;
    rigid.uav_state_estimator_state = state_estimate::STATE_RUNNING;
    for (auto backend : {TrackingBackend::DFBC, TrackingBackend::NMPC}) {
        xgc2_math::control::Se3State a, b;
        ASSERT_TRUE(readControlFeedback(rigid, backend, a));
        ASSERT_TRUE(readControlFeedback(local, backend, b));
        EXPECT_EQ(a.position, b.position);
        EXPECT_EQ(a.velocity, b.velocity);
        EXPECT_EQ(a.attitude.coeffs(), b.attitude.coeffs());
        EXPECT_EQ(a.body_rate, b.body_rate);
    }
}

TEST(LocalFeedback, ThreeAxisSmcGainsApplyPerAxisInPvaSmcAndSmcStrategy) {
    ControllerConfig config;
    config.smc.k1 = 0.9;
    config.smc.k2 = 0.36;
    config.smc.boundary_layer = 0.18;
    config.smc.k1_vec = Eigen::Vector3d(0.9, 0.9, 1.25);
    config.smc.k2_vec = Eigen::Vector3d(0.36, 0.36, 0.36);
    config.smc.boundary_layer_vec = Eigen::Vector3d(0.18, 0.18, 0.25);

    Setpoint reference;
    reference.x = 0.0;
    reference.y = 0.0;
    reference.z = 1.0;
    reference.ax = 0.1;
    reference.ay = -0.2;
    reference.az = 0.3;
    // Inside-layer z velocity error (ep_z=0, ev_z=0.10 -> s_z = 0.20 in [0.18, 0.25]) tests
    // boundary_layer_vec[2]=0.25 and k1_vec[2]=1.25; saturated x error tests k1_vec[0]=0.9.
    SensorData::LocalPv paired{Eigen::Vector3d(1.0, 0.0, 1.0), Eigen::Vector3d(0.0, 0.0, 0.10)};
    const auto pva_cmd = pvaSmcSetpoint(reference, paired, config);
    EXPECT_NEAR(pva_cmd.ax, 0.1 - 0.9, 1e-12);
    EXPECT_NEAR(pva_cmd.ay, -0.2, 1e-12);
    EXPECT_NEAR(pva_cmd.az, 0.3 - 1.25 * (0.20 / 0.25), 1e-12);

    SmcAccelerationStrategy strat;
    strat.configure(config);
    SensorData sensor;
    sensor.local_pos_stats.is_active = sensor.local_velocity_stats.is_active = true;
    sensor.imu_stats.is_active = sensor.state_stats.is_active = true;
    sensor.fcu_connected = true;
    sensor.local_x = paired.position.x();
    sensor.local_y = paired.position.y();
    sensor.local_z = paired.position.z();
    sensor.local_vx = paired.velocity.x();
    sensor.local_vy = paired.velocity.y();
    sensor.local_vz = paired.velocity.z();
    ASSERT_TRUE(strat.enter(sensor, Time(1.0)));

    TrackingStrategyInput in;
    in.now = Time(1.01);
    in.sensor = sensor;
    in.reference.position = Eigen::Vector3d(reference.x, reference.y, reference.z);
    in.reference.velocity = Eigen::Vector3d::Zero();
    in.reference.acceleration = Eigen::Vector3d(reference.ax, reference.ay, reference.az);
    TrackingStrategyResult res;
    ASSERT_TRUE(strat.update(in, res));
    EXPECT_NEAR(res.local_setpoint.ax, pva_cmd.ax, 1e-12);
    EXPECT_NEAR(res.local_setpoint.ay, pva_cmd.ay, 1e-12);
    EXPECT_NEAR(res.local_setpoint.az, pva_cmd.az, 1e-12);
}
