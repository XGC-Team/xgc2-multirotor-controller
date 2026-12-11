#include "ground_input_fixture.h"

#include <gtest/gtest.h>
#include <rigid_state_estimator_msgs/RigidStateEstimate.h>
#include <ros/time.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>

#include "px4_multirotor_controller/common/core_log.h"
#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "px4_multirotor_controller/common/world_boundary.h"
#include "px4_multirotor_controller/driver/controller_config.h"
#include "px4_multirotor_controller/driver/pose_ingress.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {
namespace {

std::atomic<int> g_counted_error_logs{0};
void countingErrorLogSink(LogLevel level, const char*) {
    if (level == LogLevel::kError) {
        g_counted_error_logs.fetch_add(1, std::memory_order_relaxed);
    }
}

void pushLocal(SensorData& sd, double stamp_s, double x, double y, double z, double qx = 0.0,
               double qy = 0.0, double qz = 0.0, double qw = 1.0) {
    const uint64_t ns = static_cast<uint64_t>(std::llround(stamp_s * 1e9));
    ingestLocalPoseSample(sd, static_cast<uint32_t>(ns / 1000000000ULL),
                          static_cast<uint32_t>(ns % 1000000000ULL), stamp_s, x, y, z, qx, qy, qz,
                          qw);
    sd.local_pos_stats.is_new = true;
}

void pushVrpn(SensorData& sd, double stamp_s, double x, double y, double z, double qx = 0.0,
              double qy = 0.0, double qz = 0.0, double qw = 1.0) {
    const uint64_t ns = static_cast<uint64_t>(std::llround(stamp_s * 1e9));
    ingestVrpnPoseSample(sd, static_cast<uint32_t>(ns / 1000000000ULL),
                         static_cast<uint32_t>(ns % 1000000000ULL), stamp_s, x, y, z, qx, qy, qz,
                         qw);
    sd.vrpn_pose_stats.is_new = true;
}

// Real controller, state implementations and state-machine runtime. Outputs are
// deliberately NOT consumed: no ROS node, MAVLink command or vehicle is used.
class PositionDistanceRuntimeTest : public ::testing::Test {
   protected:
    void SetUp() override {
        ros::Time::init();
        sensor_.local_pos_stats.is_active = true;
        sensor_.local_velocity_stats.is_active = true;
        sensor_.imu_stats.is_active = true;
        sensor_.state_stats.is_active = true;
        sensor_.uav_state_estimate_stats.is_active = true;
        sensor_.vrpn_pose_stats.is_active = true;
        sensor_.uav_state_estimator_state =
            rigid_state_estimator_msgs::RigidStateEstimate::STATE_RUNNING;
        sensor_.fcu_connected = true;
        sensor_.z = 1.0;
        test::receiveGroundBackendInputs(sensor_, 100.0);
        pushLocal(sensor_, 100.0, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, 100.0, 0.0, 0.0, 1.0);
    }

    void start(TrackingBackend backend = TrackingBackend::PX4_LOCAL) {
        controller_ = std::make_unique<DroneController>(sensor_);
        ControllerConfig config;
        config.tracking_backend = backend;
        config.takeoff_altitude = 1.0;
        controller_->setConfig(config);
        tick();
    }

    void provideTrackingInput() {
        const Eigen::Vector3d position(sensor_.local_x, sensor_.local_y, sensor_.local_z);
        const Time stamp(now_);
        sensor_.paired_local_pv = SensorData::LocalPv{position, Eigen::Vector3d::Zero(),
            now_, stamp.toNSec(), sensor_.local_pv_generation, now_};
        MpcTrajectoryState reference;
        reference.position_k = position;
        reference.planning_time = stamp;
        reference.type_mask = kDefaultPvaLocalTypeMask;
        reference.coordinate_frame = 1;
        reference.is_valid = true;
        controller_->mpcTrajectoryBuffer().cachePending(reference);
    }

    void moveToAltitude(double target) {
        const double start_z = sensor_.local_z;
        const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(target - start_z) / 0.01)));
        for (int i = 1; i <= steps; ++i) {
            sensor_.z = sensor_.vrpn_z = sensor_.local_z = start_z + (target - start_z) * i / steps;
            tick();
        }
    }

    void tick() {
        now_ += 0.01;
        test::receiveGroundBackendInputs(sensor_, now_);
        pushLocal(sensor_, now_, sensor_.local_x, sensor_.local_y, sensor_.local_z,
                  sensor_.local_qx, sensor_.local_qy, sensor_.local_qz, sensor_.local_qw);
        pushVrpn(sensor_, now_, sensor_.vrpn_x, sensor_.vrpn_y, sensor_.vrpn_z, sensor_.vrpn_qx,
                 sensor_.vrpn_qy, sensor_.vrpn_qz, sensor_.vrpn_qw);
        if (provide_tracking_input_) {
            provideTrackingInput();
        }
        controller_->update(now_);
        // Same consumption boundary as DroneRosNode::run / resetNewFlags.
        sensor_.local_pos_stats.is_new = false;
        sensor_.vrpn_pose_stats.is_new = false;
        sensor_.uav_state_estimate_stats.is_new = false;
        sensor_.state_stats.is_new = false;
        sensor_.imu_stats.is_new = false;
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

    void enterFlightState(uint32_t target) {
        ASSERT_EQ(state(), state_type::Ready);
        request(event_type::TAKEOFF_REQUESTED);
        ASSERT_EQ(state(), state_type::TakeoffInit);
        if (target == state_type::TakeoffInit) {
            return;
        }
        request(event_type::ALTCTL_READY);
        ASSERT_EQ(state(), state_type::TakeoffOffboardRequest);
        if (target == state_type::TakeoffOffboardRequest) {
            return;
        }
        request(event_type::OFFBOARD_READY);
        ASSERT_EQ(state(), state_type::TakeoffArmRequest);
        if (target == state_type::TakeoffArmRequest) {
            return;
        }
        sensor_.fcu_armed = true;
        request(event_type::ARM_READY);
        ASSERT_EQ(state(), state_type::TakeoffAscending);
        if (target == state_type::TakeoffAscending) {
            return;
        }
        request(event_type::ALTITUDE_REACHED);
        ASSERT_EQ(state(), state_type::Hover);
        if (target == state_type::Hover) {
            return;
        }
        provide_tracking_input_ = true;
        request(event_type::TRAJECTORY_TRACKING_REQUESTED);
        ASSERT_EQ(state(), state_type::Custom1);
    }

    SensorData sensor_;
    std::unique_ptr<DroneController> controller_;
    bool provide_tracking_input_{false};
    double now_{100.0};
};

TEST_F(PositionDistanceRuntimeTest, PhysicalGroundWithoutSourceBracketCannotEnterReady) {
    sensor_.last_valid_local_stamp_ns.reset();
    sensor_.last_valid_vrpn_stamp_ns.reset();
    sensor_.local_pose_ring = {};
    sensor_.vrpn_pose_ring = {};
    controller_ = std::make_unique<DroneController>(sensor_);
    ControllerConfig config;
    ingestFcuConnection(sensor_, true, now_, now_);
    config.pose_source = "physical";
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    controller_->setConfig(config);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::SelfCheck);  // Even if the adapter flag was absent.
    pushVrpn(sensor_, now_ + 0.01, 0, 0, 1);
    controller_->update(now_ + 0.01);
    EXPECT_EQ(state(), state_type::SelfCheck);
    pushLocal(sensor_, now_ + 0.01, 0, 0, 1);
    controller_->update(now_ + 0.01);
    EXPECT_EQ(state(), state_type::Ready);
}

TEST_F(PositionDistanceRuntimeTest, GroundRequiresCurrentOpticalObservationBracketAtReadyAndDueArm) {
    for (bool due_arm : {false, true}) for (bool creeping : {false, true}) {
        SCOPED_TRACE(::testing::Message() << "due_arm=" << due_arm << " creeping=" << creeping);
        controller_.reset();
        sensor_ = SensorData{};
        now_ = 100.0;
        SetUp();
        start();
        auto cfg = controller_->getConfig();
        cfg.safety.localization_delay_s = 0.05;
        controller_->setConfig(cfg);
        for (int i = 0; i < 10; ++i) tick();
        ASSERT_EQ(state(), state_type::Ready);
        if (due_arm) enterFlightState(state_type::TakeoffArmRequest);
        for (int i = 0; i < 290; ++i) tick();
        const double last_local = now_;
        for (int i = 1; i <= 5; ++i) {
            now_ = last_local + i * 0.05;
            if (creeping) {
                const Time stamp(last_local + i * 0.001);
                ASSERT_TRUE(isPoseIngressAccepted(ingestLocalPoseSample(sensor_, stamp.sec, stamp.nsec,
                    now_, 0, 0, 1, 0, 0, 0, 1)));
            }
            pushVrpn(sensor_, now_, 0.3 * i, 0, 1);
        }
        controller_->update(now_);  // The periodic ARM is now due on the same turn.
        ASSERT_EQ(state(), state_type::SelfCheck);
        for (const auto& effect : controller_->flightEffects()) {
            if (const auto* arm = std::get_if<FlightArmRequest>(&effect)) EXPECT_FALSE(arm->arm);
        }
        EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 1.5);
        EXPECT_EQ(sensor_.local_pose_invalid_count, 0u);
    }
}

TEST_F(PositionDistanceRuntimeTest, GroundRejectsInvalidRigidFeedbackAndUnobservableHeadingsAtDueArm) {
    enum Fault { RigidQuaternion, LocalHeading, OpticalHeading };
    for (Fault fault : {RigidQuaternion, LocalHeading, OpticalHeading}) for (bool arm : {false, true}) {
        SCOPED_TRACE(::testing::Message() << "fault=" << fault << " arm=" << arm);
        controller_.reset();
        sensor_ = SensorData{};
        now_ = 100.0;
        SetUp();
        start(TrackingBackend::DFBC);
        ASSERT_EQ(state(), state_type::Ready);
        if (arm) enterFlightState(state_type::TakeoffArmRequest);
        // Gradual rotation keeps optical ingress within its single-frame envelope.
        if (fault != RigidQuaternion) {
            for (unsigned i = 1; i <= 8; ++i) {
                const double pitch = (85.0 * i / 8.0) * M_PI / 180;
                if (fault == LocalHeading) {
                    sensor_.local_qy = std::sin(pitch / 2);
                    sensor_.local_qw = std::cos(pitch / 2);
                } else {
                    sensor_.vrpn_qy = std::sin(pitch / 2);
                    sensor_.vrpn_qw = std::cos(pitch / 2);
                }
                tick();
            }
        }
        for (int i = 0; i < (fault == RigidQuaternion ? 299 : 291); ++i) tick();
        const double half_pitch = 89.99 * M_PI / 360.0;
        if (fault == RigidQuaternion) sensor_.qw = std::numeric_limits<double>::quiet_NaN();
        if (fault == LocalHeading) { sensor_.local_qy = std::sin(half_pitch); sensor_.local_qw = std::cos(half_pitch); }
        if (fault == OpticalHeading) { sensor_.vrpn_qy = std::sin(half_pitch); sensor_.vrpn_qw = std::cos(half_pitch); }
        now_ += 0.001;
        tick();
        EXPECT_FALSE(sensor_.vrpn_pose_invalid);
        EXPECT_EQ(state(), state_type::SelfCheck);
        for (const auto& effect : controller_->flightEffects())
            if (const auto* req = std::get_if<FlightArmRequest>(&effect)) EXPECT_FALSE(req->arm);
    }
}


TEST_F(PositionDistanceRuntimeTest, GroundArmChecksLatestHeadingEvenWhenBracketEndpointsMatchSequences) {
    for (bool singular : {false, true}) {
        SCOPED_TRACE(singular);
        sensor_ = SensorData{};
        now_ = 100.0;
        SetUp();
        start(TrackingBackend::DFBC);
        auto cfg = controller_->getConfig();
        cfg.pose_source = "physical";
        cfg.safety.localization_delay_s = 0.05;
        controller_->setConfig(cfg);
        sensor_.requires_calibrated_imu = sensor_.mavros_inertial_valid = true;
        auto fresh_inputs = [&] {
            ingestFcuConnection(sensor_, true, now_, now_);
            sensor_.calibrated_imu_rx_s = sensor_.calibrated_imu_monotonic_s = now_;
        };
        for (int i = 0; i < 16; ++i) { fresh_inputs(); tick(); }
        ASSERT_EQ(state(), state_type::Ready);
        enterFlightState(state_type::TakeoffArmRequest);
        for (int i = 1; i <= 294; ++i) {
            const double ramp = std::min(1.0, i / 175.0);
            const double half_pitch = singular ? 85.0 * ramp * M_PI / 360.0 : 0.0;
            sensor_.vrpn_qy = sensor_.local_qy = std::sin(half_pitch);
            sensor_.vrpn_qw = sensor_.local_qw = std::cos(half_pitch);
            sensor_.local_x = singular ? 0.0 : 0.62 * ramp;
            fresh_inputs();
            tick();
            ASSERT_EQ(state(), state_type::TakeoffArmRequest);
        }
        const double left = now_;
        now_ += 0.073;
        const double half_pitch = singular ? 89.99 * M_PI / 360.0 : 0.0;
        pushLocal(sensor_, left + 0.060, singular ? 0.0 : 0.81, 0, 1,
                  0, std::sin(half_pitch), 0, std::cos(half_pitch));
        pushVrpn(sensor_, now_, 0, 0, 1, 0, sensor_.vrpn_qy, 0, sensor_.vrpn_qw);
        fresh_inputs();
        controller_->update(now_);
        const auto& pair = controller_->getPositionDistance();
        ASSERT_TRUE(pair.available && pair.headings_observable);
        ASSERT_EQ(pair.optical_seq, sensor_.vrpn_pose_seq);
        ASSERT_EQ(pair.local_bracket_end_seq, sensor_.local_pose_seq);
        EXPECT_LE(pair.metres, cfg.safety.max_aligned_position_error_m);
        bool positive_arm = false;
        for (const auto& effect : controller_->flightEffects()) {
            if (const auto* arm = std::get_if<FlightArmRequest>(&effect))
                positive_arm |= arm->arm && arm->authorization.valid();
        }
        EXPECT_EQ(positive_arm, !singular);
        EXPECT_EQ(state(), singular ? state_type::SelfCheck : state_type::TakeoffArmRequest);
    }
}

TEST_F(PositionDistanceRuntimeTest, GroundRigidEstimateReceiptCapsReadyAndPositiveArmLease) {
    for (bool due_arm : {false, true}) for (double age : {2.46, 2.7}) {
        SCOPED_TRACE(::testing::Message() << due_arm << " age=" << age);
        sensor_ = SensorData{};
        now_ = 100.0;
        SetUp();
        start(TrackingBackend::DFBC);
        auto cfg = controller_->getConfig();
        cfg.pose_source = "physical";
        controller_->setConfig(cfg);
        sensor_.requires_calibrated_imu = sensor_.mavros_inertial_valid = true;
        const auto refresh = [&] {
            ingestFcuConnection(sensor_, true, now_, now_);
            sensor_.calibrated_imu_rx_s = sensor_.calibrated_imu_monotonic_s = now_;
        };
        refresh();
        if (due_arm) enterFlightState(state_type::TakeoffArmRequest);
        for (int i = 0; i < 299; ++i) { refresh(); tick(); }
        now_ += 0.02;
        refresh();
        pushLocal(sensor_, now_, 0, 0, 1);
        pushVrpn(sensor_, now_, 0, 0, 1);
        sensor_.current_monotonic_s = now_;
        sensor_.uav_state_estimate_stats.last_message_time = Time(now_);
        sensor_.uav_state_estimate_stats.last_liveness_time = Time(now_ - age);
        ASSERT_TRUE(sensor_.uav_state_estimate_stats.is_active);
        using Clock = GroundArmAuthorization::Clock;
        const auto before = Clock::now();
        controller_->update(now_);
        const auto after = Clock::now();
        const bool recent = age < kSensorHeartbeatTimeoutS;
        EXPECT_EQ(state(), recent ? (due_arm ? state_type::TakeoffArmRequest : state_type::Ready)
                                  : state_type::SelfCheck);
        bool positive_arm = false;
        for (const auto& effect : controller_->flightEffects()) {
            const auto* arm = std::get_if<FlightArmRequest>(&effect);
            if (!arm || !arm->arm) continue;
            positive_arm = true;
            const double remaining = kSensorHeartbeatTimeoutS - age;
            EXPECT_GE(std::chrono::duration<double>(arm->authorization.expires - before).count(),
                      remaining - 1e-6);
            EXPECT_LE(std::chrono::duration<double>(arm->authorization.expires - after).count(),
                      remaining + 1e-6);
        }
        EXPECT_EQ(positive_arm, recent && due_arm);
    }
}

TEST_F(PositionDistanceRuntimeTest, GroundPassThroughRequiresCurrentVelocityAndImuReceipts) {
    start(TrackingBackend::PX4_LOCAL);
    for (auto* required : {&sensor_.local_velocity_stats, &sensor_.imu_stats}) {
        ASSERT_EQ(state(), state_type::Ready);
        ASSERT_TRUE(required->is_active);
        required->last_message_time = Time(now_ - 2.7);
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::SelfCheck);
        tick();
    }
}

TEST_F(PositionDistanceRuntimeTest, IsolatedReflectionAfterHalfSecondCannotRefreshOrReplaceTrustedPose) {
    start(TrackingBackend::PVA_PD);
    enterFlightState(state_type::Custom1);
    const double before = *sensor_.last_valid_vrpn_rx_s;
    for (unsigned i = 1; i <= 25; ++i) {
        now_ = before + 0.02 * i;
        pushLocal(sensor_, now_, 0, 0, 1);
        provideTrackingInput();
        controller_->update(now_);
    }
    pushVrpn(sensor_, now_, 3, 0, 1);
    controller_->update(now_);
    EXPECT_EQ(sensor_.vrpn_x, 0);
    EXPECT_DOUBLE_EQ(*sensor_.last_valid_vrpn_rx_s, before);
    EXPECT_EQ(state(), state_type::Custom1);
    now_ += 0.02;
    pushLocal(sensor_, now_, 0, 0, 1);
    pushVrpn(sensor_, now_, 0, 0, 1);
    provideTrackingInput();
    controller_->update(now_);
    EXPECT_DOUBLE_EQ(*sensor_.last_valid_vrpn_rx_s, now_);
    EXPECT_EQ(state(), state_type::Custom1);
}

TEST_F(PositionDistanceRuntimeTest, ExactEightHzAlignmentsAccumulateOnlyContinuousDivergence) {
    start();
    auto cfg = controller_->getConfig();
    cfg.enable_yaw_control = true;
    controller_->setConfig(cfg);
    enterFlightState(state_type::Hover);
    // 50 deg > 45 deg default when enable_yaw_control=true.
    // 0.125 s step permits 10 + 300*0.125 = 47.5 deg/frame, so ramp 25 deg then 50 deg.
    const double half_yaw25 = 25 * M_PI / 360.0;
    const double half_yaw50 = 50 * M_PI / 360.0;
    const auto observe = [&](double dt, double half_angle) {
        now_ += dt;
        pushLocal(sensor_, now_, 0, 0, 1);
        pushVrpn(sensor_, now_, 0, 0, 1, 0, 0, std::sin(half_angle), std::cos(half_angle));
        controller_->update(now_);
    };
    observe(0.125, half_yaw25);
    observe(0.125, half_yaw50);
    observe(0.125, half_yaw25);
    observe(0.125, 0);
    observe(0.125, half_yaw25);
    auto continue_breach = [&] {
        for (unsigned i = 0; i < 3; ++i) {
            observe(i % 2 ? 0.120 : 0.130, half_yaw50);
            EXPECT_EQ(state(), state_type::Hover);
        }
    };
    continue_breach();
    // A real interruption prevents two separate breaches from summing past 0.500 s.
    observe(0.5, half_yaw50);
    continue_breach();
    observe(0.14, half_yaw50);
    ASSERT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "aligned_yaw_error");
}

TEST_F(PositionDistanceRuntimeTest, ReadyRejectsMisalignedGroundPoseAndGroundFaultsReturnToSelfCheck) {
    start();
    ASSERT_EQ(state(), state_type::Ready);
    // Ground Ready MUST drop back to SelfCheck on aligned position mismatch (> 0.70 m)
    // and must NEVER preempt to Landing on the ground.
    sensor_.vrpn_x = 1.001;
    tick();
    EXPECT_TRUE(controller_->getPositionDistance().exceeded);
    EXPECT_EQ(state(), state_type::SelfCheck);
    request(event_type::TAKEOFF_REQUESTED);
    EXPECT_EQ(state(), state_type::SelfCheck);

    // Restoring alignment recovers SelfCheck -> Ready.
    sensor_.vrpn_x = 0.0;
    tick();
    ASSERT_EQ(state(), state_type::Ready);

    // When enable_yaw_control=true, ground Ready drops back to SelfCheck on aligned yaw > 45 deg.
    auto cfg = controller_->getConfig();
    cfg.enable_yaw_control = true;
    controller_->setConfig(cfg);
    for (double deg : {20.0, 40.0, 50.0}) {
        now_ += 0.08;
        const double yaw = deg * M_PI / 180.0;
        sensor_.vrpn_qz = std::sin(yaw * 0.5);
        sensor_.vrpn_qw = std::cos(yaw * 0.5);
        tick();
    }
    EXPECT_TRUE(controller_->getPositionDistance().yaw_exceeded);
    EXPECT_EQ(state(), state_type::SelfCheck);

    for (double deg : {30.0, 10.0, 0.0}) {
        now_ += 0.08;
        const double yaw = deg * M_PI / 180.0;
        sensor_.vrpn_qz = std::sin(yaw * 0.5);
        sensor_.vrpn_qw = std::cos(yaw * 0.5);
        tick();
    }
    ASSERT_EQ(state(), state_type::Ready);

    sensor_.state_stats.is_active = false;
    tick();
    EXPECT_EQ(state(), state_type::SelfCheck);

    sensor_.state_stats.is_active = true;
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    ingestVrpnPoseSample(sensor_, 200, 0, now_ + 0.005, qnan, qnan, qnan, qnan, qnan, qnan, qnan);
    controller_->update(now_ += 0.01);
    EXPECT_EQ(state(), state_type::SelfCheck);
    tick();
    ASSERT_EQ(state(), state_type::Ready);

    // Takeoff is admitted from Ready once canonical & local poses are active, valid, and aligned.
    request(event_type::TAKEOFF_REQUESTED);
    EXPECT_EQ(state(), state_type::TakeoffInit);
}

TEST_F(PositionDistanceRuntimeTest, GroundStatesNeverLandBecauseOfPositionDistance) {
    sensor_.state_stats.is_active = false;
    now_ += 0.005;
    pushVrpn(sensor_, now_, 0.85, 0.0, 1.0);
    start();
    ASSERT_EQ(state(), state_type::SelfCheck);
    ASSERT_TRUE(controller_->getPositionDistance().exceeded);
    for (int i = 0; i < 20; ++i) {
        tick();
        EXPECT_EQ(state(), state_type::SelfCheck);
    }
    sensor_.state_stats.is_active = true;
    tick();
    // Misaligned ground pose stays in SelfCheck (never Ready, never Landing).
    ASSERT_EQ(state(), state_type::SelfCheck);
    for (int i = 0; i < 20; ++i) {
        tick();
        EXPECT_EQ(state(), state_type::SelfCheck);
    }
    sensor_.vrpn_x = 0.0;
    tick();
    EXPECT_EQ(state(), state_type::Ready);
}

TEST_F(PositionDistanceRuntimeTest, ReadyRequiresActiveValidLocalAndVrpnPoses) {
    sensor_.vrpn_pose_stats.is_active = false;
    start();
    EXPECT_EQ(state(), state_type::SelfCheck);
    request(event_type::TAKEOFF_REQUESTED);
    EXPECT_EQ(state(), state_type::SelfCheck);

    sensor_.vrpn_pose_stats.is_active = true;
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    request(event_type::TAKEOFF_REQUESTED);
    EXPECT_EQ(state(), state_type::TakeoffInit);
}

TEST_F(PositionDistanceRuntimeTest, ReadySelectsAirborneBeforeTakeoff) {
    start();
    ASSERT_EQ(state(), state_type::Ready);
    sensor_.fcu_armed = true;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    tick();
    EXPECT_EQ(state(), state_type::Landing);
}

TEST_F(PositionDistanceRuntimeTest, TransitionKeepsBothDueAndLandingSetpointsInOrder) {
    start();
    enterFlightState(state_type::Hover);
    now_ += 0.04;  // Hover's existing 30 Hz publication is due on the next turn.
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Land, now_));
    tick();
    ASSERT_EQ(state(), state_type::Landing);
    const auto& outputs = controller_->flightEffects();
    ASSERT_GE(outputs.size(), 3U);
    EXPECT_TRUE(std::holds_alternative<FlightSetpoint>(outputs[0]));
    EXPECT_TRUE(std::holds_alternative<FlightSetpoint>(outputs[1]));
    EXPECT_TRUE(std::holds_alternative<FlightEvents>(outputs[2]));
}

TEST_F(PositionDistanceRuntimeTest, PreArmRevalidatesAlignmentAndSuppressesDueArmRequest) {
    start();
    auto cfg = controller_->getConfig();
    cfg.enable_yaw_control = true;
    controller_->setConfig(cfg);
    enterFlightState(state_type::TakeoffArmRequest);
    // Leave all receipts live. Gradually introduce yaw error (> 45 deg) exactly when the
    // three-second ARM retry becomes due, without introducing a jump.
    for (int i = 0; i < 295; ++i) tick();
    const double step = 10.0 * M_PI / 180.0;
    for (int n = 1; n <= 5; ++n) {
        sensor_.vrpn_qz = std::sin(n * step / 2);
        sensor_.vrpn_qw = std::cos(n * step / 2);
        tick();
    }
    EXPECT_TRUE(controller_->getPositionDistance().yaw_exceeded);
    EXPECT_EQ(state(), state_type::SelfCheck);
    for (const auto& effect : controller_->flightEffects()) {
        if (const auto* request = std::get_if<FlightArmRequest>(&effect)) EXPECT_FALSE(request->arm);
    }
    for (int n = 4; n >= 0; --n) {
        sensor_.vrpn_qz = std::sin(n * step / 2);
        sensor_.vrpn_qw = std::cos(n * step / 2);
        tick();
    }
    EXPECT_EQ(state(), state_type::Ready);
}

enum class StatusAfterExit { Altctl, Offboard, ArmedOffboard };

class DisarmedOffboardExitTest : public PositionDistanceRuntimeTest,
                                public ::testing::WithParamInterface<StatusAfterExit> {};

TEST_P(DisarmedOffboardExitTest, RevokesQueuedArmAndRequiresFreshTakeoff) {
    start();
    enterFlightState(state_type::TakeoffArmRequest);
    const auto wait_for_arm = [&]() -> std::optional<FlightArmRequest> {
        for (int i = 0; i < 310; ++i) {
            tick();
            for (const auto& effect : controller_->flightEffects())
                if (const auto* arm = std::get_if<FlightArmRequest>(&effect); arm && arm->arm)
                    return *arm;
        }
        return {};
    };
    const auto queued = wait_for_arm();
    ASSERT_TRUE(queued && queued->authorization.valid());

    // Put an old Takeoff beyond two owner batches. It must not restart the sequence.
    for (int i = 0; i < 140; ++i) ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    const auto report_mode = [&](const std::string& mode, bool armed = false) {
        controller_->observeGroundFcuStatus(true, armed, mode);
        sensor_.fcu_armed = armed;
        sensor_.fcu_mode = mode;
        sensor_.state_stats.is_new = true;
    };
    report_mode("ALTCTL");
    EXPECT_FALSE(queued->authorization.valid());  // Even before the next owner turn.
    if (GetParam() != StatusAfterExit::Altctl)
        report_mode("OFFBOARD", GetParam() == StatusAfterExit::ArmedOffboard);
    now_ += 3.0;  // A new positive ARM would be due now.
    tick();
    ASSERT_EQ(state(), state_type::SelfCheck);
    for (const auto& effect : controller_->flightEffects())
        if (const auto* arm = std::get_if<FlightArmRequest>(&effect)) EXPECT_FALSE(arm->arm);
    report_mode("OFFBOARD");
    for (int i = 0; i < 5; ++i) {
        tick();
        ASSERT_EQ(state(), state_type::Ready);
    }
    EXPECT_FALSE(queued->authorization.valid());
    enterFlightState(state_type::TakeoffArmRequest);  // New explicit Takeoff and mode confirmation.
    const auto new_arm = wait_for_arm();
    ASSERT_TRUE(new_arm && new_arm->authorization.valid());
    EXPECT_FALSE(queued->authorization.valid());
}

INSTANTIATE_TEST_SUITE_P(FcuStatusOrder, DisarmedOffboardExitTest, ::testing::Values(
    StatusAfterExit::Altctl, StatusAfterExit::Offboard, StatusAfterExit::ArmedOffboard));

TEST_F(PositionDistanceRuntimeTest, TakeoffPublishesSetpointBeforeInitialDisarmRequest) {
    start();
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    tick();
    ASSERT_EQ(state(), state_type::TakeoffInit);
    const auto& outputs = controller_->flightEffects();
    ASSERT_GE(outputs.size(), 2U);
    EXPECT_TRUE(std::holds_alternative<FlightSetpoint>(outputs[0]));
    const auto* disarm = std::get_if<FlightArmRequest>(&outputs[1]);
    ASSERT_NE(disarm, nullptr);
    EXPECT_FALSE(disarm->arm);
}

TEST_F(PositionDistanceRuntimeTest, CommandAfterFullTurnBatchRemainsForNextTurn) {
    start();
    for (int i = 0; i < 64; ++i)
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    tick();
    EXPECT_EQ(state(), state_type::Ready);
    tick();
    EXPECT_EQ(state(), state_type::TakeoffInit);
}

TEST_F(PositionDistanceRuntimeTest, FullOriginalCommandQueueReportsFailure) {
    start();
    for (int i = 0; i < 4096; ++i)
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    const auto generation = controller_->groundArmGeneration();
    const auto result = controller_->postCommand(FlightCommand::Land, now_);
    EXPECT_FALSE(result);
    EXPECT_NE(controller_->groundArmGeneration(), generation);
}

class SameTurnCommandTest : public PositionDistanceRuntimeTest,
                            public ::testing::WithParamInterface<bool> {};

TEST_P(SameTurnCommandTest, LandWinsOverTrackingRegardlessOfArrivalOrder) {
    start(TrackingBackend::DFBC);
    enterFlightState(state_type::Hover);
    const FlightCommand first = GetParam() ? FlightCommand::Land : FlightCommand::Track;
    const FlightCommand second = GetParam() ? FlightCommand::Track : FlightCommand::Land;
    ASSERT_TRUE(controller_->postCommand(first, now_));
    ASSERT_TRUE(controller_->postCommand(second, now_));
    tick();
    ASSERT_EQ(state(), state_type::Landing);
    for (const auto& output : controller_->flightEffects()) {
        EXPECT_FALSE(std::holds_alternative<FlightReferenceActivation>(output));
    }
}

TEST_P(SameTurnCommandTest, HoverWinsOverTrackingDuringAscentInEitherArrivalOrder) {
    start(TrackingBackend::DFBC);
    enterFlightState(state_type::TakeoffAscending);
    const FlightCommand first = GetParam() ? FlightCommand::Hover : FlightCommand::Track;
    const FlightCommand second = GetParam() ? FlightCommand::Track : FlightCommand::Hover;
    ASSERT_TRUE(controller_->postCommand(first, now_));
    ASSERT_TRUE(controller_->postCommand(second, now_));
    tick();
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_FALSE(controller_->custom1Requested());
    tick();
    EXPECT_EQ(state(), state_type::Hover);
}

INSTANTIATE_TEST_SUITE_P(BothArrivalOrders, SameTurnCommandTest, ::testing::Bool());

TEST_F(PositionDistanceRuntimeTest, SameTurnPositionSafetyWinsOverTracking) {
    start(TrackingBackend::DFBC);
    enterFlightState(state_type::Hover);
    // Ordinary disagreement stays diagnostic. A simultaneous gross local bounds
    // violation must still preempt the Track command and suppress activation.
    sensor_.local_x = 200.0;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
    tick();
    ASSERT_EQ(state(), state_type::Landing);
    for (const auto& output : controller_->flightEffects()) {
        EXPECT_FALSE(std::holds_alternative<FlightReferenceActivation>(output));
    }
}

TEST_F(PositionDistanceRuntimeTest, LandWinsOverArmedReturnDuringTakeoffInit) {
    start();
    enterFlightState(state_type::TakeoffInit);
    sensor_.fcu_armed = true;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Land, now_));
    tick();
    EXPECT_EQ(state(), state_type::Landing);
}

TEST_F(PositionDistanceRuntimeTest, DeferredCompletionIsDiagnosedOnlyWhenItActuallyOccurs) {
    start();
    enterFlightState(state_type::TakeoffAscending);
    sensor_.local_z = sensor_.vrpn_z = sensor_.z = controller_->getSetpoint().z;
    for (int i = 0; i < 4; ++i) {
        sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = true;
        tick();
        ASSERT_EQ(state(), state_type::TakeoffAscending);
    }
    sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = true;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Land, now_));
    tick();
    ASSERT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->flightDiagnosticEvents(),
              (std::vector<uint32_t>{event_type::LANDING_REQUESTED, event_type::ALTITUDE_REACHED}));

    // The old engine makes the unselected completion visible to the next
    // control turn; that is the same completion, not a second occurrence.
    tick();
    EXPECT_TRUE(controller_->flightDiagnosticEvents().empty());
}

TEST_F(PositionDistanceRuntimeTest, GroundReconfigureRetainsExistingCustom1PublishCadence) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    request(event_type::LANDING_REQUESTED);
    ASSERT_EQ(state(), state_type::Landing);

    sensor_.local_z = sensor_.vrpn_z = sensor_.z = 0.0;
    sensor_.fcu_armed = false;
    for (int i = 0; i < 5; ++i) {
        sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = true;
        sensor_.state_stats.is_new = true;
        tick();
    }
    ASSERT_EQ(state(), state_type::SelfCheck);
    tick();
    ASSERT_EQ(state(), state_type::Ready);

    auto config = controller_->getConfig();
    config.tracking_backend = TrackingBackend::SMC;
    controller_->setConfig(config);
    enterFlightState(state_type::Custom1);
    tick();  // First waiting-reference setpoint.
    ASSERT_TRUE(std::any_of(controller_->flightEffects().begin(), controller_->flightEffects().end(),
                            [](const FlightEffect& effect) {
                                return std::holds_alternative<FlightSetpoint>(effect);
                            }));
    now_ += 0.01;
    tick();  // The previously configured 10 ms PVA cadence still applies.
    EXPECT_TRUE(std::any_of(controller_->flightEffects().begin(), controller_->flightEffects().end(),
                            [](const FlightEffect& effect) {
                                return std::holds_alternative<FlightSetpoint>(effect);
                            }));
}

TEST_F(PositionDistanceRuntimeTest, RealSetpointDeadlineDoesNotMoveOnAnEarlyTurn) {
    start();
    EXPECT_FALSE(controller_->update(now_));
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    now_ += 0.01;
    EXPECT_TRUE(controller_->update(now_));  // Continue the entered state once.
    ASSERT_EQ(state(), state_type::TakeoffInit);
    EXPECT_FALSE(controller_->update(now_));

    const auto due = controller_->nextWake();
    ASSERT_TRUE(due);
    EXPECT_NEAR(*due - now_, kLocalSetpointPublishInterval, 1e-9);
    controller_->update(std::nextafter(*due, -std::numeric_limits<double>::infinity()));
    EXPECT_FALSE(std::any_of(controller_->flightEffects().begin(), controller_->flightEffects().end(),
                             [](const FlightEffect& effect) {
                                 return std::holds_alternative<FlightSetpoint>(effect);
                             }));
    ASSERT_TRUE(controller_->nextWake());
    EXPECT_DOUBLE_EQ(*controller_->nextWake(), *due);
    controller_->update(*due);
    EXPECT_TRUE(std::any_of(controller_->flightEffects().begin(), controller_->flightEffects().end(),
                            [](const FlightEffect& effect) {
                                return std::holds_alternative<FlightSetpoint>(effect);
                            }));
}

TEST_F(PositionDistanceRuntimeTest, ExistingTakeoffTimeoutRemainsStrictAtTheDeadline) {
    start();
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, 101.0));
    pushLocal(sensor_, 101.0, sensor_.local_x, sensor_.local_y, sensor_.local_z);
    pushVrpn(sensor_, 101.0, sensor_.vrpn_x, sensor_.vrpn_y, sensor_.vrpn_z);
    controller_->update(101.0);
    ASSERT_EQ(state(), state_type::TakeoffInit);
    // Keep pose streams fresher than the 2.0 s stale deadline while TakeoffInit
    // runs toward its strict 10.0 s timeout at 111.0 s.
    for (double t = 102.5; t < 110.5; t += 1.5) {
        pushLocal(sensor_, t, sensor_.local_x, sensor_.local_y, sensor_.local_z);
        pushVrpn(sensor_, t, sensor_.vrpn_x, sensor_.vrpn_y, sensor_.vrpn_z);
        controller_->update(t);
        sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = false;
        ASSERT_EQ(state(), state_type::TakeoffInit);
    }
    controller_->update(111.0);
    ASSERT_EQ(state(), state_type::TakeoffInit);
    const auto due = controller_->nextWake();
    ASSERT_TRUE(due);
    EXPECT_GT(*due, 111.0);
    EXPECT_LT(*due, 111.000001);
    controller_->update(*due);
    EXPECT_EQ(state(), state_type::Landing);
}

TEST_F(PositionDistanceRuntimeTest, FreshImuObservationsDoNotDependOnEmptyTurns) {
    sensor_.local_pos_stats.is_active = false;
    controller_ = std::make_unique<DroneController>(sensor_);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    config.takeoff_altitude = 1.0;
    config.safety.acc_saturation_xy = 1.0;
    config.safety.acc_saturation_z = 1.0;
    config.safety.emergency_acc_xy = 1.0;
    config.safety.emergency_acc_z = 1.0;
    controller_->setConfig(config);
    controller_->getSetpoint().type_mask = kDefaultPvaLocalTypeMask;
    controller_->getSetpoint().ax = 2.0;

    controller_->onFreshImu();
    tick();
    EXPECT_EQ(state(), state_type::SelfCheck);
    sensor_.local_pos_stats.is_active = true;
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    enterFlightState(state_type::Hover);
    controller_->getSetpoint().type_mask = kDefaultPvaLocalTypeMask;
    controller_->getSetpoint().ax = 2.0;
    controller_->onFreshImu();
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->flightDiagnosticEvents(),
              (std::vector<uint32_t>{event_type::SAFE_CONTROL_SATURATION_XY}));
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "acc_saturation_xy_demand");
    EXPECT_DOUBLE_EQ(controller_->getLastSafetyTrigger().dt_s, 0.0);
    EXPECT_DOUBLE_EQ(controller_->getLastSafetyTrigger().measured, 2.0);
    tick();  // A wake without another observation must not replay the same sample.
    EXPECT_TRUE(controller_->flightDiagnosticEvents().empty());
}

TEST_F(PositionDistanceRuntimeTest, DistinctImuSamplesEachProduceTheirOwnSaturationFacts) {
    start();
    auto config = controller_->getConfig();
    config.safety.acc_saturation_xy = 1.0;
    config.safety.acc_saturation_z = 1.0;
    config.safety.emergency_acc_xy = 1.0;
    config.safety.emergency_acc_z = 1.0;
    controller_->setConfig(config);
    enterFlightState(state_type::Hover);
    controller_->onFreshImu();  // Hover zero setpoint is not saturated.
    tick();
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_TRUE(controller_->flightDiagnosticEvents().empty());

    controller_->getSetpoint().type_mask = kDefaultPvaLocalTypeMask;
    controller_->getSetpoint().ax = 2.0;
    controller_->getSetpoint().az = -2.0;
    controller_->onFreshImu();
    controller_->onFreshImu();  // Two distinct received samples in the same turn.
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->flightDiagnosticEvents(),
              (std::vector<uint32_t>{event_type::SAFE_CONTROL_SATURATION_XY,
                                     event_type::SAFE_CONTROL_SATURATION_Z,
                                     event_type::SAFE_CONTROL_SATURATION_XY,
                                     event_type::SAFE_CONTROL_SATURATION_Z}));
    sensor_.imu_stats.is_new = true;  // No new ingress: flags cannot replay a sample.
    tick();
    EXPECT_TRUE(controller_->flightDiagnosticEvents().empty());
}

class PositionDistanceFlightTest : public PositionDistanceRuntimeTest,
                                   public ::testing::WithParamInterface<uint32_t> {};

TEST_P(PositionDistanceFlightTest, OnlyFlightStatesEnterExistingLandingOnce) {
    const auto target = GetParam();
    start(target == state_type::Custom1 ? TrackingBackend::DFBC : TrackingBackend::PX4_LOCAL);
    enterFlightState(target);
    ASSERT_EQ(state(), target);
    tick();
    ASSERT_EQ(state(), target);  // Normal distance does not interrupt flight.

    // In the early Takeoff children, also prove the parent safety rule wins
    // over the existing child-level armed/Ready transition.
    sensor_.fcu_armed = true;
    sensor_.local_x = 120.0;  // Independently measured outside the gross local arena.
    tick();
    ASSERT_EQ(state(), state_type::Landing);

    // Landing::onEnter clears this latch; onTick does not. Its survival proves
    // no Landing re-entry, without timing sleeps or an added production counter.
    controller_->requestCustom1Tracking();
    for (int i = 0; i < 100; ++i) {
        tick();
        ASSERT_EQ(state(), state_type::Landing);
        ASSERT_TRUE(controller_->custom1Requested());
        for (const auto event : controller_->flightDiagnosticEvents()) {
            EXPECT_NE(event, event_type::LANDING_REQUESTED);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(
    ExistingFlightStates, PositionDistanceFlightTest,
    ::testing::Values(state_type::TakeoffInit, state_type::TakeoffOffboardRequest,
                      state_type::TakeoffArmRequest, state_type::TakeoffAscending,
                      state_type::Hover, state_type::Custom1));

TEST_F(PositionDistanceRuntimeTest, AllActivePhasesQuarantineSingleInvalidSe3Pose) {
    for (const uint32_t target : {state_type::TakeoffInit, state_type::TakeoffOffboardRequest,
                                  state_type::TakeoffArmRequest, state_type::TakeoffAscending,
                                  state_type::Hover, state_type::Custom1}) {
        SensorData sd;
        sd.local_pos_stats.is_active = true;
        sd.local_velocity_stats.is_active = true;
        sd.imu_stats.is_active = true;
        sd.state_stats.is_active = true;
        sd.uav_state_estimate_stats.is_active = true;
        sd.vrpn_pose_stats.is_active = true;
        sd.uav_state_estimator_state =
            rigid_state_estimator_msgs::RigidStateEstimate::STATE_RUNNING;
        sd.fcu_connected = true;
        double t = 100.0;
        ingestLocalPoseSample(sd, 100, 0, t, 1.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0);
        ingestVrpnPoseSample(sd, 100, 0, t, 1.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0);

        test::receiveGroundBackendInputs(sd, t);
        DroneController ctrl(sd);
        ControllerConfig cfg;
        cfg.tracking_backend =
            (target == state_type::Custom1) ? TrackingBackend::DFBC : TrackingBackend::PX4_LOCAL;
        cfg.takeoff_altitude = 1.0;
        ctrl.setConfig(cfg);

        auto step = [&](double dt = 0.01) {
            t += dt;
            sd.z = sd.local_z;
            ctrl.update(t);
            sd.local_pos_stats.is_new = false;
            sd.vrpn_pose_stats.is_new = false;
            sd.state_stats.is_new = false;
        };
        step();
        ASSERT_EQ(static_cast<uint32_t>(ctrl.flightState()), state_type::Ready);
        ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t));
        step();
        if (target != state_type::TakeoffInit) {
            sd.fcu_mode = "ALTCTL";
            sd.state_stats.is_new = true;
            step();
            sd.state_stats.is_new = true;
            step();
            if (target != state_type::TakeoffOffboardRequest) {
                sd.fcu_mode = "OFFBOARD";
                sd.state_stats.is_new = true;
                step();
                if (target != state_type::TakeoffArmRequest) {
                    sd.fcu_armed = true;
                    sd.state_stats.is_new = true;
                    step();
                    if (target == state_type::Hover || target == state_type::Custom1) {
                        for (int i = 0; i < 6; ++i) {
                            t += 0.02;
                            const uint64_t ns = static_cast<uint64_t>(std::llround(t * 1e9));
                            ingestLocalPoseSample(sd, static_cast<uint32_t>(ns / 1000000000ULL),
                                                  static_cast<uint32_t>(ns % 1000000000ULL), t, 1.0,
                                                  2.0, 1.0, 0.0, 0.0, 0.0, 1.0);
                            ingestVrpnPoseSample(sd, static_cast<uint32_t>(ns / 1000000000ULL),
                                                 static_cast<uint32_t>(ns % 1000000000ULL), t, 1.0,
                                                 2.0, 1.0, 0.0, 0.0, 0.0, 1.0);
                            sd.local_pos_stats.is_new = true;
                            sd.vrpn_pose_stats.is_new = true;
                            sd.uav_state_estimate_stats.is_new = true;
                            sd.z = sd.local_z;
                            ctrl.update(t);
                            sd.local_pos_stats.is_new = false;
                            sd.vrpn_pose_stats.is_new = false;
                            sd.uav_state_estimate_stats.is_new = false;
                            sd.state_stats.is_new = false;
                        }
                        if (target == state_type::Custom1) {
                            ASSERT_TRUE(ctrl.postCommand(FlightCommand::Track, t));
                            step();
                        }
                    }
                }
            }
        }
        ASSERT_EQ(static_cast<uint32_t>(ctrl.flightState()), target);

        const double qnan = std::numeric_limits<double>::quiet_NaN();
        const auto invalid_res =
            ingestVrpnPoseSample(sd, 101, 0, t + 0.01, qnan, qnan, qnan, qnan, qnan, qnan, qnan);
        EXPECT_EQ(invalid_res, PoseIngressResult::RejectedInvalid);
        EXPECT_TRUE(sd.vrpn_pose_invalid);
        EXPECT_DOUBLE_EQ(sd.vrpn_x, 1.0);
        EXPECT_DOUBLE_EQ(sd.vrpn_y, 2.0);
        EXPECT_DOUBLE_EQ(sd.vrpn_z, 1.0);
        step();
        EXPECT_NE(ctrl.flightState(), FlightState::Landing);
        EXPECT_FALSE(ctrl.getLastSafetyTrigger().triggered);
        EXPECT_DOUBLE_EQ(*sd.last_valid_vrpn_rx_s, *sd.last_valid_local_rx_s);
    }
}

TEST_F(PositionDistanceRuntimeTest, Aligned50MsDelayPairingAndUnpairableNonFault) {
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    ingestLocalPoseSample(sd, 100, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    t = 100.05;
    ingestLocalPoseSample(sd, 100, 50000000, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestVrpnPoseSample(sd, 100, 50000000, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);

    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.safety.localization_delay_s = 0.050;
    cfg.safety.max_aligned_position_error_m = 0.50;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_EQ(ctrl.flightState(), FlightState::Ready);

    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    sd.fcu_mode = "ALTCTL";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_mode = "OFFBOARD";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_armed = true;
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    for (int i = 0; i < 6; ++i) {
        const uint32_t nsec = static_cast<uint32_t>((i + 2) * 50000000);
        ingestLocalPoseSample(sd, 100, nsec, t += 0.05, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
        ingestVrpnPoseSample(sd, 100, nsec, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
        sd.local_pos_stats.is_new = sd.vrpn_pose_stats.is_new = true;
        ctrl.update(t);
    }
    ASSERT_EQ(ctrl.flightState(), FlightState::Hover);

    // Move at 12 m/s only along local & vrpn consistently at t_vrpn = t_local + 50 ms.
    // Naive same-time diff = 12 * 0.05 = 0.60 m (> 0.50 m!), aligned 50 ms diff = 0.00 m.
    t = 101.0;
    ingestLocalPoseSample(sd, 101, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestLocalPoseSample(sd, 101, 40000000, t + 0.04, 0.48, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestLocalPoseSample(sd, 101, 80000000, t + 0.08, 0.96, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestVrpnPoseSample(sd, 101, 90000000, t + 0.09, 0.48, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ctrl.update(t + 0.09);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    ASSERT_TRUE(ctrl.getPositionDistance().available);
    EXPECT_NEAR(ctrl.getPositionDistance().metres, 0.0, 1e-6);
    EXPECT_FALSE(ctrl.getPositionDistance().exceeded);

    // Gap > 100 ms in local_history must mark available=false and NEVER fault.
    ingestLocalPoseSample(sd, 101, 250000000, t + 0.25, 0.96, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestVrpnPoseSample(sd, 101, 200000000, t + 0.26, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ctrl.update(t + 0.26);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    EXPECT_FALSE(ctrl.getPositionDistance().available);

    // Duplicate/regressing stamp increments anomaly count, never faults & never refreshes rx.
    const double saved_vrpn_rx = *sd.last_valid_vrpn_rx_s;
    const auto dup = ingestVrpnPoseSample(sd, 101, 200000000, t + 0.50, 2.0, 0.0, 1.0, 0.0, 0.0,
                                          0.0, 1.0);
    EXPECT_EQ(dup, PoseIngressResult::AcceptedNonFreshStamp);
    EXPECT_DOUBLE_EQ(*sd.last_valid_vrpn_rx_s, saved_vrpn_rx);
    ctrl.update(t + 0.50);
    EXPECT_GE(ctrl.getMocapStampAnomalyCount(), 1U);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
}

TEST_F(PositionDistanceRuntimeTest, RealDtJumpToleranceS3DoubleCoverGrossBoundsAndWakeTimeout) {
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    ingestLocalPoseSample(sd, 100, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestVrpnPoseSample(sd, 100, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.safety.max_aligned_position_error_m = 5.0;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    sd.fcu_mode = "ALTCTL";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_mode = "OFFBOARD";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_armed = true;
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    for (int i = 0; i < 6; ++i) {
        pushLocal(sd, t += 0.01, 0.0, 0.0, 1.0);
        pushVrpn(sd, t, 0.0, 0.0, 1.0);
        ctrl.update(t);
    }
    ASSERT_EQ(ctrl.flightState(), FlightState::Hover);

    // 0.2 s gap at 6 m/s (1.2 m <= 2.2 m limit) and 50 deg (<= 65 deg limit): NO fault.
    const double a50 = 50.0 * M_PI / 180.0;
    pushVrpn(sd, t + 0.20, 1.2, 0.0, 1.0, 0.0, 0.0, std::sin(a50 * 0.5), std::cos(a50 * 0.5));
    ctrl.update(t + 0.20);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // S3 double-cover: q -> -q has shortest angle 0 rad, NO jump fault.
    pushVrpn(sd, t + 0.25, 1.2, 0.0, 1.0, 0.0, 0.0, -std::sin(a50 * 0.5), -std::cos(a50 * 0.5));
    ctrl.update(t + 0.25);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // 0.4 s gap at 6 m/s (2.4 m <= 3.4 m limit) and 100 deg total rotation (+50 deg <= 115 deg):
    const double a100 = 100.0 * M_PI / 180.0;
    pushLocal(sd, t + 0.65, 3.6, 0.0, 1.0, 0.0, 0.0, std::sin(a100 * 0.5), std::cos(a100 * 0.5));
    pushVrpn(sd, t + 0.65, 3.6, 0.0, 1.0, 0.0, 0.0, std::sin(a100 * 0.5), std::cos(a100 * 0.5));
    ctrl.update(t + 0.65);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // Repeated teleports are compared against the last trusted pose.
    pushVrpn(sd, t + 0.75, 6.0, 0.0, 1.0, 0.0, 0.0, std::sin(a100 * 0.5), std::cos(a100 * 0.5));
    ctrl.update(t + 0.75);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    pushVrpn(sd, t + 0.83, 6.0, 0.0, 1.0);
    pushVrpn(sd, t + 0.91, 6.0, 0.0, 1.0);
    ctrl.update(t + 0.91);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    EXPECT_DOUBLE_EQ(sd.vrpn_x, 3.6);
}

TEST_F(PositionDistanceRuntimeTest, PerAxisJumpDiagonalVsAxisAndNormalizedQuaternionDot) {
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    pushLocal(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    pushVrpn(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.safety.max_aligned_position_error_m = 5.0;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    sd.fcu_mode = "ALTCTL";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_mode = "OFFBOARD";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_armed = true;
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    pushLocal(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    pushVrpn(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    for (int i = 0; i < 6; ++i) {
        pushLocal(sd, t += 0.01, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
        pushVrpn(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
        ctrl.update(t);
    }
    ASSERT_EQ(ctrl.flightState(), FlightState::Hover);

    // Repeated non-unit quaternion q=(0,0,0,0.96) at dt=0.004 s -> 0 rad angular jump (NO Land).
    t += 0.004;
    pushLocal(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    pushVrpn(sd, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.96);
    ctrl.update(t);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // Diagonal dx=dy=dz=0.70 m in dt=0.033 s: hypot=1.212 > 1.198, but max_axis=0.70 <= 1.198!
    t += 0.033;
    pushLocal(sd, t, 0.70, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    pushVrpn(sd, t, 0.70, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    ctrl.update(t);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // A single-axis reflection is quarantined; the return frame is compared to the trusted pose.
    t += 0.033;
    pushVrpn(sd, t, 1.95, 0.70, 1.70, 0.0, 0.0, 0.0, 0.96);
    ctrl.update(t);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    EXPECT_DOUBLE_EQ(sd.vrpn_x, 0.70);
    pushVrpn(sd, t + 0.033, 0.70, 0.70, 1.70);
    ctrl.update(t + 0.033);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
}

TEST_F(PositionDistanceRuntimeTest, LocalEstimatorCorrectionDoesNotMaskGrossArenaBounds) {
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    pushLocal(sd, t, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0);
    pushVrpn(sd, t, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0);
    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 0.1;
    cfg.safety.max_aligned_position_error_m = 50.0;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    sd.fcu_mode = "ALTCTL";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_mode = "OFFBOARD";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_armed = true;
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    for (int i = 0; i < 6; ++i) {
        pushLocal(sd, t += 0.01, 0.0, 0.0, 0.1);
        pushVrpn(sd, t, 0.0, 0.0, 0.1);
        ctrl.update(t);
    }
    ASSERT_EQ(ctrl.flightState(), FlightState::Hover);

    // A one-frame local estimator correction does not prove ground contact or a physical runaway.
    pushLocal(sd, t += 0.02, 2.5, 0.0, 0.05);
    ctrl.update(t);
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);
    EXPECT_FALSE(ctrl.isLocalPositionFaulted());

    // Separate check for local gross bounds (x = 120.0 -> SAFE_LOCAL_GROSS_BOUNDS_VIOLATION).
    SensorData sd2;
    sd2.local_pos_stats.is_active = sd2.local_velocity_stats.is_active = true;
    sd2.imu_stats.is_active = sd2.state_stats.is_active = sd2.vrpn_pose_stats.is_active = true;
    sd2.fcu_connected = true;
    t = 200.0;
    pushLocal(sd2, t, 99.5, 0.0, 1.0);
    pushVrpn(sd2, t, 99.5, 0.0, 1.0);
    test::receiveGroundBackendInputs(sd2, t);
    DroneController ctrl2(sd2);
    cfg.takeoff_altitude = 1.0;
    ctrl2.setConfig(cfg);
    ctrl2.update(t);
    ASSERT_TRUE(ctrl2.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl2.update(t);
    pushLocal(sd2, t += 0.2, 100.2, 0.0, 1.0);
    ctrl2.update(t);
    EXPECT_EQ(ctrl2.flightState(), FlightState::Landing);
    EXPECT_EQ(ctrl2.getLastSafetyTrigger().event_id, event_type::SAFE_LOCAL_GROSS_BOUNDS_VIOLATION);
    EXPECT_TRUE(ctrl2.isLocalPositionFaulted());
}

TEST_F(PositionDistanceRuntimeTest, RecoveredCoalescedReflectionStaysActiveAndPersistent130HzInvalidBurstLands) {
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    pushLocal(sd, t, 0.0, 0.0, 1.0);
    pushVrpn(sd, t, 0.0, 0.0, 1.0);

    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    ASSERT_EQ(ctrl.flightState(), FlightState::TakeoffInit);

    // Coalesced burst: ONE invalid qNaN frame followed immediately by a valid frame BEFORE one update().
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    ingestVrpnPoseSample(sd, 100, 15000000, t + 0.005, qnan, qnan, qnan, qnan, qnan, qnan, qnan);
    pushVrpn(sd, t + 0.008, 0.0, 0.0, 1.0);
    EXPECT_FALSE(sd.vrpn_pose_invalid);
    EXPECT_EQ(sd.vrpn_pose_invalid_count, 1U);
    ctrl.update(t + 0.01);
    EXPECT_NE(ctrl.flightState(), FlightState::Landing);
    EXPECT_FALSE(ctrl.getLastSafetyTrigger().triggered);

    // Feed invalid frames at 130 Hz through the strict trusted-pose timeout. Landing holds idempotently
    // and emitted error log entries stay bounded (<= 3).
    g_counted_error_logs.store(0, std::memory_order_relaxed);
    setLogSink(&countingErrorLogSink);
    double burst_t = t + 0.01;
    for (int i = 0; i < 300; ++i) {
        burst_t += 1.0 / 130.0;
        const uint64_t ns = static_cast<uint64_t>(std::llround(burst_t * 1e9));
        ingestVrpnPoseSample(sd, static_cast<uint32_t>(ns / 1000000000ULL),
                             static_cast<uint32_t>(ns % 1000000000ULL), burst_t, qnan, qnan, qnan,
                             qnan, qnan, qnan, qnan);
        pushLocal(sd, burst_t, 0.0, 0.0, 1.0);
        ctrl.update(burst_t);
        if (burst_t - *sd.last_valid_vrpn_rx_s <= 2.0) EXPECT_NE(ctrl.flightState(), FlightState::Landing);
        else EXPECT_EQ(ctrl.flightState(), FlightState::Landing);
    }
    setLogSink(nullptr);
    EXPECT_LE(g_counted_error_logs.load(std::memory_order_relaxed), 3);
}

TEST_F(PositionDistanceRuntimeTest, ControlVelocityBoundsAndSilentTimeoutWakeAndRequireFlag) {
    // require_control_velocity_bounds=true without controlVelocityBounds must throw.
    EXPECT_THROW(readControllerConfig(ControllerParameters([](const std::string& key,
                                                              ControllerParameterValue& out) {
                     if (key == "world_boundary_json") {
                         out = std::string(
                             R"({"schemaVersion":1,"frameId":"world","unit":"m","controlBounds":{"xMin":-5,"xMax":5,"yMin":-5,"yMax":5,"zMin":0,"zMax":3},"groundZ":0})");
                         return true;
                     }
                     if (key == "require_control_velocity_bounds") {
                         out = true;
                         return true;
                     }
                     return false;
                 })),
                 std::invalid_argument);

    auto wb = parseWorldBoundary(
        R"({"schemaVersion":1,"frameId":"world","unit":"m","controlBounds":{"xMin":-5,"xMax":5,"yMin":-5,"yMax":5,"zMin":0,"zMax":3},"groundZ":0,"controlVelocityBounds":{"vxMin":-2,"vxMax":2,"vyMin":-2,"vyMax":2,"vzMin":-1,"vzMax":1.5},"planningBounds":{"xMin":-4,"xMax":4,"yMin":-4,"yMax":4,"zMin":0.5,"zMax":2.5},"planningVelocityBounds":{"vxMin":-1,"vxMax":1,"vyMin":-1,"vyMax":1,"vzMin":-0.5,"vzMax":0.5}})");
    SensorData sd;
    sd.local_pos_stats.is_active = sd.local_velocity_stats.is_active = true;
    sd.imu_stats.is_active = sd.state_stats.is_active = sd.vrpn_pose_stats.is_active = true;
    sd.fcu_connected = true;
    double t = 100.0;
    ingestLocalPoseSample(sd, 100, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    ingestVrpnPoseSample(sd, 100, 0, t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);

    test::receiveGroundBackendInputs(sd, t);
    DroneController ctrl(sd);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.safety.world_boundary = wb;
    cfg.safety.require_control_velocity_bounds = true;
    ctrl.setConfig(cfg);
    ctrl.update(t);
    ASSERT_TRUE(ctrl.postCommand(FlightCommand::Takeoff, t += 0.01));
    ctrl.update(t);
    sd.fcu_mode = "ALTCTL";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_mode = "OFFBOARD";
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.fcu_armed = true;
    sd.state_stats.is_new = true;
    ctrl.update(t += 0.01);
    for (int i = 0; i < 6; ++i) {
        pushLocal(sd, t += 0.01, 0.0, 0.0, 1.0);
        pushVrpn(sd, t, 0.0, 0.0, 1.0);
        ctrl.update(t);
    }
    ASSERT_EQ(ctrl.flightState(), FlightState::Hover);

    // vx = 1.9, vy = 1.9 => speed = 2.687 > 2.0, but both axes inside [-2, 2]: MUST NOT fault!
    sd.local_vx = 1.9;
    sd.local_vy = 1.9;
    sd.local_velocity_stats.is_new = true;
    ctrl.update(t += 0.01);
    sd.local_velocity_stats.is_new = false;
    EXPECT_EQ(ctrl.flightState(), FlightState::Hover);

    // Silent pose stream stop wakes via nextWake() up to last_valid_vrpn_rx_s + 2.0 s (102.11) -> TimeoutVrpnPose -> Landing.
    for (int step = 0; step < 100 && ctrl.flightState() == FlightState::Hover; ++step) {
        const auto wake = ctrl.nextWake();
        ASSERT_TRUE(wake);
        t = *wake;
        if (!sd.last_valid_local_rx_s || (t - *sd.last_valid_local_rx_s) > 0.5) {
            pushLocal(sd, t, 0.0, 0.0, 1.0);
        }
        ctrl.update(t);
    }
    EXPECT_NEAR(t, 102.11, 1e-3);
    EXPECT_EQ(ctrl.flightState(), FlightState::Landing);
    EXPECT_EQ(ctrl.getLastSafetyTrigger().event_id, event_type::SAFE_TIMEOUT_VRPN_POSE);
}

TEST_F(PositionDistanceRuntimeTest, F04_TimesyncBackstepsReanchorWhileFrozenDuplicateStillTimesOut) {
    start();
    enterFlightState(state_type::Hover);
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), now_, 0U,
                                                  sensor_.local_pv_generation};
    const uint64_t gen_before = sensor_.local_pv_generation;

    // (1) An isolated large backstep cannot invalidate live feedback. Three advancing
    // samples on the new timeline corroborate the reset and retire the old pair.
    const uint64_t back_2p5_ns = *sensor_.last_valid_local_stamp_ns - 2500000000ULL;
    for (unsigned i = 0; i < 3; ++i) {
        now_ += 0.02;
        const uint64_t stamp = back_2p5_ns + i * 20000000ULL;
        const auto result = ingestLocalPoseSample(
            sensor_, static_cast<uint32_t>(stamp / 1000000000ULL),
            static_cast<uint32_t>(stamp % 1000000000ULL), now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        EXPECT_EQ(result, i < 2 ? PoseIngressResult::AcceptedNonFreshStamp
                                : PoseIngressResult::AcceptedClockReset);
        if (i < 2) EXPECT_EQ(gen_before, sensor_.local_pv_generation);
    }
    EXPECT_EQ(sensor_.local_clock_reset_count, 1U);
    EXPECT_FALSE(sensor_.paired_local_pv.has_value());
    EXPECT_GT(sensor_.local_pv_generation, gen_before);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);

    // (2) Sub-0.5 s backward TIMESYNC step (-0.30 s) with advancing frames: quarantined for first
    // 2 frames, then cleanly re-anchors on 3rd advancing frame (< 0.5 s window).
    sensor_.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d(0.0, 0.0, 1.0),
                                                  Eigen::Vector3d::Zero(), now_, 0U,
                                                  sensor_.local_pv_generation};
    const uint64_t base_ns = *sensor_.last_valid_local_stamp_ns;
    const uint64_t step_0p3_ns = base_ns - 300000000ULL;
    for (int i = 0; i < 3; ++i) {
        now_ += 0.02;
        const uint64_t s_ns = step_0p3_ns + static_cast<uint64_t>(i) * 20000000ULL;
        const auto res = ingestLocalPoseSample(
            sensor_, static_cast<uint32_t>(s_ns / 1000000000ULL),
            static_cast<uint32_t>(s_ns % 1000000000ULL), now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        if (i < 2) {
            EXPECT_EQ(res, PoseIngressResult::AcceptedNonFreshStamp);
        } else {
            EXPECT_EQ(res, PoseIngressResult::AcceptedClockReset);
        }
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }
    EXPECT_EQ(sensor_.local_clock_reset_count, 2U);
    EXPECT_FALSE(sensor_.paired_local_pv.has_value());

    // (3) Frozen duplicate stamp repeated past pose_stale_timeout_s MUST NOT re-anchor and MUST
    // fire TimeoutLocalPosition -> Landing!
    const uint64_t frozen_ns = *sensor_.last_valid_local_stamp_ns;
    const double last_good_rx = *sensor_.last_valid_local_rx_s;
    for (int i = 1; i <= 20; ++i) {
        now_ = last_good_rx + i * 0.1;
        const uint64_t submitted_stamp = (i % 2 == 0) ? frozen_ns : 0;
        const auto dup = ingestLocalPoseSample(
            sensor_, static_cast<uint32_t>(submitted_stamp / 1000000000ULL),
            static_cast<uint32_t>(submitted_stamp % 1000000000ULL), now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        EXPECT_EQ(dup, PoseIngressResult::AcceptedNonFreshStamp);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
        controller_->update(now_);
        ASSERT_EQ(state(), state_type::Hover);
    }
    const auto wake = controller_->nextWake();
    ASSERT_TRUE(wake);
    ASSERT_GT(*wake, now_);
    controller_->update(*wake);
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().event_id, event_type::SAFE_TIMEOUT_LOCAL_POS);
}

TEST_F(PositionDistanceRuntimeTest, F05_TransientLocalAttitudeStepAndSustainedAlignedYawDivergence) {
    start();
    enterFlightState(state_type::Hover);

    // 1-frame moderate yaw glitch (25 deg) followed by recovery does NOT false-land.
    const double yaw25 = 25.0 * M_PI / 180.0;
    now_ += 0.02;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw25 * 0.5), std::cos(yaw25 * 0.5));
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_DOUBLE_EQ(sensor_.vrpn_qz, 0.0);
    tick();
    EXPECT_FALSE(sensor_.vrpn_pose_invalid);
    EXPECT_EQ(state(), state_type::Hover);

    // Separate run for 59-deg 10 ms local attitude teleport (previously missed by 60-deg floor!).
    sensor_ = SensorData{};
    SetUp();
    now_ = 200.0;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
    start();
    enterFlightState(state_type::Hover);
    const double yaw59 = 59.0 * M_PI / 180.0;
    now_ += 0.01;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw59 * 0.5), std::cos(yaw59 * 0.5));
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_FALSE(controller_->isLocalPositionFaulted());

    // Separate run for gradual 50-deg yaw drift (inside jump rate, > 45-deg aligned yaw limit
    // when enable_yaw_control=true): diagnostic during short crossings and actionable after > 0.5 s.
    sensor_ = SensorData{};
    SetUp();
    now_ = 300.0;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
    start();
    auto cfg_yaw = controller_->getConfig();
    cfg_yaw.enable_yaw_control = true;
    controller_->setConfig(cfg_yaw);
    enterFlightState(state_type::Hover);
    for (double deg : {15.0, 30.0, 42.0}) {
        now_ += 0.05;
        const double rad = deg * M_PI / 180.0;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(rad * 0.5), std::cos(rad * 0.5));
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }

    const double yaw50 = 50.0 * M_PI / 180.0;
    now_ += 0.05;  // +8 deg -> 50 deg total (> 45 deg default limit)
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw50 * 0.5), std::cos(yaw50 * 0.5));
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_TRUE(controller_->getPositionDistance().yaw_exceeded);

    now_ += 0.05;  // Moderate disagreement during a crossing remains diagnostic.
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
    pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw50 * 0.5), std::cos(yaw50 * 0.5));
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);
    for (int i = 0; i < 42; ++i) {
        now_ += 0.05;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(yaw50 * 0.5), std::cos(yaw50 * 0.5));
        controller_->update(now_);
    }
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().event_id,
              event_type::SAFE_ALIGNED_POSE_ERROR_EXCEEDED);
}

TEST_F(PositionDistanceRuntimeTest, F05_Custom1TracksAcrossMocapLossThroughTwoSeconds) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    const double last_pose = *sensor_.last_valid_vrpn_rx_s;
    for (int i = 1; i <= 101; ++i) {
        now_ = last_pose + i * 0.020;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        provideTrackingInput();
        controller_->update(now_);
        EXPECT_EQ(state(), i <= 100 ? state_type::Custom1 : state_type::Landing);
    }
    EXPECT_EQ(controller_->getLastSafetyTrigger().signal, FlightSignal::TimeoutVrpnPose);
}

TEST_F(PositionDistanceRuntimeTest, F05_Custom1TransientSpatialReflectionsAndDisagreementRecover) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    for (int i = 1; i <= 75; ++i) {
        now_ += 0.02;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        provideTrackingInput();
        // Keep the moderate disagreement to 0.40 s (< 0.500 s aligned_pose_error_persist_s).
        const double canonical_x = i < 21 ? 4.0 : (i < 42 ? 0.85 : 0.0);
        pushVrpn(sensor_, now_, canonical_x, 0.0, 1.0);
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Custom1);
    }
    EXPECT_FALSE(controller_->getPositionDistance().exceeded);
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
}

TEST_F(PositionDistanceRuntimeTest, F05_MovingRobotReacquiresCorroboratedPoseAfterCrossing) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    for (int i = 1; i <= 40; ++i) {
        now_ += 0.02;
        const double x = i * 0.04;
        pushLocal(sensor_, now_, x, 0.0, 1.0);
        provideTrackingInput();
        pushVrpn(sensor_, now_, i < 40 ? -8.0 : x, 0.0, 1.0);
        controller_->update(now_);
        ASSERT_EQ(state(), state_type::Custom1);
        if (i < 40) EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 0.0);
    }
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 1.6);
    EXPECT_FALSE(sensor_.vrpn_pose_invalid);
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
}

TEST_F(PositionDistanceRuntimeTest, F05_SingleMalformedLocalPoseRetiresPairWithoutLeavingCustom1) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    now_ += 0.02;
    const auto previous_stamp = sensor_.last_valid_local_stamp_ns;
    const uint64_t generation = sensor_.local_pv_generation;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(ingestLocalPoseSample(sensor_, 200, 0, now_, nan, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::RejectedInvalid);
    EXPECT_FALSE(sensor_.paired_local_pv);
    EXPECT_GT(sensor_.local_pv_generation, generation);
    EXPECT_EQ(sensor_.last_valid_local_stamp_ns, previous_stamp);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Custom1);
    pushLocal(sensor_, now_ + 0.02, 0.0, 0.0, 1.0);
    now_ += 0.02;
    provideTrackingInput();
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Custom1);
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
}

TEST_F(PositionDistanceRuntimeTest, F05_TransientFusedMocapOnlyFlagsDoNotLand) {
    start(TrackingBackend::DFBC);
    enterFlightState(state_type::Custom1);
    sensor_.uav_state_estimator_state = state_estimate::STATE_COASTING;
    sensor_.uav_state_estimator_flags = state_estimate::FLAG_VRPN_STALE | state_estimate::FLAG_FILTER_IMU_ONLY;
    for (int i = 0; i < 110; ++i) {
        if (i == 90) sensor_.uav_state_estimator_flags = 0;
        provideTrackingInput();
        tick();
        EXPECT_EQ(state(), state_type::Custom1);
    }
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
}

TEST_F(PositionDistanceRuntimeTest, F05_HeaderOnlyHeartbeatLossRequiresMeasuredAge) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    sensor_.imu_stats.is_active = false;
    for (double age : {0.15, 0.5, 2.0, 2.5, 2.51}) {
        sensor_.imu_stats.time_since_last_msg = age;
        provideTrackingInput();
        tick();
        EXPECT_EQ(state(), age <= 2.5 ? state_type::Custom1 : state_type::Landing);
    }
    EXPECT_EQ(controller_->getLastSafetyTrigger().signal, FlightSignal::TimeoutImu);
}

TEST_F(PositionDistanceRuntimeTest, F05_DisconnectWinsDuringTransientMocapLoss) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);
    now_ += 0.401;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    provideTrackingInput();
    sensor_.fcu_connected = false;
    ++sensor_.fcu_disconnect_count;
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Landing);
}

TEST_F(PositionDistanceRuntimeTest, F05_PhysicalCalibratedImuStaleAndSustainedAcceleration) {
    sensor_.requires_calibrated_imu = true;
    start();
    EXPECT_EQ(state(), state_type::SelfCheck);
    sensor_.mavros_inertial_valid = true;
    sensor_.calibrated_imu_rx_s = sensor_.calibrated_imu_monotonic_s = now_;
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    enterFlightState(state_type::Hover);
    // Agile 5.0 m/s^2 vertical accel stays well inside the relaxed 8.0 m/s^2 default (no false Landing).
    const double agile_start_s = now_;
    for (int i = 1; i <= 125; ++i) {
        now_ = agile_start_s + i * 0.02;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
        sensor_.calibrated_imu_rx_s = sensor_.calibrated_imu_monotonic_s = now_;
        sensor_.mavros_world_acceleration.z() = 5.0;
        controller_->onFreshImu();
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }
    // True sustained runaway (9.0 m/s^2 > 8.0 m/s^2 for > 2.0 s) still trips SaturationZ.
    const double start_s = now_;
    for (int i = 1; i <= 121; ++i) {
        const double dt = i * 0.02;
        now_ = start_s + dt;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
        sensor_.calibrated_imu_rx_s = sensor_.calibrated_imu_monotonic_s = now_;
        sensor_.mavros_world_acceleration.z() = i <= 8 || i >= 20 ? 9.0 : 0.0;
        controller_->onFreshImu();
        controller_->update(now_);
        EXPECT_EQ(state(), i > 120 ? state_type::Landing : state_type::Hover);
    }
    EXPECT_EQ(controller_->getLastSafetyTrigger().signal, FlightSignal::SaturationZ);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "acc_saturation_z_imu");
    EXPECT_NEAR(controller_->getLastSafetyTrigger().dt_s, 2.02, 1e-9);
    EXPECT_DOUBLE_EQ(controller_->getLastSafetyTrigger().measured, 9.0);
}

TEST_F(PositionDistanceRuntimeTest, F05_PhysicalImuStalenessUsesReceiptClock) {
    sensor_.requires_calibrated_imu = sensor_.mavros_inertial_valid = true;
    sensor_.calibrated_imu_rx_s = now_;
    sensor_.current_monotonic_s = 50.0;
    sensor_.calibrated_imu_monotonic_s = 50.0;
    start();
    enterFlightState(state_type::Hover);
    sensor_.current_monotonic_s = 50.499;
    tick();
    EXPECT_EQ(state(), state_type::Hover);
    sensor_.current_monotonic_s = 52.000;
    tick();
    EXPECT_EQ(state(), state_type::Hover);
    sensor_.current_monotonic_s = 52.001;
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().signal, FlightSignal::TimeoutImu);
}

TEST_F(PositionDistanceRuntimeTest, F14_FcuDisconnectedTriggersImmediateLandingAndBlocksGroundReady) {
    sensor_.fcu_connected = false;
    start();
    EXPECT_EQ(state(), state_type::SelfCheck);
    request(event_type::TAKEOFF_REQUESTED);
    EXPECT_EQ(state(), state_type::SelfCheck);

    sensor_.fcu_connected = true;
    sensor_.last_fcu_connected_rx_s = now_;
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    enterFlightState(state_type::Hover);

    // Simulate MAVROS continuing to publish 1 Hz /mavros/state with connected=false while
    // state_stats.is_active is still true: must IMMEDIATELY trigger TimeoutFcuState -> Landing!
    sensor_.fcu_connected = false;
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().event_id, event_type::SAFE_TIMEOUT_STATE);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "fcu_disconnected");
}

TEST_F(PositionDistanceRuntimeTest, R3_AscentBlocksTrackAndHoverEntersCustom1Immediately) {
    for (const auto backend :
         {TrackingBackend::PVA_PD, TrackingBackend::PVA_SMC, TrackingBackend::PX4_LOCAL}) {
        sensor_ = SensorData{};
        provide_tracking_input_ = false;
        now_ = 100.0;
        SetUp();
        sensor_.local_z = sensor_.vrpn_z = sensor_.z = 0.0;
        pushLocal(sensor_, now_, 0.0, 0.0, 0.0);
        pushVrpn(sensor_, now_, 0.0, 0.0, 0.0);
        controller_ = std::make_unique<DroneController>(sensor_);
        ControllerConfig cfg;
        cfg.tracking_backend = backend;
        cfg.takeoff_altitude = 1.5;
        controller_->setConfig(cfg);
        tick();
        ASSERT_EQ(state(), state_type::Ready);
        enterFlightState(state_type::TakeoffAscending);

        // Climb to mid-air z=0.5 m (below takeoff_altitude=1.5 m) and send Track during ascent.
        moveToAltitude(0.5);
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
        tick();
        // Hazard A closed: MUST stay in TakeoffAscending and NEVER latch custom1Requested()!
        EXPECT_EQ(state(), state_type::TakeoffAscending);
        EXPECT_FALSE(controller_->custom1Requested());

        // Entering Hover clears any prior request; once in Hover, Track enters Custom1 immediately
        // (without arbitrary C-01 hover dwell or C-02 synchronous setpoint refusal) and holds
        // safe zero-velocity hover until the planner emits an aligned setpoint.
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
        tick();
        ASSERT_EQ(state(), state_type::Hover);
        EXPECT_FALSE(controller_->custom1Requested());

        sensor_.local_vz = sensor_.vz = 0.4;
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
        tick();
        EXPECT_EQ(state(), state_type::Custom1);
    }
}

TEST_F(PositionDistanceRuntimeTest, W1_3_CoalescedDisconnectLandsAndSuppressesArmOnAbortTurn) {
    // Part 1: Coalesced disconnect->reconnect edge in a single turn still trips Landing.
    start();
    enterFlightState(state_type::Hover);
    ++sensor_.fcu_disconnect_count;
    sensor_.fcu_connected = true;  // Reconnected before update() ran.
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().event_id, event_type::SAFE_TIMEOUT_STATE);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "fcu_disconnected");

    // Part 2: Disconnect coinciding with TakeoffArmRequest retry timer emits ZERO FlightArmRequest{true}.
    sensor_ = SensorData{};
    SetUp();
    now_ = 200.0;
    pushLocal(sensor_, now_, 0.0, 0.0, 0.0);
    pushVrpn(sensor_, now_, 0.0, 0.0, 0.0);
    start();
    enterFlightState(state_type::TakeoffArmRequest);
    // Advance right past the 1.0 s arm-retry deadline while disconnecting FCU on the same turn.
    now_ += 1.05;
    pushLocal(sensor_, now_, 0.0, 0.0, 0.0);
    pushVrpn(sensor_, now_, 0.0, 0.0, 0.0);
    sensor_.fcu_connected = false;
    ++sensor_.fcu_disconnect_count;
    controller_->update(now_);
    ASSERT_EQ(state(), state_type::Landing);
    for (const auto& effect : controller_->flightEffects()) {
        if (const auto* arm = std::get_if<FlightArmRequest>(&effect)) {
            EXPECT_FALSE(arm->arm) << "Must never emit positive arm request on disconnect abort turn";
        }
    }
}

TEST_F(PositionDistanceRuntimeTest, W1_4_DuplicateVrpnKeepsReadyAndClockResetStillCatchesJump) {
    // Part 1: Duplicate VRPN stamp in Ready must NOT erase alignment or bounce to SelfCheck.
    start();
    ASSERT_EQ(state(), state_type::Ready);
    ASSERT_TRUE(controller_->getPositionDistance().available);
    const uint64_t saved_stamp = *sensor_.last_valid_vrpn_stamp_ns;
    now_ += 0.02;
    const auto dup = ingestVrpnPoseSample(
        sensor_, static_cast<uint32_t>(saved_stamp / 1000000000ULL),
        static_cast<uint32_t>(saved_stamp % 1000000000ULL), now_, 250.0, 0.0, 1.0, 0, 0, 0, 1);
    EXPECT_EQ(dup, PoseIngressResult::AcceptedNonFreshStamp);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Ready);
    EXPECT_TRUE(controller_->getPositionDistance().available);
    EXPECT_GE(controller_->getMocapStampAnomalyCount(), 1U);

    // Part 2: A corroborated source reset alone is insufficient to trust a reflected
    // spatial sample. A single displaced frame is quarantined and recovery preserves Hover.
    enterFlightState(state_type::Hover);
    now_ += 0.02;
    const uint64_t back_ns = *sensor_.last_valid_vrpn_stamp_ns - 2000000000ULL;
    for (unsigned i = 0; i < 3; ++i) {
        const uint64_t stamp = back_ns + 20000000ULL * i;
        now_ += 0.02;
        const auto result = ingestVrpnPoseSample(
            sensor_, static_cast<uint32_t>(stamp / 1000000000ULL),
            static_cast<uint32_t>(stamp % 1000000000ULL), now_, i == 2 ? 5.5 : 0.0,
            0.0, 1.0, 0, 0, 0, 1);
        EXPECT_FALSE(isPoseIngressAccepted(result));
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 0.0);
    now_ += 0.02;
    const uint64_t recovered = back_ns + 60000000ULL;
    ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(recovered / 1000000000ULL),
                                  static_cast<uint32_t>(recovered % 1000000000ULL),
                                  now_, 0.0, 0.0, 1.0, 0, 0, 0, 1),
              PoseIngressResult::AcceptedFresh);
    EXPECT_FALSE(sensor_.vrpn_pose_invalid);
    EXPECT_EQ(sensor_.last_valid_vrpn_stamp_ns, recovered);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Hover);
}

TEST_F(PositionDistanceRuntimeTest, W1_7_W1_8_HoverClearsLatchedTrackOverBatchAndReentryAltitude) {
    sensor_.local_z = sensor_.vrpn_z = sensor_.z = 0.0;
    pushLocal(sensor_, now_, 0.0, 0.0, 0.0);
    pushVrpn(sensor_, now_, 0.0, 0.0, 0.0);
    controller_ = std::make_unique<DroneController>(sensor_);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PVA_PD;
    cfg.takeoff_altitude = 1.5;
    controller_->setConfig(cfg);
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    enterFlightState(state_type::TakeoffAscending);

    // W1-7 (a): >64 commands queued before TakeoffAscending -> Hover with trailing Track are purged.
    moveToAltitude(1.45);
    sensor_.local_z = sensor_.vrpn_z = sensor_.z = 1.5;
    for (int i = 0; i < 65; ++i) {
        ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    }
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
    tick();
    ASSERT_EQ(state(), state_type::Hover);
    for (int i = 0; i < 30; ++i) {
        tick();
        EXPECT_EQ(state(), state_type::Hover);
        EXPECT_FALSE(controller_->custom1Requested());
    }

    // W1-7 (b): Same-turn Hover overrides Track and keeps the aircraft in Hover.
    provide_tracking_input_ = true;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    tick();
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_FALSE(controller_->custom1Requested());

    // W1-8: First Custom1 entry and airborne re-entry at z = 2.5 m both succeed immediately!
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
    tick();
    ASSERT_EQ(state(), state_type::Custom1);

    moveToAltitude(2.5);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Hover, now_));
    tick();
    ASSERT_EQ(state(), state_type::Hover);
    sensor_.local_vz = sensor_.vz = 0.45;
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Track, now_));
    tick();
    EXPECT_EQ(state(), state_type::Custom1);
}

TEST_F(PositionDistanceRuntimeTest, YawDisabledLogsThrottledWarningOnlyNeverBlocksOrLands) {
    start();
    ASSERT_FALSE(controller_->getConfig().enable_yaw_control);
    ASSERT_EQ(state(), state_type::Ready);

    static std::atomic<int> warn_logs{0};
    warn_logs.store(0);
    setLogSink([](LogLevel level, const char* msg) {
        if (level == LogLevel::kWarn && msg && std::string(msg).find("aligned_yaw_error") != std::string::npos) {
            warn_logs.fetch_add(1, std::memory_order_relaxed);
        }
    });
    struct ResetSink { ~ResetSink() { setLogSink(nullptr); } } reset_sink;

    // Ramp yaw mismatch to 90 deg on the ground: Ready and Takeoff MUST NOT be blocked.
    for (double deg : {20.0, 40.0, 60.0, 80.0, 90.0}) {
        now_ += 0.08;
        const double yaw = deg * M_PI / 180.0;
        sensor_.vrpn_qz = std::sin(yaw * 0.5);
        sensor_.vrpn_qw = std::cos(yaw * 0.5);
        tick();
        EXPECT_EQ(state(), state_type::Ready);
    }
    EXPECT_TRUE(controller_->getPositionDistance().yaw_exceeded);
    EXPECT_GE(warn_logs.load(), 1);

    // Takeoff admission succeeds despite 90 deg yaw mismatch when enable_yaw_control=false.
    enterFlightState(state_type::Hover);
    const int warns_before_hover = warn_logs.load();

    // Sustain 90 deg yaw mismatch for 4.0 s mid-air: MUST stay in Hover, zero Emergency Landing,
    // and warnings remain throttled (~1 Hz).
    for (int i = 0; i < 80; ++i) {
        now_ += 0.05;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, 0, 1);
        pushVrpn(sensor_, now_, 0.0, 0.0, 1.0, 0, 0, std::sin(M_PI / 4.0), std::cos(M_PI / 4.0));
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
    const int hover_warns = warn_logs.load() - warns_before_hover;
    EXPECT_GE(hover_warns, 3);
    EXPECT_LE(hover_warns, 6);
}

TEST_F(PositionDistanceRuntimeTest, OpticalRecoveryAcceptsTwoConsistentFramesWithoutEkfVeto) {
    start(TrackingBackend::PVA_SMC);
    enterFlightState(state_type::Custom1);

    // Simulate a 0.60 s optical occlusion behind a pillar while PX4 EKF (local_pose) stays fresh
    // at (0.0, 0.0, 1.0) and drifts 3.0 m away from true vehicle optical pose (3.0, 0.0, 1.0)
    // (exceeding pos_limit = 1.0 + 6.0 * 0.25 = 2.5 m so EKF genuinely disagrees).
    const double gap_start = now_;
    for (int i = 1; i <= 30; ++i) {
        now_ = gap_start + 0.02 * i;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        provideTrackingInput();
        controller_->update(now_);
    }
    ASSERT_TRUE(sensor_.local_pos_stats.is_active);
    ASSERT_FALSE(sensor_.local_pose_invalid);

    // Frame 1 after pillar occlusion: fresh drifted EKF disagrees (> 2.5 m), frame 1 is quarantined.
    now_ += 0.02;
    const uint64_t ns1 = static_cast<uint64_t>(std::llround(now_ * 1e9));
    EXPECT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns1 / 1000000000ULL),
                                   static_cast<uint32_t>(ns1 % 1000000000ULL), now_,
                                   3.0, 0.0, 1.0, 0, 0, 0, 1, now_, 1.0),
              PoseIngressResult::RejectedJump);
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 0.0);

    // Frame 2 arrives 20 ms later at consistent optical pose (3.02, 0.0, 1.0):
    // MUST be accepted immediately without EKF local-veto lock even while EKF stays fresh & drifted!
    now_ += 0.02;
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);  // EKF is still fresh and still drifted 3.02 m away!
    const uint64_t ns2 = static_cast<uint64_t>(std::llround(now_ * 1e9));
    EXPECT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns2 / 1000000000ULL),
                                   static_cast<uint32_t>(ns2 % 1000000000ULL), now_,
                                   3.02, 0.0, 1.0, 0, 0, 0, 1, now_, 1.0),
              PoseIngressResult::AcceptedFresh);
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 3.02);
    EXPECT_FALSE(sensor_.vrpn_pose_invalid);
    EXPECT_EQ(sensor_.mocap_rejection.count, 0U);

    // (A1-1) Verify shipped profile position_jump_threshold (1.5 m, NOT legacy 100 m):
    // an isolated 3.0 m optical spike at dt=20 ms (limit = 1.5 + 6*0.02 = 1.62 m) MUST be REJECTED!
    now_ += 0.02;
    const uint64_t ns3 = static_cast<uint64_t>(std::llround(now_ * 1e9));
    EXPECT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns3 / 1000000000ULL),
                                   static_cast<uint32_t>(ns3 % 1000000000ULL), now_,
                                   6.02, 0.0, 1.0, 0, 0, 0, 1, now_, 1.5),
              PoseIngressResult::RejectedJump);
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 3.02);

    // Normal in-bound motion (1.0 m <= 1.62 m) under shipped 1.5 m threshold is accepted cleanly.
    now_ += 0.02;
    const uint64_t ns4 = static_cast<uint64_t>(std::llround(now_ * 1e9));
    EXPECT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns4 / 1000000000ULL),
                                   static_cast<uint32_t>(ns4 % 1000000000ULL), now_,
                                   4.02, 0.0, 1.0, 0, 0, 0, 1, now_, 1.5),
              PoseIngressResult::AcceptedFresh);
    EXPECT_DOUBLE_EQ(sensor_.vrpn_x, 4.02);
}

TEST_F(PositionDistanceRuntimeTest, GroundImuTimeoutIsOnePointFiveSecondsAndLeaseExceedsOneSecond) {
    sensor_ = SensorData{};
    now_ = 100.0;
    double last_mono_s = 50.0;
    sensor_.local_pos_stats.is_active = true;
    sensor_.local_velocity_stats.is_active = true;
    sensor_.imu_stats.is_active = true;
    sensor_.state_stats.is_active = true;
    sensor_.uav_state_estimate_stats.is_active = true;
    sensor_.vrpn_pose_stats.is_active = true;
    sensor_.uav_state_estimator_state =
        rigid_state_estimator_msgs::RigidStateEstimate::STATE_RUNNING;
    sensor_.fcu_connected = true;
    sensor_.z = 1.0;
    sensor_.requires_calibrated_imu = true;
    sensor_.mavros_inertial_valid = true;
    sensor_.current_monotonic_s = last_mono_s;
    sensor_.calibrated_imu_rx_s = now_;
    sensor_.calibrated_imu_monotonic_s = last_mono_s;
    test::receiveGroundBackendInputs(sensor_, now_);
    ingestFcuConnection(sensor_, true, now_, last_mono_s);
    {
        const uint64_t ns = static_cast<uint64_t>(std::llround(now_ * 1e9));
        ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                        static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                        0, 0, 1, 0, 0, 0, 1, last_mono_s),
                  PoseIngressResult::AcceptedFresh);
        ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                       static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                       0, 0, 1, 0, 0, 0, 1, last_mono_s),
                  PoseIngressResult::AcceptedFresh);
    }
    controller_ = std::make_unique<DroneController>(sensor_);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.pose_source = "physical";
    controller_->setConfig(cfg);
    ASSERT_DOUBLE_EQ(controller_->getConfig().safety.timeout_imu, 1.5);

    const auto step_mono = [&](double mono_s, bool refresh_imu) {
        const double dt = mono_s - last_mono_s;
        last_mono_s = mono_s;
        sensor_.current_monotonic_s = mono_s;
        now_ += dt;
        test::receiveGroundBackendInputs(sensor_, now_);
        ingestFcuConnection(sensor_, true, now_, mono_s);
        const uint64_t ns = static_cast<uint64_t>(std::llround(now_ * 1e9));
        ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                        static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                        0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
        ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                       static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                       0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
        if (refresh_imu) {
            sensor_.calibrated_imu_rx_s = now_;
            sensor_.calibrated_imu_monotonic_s = mono_s;
        }
        controller_->update(now_);
    };

    step_mono(50.10, true);
    ASSERT_EQ(state(), state_type::Ready);

    // 1.0 s ground IMU gap (previously failed at 0.5 s!) must stay Ready.
    step_mono(51.10, false);
    EXPECT_EQ(state(), state_type::Ready);

    // >= 1.5 s ground IMU gap drops Ready -> SelfCheck cleanly.
    step_mono(51.65, false);
    EXPECT_EQ(state(), state_type::SelfCheck);

    // Refreshing IMU recovers Ready, and positive ARM lease exceeds 1.0 s.
    step_mono(51.75, true);
    ASSERT_EQ(state(), state_type::Ready);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    step_mono(51.76, true);
    ASSERT_EQ(state(), state_type::TakeoffInit);
    sensor_.fcu_mode = "ALTCTL";
    for (int i = 0; i < 2; ++i) { sensor_.state_stats.is_new = true; step_mono(51.80 + i * 0.05, true); }
    sensor_.fcu_mode = "OFFBOARD";
    sensor_.state_stats.is_new = true;
    step_mono(51.90, true);
    ASSERT_EQ(state(), state_type::TakeoffArmRequest);
    std::optional<FlightArmRequest> arm_req;
    for (int i = 1; i <= 40 && !arm_req; ++i) {
        step_mono(51.90 + i * 0.10, true);
        for (const auto& effect : controller_->flightEffects()) {
            if (const auto* req = std::get_if<FlightArmRequest>(&effect); req && req->arm) {
                arm_req = *req;
            }
        }
    }
    ASSERT_TRUE(arm_req && arm_req->authorization.valid());
    const double remaining_s =
        std::chrono::duration<double>(arm_req->authorization.expires -
                                      GroundArmAuthorization::Clock::now())
            .count();
    EXPECT_GT(remaining_s, 1.0);
}

TEST_F(PositionDistanceRuntimeTest, PendingVrpnExpiryUsesMonotonicClockAcrossWallSteps) {
    sensor_ = SensorData{};
    now_ = 100.0;
    double mono_s = 50.0;
    sensor_.local_pos_stats.is_active = true;
    sensor_.local_velocity_stats.is_active = true;
    sensor_.imu_stats.is_active = true;
    sensor_.state_stats.is_active = true;
    sensor_.uav_state_estimate_stats.is_active = true;
    sensor_.vrpn_pose_stats.is_active = true;
    sensor_.uav_state_estimator_state =
        rigid_state_estimator_msgs::RigidStateEstimate::STATE_RUNNING;
    sensor_.fcu_connected = true;
    sensor_.z = 1.0;
    sensor_.current_monotonic_s = mono_s;
    test::receiveGroundBackendInputs(sensor_, now_);
    ingestFcuConnection(sensor_, true, now_, mono_s);
    {
        const uint64_t ns = static_cast<uint64_t>(std::llround(now_ * 1e9));
        ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                        static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                        0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
        ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                       static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                       0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
    }
    controller_ = std::make_unique<DroneController>(sensor_);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PX4_LOCAL;
    cfg.takeoff_altitude = 1.0;
    cfg.safety.localization_delay_s = 0.0;
    controller_->setConfig(cfg);

    const auto step_steady = [&](double dt = 0.01) {
        now_ += dt;
        mono_s += dt;
        sensor_.current_monotonic_s = mono_s;
        test::receiveGroundBackendInputs(sensor_, now_);
        ingestFcuConnection(sensor_, true, now_, mono_s);
        const uint64_t ns = static_cast<uint64_t>(std::llround(now_ * 1e9));
        ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                        static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                        0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
        ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(ns / 1000000000ULL),
                                       static_cast<uint32_t>(ns % 1000000000ULL), now_,
                                       0, 0, 1, 0, 0, 0, 1, mono_s),
                  PoseIngressResult::AcceptedFresh);
        sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = true;
        controller_->update(now_);
        sensor_.local_pos_stats.is_new = sensor_.vrpn_pose_stats.is_new = false;
        sensor_.state_stats.is_new = false;
    };

    step_steady();
    ASSERT_EQ(state(), state_type::Ready);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Takeoff, now_));
    step_steady();
    sensor_.fcu_mode = "ALTCTL";
    for (int i = 0; i < 2; ++i) { sensor_.state_stats.is_new = true; step_steady(); }
    sensor_.fcu_mode = "OFFBOARD";
    sensor_.state_stats.is_new = true;
    step_steady();
    sensor_.fcu_armed = true;
    sensor_.state_stats.is_new = true;
    step_steady();
    for (int i = 0; i < 6 && state() != state_type::Hover; ++i) {
        step_steady();
    }
    ASSERT_EQ(state(), state_type::Hover);

    // Push a VRPN sample whose target stamp (now_ + 0.02) is briefly ahead of local_history.
    const double vrpn_stamp = now_ + 0.02;
    const uint64_t v_ns = static_cast<uint64_t>(std::llround(vrpn_stamp * 1e9));
    mono_s += 0.005;
    sensor_.current_monotonic_s = mono_s;
    ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(v_ns / 1000000000ULL),
                                   static_cast<uint32_t>(v_ns % 1000000000ULL), now_,
                                   0.0, 0.0, 1.0, 0, 0, 0, 1, mono_s),
              PoseIngressResult::AcceptedFresh);
    // Wall clock jumps +10.0 s while monotonic advances only 0.01 s -> pending_vrpn_ MUST survive!
    mono_s += 0.01;
    sensor_.current_monotonic_s = mono_s;
    controller_->update(now_ + 10.0);
    // Matching local pose arrives 10 ms later on monotonic clock -> pairs cleanly with queued VRPN!
    mono_s += 0.01;
    sensor_.current_monotonic_s = mono_s;
    ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(v_ns / 1000000000ULL),
                                    static_cast<uint32_t>(v_ns % 1000000000ULL), now_ + 10.01,
                                    0.0, 0.0, 1.0, 0, 0, 0, 1, mono_s),
              PoseIngressResult::AcceptedFresh);
    controller_->update(now_ + 10.01);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_TRUE(controller_->getPositionDistance().available);
    EXPECT_EQ(controller_->getPositionDistance().optical_seq, sensor_.vrpn_pose_seq);
}

TEST_F(PositionDistanceRuntimeTest, LandingTouchdownHonorsDefaultAndConfiguredGroundAltitude) {
    start();
    ASSERT_DOUBLE_EQ(controller_->getConfig().ground_altitude_m, 0.18);
    enterFlightState(state_type::Hover);
    ASSERT_TRUE(controller_->postCommand(FlightCommand::Land, now_));
    tick();
    ASSERT_EQ(state(), state_type::Landing);

    // FS-150 resting marker height at z = 0.16 m (<= 0.18 m default) must request normal disarm.
    sensor_.local_z = sensor_.vrpn_z = sensor_.z = 0.16;
    sensor_.local_vz = sensor_.vz = 0.0;
    bool disarm_sent = false;
    for (int i = 0; i < 6; ++i) {
        tick();
        for (const auto& effect : controller_->flightEffects()) {
            if (const auto* arm = std::get_if<FlightArmRequest>(&effect); arm && !arm->arm) {
                disarm_sent = true;
            }
        }
    }
    EXPECT_TRUE(disarm_sent);
}

TEST_F(PositionDistanceRuntimeTest, PendingVrpnMixedClockDomainSampleDoesNotSubtractFromSteadyTick) {
    start();
    // Ingest a future-stamped VRPN sample WITHOUT monotonic receipt (domain-only rx_s = now_).
    const uint64_t prev_seq = controller_->getPositionDistance().optical_seq;
    const double queued_at = now_;
    const uint64_t future_ns = static_cast<uint64_t>(std::llround((queued_at + 0.20) * 1e9));
    ASSERT_EQ(ingestVrpnPoseSample(sensor_, static_cast<uint32_t>(future_ns / 1000000000ULL),
                                   static_cast<uint32_t>(future_ns % 1000000000ULL), queued_at,
                                   0.0, 0.0, 1.0, 0, 0, 0, 1, 0.0),
              PoseIngressResult::AcceptedFresh);
    const uint64_t queued_seq = sensor_.vrpn_pose_seq;
    ASSERT_NE(queued_seq, prev_seq);
    controller_->update(queued_at);
    ASSERT_EQ(controller_->getPositionDistance().optical_seq, prev_seq);

    // Later tick supplies steady clock (50.0 < queued_at = 100.0) and advances domain past 2.0 s stale budget.
    // Because the queued sample has received_monotonic=false, expiry MUST use domain (now_ - rx_s > 2.0),
    // NOT negative cross-epoch steady delta (50.0 - 100.0 = -50.0).
    now_ = queued_at + 2.5;
    sensor_.current_monotonic_s = 50.0;
    controller_->update(now_);
    EXPECT_FALSE(controller_->getPositionDistance().available);

    // Now deliver matching local pose at future_ns: if the stale pending sample was NOT evicted,
    // it would pair and report available=true with stale seq. Eviction keeps it unpaired.
    ASSERT_EQ(ingestLocalPoseSample(sensor_, static_cast<uint32_t>(future_ns / 1000000000ULL),
                                    static_cast<uint32_t>(future_ns % 1000000000ULL), now_ + 0.01,
                                    0.0, 0.0, 1.0, 0, 0, 0, 1, 0.0),
              PoseIngressResult::AcceptedFresh);
    sensor_.current_monotonic_s = 50.01;
    controller_->update(now_ + 0.01);
    EXPECT_FALSE(controller_->getPositionDistance().available);
}

TEST_F(PositionDistanceRuntimeTest, AccSaturationCommandClampDecoupledFromEmergencyThreshold) {
    start();
    const auto cfg = controller_->getConfig();
    ASSERT_DOUBLE_EQ(cfg.safety.acc_saturation_xy, 6.0);
    ASSERT_DOUBLE_EQ(cfg.safety.acc_saturation_z, 4.5);
    ASSERT_DOUBLE_EQ(cfg.safety.emergencyAccXy(), 10.0);
    ASSERT_DOUBLE_EQ(cfg.safety.emergencyAccZ(), 8.0);
    enterFlightState(state_type::Hover);

    // Normal clipped demand (6.0 m/s^2 XY, 4.5 m/s^2 Z) or agile transient (9.0 XY, 6.0 Z)
    // stays below emergencyAcc (10.0 / 8.0) and MUST NOT trip emergency landing.
    controller_->getSetpoint().type_mask = kDefaultPvaLocalTypeMask;
    controller_->getSetpoint().ax = 9.0;
    controller_->getSetpoint().az = 6.0;
    controller_->onFreshImu();
    tick();
    EXPECT_EQ(state(), state_type::Hover);

    // Demand above emergency threshold (10.5 > 10.0 m/s^2) still trips SaturationXY emergency.
    controller_->getSetpoint().ax = 10.5;
    controller_->onFreshImu();
    tick();
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "acc_saturation_xy_demand");
}

TEST_F(PositionDistanceRuntimeTest, GroundAlignmentToleratesHalfSecondLagWhileKeepingPairingGap) {
    for (bool arm_state : {false, true}) {
        for (bool optical_leads : {false, true}) {
            SCOPED_TRACE(::testing::Message()
                         << "arm_state=" << arm_state << " optical_leads=" << optical_leads);
            controller_.reset();
            sensor_ = SensorData{};
            now_ = 100.0;
            SetUp();
            start();
            auto cfg = controller_->getConfig();
            cfg.pose_source = "physical";
            cfg.safety.localization_delay_s = 0.050;
            EXPECT_DOUBLE_EQ(cfg.safety.max_pairing_gap_s, 0.100);
            EXPECT_DOUBLE_EQ(cfg.safety.ground_alignment_max_lag_s, 0.500);
            controller_->setConfig(cfg);
            const auto refresh_fcu = [&] {
                ingestFcuConnection(sensor_, true, now_, now_);
            };
            for (int i = 0; i < 10; ++i) {
                refresh_fcu();
                tick();
            }
            const uint32_t expected_active =
                arm_state ? state_type::TakeoffArmRequest : state_type::Ready;
            ASSERT_EQ(state(), state_type::Ready);
            if (arm_state) {
                refresh_fcu();
                enterFlightState(state_type::TakeoffArmRequest);
            }
            const double base_t = now_;
            // When optical leads with localization_delay_s = 0.050 s, i = 1 (base_t + 0.05) still
            // pairs at local_target = base_t, shifting the uncovered tail origin forward by 0.05 s.
            const int origin = optical_leads ? 1 : 0;
            for (int i = 1; i <= origin + 10; ++i) {
                now_ = base_t + i * 0.05;
                refresh_fcu();
                test::receiveGroundBackendInputs(sensor_, now_);
                if (optical_leads) pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
                else pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
                controller_->update(now_);
                if (i == origin + 3 || i == origin + 9 || i == origin + 10) {
                    EXPECT_EQ(state(), expected_active);
                }
            }
            // Past 0.500 s ground_alignment_max_lag_s, ground admission drops back to SelfCheck.
            now_ = base_t + (origin + 11) * 0.05;
            refresh_fcu();
            test::receiveGroundBackendInputs(sensor_, now_);
            if (optical_leads) pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            else pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
            EXPECT_EQ(state(), state_type::SelfCheck);
        }
    }

    // Linear interpolation bracket in local_history_ still enforces max_pairing_gap_s = 0.100 s.
    controller_.reset();
    sensor_ = SensorData{};
    now_ = 100.0;
    SetUp();
    start();
    auto cfg = controller_->getConfig();
    cfg.pose_source = "physical";
    cfg.safety.localization_delay_s = 0.050;
    controller_->setConfig(cfg);
    for (int i = 0; i < 10; ++i) {
        ingestFcuConnection(sensor_, true, now_, now_);
        tick();
    }
    ASSERT_TRUE(controller_->getPositionDistance().available);
    const double base_t = now_;
    now_ = base_t + 0.12;  // > 0.100 s max_pairing_gap_s, < 0.500 s ground_alignment_max_lag_s.
    test::receiveGroundBackendInputs(sensor_, now_);
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    pushVrpn(sensor_, base_t + 0.11, 0.0, 0.0, 1.0);  // targets base_t + 0.06 inside gap.
    controller_->update(now_);
    EXPECT_FALSE(controller_->getPositionDistance().available);
}

TEST_F(PositionDistanceRuntimeTest, AlignedPoseErrorPersistsHalfSecondWhileHonoringCountAndTimeout) {
    start();
    const auto defaults = controller_->getConfig();
    EXPECT_DOUBLE_EQ(defaults.safety.aligned_pose_error_persist_s, 0.500);
    EXPECT_EQ(defaults.safety.aligned_pose_error_persist_count, 2);
    EXPECT_DOUBLE_EQ(defaults.safety.pose_stale_timeout_s, 2.0);
    enterFlightState(state_type::Hover);

    // Consecutive 0.85 m (> 0.70 m) breach stays in Hover through 0.45 s and lands at 0.55 s.
    for (int i = 0; i <= 10; ++i) {
        now_ += 0.05;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, now_, 0.85, 0.0, 1.0);
        controller_->update(now_);
        if (i <= 9) {
            EXPECT_EQ(state(), state_type::Hover) << "elapsed=" << (i * 0.05);
        }
    }
    EXPECT_FALSE(controller_->getLastSafetyTrigger().triggered);
    now_ += 0.05;  // elapsed = 0.55 s > 0.500 s.
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    pushVrpn(sensor_, now_, 0.85, 0.0, 1.0);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "aligned_pose_error");

    // aligned_pose_error_persist_count is still enforced even after aligned_pose_error_persist_s elapses.
    controller_.reset();
    sensor_ = SensorData{};
    now_ = 200.0;
    SetUp();
    start();
    auto cfg = controller_->getConfig();
    cfg.safety.aligned_pose_error_persist_s = 0.05;
    cfg.safety.aligned_pose_error_persist_count = 3;
    controller_->setConfig(cfg);
    enterFlightState(state_type::Hover);
    for (int i = 0; i < 2; ++i) {
        now_ += 0.08;
        pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
        pushVrpn(sensor_, now_, 0.85, 0.0, 1.0);
        controller_->update(now_);
        EXPECT_EQ(state(), state_type::Hover);
    }
    now_ += 0.08;  // 3rd consecutive breach spanning 0.16 s > 0.05 s.
    pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
    pushVrpn(sensor_, now_, 0.85, 0.0, 1.0);
    controller_->update(now_);
    EXPECT_EQ(state(), state_type::Landing);
    EXPECT_EQ(controller_->getLastSafetyTrigger().reason, "aligned_pose_error");
}

TEST_F(PositionDistanceRuntimeTest, GroundAlignmentAt120HzRetainsBracketAcrossBothLeadDirections) {
    const auto reset_in_arm_request = [&](double delay_s) {
        controller_.reset();
        sensor_ = SensorData{};
        now_ = 100.0;
        SetUp();
        start();
        auto cfg = controller_->getConfig();
        cfg.pose_source = "physical";
        cfg.safety.localization_delay_s = delay_s;
        EXPECT_DOUBLE_EQ(cfg.safety.max_pairing_gap_s, 0.100);
        EXPECT_DOUBLE_EQ(cfg.safety.ground_alignment_max_lag_s, 0.500);
        EXPECT_DOUBLE_EQ(cfg.safety.aligned_pose_error_persist_s, 0.500);
        EXPECT_DOUBLE_EQ(cfg.safety.pose_stale_timeout_s, 2.0);
        controller_->setConfig(cfg);
        for (int i = 0; i < 10; ++i) {
            ingestFcuConnection(sensor_, true, now_, now_);
            tick();
        }
        ASSERT_EQ(state(), state_type::Ready);
        ingestFcuConnection(sensor_, true, now_, now_);
        enterFlightState(state_type::TakeoffArmRequest);
        ASSERT_EQ(state(), state_type::TakeoffArmRequest);
        ASSERT_TRUE(controller_->getPositionDistance().available);
    };

    // Exercise both lead directions at 120 Hz (48 unpaired samples at 0.40 s, > legacy cap of 32),
    // verifying TakeoffArmRequest holds through 0.40 s and trips to SelfCheck at 0.55 s (> 0.500 s).
    for (bool optical_leads : {false, true}) {
        SCOPED_TRACE(::testing::Message() << "rate_hz=120 optical_leads=" << optical_leads);
        reset_in_arm_request(0.050);
        const double base_t = now_;
        const int origin = optical_leads ? 6 : 0;  // 6 / 120 s = 0.050 s localization_delay_s.
        for (int i = 1; i <= origin + 48; ++i) {
            now_ = base_t + static_cast<double>(i) / 120.0;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            if (optical_leads) pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            else pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
            ASSERT_TRUE(controller_->getPositionDistance().available) << "step=" << i;
            ASSERT_EQ(state(), state_type::TakeoffArmRequest) << "step=" << i;
        }
        for (int i = origin + 49; i <= origin + 66; ++i) {
            now_ = base_t + static_cast<double>(i) / 120.0;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            if (optical_leads) pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            else pushLocal(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
            if (i <= origin + 60) {
                EXPECT_EQ(state(), state_type::TakeoffArmRequest) << "step=" << i;
            }
        }
        EXPECT_EQ(state(), state_type::SelfCheck);
    }

    // Even at 500 Hz (200 unpaired optical samples in 0.40 s, exceeding queue cap 128),
    // shedding excess oldest pending samples preserves the last verified aligned bracket
    // through 0.40 s and still trips past 0.500 s (at 0.55 s).
    {
        SCOPED_TRACE("rate_hz=500 optical_leads_overflow_shedding");
        reset_in_arm_request(0.050);
        const double base_t = now_;
        const int origin = 25;  // 25 / 500 s = 0.050 s.
        for (int i = 1; i <= origin + 200; ++i) {
            now_ = base_t + static_cast<double>(i) * 0.002;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
            ASSERT_TRUE(controller_->getPositionDistance().available) << "step=" << i;
            ASSERT_EQ(state(), state_type::TakeoffArmRequest) << "step=" << i;
        }
        for (int i = origin + 201; i <= origin + 275; ++i) {
            now_ = base_t + static_cast<double>(i) * 0.002;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
        }
        EXPECT_EQ(state(), state_type::SelfCheck);
    }

    // Continuous 120 Hz local catch-up after a 0.40 s optical lead re-brackets seamlessly.
    {
        SCOPED_TRACE("rate_hz=120 optical_lead_smooth_catchup");
        reset_in_arm_request(0.050);
        const double base_t = now_;
        for (int i = 1; i <= 54; ++i) {
            now_ = base_t + static_cast<double>(i) / 120.0;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
        }
        ASSERT_EQ(state(), state_type::TakeoffArmRequest);
        for (int i = 1; i <= 48; ++i) {
            const double local_stamp = base_t + static_cast<double>(i) / 120.0;
            pushLocal(sensor_, local_stamp, 0.0, 0.0, 1.0);
            controller_->update(now_);
        }
        EXPECT_TRUE(controller_->getPositionDistance().available);
        EXPECT_EQ(controller_->getPositionDistance().optical_seq, sensor_.vrpn_pose_seq);
        EXPECT_EQ(state(), state_type::TakeoffArmRequest);
    }

    // A local jump > max_pairing_gap_s (0.100 s) after a 120 Hz optical lead is still rejected.
    {
        SCOPED_TRACE("rate_hz=120 optical_lead_rejects_large_interpolation_gap");
        reset_in_arm_request(0.050);
        const double base_t = now_;
        for (int i = 1; i <= 54; ++i) {
            now_ = base_t + static_cast<double>(i) / 120.0;
            ingestFcuConnection(sensor_, true, now_, now_);
            test::receiveGroundBackendInputs(sensor_, now_);
            pushVrpn(sensor_, now_, 0.0, 0.0, 1.0);
            controller_->update(now_);
        }
        ASSERT_TRUE(controller_->getPositionDistance().available);
        // Land strictly after the 54th VRPN target (base_t + 0.40 s) so no exact timestamp matches;
        // every pending optical target must interpolate across the 0.404 s (> 0.100 s) gap and fail.
        pushLocal(sensor_, base_t + 0.404, 0.0, 0.0, 1.0);
        controller_->update(now_);
        EXPECT_FALSE(controller_->getPositionDistance().available);
        EXPECT_EQ(state(), state_type::SelfCheck);
    }
}

}  // namespace
}  // namespace px4_multirotor_controller
