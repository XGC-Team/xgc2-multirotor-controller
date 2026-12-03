#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <variant>

#include "px4_multirotor_controller/drone_controller.h"
#include "px4_multirotor_controller/uav/state_machine/hover_state.h"
#include "px4_multirotor_controller/uav/state_machine/landing_state.h"

namespace px4_multirotor_controller {
namespace {

// A physical receiver can step independently of both the FCU and its local monotonic clock.
struct PhysicalTurn {
    SensorData sensor;
    DroneController controller{sensor};

    PhysicalTurn() {
        sensor.local_pos_stats.is_active = sensor.local_velocity_stats.is_active = true;
        sensor.fcu_connected = sensor.fcu_armed = sensor.state_stats.is_active = true;
        sensor.local_qw = 1.0;
        ControllerConfig config;
        config.tracking_backend = TrackingBackend::PX4_LOCAL;
        config.enable_yaw_control = true;
        config.yaw_smoother.publish_yaw_rate = true;
        controller.setConfig(config);
    }

    void turn(double elapsed, double wall_step, bool new_pose = true) {
        sensor.current_monotonic_s = 20.0 + elapsed;
        sensor.local_pos_stats.is_new = new_pose;
        if (new_pose) {
            ++sensor.local_pose_seq;
            // Receive the sample just before the host clock change on this turn.
            sensor.last_valid_local_rx_s = 100.0 + elapsed;
            sensor.last_valid_local_rx_monotonic_s = 20.0 + elapsed;
        }
        controller.update(100.0 + elapsed + wall_step);
    }
};

TEST(PhysicalClockSteps, HoverEntersCustom1ImmediatelyWithoutDwellAcrossWallSteps) {
    for (const double step : {-1.0, 1.0}) {
        SCOPED_TRACE(step);
        PhysicalTurn f;
        f.sensor.local_z = 1.0;
        f.sensor.local_vz = 0.4;
        f.turn(0.0, 0.0);
        HoverState hover(f.controller);
        hover.onEnter();
        f.turn(0.01, step);
        hover.onEvent(FlightCommand::Track);
        EXPECT_TRUE(f.controller.custom1Requested());
        // A vertical speed blip or wall-clock step during Hover never cancels a latched Track.
        f.turn(0.05, step);
        hover.onTick();
        EXPECT_TRUE(f.controller.custom1Requested());
    }
}

TEST(PhysicalClockSteps, ActiveYawSlewAdvancesOnPhysicalTimeThroughBothWallSteps) {
    for (const double step : {-4.0, 4.0}) {
        SCOPED_TRACE(step);
        PhysicalTurn f;
        Setpoint sp;
        f.turn(0.0, 0.0);
        f.controller.trackAndApplyYaw(sp, 1.5, f.controller.getCurrentTime(), true);
        f.turn(0.08, 0.0);
        f.controller.trackAndApplyYaw(sp, 1.5, f.controller.getCurrentTime(), false);
        const double yaw = f.controller.yawSmoother().unwrappedAngle();
        const double rate = sp.yaw_rate;
        ASSERT_GT(rate, 0.0);
        // Receipt predates the step. It is 10 ms old in the physical domain.
        f.turn(0.09, step, false);
        f.controller.trackAndApplyYaw(sp, 1.5, f.controller.getCurrentTime(), false);
        EXPECT_EQ(sp.type_mask & (kIgnoreYawBit | kIgnoreYawRateBit), 0u);
        EXPECT_GT(f.controller.yawSmoother().unwrappedAngle(), yaw);
        EXPECT_GT(sp.yaw_rate, rate);
        EXPECT_NEAR(f.controller.yawSmoother().lastTime(), 20.09, 1e-9);
    }
}

TEST(PhysicalClockSteps, LowAltitudeDescentAndTouchdownSurviveBothWallSteps) {
    for (const double step : {-4.0, 4.0}) {
        SCOPED_TRACE(step);
        PhysicalTurn f;
        f.sensor.local_z = 0.05;
        f.turn(0.0, 0.0);
        LandingState landing(f.controller);
        landing.onEnter();
        const double low_descent = f.controller.getSetpoint().vz;
        EXPECT_DOUBLE_EQ(low_descent, -0.9);
        for (int i = 1; i <= 5; ++i) {
            f.turn(i * 0.05, i >= 3 ? step : 0.0);
            landing.onTick();
            EXPECT_DOUBLE_EQ(f.controller.getSetpoint().vz, low_descent);
            const auto& effects = f.controller.flightEffects();
            EXPECT_TRUE(std::any_of(effects.begin(), effects.end(), [](const FlightEffect& e) {
                return std::holds_alternative<FlightSetpoint>(e);
            }));
            const auto disarms = std::count_if(effects.begin(), effects.end(), [](const FlightEffect& e) {
                const auto* arm = std::get_if<FlightArmRequest>(&e);
                return arm && !arm->arm && arm->source == ArmIntentSource::LandingTouchdown;
            });
            EXPECT_EQ(disarms, i == 5 ? 1 : 0);
        }
    }
}

TEST(PhysicalClockSteps, FlightRuntimeElapsedAndTakeoffTimeoutUseMonotonicClockAcrossWallSteps) {
    for (const double wall_step : {-25.0, 25.0}) {
        SCOPED_TRACE(wall_step);
        SensorData sensor;
        sensor.local_pos_stats.is_active = sensor.local_velocity_stats.is_active = true;
        sensor.imu_stats.is_active = sensor.state_stats.is_active = true;
        sensor.vrpn_pose_stats.is_active = true;
        sensor.fcu_connected = true;
        sensor.fcu_mode = "MANUAL";
        sensor.local_qw = sensor.vrpn_qw = 1.0;
        DroneController controller(sensor);
        ControllerConfig config;
        config.tracking_backend = TrackingBackend::PX4_LOCAL;
        controller.setConfig(config);

        const auto refresh = [&](double mono_s, double wall_s) {
            sensor.current_monotonic_s = mono_s;
            sensor.local_pos_stats.last_message_time = Time(wall_s);
            sensor.local_pos_stats.last_liveness_time = Time(mono_s);
            sensor.local_velocity_stats.last_message_time = Time(wall_s);
            sensor.local_velocity_stats.last_liveness_time = Time(mono_s);
            sensor.imu_stats.last_message_time = Time(wall_s);
            sensor.imu_stats.last_liveness_time = Time(mono_s);
            sensor.state_stats.last_message_time = Time(wall_s);
            sensor.state_stats.last_liveness_time = Time(mono_s);
            sensor.vrpn_pose_stats.last_message_time = Time(wall_s);
            sensor.vrpn_pose_stats.last_liveness_time = Time(mono_s);
            sensor.last_valid_local_rx_s = wall_s;
            sensor.last_valid_local_rx_monotonic_s = mono_s;
            sensor.last_valid_vrpn_rx_s = wall_s;
            sensor.last_valid_vrpn_rx_monotonic_s = mono_s;
            sensor.last_fcu_connected_rx_s = wall_s;
            sensor.last_fcu_connected_rx_monotonic_s = mono_s;
        };

        refresh(50.0, 1000.0);
        controller.update(1000.0);
        ASSERT_EQ(controller.flightState(), FlightState::Ready);

        ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, 1000.01));
        refresh(50.01, 1000.01);
        controller.update(1000.01);
        ASSERT_EQ(controller.flightState(), FlightState::TakeoffInit);

        // Wall clock steps +/-25 s while monotonic time advances only 1.0 s:
        // FlightRuntime::elapsed() MUST stay 1.0 s (NEVER false-timeout on +25 s wall jump!).
        refresh(51.01, 1001.01 + wall_step);
        controller.update(1001.01 + wall_step);
        EXPECT_EQ(controller.flightState(), FlightState::TakeoffInit);
        EXPECT_NEAR(std::chrono::duration<double>(controller.flightElapsed()).count(), 1.0, 1e-6);

        // Next wake deadline must remain in domain clock (around wall + 9.0 s), never raw monotonic 60 s.
        const auto wake = controller.nextWake();
        ASSERT_TRUE(wake);
        EXPECT_GT(*wake, 1001.01 + wall_step);
        EXPECT_LE(*wake, 1001.01 + wall_step + 9.1);

        // Real 10.01 s monotonic elapsed still trips the 10 s TakeoffInit timeout cleanly.
        for (int step = 2; step <= 10; ++step) {
            refresh(50.01 + step, 1000.01 + step + wall_step);
            controller.update(1000.01 + step + wall_step);
            EXPECT_EQ(controller.flightState(), FlightState::TakeoffInit);
        }
        refresh(60.02, 1010.02 + wall_step);
        controller.update(1010.02 + wall_step);
        EXPECT_EQ(controller.flightState(), FlightState::Landing);
    }
}

TEST(FlightRuntimeClock, SteadyEntryFollowedByOmittedLivenessDoesNotCrossCompareEpochs) {
    SensorData sensor;
    sensor.local_pos_stats.is_active = sensor.local_velocity_stats.is_active = true;
    sensor.imu_stats.is_active = sensor.state_stats.is_active = true;
    sensor.vrpn_pose_stats.is_active = true;
    sensor.local_pos_stats.is_new = sensor.vrpn_pose_stats.is_new = true;
    sensor.fcu_connected = true;
    sensor.fcu_mode = "MANUAL";
    sensor.local_qw = sensor.vrpn_qw = 1.0;
    DroneController controller(sensor);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    controller.setConfig(config);

    const auto refresh_steady = [&](double mono_s, double wall_s) {
        sensor.current_monotonic_s = mono_s;
        sensor.local_pos_stats.last_message_time = Time(wall_s);
        sensor.local_pos_stats.last_liveness_time = Time(mono_s);
        sensor.local_velocity_stats.last_message_time = Time(wall_s);
        sensor.local_velocity_stats.last_liveness_time = Time(mono_s);
        sensor.imu_stats.last_message_time = Time(wall_s);
        sensor.imu_stats.last_liveness_time = Time(mono_s);
        sensor.state_stats.last_message_time = Time(wall_s);
        sensor.state_stats.last_liveness_time = Time(mono_s);
        sensor.vrpn_pose_stats.last_message_time = Time(wall_s);
        sensor.vrpn_pose_stats.last_liveness_time = Time(mono_s);
        sensor.last_valid_local_rx_s = wall_s;
        sensor.last_valid_local_rx_monotonic_s = mono_s;
        sensor.last_valid_vrpn_rx_s = wall_s;
        sensor.last_valid_vrpn_rx_monotonic_s = mono_s;
        sensor.last_fcu_connected_rx_s = wall_s;
        sensor.last_fcu_connected_rx_monotonic_s = mono_s;
    };

    refresh_steady(50.0, 1000.0);
    controller.update(1000.0);
    ASSERT_EQ(controller.flightState(), FlightState::Ready);

    ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, 1000.01));
    refresh_steady(50.01, 1000.01);
    controller.update(1000.01);
    ASSERT_EQ(controller.flightState(), FlightState::TakeoffInit);

    // Subsequent update omits liveness (current_monotonic_s = 0.0):
    // MUST compare domain-to-domain (~1.0 s), NEVER domain (1001.01) minus monotonic (50.01) = 951 s!
    sensor.current_monotonic_s = 0.0;
    sensor.local_pos_stats.last_message_time = Time(1001.01);
    sensor.local_velocity_stats.last_message_time = Time(1001.01);
    sensor.imu_stats.last_message_time = Time(1001.01);
    sensor.state_stats.last_message_time = Time(1001.01);
    sensor.vrpn_pose_stats.last_message_time = Time(1001.01);
    sensor.last_valid_local_rx_s = 1001.01;
    sensor.last_valid_vrpn_rx_s = 1001.01;
    sensor.last_fcu_connected_rx_s = 1001.01;
    controller.update(1001.01);
    EXPECT_EQ(controller.flightState(), FlightState::TakeoffInit);
    EXPECT_NEAR(std::chrono::duration<double>(controller.flightElapsed()).count(), 1.0, 1e-6);
    const auto wake = controller.nextWake();
    ASSERT_TRUE(wake);
    EXPECT_GT(*wake, 1001.01);
    EXPECT_LE(*wake, 1010.1);
}
}  // namespace
}  // namespace px4_multirotor_controller
