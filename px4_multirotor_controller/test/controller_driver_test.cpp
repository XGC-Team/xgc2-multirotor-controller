#include "ground_input_fixture.h"

#include <gtest/gtest.h>
#include <atomic>
#include <condition_variable>
#include <future>
#include <limits>
#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "px4_multirotor_controller/driver/controller_driver.h"
#include "px4_multirotor_controller/driver/controller_config.h"
using namespace px4_multirotor_controller;
namespace {
void checkReplayedSourceWindow(int sample_count) {
    SCOPED_TRACE(sample_count);
    SensorData sensor;
    sensor.requires_calibrated_imu = true;
    ControllerDriver driver(sensor);
    driver.start(Time(100));
    BodyInertialInput imu;
    imu.orientation = Eigen::Quaterniond::Identity();
    imu.specific_force.z() = driver.controller().getConfig().nmpc.gravity;
    double arrival = 20.0;
    const auto sample = [&](uint64_t stamp_ns, bool expect_accept) {
        arrival += 0.02;
        const auto sec = static_cast<uint32_t>(stamp_ns / 1000000000ULL);
        const auto nsec = static_cast<uint32_t>(stamp_ns % 1000000000ULL);
        SCOPED_TRACE(::testing::Message() << "stamp=" << stamp_ns << " arrival=" << arrival);
        const auto local = ingestLocalPoseSample(sensor, sec, nsec, arrival, 0, 0, 1,
                                                  0, 0, 0, 1, arrival);
        const auto optical = ingestVrpnPoseSample(sensor, sec, nsec, arrival, 0, 0, 1,
                                                   0, 0, 0, 1, arrival);
        EXPECT_EQ(isPoseIngressAccepted(local), expect_accept);
        EXPECT_EQ(isPoseIngressAccepted(optical), expect_accept);
        imu.stamp_sec = Time(sec, nsec).toSec();
        EXPECT_EQ(driver.ingestBodyImu(imu, arrival, arrival), expect_accept);
    };
    const uint64_t base = 100000000000ULL;
    for (int i = 0; i < sample_count; ++i) sample(base + i * 20000000ULL, true);
    const double last_good = arrival;
    for (int i = 0; i < 200; ++i) sample(base + (i % sample_count) * 20000000ULL, false);
    EXPECT_GT(arrival - last_good, driver.controller().getConfig().safety.pose_stale_timeout_s);
    EXPECT_DOUBLE_EQ(sensor.last_valid_local_rx_monotonic_s.value(), last_good);
    EXPECT_DOUBLE_EQ(sensor.last_valid_vrpn_rx_monotonic_s.value(), last_good);
    EXPECT_DOUBLE_EQ(sensor.calibrated_imu_monotonic_s.value(), last_good);
    EXPECT_EQ(sensor.local_clock_reset_count, 0u);
    EXPECT_EQ(sensor.vrpn_clock_reset_count, 0u);
    sensor.local_pos_stats.is_active = true;
    // A genuine small reset has new stamps inside the exactly known suffix.
    // A large reset can also establish a new interval below the old origin.
    const uint64_t high = base + (sample_count - 1) * 20000000ULL;
    // Off-grid stamps can prove a new epoch even in the evicted prefix.
    const uint64_t small_reset = sample_count > 32 ? base + 1000000ULL : high - 48000000ULL;
    for (uint64_t reset : std::array<uint64_t, 2>{small_reset, base - 3000000000ULL}) {
        for (int i = 0; i < 4; ++i) sample(reset + i * 20000000ULL, i >= 2);
    }
    EXPECT_EQ(sensor.local_clock_reset_count, 2u);
    EXPECT_EQ(sensor.vrpn_clock_reset_count, 2u);
    driver.stop();
}
}  // namespace

TEST(ControllerIngress, FourStampReplayCannotRenewPoseOrCalibratedImuButNewEpochsRecover) {
    checkReplayedSourceWindow(4);
}

TEST(ControllerIngress, ThirtyThreeAndFiftyStampReplaysCannotRenewPoseOpticalOrImu) {
    checkReplayedSourceWindow(33);
    checkReplayedSourceWindow(50);
}

TEST(ControllerIngress, JitteredHistoryStillConfirmsGenuineBackstepWithinTimeout) {
    SensorData sensor;
    sensor.requires_calibrated_imu = true;
    sensor.local_pos_stats.is_active = true;
    ControllerDriver driver(sensor);
    driver.start(Time(100));
    BodyInertialInput imu;
    imu.orientation = Eigen::Quaterniond::Identity();
    imu.specific_force.z() = driver.controller().getConfig().nmpc.gravity;
    double arrival = 20.0;
    const auto sample = [&](uint64_t stamp_ns, bool expect_accept) {
        arrival += 0.02;
        const auto sec = static_cast<uint32_t>(stamp_ns / 1000000000ULL);
        const auto nsec = static_cast<uint32_t>(stamp_ns % 1000000000ULL);
        SCOPED_TRACE(::testing::Message() << "stamp=" << stamp_ns << " arrival=" << arrival);
        const auto local = ingestLocalPoseSample(sensor, sec, nsec, arrival, 0, 0, 1,
                                                 0, 0, 0, 1, arrival);
        const auto optical = ingestVrpnPoseSample(sensor, sec, nsec, arrival, 0, 0, 1,
                                                  0, 0, 0, 1, arrival);
        EXPECT_EQ(isPoseIngressAccepted(local), expect_accept);
        EXPECT_EQ(isPoseIngressAccepted(optical), expect_accept);
        imu.stamp_sec = Time(sec, nsec).toSec();
        EXPECT_EQ(driver.ingestBodyImu(imu, arrival, arrival), expect_accept);
    };

    // R3 counterexample: 50 Hz from 100..112 s with 1 ns displacement on an earlier stamp.
    const uint64_t base = 100000000000ULL;
    for (int i = 0; i <= 600; ++i) {
        const uint64_t jitter = (i == 1) ? 1ULL : 0ULL;
        sample(base + static_cast<uint64_t>(i) * 20000000ULL + jitter, true);
    }
    const double before_backstep = arrival;
    // Genuine backstep to 108.000001 s advancing by 20 ms confirms on frame 3 (+40 ms << 2.0 s).
    const uint64_t backstep = 108000001000ULL;
    for (int i = 0; i < 4; ++i) {
        sample(backstep + static_cast<uint64_t>(i) * 20000000ULL, i >= 2);
    }
    EXPECT_LT(sensor.last_valid_local_rx_monotonic_s.value() - before_backstep, 0.20);
    EXPECT_EQ(sensor.local_clock_reset_count, 1u);
    EXPECT_EQ(sensor.vrpn_clock_reset_count, 1u);
    driver.stop();
}

TEST(ControllerIngress, NativePairRequiresCurrentEpochPoseAndPositionAfterOverlappingReset) {
    SensorData sensor;
    sensor.fcu_connected = true;
    ControllerDriver driver(sensor);
    const auto pose = [&](uint32_t ns, double x, double time) {
        const auto result = ingestLocalPoseSample(sensor, 100, ns, time, x, 0, 1, 0, 0, 0, 1, time);
        if (isPoseIngressAccepted(result)) driver.confirmPendingNativePv(time);
        return result;
    };
    const auto pair = [&](uint32_t ns, double x, double time) {
        driver.ingestPairedLocalPv({x, 0, 1}, Eigen::Vector3d::Zero(),
                                   time, 100000000000ULL + ns, time, false);
    };
    const auto vel = [&](uint32_t ns, double vx, double time) {
        driver.ingestNativeLocalVelocity({vx, 0, 0}, 100000000000ULL + ns, time);
    };
    vel(80000000, 1, 30.0);
    vel(0, 0, 30.01);
    vel(10000000, 0, 30.02);
    vel(20000000, 0, 30.03);
    ASSERT_EQ(pose(80000000, 5, 30.0), PoseIngressResult::AcceptedFresh);
    ASSERT_EQ(pose(0, 0, 30.01), PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(pose(10000000, 0, 30.02), PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(pose(20000000, 0, 30.03), PoseIngressResult::AcceptedClockReset);
    pair(70000000, 5, 30.04);
    vel(70000000, 0, 30.045);
    EXPECT_FALSE(sensor.paired_local_pv);
    ASSERT_EQ(pose(70000000, 0, 30.05), PoseIngressResult::AcceptedFresh);
    EXPECT_FALSE(sensor.paired_local_pv);
    pair(70000000, 5, 30.06);
    EXPECT_FALSE(sensor.paired_local_pv);
    pair(71000000, 0.2, 30.07);
    EXPECT_FALSE(sensor.paired_local_pv);
    ASSERT_EQ(pose(71000000, 0.2, 30.08), PoseIngressResult::AcceptedFresh);
    EXPECT_FALSE(sensor.paired_local_pv);
    vel(71000000, 1, 30.085);
    EXPECT_FALSE(sensor.paired_local_pv); // position matched, but velocity belonged to the old pair
    driver.ingestPairedLocalPv({0.2, 0, 1}, {1, 0, 0}, 30.09, 100071000000ULL, 30.09);
    ASSERT_TRUE(sensor.paired_local_pv);
    EXPECT_DOUBLE_EQ(sensor.paired_local_pv->pair_receipt_monotonic_s, 30.09);
    EXPECT_EQ(sensor.paired_local_pv->clock_generation, sensor.local_pv_generation);
}

TEST(ControllerIngress, NativeVelocityMissingOverlappingResetRecoversBeyondRetiredSourceWindow) {
    SensorData sensor;
    sensor.fcu_connected = true;
    ControllerDriver driver(sensor);
    const Eigen::Vector3d p(0, 0, 1);
    const Eigen::Vector3d velocity(1, 0, 0);
    const auto pose = [&](uint32_t ns, double t) {
        const auto result = ingestLocalPoseSample(sensor, 100, ns, t, 0, 0, 1, 0, 0, 0, 1, t);
        if (isPoseIngressAccepted(result)) driver.confirmPendingNativePv(t);
        return result;
    };
    driver.ingestNativeLocalVelocity(velocity, 99950000000ULL, 29.98);
    ASSERT_EQ(pose(80000000, 30.0), PoseIngressResult::AcceptedFresh);
    ASSERT_EQ(pose(0, 30.01), PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(pose(10000000, 30.02), PoseIngressResult::AcceptedNonFreshStamp);
    ASSERT_EQ(pose(20000000, 30.03), PoseIngressResult::AcceptedClockReset);
    // The independent velocity clock appears to advance across the outage.
    // Matching data in the ambiguous source interval cannot authenticate this pair.
    driver.ingestNativeLocalVelocity(velocity, 100070000000ULL, 30.06);
    driver.ingestPairedLocalPv(p, velocity, 30.06, 100070000000ULL, 30.06);
    ASSERT_EQ(pose(70000000, 30.07), PoseIngressResult::AcceptedFresh);
    EXPECT_FALSE(sensor.paired_local_pv);
    ASSERT_EQ(pose(210000000, 30.21), PoseIngressResult::AcceptedFresh);
    driver.ingestPairedLocalPv(p, velocity, 30.21, 100210000000ULL, 30.21);
    EXPECT_FALSE(sensor.paired_local_pv);
    driver.ingestNativeLocalVelocity(velocity, 100210000000ULL, 30.22);
    ASSERT_TRUE(sensor.paired_local_pv);
    EXPECT_EQ(sensor.paired_local_pv->pair_stamp_ns, 100210000000ULL);
    EXPECT_DOUBLE_EQ(sensor.paired_local_pv->pair_receipt_monotonic_s, 30.21);
}

TEST(ControllerConnection, DisconnectedReceiptsPreserveLastConnectedTimeAndRetirePairOnce) {
    SensorData data;
    ingestFcuConnection(data, true, 500.0, 10.0);
    data.paired_local_pv = SensorData::LocalPv{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                              500.0, 120000000000ULL, 0, 10.0};
    ingestFcuConnection(data, false, 505.0, 10.1);
    EXPECT_FALSE(data.fcu_connected);
    EXPECT_FALSE(data.paired_local_pv);
    const uint64_t generation = data.local_pv_generation;
    ingestFcuConnection(data, false, 450.0, 11.1);
    ASSERT_TRUE(data.last_fcu_connected_rx_monotonic_s);
    EXPECT_DOUBLE_EQ(*data.last_fcu_connected_rx_monotonic_s, 10.0);
    EXPECT_DOUBLE_EQ(*data.last_fcu_connected_rx_s, 500.0);
    EXPECT_EQ(data.fcu_disconnect_count, 1U);
    EXPECT_EQ(data.local_pv_generation, generation);
    ingestFcuConnection(data, true, 451.0, 11.2);
    EXPECT_TRUE(data.fcu_connected);
    EXPECT_TRUE(data.paired_local_pv_awaiting_fresh_pose);
    EXPECT_DOUBLE_EQ(*data.last_fcu_connected_rx_monotonic_s, 11.2);
}
TEST(ControllerStatistics, SystemStepsCannotExpireLivePoseOrExtendFrozenFeedback) {
    SensorData data;
    ControllerDriver driver(data);
    ControllerConfig cfg;
    cfg.tracking_backend = TrackingBackend::PVA_PD;
    driver.controller().setConfig(cfg);
    driver.start(Time(1000.0), Time(30.0));
    ingestFcuConnection(data, true, 1000.0, 30.0);
    ASSERT_EQ(ingestLocalPoseSample(data, 800, 0, 1000.0, 0, 0, 1, 0, 0, 0, 1, 30.0),
              PoseIngressResult::AcceptedFresh);
    for (auto stream : {SensorStream::State, SensorStream::LocalPose, SensorStream::LocalVelocity}) {
        driver.statistics().observe(stream, Time(1000.0), Time(30.0));
    }
    driver.ingestPairedLocalPv(Eigen::Vector3d(0, 0, 1), Eigen::Vector3d::Zero(),
                               1000.0, 800000000000ULL, 30.0, true);
    driver.update(Time(1030.0), Time(30.05));
    ASSERT_TRUE(data.paired_local_pv);
    EXPECT_TRUE(data.local_pos_stats.is_active);
    EXPECT_TRUE(data.local_velocity_stats.is_active);
    EXPECT_TRUE(data.state_stats.is_active);
    EXPECT_EQ(data.local_pos_stats.last_message_time, Time(1000.0));
    EXPECT_NEAR(sensor_checks::livenessDeadline(data, 1030.0, 1000.0, 30.0, 2.0), 1031.95, 1e-10);

    // Wall time goes backwards with no new source stamps. Pair survives 160 ms jitter (TTL = 0.50 s)
    // and expires strictly past its 0.50 s monotonic TTL.
    const auto generation = data.local_pv_generation;
    driver.update(Time(970.0), Time(30.16));
    EXPECT_TRUE(data.paired_local_pv);
    driver.update(Time(970.0), Time(30.51));
    EXPECT_FALSE(data.paired_local_pv);
    EXPECT_GT(data.local_pv_generation, generation);
    EXPECT_TRUE(data.local_pos_stats.is_active);
    const auto wake = driver.nextWake(true);
    ASSERT_TRUE(wake);
    EXPECT_GT(*wake, Time(970.0).toNSec());
    EXPECT_LE(*wake, Time(970.1).toNSec());

    const auto timeout_generation = data.local_pv_generation;
    ASSERT_EQ(ingestLocalPoseSample(data, 800, 0, 970.1, 0, 0, 1, 0, 0, 0, 1, 31.9),
              PoseIngressResult::AcceptedNonFreshStamp);
    driver.update(Time(970.2), Time(32.0));
    EXPECT_TRUE(data.local_pos_stats.is_active);
    ASSERT_TRUE(driver.nextWake(true));
    EXPECT_GT(*driver.nextWake(true), Time(970.2).toNSec());
    driver.update(Time(970, 200000001), Time(32, 1));
    EXPECT_FALSE(data.local_pos_stats.is_active);
    EXPECT_TRUE(data.paired_local_pv_awaiting_fresh_pose);
    EXPECT_GT(data.local_pv_generation, timeout_generation);
    driver.ingestPairedLocalPv(Eigen::Vector3d(0, 0, 1), Eigen::Vector3d::Zero(),
                               970.2, 800000000001ULL, 32.0);
    EXPECT_FALSE(data.paired_local_pv);
    driver.stop();
}
TEST(ControllerStatistics, OriginalWindowJitterAndSingleMessageHeartbeat) {
    SensorData data; SensorStatistics statistics(data); statistics.start(Time(100.0));
    statistics.observe(SensorStream::State, Time(100.01));
    statistics.advance(Time(101.0)); statistics.advance(Time(102.0));
    statistics.advance(Time(102.6)); EXPECT_TRUE(data.state_stats.is_active);
    statistics.advance(Time(103.0)); EXPECT_FALSE(data.state_stats.is_active);
    EXPECT_DOUBLE_EQ(data.state_stats.time_since_last_msg, 2.99);
    statistics.observe(SensorStream::State, Time(103.1)); EXPECT_TRUE(data.state_stats.is_active);
    statistics.resetNewFlags(); EXPECT_FALSE(data.state_stats.is_new);
    for (int i = 1; i <= 10; ++i) statistics.observe(SensorStream::LocalPose, Time(103.0 + i * 0.02));
    statistics.advance(Time(103.3));
    EXPECT_NEAR(data.local_pos_stats.frequency_hz, 50.0, 1e-9);
    EXPECT_NEAR(data.local_pos_stats.dt_max, 0.02, 1e-9);
    EXPECT_GT(data.local_pos_stats.jitter, 0.0); // original first dt is zero
}
TEST(ControllerConfiguration, OwningProfileValuesAndValidation) {
    auto getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "tracking_backend") { value = std::string("dfbc"); return true; }
        if (key == "nmpc/control_period") { value = -1.0; return true; }
        return false;
    };
    auto config = readControllerConfig(ControllerParameters(getter));
    EXPECT_EQ(config.tracking_backend, TrackingBackend::DFBC);
    EXPECT_DOUBLE_EQ(config.takeoff_altitude, 2.3); // owning YAML, not C++ default
    EXPECT_DOUBLE_EQ(config.nmpc.control_period, 0.01); // unchanged validation
    EXPECT_TRUE(config.dfbc.acceleration_correction_enabled);
    EXPECT_EQ(config.pose_source, "simulation");
    EXPECT_EQ(config.vrpn_pose_topic, "pose");
    EXPECT_DOUBLE_EQ(config.safety.localization_delay_s, 0.0);
    EXPECT_DOUBLE_EQ(config.safety.max_pairing_gap_s, 0.100);
    EXPECT_DOUBLE_EQ(config.safety.ground_alignment_max_lag_s, 0.500);
    EXPECT_EQ(config.safety.aligned_pose_error_persist_count, 2);
    EXPECT_DOUBLE_EQ(config.safety.aligned_pose_error_persist_s, 0.500);
    EXPECT_DOUBLE_EQ(config.safety.position_jump_threshold, 1.5);
    EXPECT_DOUBLE_EQ(config.safety.acc_saturation_xy, 6.0);
    EXPECT_DOUBLE_EQ(config.safety.acc_saturation_z, 4.5);
    EXPECT_DOUBLE_EQ(config.safety.emergency_acc_xy, 10.0);
    EXPECT_DOUBLE_EQ(config.safety.emergency_acc_z, 8.0);
    EXPECT_NEAR(config.safety.max_aligned_yaw_error_rad * 180.0 / 3.14159265358979323846, 45.0, 1e-9);
    EXPECT_DOUBLE_EQ(config.safety.paired_local_pv_timeout_s, 0.50);
    EXPECT_DOUBLE_EQ(config.ground_altitude_m, 0.18);

    // (A1-2) Shipped profile with omitted pose_source + vision_pose topic infers physical + 0.050s once.
    auto vision_inferred_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "vrpn_pose_topic") { value = std::string("mavros/vision_pose/pose"); return true; }
        if (key == "ground_altitude_m") { value = 0.22; return true; }
        return false;
    };
    auto inferred_config = readControllerConfig(ControllerParameters(vision_inferred_getter));
    EXPECT_EQ(inferred_config.pose_source, "physical");
    EXPECT_EQ(inferred_config.vrpn_pose_topic, "mavros/vision_pose/pose");
    EXPECT_DOUBLE_EQ(inferred_config.safety.localization_delay_s, 0.050);
    EXPECT_DOUBLE_EQ(inferred_config.ground_altitude_m, 0.22);

    // (A1-2) ROS remap from generic "pose" to "/uav1/mavros/vision_pose/pose" infers physical once.
    auto omitted_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        return false;
    };
    auto remapped_config = readControllerConfig(
        ControllerParameters(omitted_getter), "",
        [](const std::string& topic) {
            return topic == "pose" ? std::string("/uav1/mavros/vision_pose/pose") : topic;
        });
    EXPECT_EQ(remapped_config.pose_source, "physical");
    EXPECT_EQ(remapped_config.vrpn_pose_topic, "pose");
    EXPECT_DOUBLE_EQ(remapped_config.safety.localization_delay_s, 0.050);

    // (A1-2) Explicit simulation override with vision_pose topic keeps simulation + 0.0s (no split IMU policy).
    auto explicit_sim_vision_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "pose_source") { value = std::string("simulation"); return true; }
        if (key == "vrpn_pose_topic") { value = std::string("mavros/vision_pose/pose"); return true; }
        return false;
    };
    auto explicit_sim_cfg = readControllerConfig(ControllerParameters(explicit_sim_vision_getter));
    EXPECT_EQ(explicit_sim_cfg.pose_source, "simulation");
    EXPECT_EQ(explicit_sim_cfg.vrpn_pose_topic, "mavros/vision_pose/pose");
    EXPECT_DOUBLE_EQ(explicit_sim_cfg.safety.localization_delay_s, 0.0);

    // Omitted pose_source without vision_pose topic defaults safely to simulation without throwing.
    auto omitted_config = readControllerConfig(ControllerParameters(omitted_getter, {}, false));
    EXPECT_EQ(omitted_config.pose_source, "simulation");
    EXPECT_EQ(omitted_config.vrpn_pose_topic, "pose");
    EXPECT_DOUBLE_EQ(omitted_config.safety.localization_delay_s, 0.0);

    // Explicit physical override + explicit delay override.
    auto physical_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "pose_source") { value = std::string("physical"); return true; }
        return false;
    };
    auto physical_config = readControllerConfig(ControllerParameters(physical_getter));
    EXPECT_EQ(physical_config.pose_source, "physical");
    EXPECT_EQ(physical_config.vrpn_pose_topic, "mavros/vision_pose/pose");
    EXPECT_DOUBLE_EQ(physical_config.safety.localization_delay_s, 0.050);

    auto physical_delay_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "pose_source") { value = std::string("physical"); return true; }
        if (key == "safety/localization_delay_s") { value = 0.075; return true; }
        return false;
    };
    auto physical_delay_cfg = readControllerConfig(ControllerParameters(physical_delay_getter));
    EXPECT_EQ(physical_delay_cfg.pose_source, "physical");
    EXPECT_DOUBLE_EQ(physical_delay_cfg.safety.localization_delay_s, 0.075);

    auto lag_override_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "safety/ground_alignment_max_lag_s") { value = 0.35; return true; }
        return false;
    };
    EXPECT_DOUBLE_EQ(
        readControllerConfig(ControllerParameters(lag_override_getter))
            .safety.ground_alignment_max_lag_s,
        0.35);
    for (double bad_lag : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN()}) {
        auto bad_lag_getter = [bad_lag](const std::string& key, ControllerParameterValue& value) {
            if (key == "world_boundary_json") { value = std::string("null"); return true; }
            if (key == "safety/ground_alignment_max_lag_s") { value = bad_lag; return true; }
            return false;
        };
        EXPECT_THROW(readControllerConfig(ControllerParameters(bad_lag_getter)),
                     std::invalid_argument);
    }

    auto persist_override_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "safety/aligned_pose_error_persist_s") { value = 0.75; return true; }
        return false;
    };
    EXPECT_DOUBLE_EQ(
        readControllerConfig(ControllerParameters(persist_override_getter))
            .safety.aligned_pose_error_persist_s,
        0.75);
    for (double bad_persist : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
        auto bad_persist_getter = [bad_persist](const std::string& key,
                                                ControllerParameterValue& value) {
            if (key == "world_boundary_json") { value = std::string("null"); return true; }
            if (key == "safety/aligned_pose_error_persist_s") { value = bad_persist; return true; }
            return false;
        };
        EXPECT_THROW(readControllerConfig(ControllerParameters(bad_persist_getter)),
                     std::invalid_argument);
    }

    auto bad_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "pose_source") { value = std::string("auto"); return true; }
        return false;
    };
    EXPECT_THROW(readControllerConfig(ControllerParameters(bad_getter)), std::invalid_argument);

    // (A1-1) Absurd position_jump_threshold (e.g. legacy 100.0 m) is rejected closed.
    auto bad_jump_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "position_jump_threshold") { value = 100.0; return true; }
        return false;
    };
    EXPECT_THROW(readControllerConfig(ControllerParameters(bad_jump_getter)), std::invalid_argument);

    // (A1-5) ground_altitude_m bounded to (0.0, 0.40]: 0.24 & 0.40 pass; 0.0, -0.1, 0.41 fail.
    auto max_ground_getter = [](const std::string& key, ControllerParameterValue& value) {
        if (key == "world_boundary_json") { value = std::string("null"); return true; }
        if (key == "ground_altitude_m") { value = 0.40; return true; }
        return false;
    };
    EXPECT_DOUBLE_EQ(readControllerConfig(ControllerParameters(max_ground_getter)).ground_altitude_m, 0.40);
    for (double bad_alt : {0.0, -0.05, 0.41, 2.0}) {
        auto bad_alt_getter = [bad_alt](const std::string& key, ControllerParameterValue& value) {
            if (key == "world_boundary_json") { value = std::string("null"); return true; }
            if (key == "ground_altitude_m") { value = bad_alt; return true; }
            return false;
        };
        EXPECT_THROW(readControllerConfig(ControllerParameters(bad_alt_getter)), std::invalid_argument)
            << "bad ground_altitude_m=" << bad_alt;
    }
}
TEST(ControllerClock, PausedAndSlowTakeoffUsesUpdateTimeForRequestsAndTimeout) {
    SensorData data;
    data.local_pos_stats.is_active = data.local_velocity_stats.is_active = true;
    data.imu_stats.is_active = data.state_stats.is_active = true;
    data.vrpn_pose_stats.is_active = true;
    data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
    data.fcu_connected = true;
    data.fcu_mode = "MANUAL";
    DroneController controller(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    controller.setConfig(config);
    test::receiveGroundBackendInputs(data, 100.0);
    controller.update(100.0);
    ASSERT_EQ(controller.flightState(), FlightState::Ready);
    ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, 100.0));
    constexpr double entered_at = 100.01;
    controller.update(entered_at);
    ASSERT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::TakeoffInit);
    bool disarm_requested = false;
    for (const auto& effect : controller.flightEffects()) {
        if (const auto* request = std::get_if<FlightArmRequest>(&effect)) {
            disarm_requested = !request->arm;
        }
    }
    EXPECT_TRUE(disarm_requested);
    auto altctl_requests = [&] {
        unsigned count = 0;
        for (const auto& effect : controller.flightEffects()) {
            if (const auto* request = std::get_if<FlightModeRequest>(&effect))
                if (request->mode == "ALTCTL") ++count;
        }
        return count;
    };
    auto elapsed = [&] {
        return std::chrono::duration<double>(controller.flightElapsed()).count();
    };

    // The slow Gazebo window advanced only 1.988 seconds of controller time.
    controller.update(entered_at + 1.988);
    EXPECT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::TakeoffInit);
    EXPECT_EQ(altctl_requests(), 0U);
    EXPECT_NEAR(elapsed(), 1.988, 1e-6);
    for (int i = 0; i < 100; ++i) {
        controller.update(entered_at + 1.988);  // paused clock, no wall-clock sleep
        EXPECT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::TakeoffInit);
        EXPECT_EQ(altctl_requests(), 0U);
    }
    // Another controller's update must not advance this instance's elapsed time.
    DroneController other(data);
    other.setConfig(config);
    other.update(1000.0);
    EXPECT_NEAR(elapsed(), 1.988, 1e-6);

    controller.update(entered_at + 3.0);
    EXPECT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::TakeoffInit);
    EXPECT_EQ(altctl_requests(), 1U);
    controller.update(entered_at + 3.0);
    EXPECT_EQ(altctl_requests(), 0U);
    controller.update(entered_at + 10.0);
    EXPECT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::TakeoffInit);
    controller.update(entered_at + 10.01);
    EXPECT_EQ(static_cast<uint32_t>(controller.flightState()), state_type::Landing);
}
// Hover latches the altitude it is entered at, so the takeoff confirmation must be two-sided:
// the apex of a PX4 overshoot (vz ~ 0 above the target) must not hand over to Hover.
// The sensor fixture mirrors position_distance_runtime_test.cpp: every stream the Ready and
// Takeoff states require is active, and the VRPN/local pair is kept consistent (a mismatch
// above the distance limit lands the vehicle and would hide the gate under test).
TEST(TakeoffAscending, AltitudeConfirmationIsTwoSidedAroundTarget) {
    SensorData data;
    data.local_pos_stats.is_active = true;
    data.local_velocity_stats.is_active = true;
    data.imu_stats.is_active = true;
    data.state_stats.is_active = true;
    data.uav_state_estimate_stats.is_active = true;
    data.vrpn_pose_stats.is_active = true;
    data.uav_state_estimator_state = state_estimate::STATE_RUNNING;
    data.fcu_connected = true;
    data.local_z = data.vrpn_z = data.z = 0.0;
    DroneController controller(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    config.takeoff_altitude = 1.0;
    controller.setConfig(config);
    double now = 100.0;
    auto set_altitude = [&](double z, double vz) {
        data.local_z = data.vrpn_z = data.z = z;
        data.local_vz = data.vz = vz;
    };
    auto tick = [&](int frames = 1) {
        for (int i = 0; i < frames; ++i) {
            // A fresh pose sample every frame, as the ROS input producer delivers it.
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
            test::receiveGroundBackendInputs(data, now + 0.01);
            controller.update(now += 0.01);
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = false;
            data.uav_state_estimate_stats.is_new = data.state_stats.is_new = false;
            data.imu_stats.is_new = false;
        }
    };
    auto state = [&] { return static_cast<uint32_t>(controller.flightState()); };
    auto request = [&](uint32_t event_id) {
        if (event_id == event_type::ALTCTL_READY) {
            data.fcu_mode = "ALTCTL";
            for (int i = 0; i < 2; ++i) { data.state_stats.is_new = true; tick(); }
        } else if (event_id == event_type::OFFBOARD_READY) {
            data.fcu_mode = "OFFBOARD";
            data.state_stats.is_new = true; tick();
        } else if (event_id == event_type::ARM_READY) {
            data.fcu_armed = true; data.state_stats.is_new = true; tick();
        } else {
            ASSERT_EQ(event_id, event_type::TAKEOFF_REQUESTED);
            ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, now)); tick();
        }
    };
    tick();
    ASSERT_EQ(state(), state_type::Ready);
    request(event_type::TAKEOFF_REQUESTED);
    ASSERT_EQ(state(), state_type::TakeoffInit);
    request(event_type::ALTCTL_READY);
    ASSERT_EQ(state(), state_type::TakeoffOffboardRequest);
    request(event_type::OFFBOARD_READY);
    ASSERT_EQ(state(), state_type::TakeoffArmRequest);
    data.fcu_armed = true;
    request(event_type::ARM_READY);
    ASSERT_EQ(state(), state_type::TakeoffAscending);
    ASSERT_DOUBLE_EQ(controller.getSetpoint().z, 1.0);

    // Below the lower bound, even when stationary.
    set_altitude(0.85, 0.0);
    tick(20);
    EXPECT_EQ(state(), state_type::TakeoffAscending);

    // Overshoot apex 0.26 m above the target with vz ~ 0.
    set_altitude(1.26, 0.01);
    tick(20);
    EXPECT_EQ(state(), state_type::TakeoffAscending);

    // Just outside the upper bound stays unconfirmed.
    set_altitude(1.11, 0.01);
    tick(20);
    EXPECT_EQ(state(), state_type::TakeoffAscending);

    // Inside the band but still moving (>= 0.10 m/s) does not confirm either.
    set_altitude(1.03, 0.2);
    tick(20);
    EXPECT_EQ(state(), state_type::TakeoffAscending);

    // Settled near the target with physical mocap vz noise (0.08 m/s < 0.10 m/s): Hover is entered
    // and holds exact takeoff target altitude (1.0 m), NOT the +3 cm settled offset (1.03 m).
    set_altitude(1.03, 0.08);
    tick(10);
    EXPECT_EQ(state(), state_type::Hover);
    EXPECT_NEAR(controller.getSetpoint().z, 1.0, 1e-9);
}

TEST(TakeoffAscending, OvershootSettlementHandsOffExactTargetWhileManualHoverAndTimeoutDoNot) {
    auto run_to_ascending = [&](SensorData& data, std::unique_ptr<DroneController>& controller,
                                double& now, double init_x, double init_y, double init_z,
                                double target_z) {
        data = SensorData{};
        data.local_pos_stats.is_active = data.local_velocity_stats.is_active = true;
        data.imu_stats.is_active = data.state_stats.is_active = true;
        data.uav_state_estimate_stats.is_active = data.vrpn_pose_stats.is_active = true;
        data.uav_state_estimator_state = state_estimate::STATE_RUNNING;
        data.fcu_connected = true;
        data.local_x = data.vrpn_x = data.x = init_x;
        data.local_y = data.vrpn_y = data.y = init_y;
        data.local_z = data.vrpn_z = data.z = init_z;
        data.local_qw = data.vrpn_qw = data.qw = 1.0;

        controller = std::make_unique<DroneController>(data);
        ControllerConfig config;
        config.tracking_backend = TrackingBackend::PX4_LOCAL;
        config.takeoff_altitude = target_z;
        controller->setConfig(config);

        auto tick = [&](double dt = 0.01) {
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
            test::receiveGroundBackendInputs(data, now + dt);
            controller->update(now += dt);
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = false;
            data.uav_state_estimate_stats.is_new = data.state_stats.is_new = false;
            data.imu_stats.is_new = false;
        };

        tick();
        ASSERT_EQ(controller->flightState(), FlightState::Ready);
        ASSERT_TRUE(controller->postCommand(FlightCommand::Takeoff, now));
        tick();
        ASSERT_EQ(controller->flightState(), FlightState::TakeoffInit);
        data.fcu_mode = "ALTCTL";
        for (int i = 0; i < 2; ++i) { data.state_stats.is_new = true; tick(); }
        ASSERT_EQ(controller->flightState(), FlightState::TakeoffOffboardRequest);
        data.fcu_mode = "OFFBOARD";
        data.state_stats.is_new = true;
        tick();
        ASSERT_EQ(controller->flightState(), FlightState::TakeoffArmRequest);
        data.fcu_armed = true;
        data.state_stats.is_new = true;
        tick();
        ASSERT_EQ(controller->flightState(), FlightState::TakeoffAscending);
        ASSERT_DOUBLE_EQ(controller->getSetpoint().x, init_x);
        ASSERT_DOUBLE_EQ(controller->getSetpoint().y, init_y);
        ASSERT_DOUBLE_EQ(controller->getSetpoint().z, target_z);
    };

    // (a) Overshoot apex (1.63 m) descending slowly and settling at z = target + 0.095 (1.595 m)
    //     hands off exact (setpoint.x, setpoint.y, target) to HoverState instead of latching 1.595 m.
    {
        SensorData data;
        std::unique_ptr<DroneController> controller;
        double now = 100.0;
        run_to_ascending(data, controller, now, 1.25, -0.75, 0.05, 1.50);
        auto step_pose = [&](double x, double y, double z, double vz, int frames) {
            data.local_x = data.vrpn_x = data.x = x;
            data.local_y = data.vrpn_y = data.y = y;
            data.local_z = data.vrpn_z = data.z = z;
            data.local_vz = data.vz = vz;
            for (int i = 0; i < frames; ++i) {
                data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
                test::receiveGroundBackendInputs(data, now + 0.02);
                controller->update(now += 0.02);
                data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = false;
            }
        };
        step_pose(1.30, -0.70, 1.63, 0.00, 10);  // Overshoot apex above band
        ASSERT_EQ(controller->flightState(), FlightState::TakeoffAscending);
        step_pose(1.32, -0.68, 1.595, -0.02, 5);  // Settles inside upper band (target + 0.095)
        EXPECT_EQ(controller->flightState(), FlightState::Hover);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().x, 1.25);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().y, -0.75);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().z, 1.50);
        // Handoff was consumed once on Hover entry and cannot linger.
        EXPECT_FALSE(controller->consumeHandoffHoverPosition().has_value());
    }

    // (b1) Manual FlightCommand::Hover mid-ascent latches measured current position (no jump to target).
    {
        SensorData data;
        std::unique_ptr<DroneController> controller;
        double now = 200.0;
        run_to_ascending(data, controller, now, 1.25, -0.75, 0.05, 1.50);
        data.local_x = data.vrpn_x = data.x = 1.40;
        data.local_y = data.vrpn_y = data.y = -0.50;
        data.local_z = data.vrpn_z = data.z = 0.85;
        data.local_vz = data.vz = 0.30;
        ASSERT_TRUE(controller->postCommand(FlightCommand::Hover, now));
        data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
        test::receiveGroundBackendInputs(data, now + 0.02);
        controller->update(now += 0.02);
        EXPECT_EQ(controller->flightState(), FlightState::Hover);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().x, 1.40);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().y, -0.50);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().z, 0.85);
    }

    // (b2) Same-turn simultaneous FlightCommand::Hover + 5th settled frame still latches measured pose.
    {
        SensorData data;
        std::unique_ptr<DroneController> controller;
        double now = 250.0;
        run_to_ascending(data, controller, now, 1.25, -0.75, 0.05, 1.50);
        data.local_x = data.vrpn_x = data.x = 1.32;
        data.local_y = data.vrpn_y = data.y = -0.68;
        data.local_z = data.vrpn_z = data.z = 1.595;
        data.local_vz = data.vz = -0.02;
        for (int i = 0; i < 4; ++i) {
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
            test::receiveGroundBackendInputs(data, now + 0.02);
            controller->update(now += 0.02);
            ASSERT_EQ(controller->flightState(), FlightState::TakeoffAscending);
        }
        ASSERT_TRUE(controller->postCommand(FlightCommand::Hover, now));
        data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
        test::receiveGroundBackendInputs(data, now + 0.02);
        controller->update(now += 0.02);
        EXPECT_EQ(controller->flightState(), FlightState::Hover);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().x, 1.32);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().y, -0.68);
        EXPECT_DOUBLE_EQ(controller->getSetpoint().z, 1.595);
        EXPECT_FALSE(controller->consumeHandoffHoverPosition().has_value());
    }

    // (c) TakeoffTimeout mid-ascent transitions to LandingState from measured altitude (no target jump
    //     and no stale handoff position left behind for any later HoverState).
    {
        SensorData data;
        std::unique_ptr<DroneController> controller;
        double now = 300.0;
        run_to_ascending(data, controller, now, 1.25, -0.75, 0.05, 1.50);
        data.local_x = data.vrpn_x = data.x = 1.40;
        data.local_y = data.vrpn_y = data.y = -0.50;
        data.local_z = data.vrpn_z = data.z = 0.85;
        data.local_vz = data.vz = 0.0;
        // Advance past ASCENDING_TIMEOUT (30.0 s) while refreshing sensor liveness.
        for (int i = 0; i < 310; ++i) {
            data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
            test::receiveGroundBackendInputs(data, now + 0.10);
            controller->update(now += 0.10);
            if (controller->flightState() != FlightState::TakeoffAscending) break;
        }
        EXPECT_EQ(controller->flightState(), FlightState::Landing);
        EXPECT_NE(controller->getSetpoint().z, 1.50);
        EXPECT_LT(controller->getSetpoint().vz, 0.0);
        EXPECT_FALSE(controller->consumeHandoffHoverPosition().has_value());
    }
}
TEST(NmpcGeneration, InvalidatedAndUnissuedResultsCannotPoisonNextScope) {
    NmpcResultBuffer buffer;
    const auto first = buffer.beginGeneration(); const auto id1 = buffer.reserveRequestSequence();
    NmpcSolveResult result; result.control_generation = first; result.sequence = id1; result.success = true;
    ASSERT_TRUE(buffer.store(result));
    buffer.invalidateGeneration(first);
    const auto second = buffer.beginGeneration(); const auto id2 = buffer.reserveRequestSequence();
    ASSERT_GT(id2, id1); EXPECT_FALSE(buffer.store(result));
    NmpcSolveResult output; EXPECT_FALSE(buffer.consumeNewerThan(0, output));
    result.control_generation = second; result.sequence = id2 + 100;
    EXPECT_FALSE(buffer.store(result));
    result.sequence = id2; EXPECT_TRUE(buffer.store(result));
    ASSERT_TRUE(buffer.consumeNewerThan(id1, output)); EXPECT_EQ(output.sequence, id2);
}
TEST(NmpcExecution, ConfigSnapshotBusyLateCompletionStopAndRestart) {
    SensorData data; DroneController controller(data); ControllerConfig config; controller.setConfig(config);
    reference::AnalyticReference ref; ref.start_time = ref.header.stamp = Time(100.0);
    ref.duration = 60.0; ref.analytic_type = reference::AnalyticReference::ANALYTIC_HOLD;
    ref.origin.position.z = 1.0; ref.origin.orientation.w = 1.0;
    ASSERT_TRUE(controller.activeTrajectoryCache().updateAnalytic(ref, Time(100.0)));
    std::mutex mutex; std::condition_variable condition; bool entered = false, release = false;
    std::atomic<unsigned> completions{0}; std::atomic<double> captured{0.0};
    NmpcExecution execution(controller, [] { return Time(100.01); },
        [&] { ++completions; },
        [&](const NmpcExecution::Request& request) {
            captured.store(request.config.nmpc.gravity);
            { std::unique_lock<std::mutex> lock(mutex); entered = true; condition.notify_all();
              condition.wait(lock, [&] { return release; }); }
            NmpcSolveResult result; result.success = true; result.target.thrust = 0.61; return result;
        });
    execution.start();
    auto make_request = [&] {
        auto& buffer = controller.nmpcResultBuffer();
        return FlightNmpcRequest{100.01, buffer.reserveRequestSequence(), buffer.activeGeneration()};
    };
    controller.nmpcResultBuffer().beginGeneration();
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
        auto event = make_request(); event.timestamp = invalid;
        EXPECT_NO_THROW(EXPECT_TRUE(execution.handle(event)));
    }
    EXPECT_EQ(completions.load(), 0U);
    NmpcSolveResult no_result;
    EXPECT_FALSE(controller.nmpcResultBuffer().consumeNewerThan(0, no_result));
    ASSERT_TRUE(execution.handle(make_request()));
    { std::unique_lock<std::mutex> lock(mutex); ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&] { return entered; })); }
    config.nmpc.gravity = 12.0; controller.setConfig(config);
    ASSERT_TRUE(execution.handle(make_request())); // deterministic busy rejection
    NmpcSolveResult busy; ASSERT_TRUE(controller.nmpcResultBuffer().consumeNewerThan(0, busy));
    EXPECT_EQ(busy.solver_status, nmpc_solver_status::kDispatcherBusy);
    auto stopped = std::async(std::launch::async, [&] { execution.stop(); });
    // Wait on the actual generation invalidation, not a timing sleep.
    const auto invalidation_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (controller.nmpcResultBuffer().activeGeneration() != 0 && std::chrono::steady_clock::now() < invalidation_deadline) std::this_thread::yield();
    EXPECT_EQ(controller.nmpcResultBuffer().activeGeneration(), 0U);
    { std::lock_guard<std::mutex> lock(mutex); release = true; } condition.notify_all();
    ASSERT_EQ(stopped.wait_for(std::chrono::seconds(2)), std::future_status::ready); stopped.get();
    EXPECT_DOUBLE_EQ(captured.load(), 9.8066); // accepted config, not mutable 12.0
    EXPECT_EQ(completions.load(), 1U); // busy failure only, late success invalidated
    EXPECT_FALSE(controller.nmpcResultBuffer().consumeNewerThan(0, busy));
    execution.start(); controller.nmpcResultBuffer().beginGeneration();
    ASSERT_TRUE(execution.handle(make_request()));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (completions.load() < 2 && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    EXPECT_EQ(completions.load(), 2U);
    ASSERT_TRUE(controller.nmpcResultBuffer().consumeNewerThan(0, busy)); EXPECT_TRUE(busy.success);
    EXPECT_EQ(busy.stamp, Time(100.01)); // original accepted request time, not completion time
    EXPECT_DOUBLE_EQ(captured.load(), 12.0);
    execution.stop();
}

// The owner may request the next solve as soon as it is notified: the worker must already be idle.
TEST(NmpcExecution, WorkerIsIdleWhenItsResultIsNotified) {
    SensorData data; DroneController controller(data); ControllerConfig config; controller.setConfig(config);
    reference::AnalyticReference ref; ref.start_time = ref.header.stamp = Time(100.0);
    ref.duration = 60.0; ref.analytic_type = reference::AnalyticReference::ANALYTIC_HOLD;
    ref.origin.position.z = 1.0; ref.origin.orientation.w = 1.0;
    ASSERT_TRUE(controller.activeTrajectoryCache().updateAnalytic(ref, Time(100.0)));
    std::atomic<unsigned> computes{0}, announcements{0};
    NmpcExecution* owner = nullptr;
    auto make_request = [&] {
        auto& buffer = controller.nmpcResultBuffer();
        return FlightNmpcRequest{100.01, buffer.reserveRequestSequence(), buffer.activeGeneration()};
    };
    NmpcExecution execution(controller, [] { return Time(100.01); },
        [&] {
            if (++announcements == 1) owner->handle(make_request());  // the owner runs again at once
        },
        [&](const NmpcExecution::Request&) {
            ++computes; NmpcSolveResult result; result.success = true; return result;
        });
    owner = &execution;
    execution.start(); controller.nmpcResultBuffer().beginGeneration();
    ASSERT_TRUE(execution.handle(make_request()));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (computes.load() < 2 && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    EXPECT_EQ(computes.load(), 2U); // accepted and solved, not rejected as busy
    execution.stop();
}

TEST(NmpcExecution, BusyNotificationCanReenterWorkerOwner) {
    SensorData data;
    DroneController controller(data);
    controller.setConfig(ControllerConfig{});
    reference::AnalyticReference ref;
    ref.start_time = ref.header.stamp = Time(100.0);
    ref.duration = 60.0;
    ref.analytic_type = reference::AnalyticReference::ANALYTIC_HOLD;
    ref.origin.position.z = 1.0;
    ref.origin.orientation.w = 1.0;
    ASSERT_TRUE(controller.activeTrajectoryCache().updateAnalytic(ref, Time(100.0)));
    std::mutex mutex;
    std::condition_variable condition;
    bool entered = false;
    bool release = false;
    std::atomic<unsigned> notifications{0};
    NmpcExecution* owner = nullptr;
    NmpcExecution execution(controller, [] { return Time(100.01); },
        [&] {
            owner->start();  // valid re-entry; an already running worker is left untouched
            ++notifications;
        },
        [&](const NmpcExecution::Request&) {
            std::unique_lock<std::mutex> lock(mutex);
            entered = true;
            condition.notify_all();
            condition.wait(lock, [&] { return release; });
            NmpcSolveResult result;
            result.success = true;
            return result;
        });
    owner = &execution;
    execution.start();
    controller.nmpcResultBuffer().beginGeneration();
    auto request = [&] {
        auto& buffer = controller.nmpcResultBuffer();
        return FlightNmpcRequest{100.01, buffer.reserveRequestSequence(), buffer.activeGeneration()};
    };
    ASSERT_TRUE(execution.handle(request()));
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&] { return entered; }));
    }
    ASSERT_TRUE(execution.handle(request()));  // busy rejection notifies synchronously
    EXPECT_EQ(notifications.load(), 1U);
    NmpcSolveResult result;
    ASSERT_TRUE(controller.nmpcResultBuffer().consumeNewerThan(0, result));
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.solver_status, nmpc_solver_status::kDispatcherBusy);
    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    condition.notify_all();
    execution.stop();
}

TEST(NmpcExecution, StopInvalidatesWhileBusyRejectionIsPreparing) {
    SensorData data;
    DroneController controller(data);
    controller.setConfig(ControllerConfig{});
    reference::AnalyticReference ref;
    ref.start_time = ref.header.stamp = Time(100.0);
    ref.duration = 60.0;
    ref.analytic_type = reference::AnalyticReference::ANALYTIC_HOLD;
    ref.origin.position.z = 1.0;
    ref.origin.orientation.w = 1.0;
    ASSERT_TRUE(controller.activeTrajectoryCache().updateAnalytic(ref, Time(100.0)));
    std::mutex mutex;
    std::condition_variable condition;
    bool solving = false, release_solve = false, rejecting = false, release_rejection = false;
    std::atomic<unsigned> notifications{0};
    NmpcExecution execution(controller,
        [&] {
            std::unique_lock<std::mutex> lock(mutex);
            rejecting = true;
            condition.notify_all();
            condition.wait(lock, [&] { return release_rejection; });
            return Time(100.01);
        },
        [&] { ++notifications; },
        [&](const NmpcExecution::Request&) {
            std::unique_lock<std::mutex> lock(mutex);
            solving = true;
            condition.notify_all();
            condition.wait(lock, [&] { return release_solve; });
            NmpcSolveResult result;
            result.success = true;
            return result;
        });
    execution.start();
    controller.nmpcResultBuffer().beginGeneration();
    auto request = [&] {
        auto& buffer = controller.nmpcResultBuffer();
        return FlightNmpcRequest{100.01, buffer.reserveRequestSequence(), buffer.activeGeneration()};
    };
    ASSERT_TRUE(execution.handle(request()));
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&] { return solving; }));
    }
    auto rejected = std::async(std::launch::async, [&] { return execution.handle(request()); });
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&] { return rejecting; }));
    }
    auto stopped = std::async(std::launch::async, [&] { execution.stop(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (controller.nmpcResultBuffer().activeGeneration() != 0 &&
           std::chrono::steady_clock::now() < deadline)
        std::this_thread::yield();
    EXPECT_EQ(controller.nmpcResultBuffer().activeGeneration(), 0U);
    {
        std::lock_guard<std::mutex> lock(mutex);
        release_rejection = true;
        release_solve = true;
    }
    condition.notify_all();
    ASSERT_EQ(rejected.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    EXPECT_TRUE(rejected.get());
    ASSERT_EQ(stopped.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    stopped.get();
    EXPECT_EQ(notifications.load(), 0U);
    NmpcSolveResult result;
    EXPECT_FALSE(controller.nmpcResultBuffer().consumeNewerThan(0, result));
}

TEST(NmpcResultFreshness, FutureDuplicateMalformedAndDisabledTimeoutPolicy) {
    NmpcResultBuffer buffer; const auto generation = buffer.beginGeneration();
    NmpcSolveResult result; result.control_generation = generation;
    result.sequence = buffer.reserveRequestSequence(); result.success = true;
    result.stamp = Time(0.0);
    ASSERT_TRUE(buffer.store(result));
    EXPECT_TRUE(buffer.hasFreshSuccess(Time(0.0), 0.1));
    EXPECT_TRUE(buffer.hasFreshSuccess(Time(1.0), 0.0));
    EXPECT_TRUE(buffer.hasFreshSuccess(Time(1.0), -1.0));
    result.sequence = buffer.reserveRequestSequence(); result.stamp = Time(100.0);
    ASSERT_TRUE(buffer.store(result));
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(99.0), 0.1));
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(99.0), 0.0));
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(99.0), -1.0));
    EXPECT_TRUE(buffer.hasFreshSuccess(Time(100.1), 0.1));
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(100, 100000001), 0.1));
    result.stamp = Time(100.1); result.target.thrust = 0.91;
    EXPECT_FALSE(buffer.store(result)); // same request cannot rewrite stamp or target
    NmpcSolveResult stored; ASSERT_TRUE(buffer.consumeNewerThan(0, stored));
    EXPECT_EQ(stored.stamp, Time(100.0)); EXPECT_NE(stored.target.thrust, 0.91);
    EXPECT_FALSE(buffer.hasFreshSuccess(Time(100.2), 0.1)); // duplicate did not refresh success
    result.sequence = buffer.reserveRequestSequence(); result.stamp.nsec = 1000000000U;
    EXPECT_FALSE(buffer.store(result));
}
