// The px4_multirotor_controller module, loaded as a shared library and driven through the module
// ABI by an in-test host and a scripted vehicle (vehicle_sim.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <module_support/json_config.hpp>
#include <xgc2/sdk/test_host.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "module_config.h"
#include "multirotor_reference_trajectory/payloads.h"
#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/payloads.h"
#include "vehicle_sim.h"

namespace {

using module_support::JsonConfig;
using xgc2::sdk::test::ModuleLibrary;
using xgc2::sdk::test::TestHost;
using vehicle_sim::kMs;
using vehicle_sim::Vehicle;
namespace pmc = px4_multirotor_controller;
namespace conv = px4_multirotor_controller::module;

// A configuration object: the mandatory world boundary (none) plus `extra` members.
std::string config(const std::string& extra = "") {
    return "{\"world_boundary_json\": \"null\"" + (extra.empty() ? "" : ", " + extra) + "}";
}

// The takeoff gate that disarms and waits for ALTCTL is the ROS parameter skip_takeoff_init_disarm;
// the scripted vehicle takes off from OFFBOARD directly.
const char* kFlightConfig = "\"skip_takeoff_init_disarm\": true, \"takeoff_altitude\": 1.5";

class ControllerModuleTest : public ::testing::Test {
   protected:
    void SetUp() override {
        library_ = std::make_unique<ModuleLibrary>(CONTROLLER_MODULE_PATH);
    }

    void TearDown() override {
        if (host_) {
            if (host_->instance() != nullptr) {
                EXPECT_EQ(host_->stop(), XGC2_OK);
                host_->destroy();
            }
            EXPECT_EQ(host_->workerThreadsUsed(), 1U);
        }
        if (!HasFailure() || !host_)
            return;
        for (const auto& entry : host_->logs()) {
            if (entry.first >= 2) {
                std::fprintf(stderr, "module log [%d] %s\n", entry.first, entry.second.c_str());
            }
        }
    }

    void open(const std::string& json) {
        host_ = std::make_unique<TestHost>(library_->desc(), xgc2::sdk::test::Threading::kHomeWorker);
        host_->setNow(vehicle_sim::kStart);
        ASSERT_EQ(host_->create(json), XGC2_OK);
        ASSERT_EQ(host_->start(), XGC2_OK);
        vehicle_ = std::make_unique<Vehicle>(*host_);
    }

    // Runs the scripted vehicle until the controller reports `state`.
    bool reach(const std::string& state, double limit) {
        return vehicle_->runUntil([&] { return vehicle_->state() == state; }, limit);
    }

    void publishLocalPair(double x = 0.0) {
        xgc2_px4_local_pv_v1 pair{};
        const auto stamp = vehicle_->now();
        pair.stamp_sec = static_cast<uint32_t>(stamp / 1000000000LL);
        pair.stamp_nsec = static_cast<uint32_t>(stamp % 1000000000LL);
        pair.position[0] = x;
        pair.position[2] = 1.5;
        ASSERT_TRUE(host_->push("local_pv", pair, stamp));
    }

    void publishReference(xgc2_px4_position_target_v1 reference) {
        const auto stamp = vehicle_->now();
        reference.stamp_sec = static_cast<uint32_t>(stamp / 1000000000LL);
        reference.stamp_nsec = static_cast<uint32_t>(stamp % 1000000000LL);
        ASSERT_TRUE(host_->push("alg_setpoint", reference, stamp));
    }

    std::unique_ptr<ModuleLibrary> library_;
    std::unique_ptr<TestHost> host_;
    std::unique_ptr<Vehicle> vehicle_;
};

TEST_F(ControllerModuleTest, DescriptorDeclaresTheAbiAndTheTypedPorts) {
    const xgc2_module_desc* desc = library_->desc();
    ASSERT_NE(desc, nullptr);
    EXPECT_EQ(desc->abi_major, XGC2_MODULE_ABI_MAJOR);
    EXPECT_EQ(desc->abi_minor, XGC2_MODULE_ABI_MINOR);
    EXPECT_STREQ(desc->name, "px4_multirotor_controller");
    EXPECT_GT(std::strlen(desc->version), 0U);

    struct Expected {
        const char* name;
        uint32_t direction;
        uint32_t kind;
        const char* schema;
        uint32_t size;
        uint32_t align;
        uint32_t depth;  // events only
        uint32_t flags;
    };
    const auto in = XGC2_PORT_IN, out = XGC2_PORT_OUT;
    const auto state = XGC2_PORT_STATE, event = XGC2_PORT_EVENT;
#define PORT(name, dir, kind, schema, type, depth, flags) \
    { name, dir, kind, schema, sizeof(type), alignof(type), depth, flags }
    const Expected expected[] = {
        PORT("state_estimate", in, event, "xgc2.px4.state_estimate.v1", xgc2_px4_state_estimate_v1,
             8, 0),
        PORT("local_pose", in, event, "xgc2.px4.pose.v1", xgc2_px4_pose_v1, 8, XGC2_PORT_REQUIRED),
        PORT("local_velocity", in, event, "xgc2.px4.velocity.v1", xgc2_px4_velocity_v1, 8,
             XGC2_PORT_REQUIRED),
        PORT("imu", in, event, "xgc2.px4.imu.v1", xgc2_px4_imu_v1, 16, XGC2_PORT_REQUIRED),
        PORT("fcu_state", in, event, "xgc2.px4.fcu_state.v1", xgc2_px4_fcu_state_v1, 8,
             XGC2_PORT_REQUIRED),
        PORT("battery", in, event, "xgc2.px4.battery.v1", xgc2_px4_battery_v1, 4, 0),
        PORT("vrpn_pose", in, event, "xgc2.px4.pose.v1", xgc2_px4_pose_v1, 8, XGC2_PORT_REQUIRED),
        PORT("command", in, event, "xgc2.px4.command.v1", xgc2_px4_command_v1, 8, 0),
        PORT("alg_setpoint", in, event, "xgc2.px4.position_target.v1", xgc2_px4_position_target_v1,
             8, 0),
        PORT("hover_thrust", in, event, "xgc2.px4.hover_thrust.v1", xgc2_px4_hover_thrust_v1, 8, 0),
        PORT("ref_active_analytic", in, state, "xgc2.px4.reference_analytic.v1",
             xgc2_px4_reference_analytic_v1, 0, 0),
        PORT("ref_active_sampled", in, state, "xgc2.px4.reference_sampled.v1",
             xgc2_px4_reference_sampled_v1, 0, 0),
        PORT("local_pv", in, event, "xgc2.px4.local_pv.v1", xgc2_px4_local_pv_v1, 8, 0),
        PORT("setpoint", out, state, "xgc2.px4.position_target.v1", xgc2_px4_position_target_v1, 0,
             0),
        PORT("attitude_rate", out, state, "xgc2.px4.attitude_rate_target.v1",
             xgc2_px4_attitude_rate_target_v1, 0, 0),
        PORT("fcu_request", out, event, "xgc2.px4.fcu_request.v1", xgc2_px4_fcu_request_v1, 8, 0),
        PORT("status", out, state, "xgc2.px4.controller_status.v1", xgc2_px4_controller_status_v1,
             0, 0),
        PORT("ref_request", out, event, "xgc2.px4.reference_analytic.v1",
             xgc2_px4_reference_analytic_v1, 4, 0),
    };
#undef PORT
    ASSERT_EQ(desc->port_count, sizeof expected / sizeof expected[0]);
    ASSERT_LE(desc->port_count, XGC2_MODULE_MAX_PORTS);
    bool outputs_started = false;
    for (uint32_t i = 0; i < desc->port_count; ++i) {
        const xgc2_port_desc& p = desc->ports[i];
        EXPECT_STREQ(p.name, expected[i].name);
        EXPECT_EQ(p.direction, expected[i].direction) << p.name;
        EXPECT_EQ(p.kind, expected[i].kind) << p.name;
        EXPECT_STREQ(p.schema_id, expected[i].schema) << p.name;
        EXPECT_EQ(p.size, expected[i].size) << p.name;
        EXPECT_EQ(p.align, expected[i].align) << p.name;
        EXPECT_EQ(p.queue_depth, expected[i].depth) << p.name;
        EXPECT_EQ(p.flags, expected[i].flags) << p.name;
        // The module numbers changed_inputs by the port index: every input precedes every output.
        outputs_started = outputs_started || p.direction == XGC2_PORT_OUT;
        EXPECT_FALSE(outputs_started && p.direction == XGC2_PORT_IN) << p.name;
    }
}

TEST(ControllerModuleConfig, KeysAreReadLikeTheRosParameters) {
    const std::string text = config(
        "\"takeoff_altitude\": 1.75, \"skip_takeoff_init_disarm\": true, "
        "\"tracking_backend\": \"dfbc\", \"local_type_mask\": 3135, \"max_velocity_xy\": 7.5, "
        "\"smc\": {\"k1\": 0.7, \"k2\": 0.8, \"boundary_layer\": 0.02}, "
        "\"dfbc\": {\"position_natural_frequency\": [1.0, 1.5, 2.0], \"tilt_gain\": 7.0, "
        "\"use_body_rate_feedforward\": false}, "
        "\"nmpc\": {\"control_period\": 0.02, \"reference_analytic_type\": 3, "
        "\"reference_radius\": 2.5}, \"hover_thrust\": {\"enabled\": true}");
    const xgc2_config raw{text.c_str(), text.size()};
    JsonConfig json(&raw);
    const pmc::ControllerConfig c = conv::readConfig(json, [](bool, const std::string&) {});
    EXPECT_DOUBLE_EQ(c.takeoff_altitude, 1.75);
    EXPECT_TRUE(c.skip_takeoff_init_disarm);
    EXPECT_EQ(c.tracking_backend, pmc::TrackingBackend::DFBC);
    EXPECT_EQ(c.local_type_mask, 3135U);
    EXPECT_DOUBLE_EQ(c.safety.max_velocity_xy, 7.5);
    EXPECT_DOUBLE_EQ(c.smc.k1, 0.7);
    EXPECT_DOUBLE_EQ(c.smc.k2, 0.8);
    EXPECT_DOUBLE_EQ(c.smc.boundary_layer, 0.02);
    EXPECT_DOUBLE_EQ(c.dfbc.position_natural_frequency.y(), 1.5);
    EXPECT_DOUBLE_EQ(c.dfbc.tilt_gain, 7.0);
    EXPECT_FALSE(c.dfbc.use_body_rate_feedforward);
    EXPECT_DOUBLE_EQ(c.nmpc.control_period, 0.02);
    EXPECT_EQ(c.nmpc.reference_analytic_type, 3);
    EXPECT_DOUBLE_EQ(c.nmpc.reference_radius, 2.5);
    EXPECT_FALSE(c.safety.world_boundary.has_value());
}

TEST(ControllerModuleConfig, NativeV1PhysicalRequiresNumericalImuAndSimulationRemainsAvailable) {
    const auto read = [](const std::string& source) {
        const std::string text = config("\"pose_source\": \"" + source +
            "\", \"feedback_source\": \"rigid_estimate\", \"hover_thrust\": {\"source\": \"external\"}");
        const xgc2_config raw{text.c_str(), text.size()};
        JsonConfig json(&raw);
        return conv::readConfig(json, [](bool, const std::string&) {});
    };
    EXPECT_THROW(read("physical"), std::invalid_argument);
    EXPECT_EQ(read("simulation").pose_source, "simulation");
}

TEST(ControllerModuleConfig, OptionalPerAxisSmcVectorsAreAcceptedAndValidated) {
    const std::string text = config(
        "\"tracking_backend\": \"smc\", "
        "\"smc\": {\"k1\": 0.9, \"k2\": 0.36, \"boundary_layer\": 0.18, "
        "\"k1_vec\": [0.9, 0.9, 1.25], \"k2_vec\": [0.36, 0.36, 0.36], "
        "\"boundary_layer_vec\": [0.18, 0.18, 0.25]}");
    const xgc2_config raw{text.c_str(), text.size()};
    JsonConfig json(&raw);
    const pmc::ControllerConfig c = conv::readConfig(json, [](bool, const std::string&) {});
    ASSERT_TRUE(c.smc.k1_vec.has_value());
    ASSERT_TRUE(c.smc.k2_vec.has_value());
    ASSERT_TRUE(c.smc.boundary_layer_vec.has_value());
    EXPECT_DOUBLE_EQ(c.smc.k1Axis(2), 1.25);
    EXPECT_DOUBLE_EQ(c.smc.k2Axis(2), 0.36);
    EXPECT_DOUBLE_EQ(c.smc.boundaryLayerAxis(2), 0.25);
}

TEST(ControllerModuleConfig, AbsentKeysKeepTheValuesOfTheOwningProfile) {
    const std::string text = config();
    const xgc2_config raw{text.c_str(), text.size()};
    JsonConfig json(&raw);
    const pmc::ControllerConfig c = conv::readConfig(json, [](bool, const std::string&) {});
    // config/uav_nmpc.yaml, not the C++ defaults of ControllerConfig (1.5 m, 3.0 m/s, ...).
    EXPECT_DOUBLE_EQ(c.takeoff_altitude, 2.3);
    EXPECT_EQ(c.tracking_backend, pmc::TrackingBackend::PX4_LOCAL);
    EXPECT_EQ(c.local_type_mask, 3072U);
    EXPECT_DOUBLE_EQ(c.safety.position_jump_threshold, 1.5);
    EXPECT_TRUE(c.dfbc.acceleration_correction_enabled);
    EXPECT_TRUE(c.nmpc.hover_thrust_enabled);
}

TEST(ControllerModuleConfig, WorldBoundaryIsReadAsTheNodeReadsIt) {
    const std::string boundary =
        "{\\\"schemaVersion\\\":1,\\\"frameId\\\":\\\"world\\\",\\\"unit\\\":\\\"m\\\","
        "\\\"groundZ\\\":0.0,\\\"controlBounds\\\":{\\\"xMin\\\":-5,\\\"xMax\\\":5,\\\"yMin\\\":-4,"
        "\\\"yMax\\\":4,\\\"zMin\\\":0,\\\"zMax\\\":6}}";
    const std::string text = "{\"world_boundary_json\": \"" + boundary + "\"}";
    const xgc2_config raw{text.c_str(), text.size()};
    JsonConfig json(&raw);
    const pmc::ControllerConfig c = conv::readConfig(json, [](bool, const std::string&) {});
    ASSERT_TRUE(c.safety.world_boundary.has_value());
    ASSERT_TRUE(c.safety.world_boundary->control_bounds.has_value());
    EXPECT_TRUE(c.safety.world_boundary->control_bounds->outside(6.0, 0.0, 1.0));
    EXPECT_FALSE(c.safety.world_boundary->control_bounds->outside(1.0, 1.0, 1.0));
}

TEST_F(ControllerModuleTest, RefusesAnInvalidConfiguration) {
    struct Bad {
        std::string json;
        std::string message;
    };
    const Bad bad[] = {
        {"{}", "world_boundary_json must explicitly contain"},  // the geofence is never defaulted
        {"[]", "not a JSON object"},
        {config("\"pose_source\": \"physical\", \"feedback_source\": \"rigid_estimate\", "
                "\"hover_thrust\": {\"source\": \"external\"}"),
         "physical pose_source requires a numerical IMU input"},
        {config("\"feedback_source\": \"mavros_local\""),
         "module imu.v1 cannot supply mavros_local feedback"},
        {config("\"hover_thrust\": {\"source\": \"internal\"}"),
         "module imu.v1 cannot supply internal hover thrust inputs"},
        {"{", "not a JSON object"},
        {config("\"takeoff_altitude\": \"high\""), "'takeoff_altitude' must be a number"},
        {config("\"local_type_mask\": 3.5"), "'local_type_mask' must be an integer"},
        {config("\"skip_takeoff_init_disarm\": 1"), "'skip_takeoff_init_disarm' must be a boolean"},
        {config("\"dfbc\": {\"position_natural_frequency\": [1.0, \"x\"]}"),
         "must be an array of numbers"},
        {config("\"takeof_altitude\": 2.0"), "unknown configuration key 'takeof_altitude'"},
        {config("\"nmpc\": {\"control_perod\": 0.01}"),
         "unknown configuration key 'nmpc/control_perod'"},
        {config("\"smc\": {\"k1_vec\": [0.9, 0.9]}"),
         "'smc/k1_vec' must have 3 positive numbers"},
        {config("\"smc\": {\"boundary_layer_vec\": [0.18, 0.0, 0.25]}"),
         "'smc/boundary_layer_vec' must contain 3 positive finite numbers"},
        {"{\"world_boundary_json\": \"{}\"}", "world_boundary_json"},
    };
    for (const Bad& b : bad) {
        TestHost host(library_->desc(), xgc2::sdk::test::Threading::kHomeWorker);
        EXPECT_EQ(host.create(b.json), XGC2_ERR_INVALID) << b.json;
        EXPECT_EQ(host.instance(), nullptr) << b.json;
        EXPECT_TRUE(host.logged(3, b.message)) << b.json;
    }
}

TEST_F(ControllerModuleTest, StartDisablesThePumpAndRequestsTheInitialTurn) {
    open(config());
    EXPECT_EQ(host_->periodNs(), 0);
    EXPECT_GE(host_->wakeCount(), 1U);
    EXPECT_EQ(host_->lastReportDetail(), "SelfCheck");
    EXPECT_EQ(host_->reports().front().first, 0);
}

TEST_F(ControllerModuleTest, NativeImuEventTriggersExistingSaturationWithoutEmptyTicks) {
    open(config(std::string(kFlightConfig) + ", \"tracking_backend\": \"px4_local\", "
                "\"acc_saturation_xy\": 1.0, \"safety\": {\"emergency_acc_xy\": 1.0}"));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();
    xgc2_px4_position_target_v1 reference{};
    reference.coordinate_frame = 1;
    reference.type_mask = pmc::kDefaultPvaLocalTypeMask;
    reference.position[2] = vehicle_->altitude();
    ASSERT_TRUE(host_->push("alg_setpoint", reference, vehicle_->now()));
    vehicle_->run(0.001);
    std::strcpy(command.text, "custom1");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Custom1", 3.0)) << vehicle_->state();

    reference.acceleration[0] = 2.0;
    ASSERT_TRUE(host_->push("alg_setpoint", reference, vehicle_->now()));
    ASSERT_TRUE(vehicle_->runUntil(
        [&] { return vehicle_->last_setpoint.acceleration[0] == 2.0; }, 0.2));
    ASSERT_EQ(host_->lastReportDetail(), "Custom1");
    ASSERT_EQ(host_->step(XGC2_STEP_WAKE), XGC2_OK);
    EXPECT_EQ(host_->lastReportDetail(), "Custom1");  // no fresh IMU

    xgc2_px4_imu_v1 imu{};
    ASSERT_TRUE(host_->push("imu", imu, host_->now()));
    ASSERT_TRUE(host_->push("imu", imu, host_->now()));
    ASSERT_EQ(host_->step(XGC2_STEP_INPUT), XGC2_OK);
    EXPECT_EQ(host_->lastReportDetail(), "Landing");
}

TEST_F(ControllerModuleTest, BecomesReadyWithTheSensorsAndLeavesReadyWithoutThem) {
    open(config());
    ASSERT_TRUE(reach("Ready", 3.0));
    // Ground admission stays valid across brief CPU/transport jitter up to
    // pose_stale_timeout_s (2.0 s), then expires cleanly back to SelfCheck.
    vehicle_->setSensorsOff(true);
    EXPECT_FALSE(vehicle_->runUntil([&] { return vehicle_->state() != "Ready"; }, 0.25));
    EXPECT_TRUE(vehicle_->runUntil([&] { return vehicle_->state() != "Ready"; }, 2.0));
    EXPECT_FALSE(vehicle_->failed);
}

TEST_F(ControllerModuleTest, InputTurnProcessesTheCommandWithoutAnExtraTimer) {
    open(config(kFlightConfig));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_EQ(host_->step(XGC2_STEP_INPUT), XGC2_OK);
    EXPECT_EQ(host_->lastReportDetail(), "TakeoffInit");
    host_->clearOutputs();
    const auto deadline = host_->pendingDeadline();
    ASSERT_EQ(host_->step(XGC2_STEP_INPUT), XGC2_OK);  // No new input.
    EXPECT_EQ(host_->pendingDeadline(), deadline);
    EXPECT_TRUE(host_->outputs("setpoint").empty());
}

TEST_F(ControllerModuleTest, LifecycleAndStepsUseTheSameHomeWorker) {
    // The controller's state machine accepts updates from one thread only, as guaranteed by sticky
    // per-instance affinity throughout the lifecycle, including stop/start.
    open(config(kFlightConfig));
    EXPECT_NE(host_->homeWorkerThread(), std::this_thread::get_id());
    ASSERT_EQ(host_->configure(config(kFlightConfig)), XGC2_OK);
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << "state " << vehicle_->state();
    ASSERT_EQ(host_->stop(), XGC2_OK);
    ASSERT_EQ(host_->start(), XGC2_OK);
    ASSERT_TRUE(reach("Ready", 3.0));
    ASSERT_EQ(host_->stop(), XGC2_OK);
    host_->destroy();
    EXPECT_EQ(host_->workerThreadsUsed(), 1U);
}

TEST_F(ControllerModuleTest, TakeoffRequestsOffboardAndArmingAndStreamsSetpoints) {
    open(config(kFlightConfig));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << "state " << vehicle_->state();

    const std::vector<std::string> expected_states = {
        "SelfCheck",        "Ready", "TakeoffInit", "TakeoffOffboardRequest", "TakeoffArmRequest",
        "TakeoffAscending", "Hover"};
    EXPECT_EQ(vehicle_->states, expected_states);
    ASSERT_GE(vehicle_->requests.size(), 2U);
    bool offboard = false, arm = false;
    for (const auto& r : vehicle_->requests) {
        if (r.kind == XGC2_PX4_FCU_REQUEST_MODE && std::strcmp(r.mode, "OFFBOARD") == 0)
            offboard = true;
        if (r.kind == XGC2_PX4_FCU_REQUEST_ARM && r.arm == 1)
            arm = true;
    }
    EXPECT_TRUE(offboard);
    EXPECT_TRUE(arm);
    EXPECT_GT(vehicle_->setpoints, 100U);
    EXPECT_NEAR(vehicle_->last_setpoint.position[2], 1.5, 1e-9);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kHoverPositionVelocityTypeMask);  // Hover
    EXPECT_NEAR(vehicle_->altitude(), 1.5, 0.1);
    EXPECT_FALSE(vehicle_->failed);
    // Every output is stamped with the step's time.
    EXPECT_GE(vehicle_->last_setpoint.stamp_sec, 100U);
}

TEST_F(ControllerModuleTest, PvaSmcUsesOnlyAnExplicitCompleteLocalPair) {
    open(config(std::string(kFlightConfig) +
                ", \"tracking_backend\": \"pva_smc\", "
                "\"smc\": {\"k1\": 0.4, \"k2\": 0.4, \"boundary_layer\": 0.15}"));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();
    xgc2_px4_position_target_v1 reference{};
    reference.coordinate_frame = 1;
    reference.type_mask = pmc::kDefaultPvaLocalTypeMask;
    reference.position[2] = 1.5;
    reference.acceleration[0] = 0.3;
    publishReference(reference);
    std::strcpy(command.text, "custom1");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    // Independent 50 Hz pose and velocity ports never authorize paired tracking:
    // Custom1 enters immediately but holds frozen hover until an explicit local pair arrives.
    vehicle_->run(0.15);
    EXPECT_EQ(vehicle_->state(), "Custom1");
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kHoverPositionVelocityTypeMask);
    EXPECT_DOUBLE_EQ(vehicle_->last_setpoint.acceleration[0], 0.0);

    publishReference(reference);
    publishLocalPair(0.25);
    ASSERT_TRUE(reach("Custom1", 0.05)) << vehicle_->state();
    const auto before = vehicle_->setpoints;
    vehicle_->run(0.03);
    ASSERT_GT(vehicle_->setpoints, before);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kDefaultPvaLocalTypeMask);
    EXPECT_EQ(vehicle_->last_setpoint.coordinate_frame, 1);
    EXPECT_DOUBLE_EQ(vehicle_->last_setpoint.position[2], 1.5);
    EXPECT_NEAR(vehicle_->last_setpoint.acceleration[0], -0.1, 1e-12);

    const auto prior = vehicle_->setpoints;
    ASSERT_TRUE(vehicle_->runUntil([&] { return vehicle_->setpoints > prior; }, 0.03));
    const auto immediately_before_switch = vehicle_->setpoints;
    reference.position[0] = 0.5;
    publishLocalPair(0.25);
    publishReference(reference);
    vehicle_->run(0.001);
    EXPECT_EQ(vehicle_->setpoints, immediately_before_switch + 1);
    EXPECT_NEAR(vehicle_->last_setpoint.position[0], 0.50000015, 1e-12);

    const auto before_periods = vehicle_->setpoints;
    vehicle_->run(0.095);
    EXPECT_GE(vehicle_->setpoints - before_periods, 9U);
    EXPECT_LE(vehicle_->setpoints - before_periods, 10U);
    // Within 3x planning_period (0.30 s) jitter grace: stays smoothly in PVA tracking without abrupt chop!
    vehicle_->run(0.02);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kDefaultPvaLocalTypeMask);
    // Past 3x planning_period grace (0.30 s) with no new reference: freezes cleanly to zeroed hover!
    for (int i = 0; i < 4; ++i) {
        publishLocalPair(0.25);
        vehicle_->run(0.055);
    }
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kHoverPositionVelocityTypeMask);
    EXPECT_DOUBLE_EQ(vehicle_->last_setpoint.acceleration[0], 0.0);
    EXPECT_FALSE(vehicle_->failed);
}

TEST_F(ControllerModuleTest, PvaSmcLiftsAtControlTimeEvenWithPx4LocalZohConfigured) {
    open(config(std::string(kFlightConfig) +
                ", \"tracking_backend\": \"pva_smc\", \"px4_local_lift\": \"zero_order_hold\", "
                "\"smc\": {\"k1\": 0.4, \"k2\": 0.4, \"boundary_layer\": 0.15}"));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();
    xgc2_px4_position_target_v1 reference{};
    reference.coordinate_frame = 1;
    reference.type_mask = pmc::kDefaultPvaLocalTypeMask;
    reference.position[2] = 1.5;
    publishReference(reference);
    publishLocalPair();
    std::strcpy(command.text, "custom1");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Custom1", 0.05)) << vehicle_->state();
    vehicle_->run(0.001);

    reference.position[0] = 0.4;
    reference.velocity[0] = 0.4;
    reference.acceleration[0] = 0.3;
    publishReference(reference);
    const auto before = vehicle_->setpoints;
    vehicle_->run(0.001);
    ASSERT_EQ(vehicle_->setpoints, before + 1);
    EXPECT_NEAR(vehicle_->last_setpoint.position[0], 0.40040015, 1e-12);
    EXPECT_NEAR(vehicle_->last_setpoint.velocity[0], 0.4003, 1e-12);
    EXPECT_NEAR(vehicle_->last_setpoint.acceleration[0], 0.7, 1e-12);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask, pmc::kDefaultPvaLocalTypeMask);
}

TEST_F(ControllerModuleTest, CommandsAreMappedAsTheRosNodeMapsThem) {
    open(config(kFlightConfig));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 unknown{};
    std::strcpy(unknown.text, "dance");
    ASSERT_TRUE(host_->push("command", unknown, vehicle_->now()));
    vehicle_->run(0.01);
    EXPECT_TRUE(host_->logged(2, "unknown command: dance"));
    EXPECT_EQ(vehicle_->state(), "Ready");
    xgc2_px4_command_v1 alias{};
    std::strcpy(alias.text, "TAKEOFF");
    ASSERT_TRUE(host_->push("command", alias, vehicle_->now()));
    EXPECT_TRUE(reach("TakeoffInit", 1.0));
}

TEST_F(ControllerModuleTest, ConfigureOnTheGroundTakesEffectAndIsRefusedInFlight) {
    open(config());
    ASSERT_TRUE(reach("Ready", 3.0));
    ASSERT_EQ(host_->configure(config(kFlightConfig)), XGC2_OK);
    // The new takeoff altitude is the setpoint of the next takeoff.
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("TakeoffInit", 1.0));
    vehicle_->run(0.1);
    EXPECT_NEAR(vehicle_->last_setpoint.position[2], 1.5, 1e-9);
    // Flying: refused, and nothing changes.
    EXPECT_EQ(host_->configure(config("\"takeoff_altitude\": 4.0")), XGC2_ERR_STATE);
    EXPECT_TRUE(host_->logged(2, "configuration refused"));
    // An invalid configuration is refused first, wherever the controller is.
    EXPECT_EQ(host_->configure("{}"), XGC2_ERR_INVALID);
}

TEST_F(ControllerModuleTest, StopTearsTheControllerDownAndStartBeginsFresh) {
    open(config(kFlightConfig));
    ASSERT_TRUE(reach("Ready", 3.0));
    ASSERT_EQ(host_->stop(), XGC2_OK);
    host_->setNow(host_->now() + kMs);
    EXPECT_EQ(host_->step(), XGC2_ERR_STATE);
    ASSERT_EQ(host_->start(), XGC2_OK);
    EXPECT_EQ(host_->lastReportDetail(), "SelfCheck");  // no history: sensors must be seen again
    EXPECT_EQ(host_->start(), XGC2_ERR_STATE);          // already started
    EXPECT_EQ(host_->stop(), XGC2_OK);
    EXPECT_EQ(host_->stop(), XGC2_OK);  // stopping twice is harmless
}

TEST_F(ControllerModuleTest, AFullFcuRequestQueueDegradesTheHealth) {
    open(config(kFlightConfig));
    ASSERT_TRUE(reach("Ready", 3.0));
    host_->limitOutput("fcu_request", 0);
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(vehicle_->runUntil([&] { return host_->refusedWrites("fcu_request") > 0; }, 10.0));
    vehicle_->run(0.01);
    EXPECT_EQ(host_->reports().back().first, 1);
    EXPECT_TRUE(host_->logged(3, "output fcu_request is not writable"));
}

// DFBC and NMPC take the fused estimate, the hover thrust estimate and a reference trajectory. The
// scripted vehicle hovers; the controller's reference activation request goes to the reference
// module and its active reference comes back, as the host's channels carry them.
class ControllerChainTest : public ControllerModuleTest {
   protected:
    void SetUp() override {
        ControllerModuleTest::SetUp();
        reference_library_ = std::make_unique<ModuleLibrary>(referenceModulePath());
    }

    void TearDown() override {
        ControllerModuleTest::TearDown();
        if (reference_) {
            EXPECT_EQ(reference_->stop(), XGC2_OK);
            reference_->destroy();
            EXPECT_EQ(reference_->workerThreadsUsed(), 1U);
        }
    }

    // The reference module is built by the other package of this repository: look for it in the
    // devel space (the merged one of catkin build, the single one of catkin_make).
    static std::string referenceModulePath() {
        std::string candidates = REFERENCE_MODULE_DIRECTORIES;
        size_t begin = 0;
        while (begin <= candidates.size()) {
            const size_t end = std::min(candidates.find(':', begin), candidates.size());
            const std::string path =
                candidates.substr(begin, end - begin) + "/libpx4_multirotor_reference_module.so";
            if (std::ifstream(path).good())
                return path;
            begin = end + 1;
        }
        throw std::runtime_error("libpx4_multirotor_reference_module.so is not built in " +
                                 candidates);
    }

    void openChain(const std::string& backend) {
        open(config(std::string(kFlightConfig) + ", \"tracking_backend\": \"" + backend + "\""));
        reference_ = std::make_unique<TestHost>(reference_library_->desc(), xgc2::sdk::test::Threading::kHomeWorker);
        reference_->setNow(vehicle_sim::kStart);
        ASSERT_EQ(reference_->create("{}"), XGC2_OK);
        ASSERT_EQ(reference_->start(), XGC2_OK);
        EXPECT_NE(host_->homeWorkerThread(), reference_->homeWorkerThread());
        vehicle_->attachReference(reference_.get());
    }

    // To Hover, then the operator's custom1 command.
    void takeOffAndTrack() {
        ASSERT_TRUE(reach("Ready", 3.0));
        xgc2_px4_command_v1 command{};
        std::strcpy(command.text, "takeoff");
        ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
        ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();
        std::strcpy(command.text, "custom1");
        ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
        ASSERT_TRUE(reach("Custom1", 1.0));
    }

    std::unique_ptr<ModuleLibrary> reference_library_;
    std::unique_ptr<TestHost> reference_;
};

TEST_F(ControllerChainTest, Custom1RequestsAReferenceAndDfbcTracksIt) {
    openChain("dfbc");
    takeOffAndTrack();
    // Custom1 asks the reference generator for a trajectory that starts at the estimate ...
    ASSERT_TRUE(vehicle_->runUntil([&] { return !vehicle_->reference_requests.empty(); }, 1.0));
    const auto& request = vehicle_->reference_requests.front();
    EXPECT_STREQ(request.header.frame_id, "map");
    EXPECT_EQ(request.request_id, 1U);
    EXPECT_NEAR(request.origin_position[2], vehicle_->lastEstimateAltitude(), 1e-9);
    // ... which the reference module accepts and publishes as the active reference, and the
    // controller then streams attitude-rate commands for it.
    ASSERT_TRUE(vehicle_->runUntil([&] { return vehicle_->attitude.size() > 20; }, 5.0));
    for (const auto& a : vehicle_->attitude) {
        EXPECT_TRUE(std::isfinite(a.thrust));
        EXPECT_GE(a.thrust, 0.0);
        EXPECT_LE(a.thrust, 1.0);
        EXPECT_TRUE(std::isfinite(a.body_rate[0]) && std::isfinite(a.body_rate[1]) &&
                    std::isfinite(a.body_rate[2]));
    }
    EXPECT_FALSE(vehicle_->failed);
}

TEST_F(ControllerChainTest, NmpcResultWakesTheHostAndIsConsumedWithoutWaitingForThePeriod) {
    openChain("nmpc");
    takeOffAndTrack();

    // Step until the solver worker reports a result: the module wakes the host from the worker's
    // thread, so the host can run the consuming step at once.
    bool woken = false;
    for (int i = 0; i < 3000 && !woken; ++i) {
        const uint64_t seen = host_->wakeCount();
        vehicle_->step();
        woken = host_->waitWake(seen, std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(woken) << "state " << vehicle_->state();
    EXPECT_NE(host_->lastWakeThread(), std::this_thread::get_id());
    EXPECT_NE(host_->lastWakeThread(), host_->homeWorkerThread());

    // The extra step runs at the same clock time (no period elapsed) and publishes the command.
    const size_t before = vehicle_->attitude.size();
    vehicle_->wakeStep();
    ASSERT_EQ(vehicle_->attitude.size(), before + 1);
    const auto& command = vehicle_->attitude.back();
    EXPECT_TRUE(std::isfinite(command.thrust));
    EXPECT_GE(command.thrust, 0.1);  // normalized_thrust_min of the profile
    EXPECT_LE(command.thrust, 0.9);  // normalized_thrust_max
    EXPECT_EQ(static_cast<int64_t>(command.stamp_sec) * 1000000000LL + command.stamp_nsec,
              vehicle_->now());
    EXPECT_FALSE(vehicle_->failed);

    // Stopping joins the worker: no wake after stop() returns.
    const uint64_t wakes = host_->wakeCount();
    ASSERT_EQ(host_->stop(), XGC2_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(host_->wakeCount(), wakes);
}

TEST_F(ControllerModuleTest, SingleInvalidVrpnPoseInHoverIsQuarantinedAndValidStreamRecovers) {
    open(config(std::string(kFlightConfig) + ", \"tracking_backend\": \"nmpc\""));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();

    const int64_t t_invalid = vehicle_->now();
    xgc2_px4_pose_v1 bad_pose{};
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    bad_pose.stamp_sec = static_cast<uint32_t>(t_invalid / 1000000000LL);
    bad_pose.stamp_nsec = static_cast<uint32_t>(t_invalid % 1000000000LL);
    for (double& p : bad_pose.position) p = qnan;
    for (double& q : bad_pose.orientation_xyzw) q = qnan;
    ASSERT_TRUE(host_->push("vrpn_pose", bad_pose, t_invalid));
    ASSERT_EQ(host_->step(XGC2_STEP_INPUT), XGC2_OK);
    EXPECT_EQ(vehicle_->state(), "Hover");
    vehicle_->run(0.45);  // Healthy frames arrive before the degradation deadline.
    EXPECT_EQ(vehicle_->state(), "Hover");
    EXPECT_FALSE(vehicle_->failed);
}

TEST_F(ControllerModuleTest, YawSmootherWorksThroughNativeModuleConfigAndTransitions) {
    // Reject invalid yaw_smoother config in native module JSON.
    {
        TestHost bad_host(library_->desc(), xgc2::sdk::test::Threading::kHomeWorker);
        const std::string bad_json =
            config(std::string(kFlightConfig) +
                   ", \"yaw_smoother\": {\"max_rate_rad_s\": -0.5}");
        EXPECT_EQ(bad_host.create(bad_json), XGC2_ERR_INVALID);
        EXPECT_EQ(bad_host.instance(), nullptr);
    }

    open(config(std::string(kFlightConfig) +
                ", \"tracking_backend\": \"pva_smc\", \"enable_yaw_control\": true, "
                "\"yaw_smoother\": {\"max_rate_rad_s\": 0.6, \"max_accel_rad_s2\": 1.0, "
                "\"hover_target_yaw_rad\": 0.5, \"publish_yaw_rate\": false}"));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("TakeoffInit", 2.0)) << vehicle_->state();
    // Takeoff strictly masks both yaw fields.
    EXPECT_EQ(vehicle_->last_setpoint.coordinate_frame, 1U);
    EXPECT_NE(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawBit, 0U);
    EXPECT_NE(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawRateBit, 0U);

    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();
    // Hover aligns smoothly toward hover_target_yaw_rad = 0.5 rad (angle-only).
    EXPECT_EQ(vehicle_->last_setpoint.coordinate_frame, 1U);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawBit, 0U);
    EXPECT_NE(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawRateBit, 0U);
    const double yaw_at_hover_enter = vehicle_->last_setpoint.yaw;
    vehicle_->run(0.5);
    EXPECT_GT(vehicle_->last_setpoint.yaw, yaw_at_hover_enter + 0.05);
    EXPECT_LE(vehicle_->last_setpoint.yaw, 0.5 + 1e-6);

    // Mid-turn Custom1 entry succeeds without a yaw-completion gate and preserves frame 1.
    xgc2_px4_position_target_v1 reference{};
    reference.position[2] = 1.5;
    reference.coordinate_frame = 1;
    reference.type_mask = pmc::kIgnoreYawRateBit;
    publishReference(reference);
    publishLocalPair();
    std::strcpy(command.text, "custom1");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Custom1", 3.0)) << vehicle_->state();
    EXPECT_EQ(vehicle_->last_setpoint.coordinate_frame, 1U);
    EXPECT_EQ(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawBit, 0U);

    // Landing strictly restores both yaw ignore bits.
    std::strcpy(command.text, "land");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Landing", 3.0)) << vehicle_->state();
    EXPECT_EQ(vehicle_->last_setpoint.coordinate_frame, 1U);
    EXPECT_NE(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawBit, 0U);
    EXPECT_NE(vehicle_->last_setpoint.type_mask & pmc::kIgnoreYawRateBit, 0U);
    EXPECT_DOUBLE_EQ(vehicle_->last_setpoint.yaw_rate, 0.0);
    EXPECT_FALSE(vehicle_->failed);
}

TEST_F(ControllerModuleTest, ShippedProfileRejectsIsolatedThreeMeterOpticalSpike) {
    open(config(std::string(kFlightConfig) + ", \"tracking_backend\": \"px4_local\""));
    ASSERT_TRUE(reach("Ready", 3.0));
    xgc2_px4_command_v1 command{};
    std::strcpy(command.text, "takeoff");
    ASSERT_TRUE(host_->push("command", command, vehicle_->now()));
    ASSERT_TRUE(reach("Hover", 20.0)) << vehicle_->state();

    // Inject an isolated 3.0 m optical spike at dt=20 ms through the native module using
    // shipped uav_nmpc.yaml (position_jump_threshold=1.5 m -> max_position(0.02)=1.62 m < 3.0 m).
    // The spike MUST be rejected at ingress (must NOT enter aligned-pose history or trip Landing).
    xgc2_px4_pose_v1 spike{};
    const auto t_spike = vehicle_->now() + 20000000LL;
    spike.stamp_sec = static_cast<uint32_t>(t_spike / 1000000000LL);
    spike.stamp_nsec = static_cast<uint32_t>(t_spike % 1000000000LL);
    spike.position[0] = 3.0;
    spike.position[2] = vehicle_->altitude();
    spike.orientation_xyzw[3] = 1.0;
    ASSERT_TRUE(host_->push("vrpn_pose", spike, t_spike));
    vehicle_->run(0.2);
    EXPECT_EQ(vehicle_->state(), "Hover");
    EXPECT_FALSE(vehicle_->failed);
}

}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
