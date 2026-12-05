// The real ROS input producer against the module: the same messages must lead the controller
// through the same flight states. A SensorInputProducer subscribes to real topics (a private ROS
// master, see controller_transport_parity.test), while the module gets the same messages as
// payloads, mapped as the ROS edge maps them (replay/ros_payload_mapping.h). Time is simulated: the
// producer's receipt time is ros::Time::now(), the module's is the sample stamp, and both are set
// to the tick's time.
//
// The scenario: the sensors speak twice, then fall silent. After 2.5 s without messages they time
// out and the controller leaves Ready (SAFE_TIMEOUT_STATE), on both paths at the same tick.

#include "ground_input_fixture.h"

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <gtest/gtest.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/UInt32MultiArray.h>

#include <xgc2/sdk/test_host.hpp>
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <future>
#include <mutex>
#include <string>

#include "px4_multirotor_controller/driver/controller_config.h"
#include "px4_multirotor_controller/driver/controller_driver.h"
#include "px4_multirotor_controller/input/sensor_input_producer.h"
#include "px4_multirotor_controller/output/control_output_consumer.h"
#include "px4_multirotor_controller/output/debug_output_consumer.h"
#include "px4_multirotor_controller/output/px4_service_output_consumer.h"
#include "replay/ros_payload_mapping.h"

using namespace px4_multirotor_controller;
namespace edge = ros_payload_mapping;

TEST(ControllerTransports, SameMessagesGiveTheSameStateStampHeartbeatAndStop) {
    xgc2::sdk::test::ModuleLibrary library(CONTROLLER_MODULE_PATH);
    xgc2::sdk::test::TestHost host(library.desc(), xgc2::sdk::test::Threading::kHomeWorker);
    host.setNow(static_cast<int64_t>(Time(100.0).toNSec()));
    ASSERT_EQ(host.create("{\"world_boundary_json\": \"null\", \"tracking_backend\": \"smc\"}"),
              XGC2_OK);
    ASSERT_EQ(host.start(), XGC2_OK);

    ros::Time::setNow(ros::Time(100.0));
    ros::NodeHandle nh("controller_parity");
    SensorData data;
    ControllerDriver ros_driver(data);
    ControllerParameters parameters([](const std::string& key, ControllerParameterValue& out) {
        if (key == "world_boundary_json") {
            out = std::string("null");
            return true;
        }
        if (key == "tracking_backend") {
            out = std::string("smc");
            return true;
        }
        return false;
    });
    ros_driver.controller().setConfig(readControllerConfig(parameters));
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, ros_driver.statistics(), 20, [] {});
    producer.start();
    ros_driver.start(Time(100.0));
    auto local = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto pose = nh.advertise<geometry_msgs::PoseStamped>("pose", 20);
    auto velocity =
        nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 20);
    auto imu = nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 20);
    auto state = nh.advertise<mavros_msgs::State>("mavros/state", 20);
    const auto connected_deadline = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!local.getNumSubscribers() || !pose.getNumSubscribers() ||
            !velocity.getNumSubscribers() || !imu.getNumSubscribers() ||
            !state.getNumSubscribers()) &&
           ros::WallTime::now() < connected_deadline) {
        ros::spinOnce();
        ros::WallDuration(0.002).sleep();
    }
    ASSERT_TRUE(local.getNumSubscribers() && pose.getNumSubscribers() &&
                velocity.getNumSubscribers() && imu.getNumSubscribers() &&
                state.getNumSubscribers());
    EXPECT_EQ(local.getNumSubscribers(), 1U);
    EXPECT_EQ(velocity.getNumSubscribers(), 1U);

    uint64_t seen_wakes = 0;
    auto tick = [&](double time, bool send) {
        ros::Time::setNow(ros::Time(time));
        host.setNow(static_cast<int64_t>(Time(time).toNSec()));
        if (send) {
            geometry_msgs::PoseStamped p;
            p.header.stamp = ros::Time(time);
            p.pose.orientation.w = 1.0;
            geometry_msgs::TwistStamped v;
            v.header.stamp = p.header.stamp;
            sensor_msgs::Imu i;
            i.header.stamp = p.header.stamp;
            i.orientation.w = 1.0;
            i.linear_acceleration.z = 9.8066;
            mavros_msgs::State s;
            s.header.stamp = p.header.stamp;
            s.connected = true;
            s.mode = "ALTCTL";
            local.publish(p);
            pose.publish(p);
            velocity.publish(v);
            imu.publish(i);
            state.publish(s);
            // The same messages, as the ROS edge hands them to the module.
            const int64_t receipt = host.now();
            ASSERT_TRUE(host.push("local_pose", edge::map(p), receipt));
            ASSERT_TRUE(host.push("vrpn_pose", edge::map(p), receipt));
            ASSERT_TRUE(host.push("local_velocity", edge::map(v), receipt));
            ASSERT_TRUE(host.push("imu", edge::imuSample(i.header.stamp), receipt));
            ASSERT_TRUE(host.push("fcu_state", edge::map(s), receipt));
            const auto delivery_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
            auto all_received = [&] {
                return data.local_pos_stats.is_new && data.vrpn_pose_stats.is_new &&
                       data.local_velocity_stats.is_new && data.imu_stats.is_new &&
                       data.state_stats.is_new;
            };
            while (!all_received() && ros::WallTime::now() < delivery_deadline) {
                ros::spinOnce();
                ros::WallDuration(0.002).sleep();
            }
            EXPECT_TRUE(all_received());
            EXPECT_EQ(data.local_pos_stats.last_message_time.toNSec(),
                      static_cast<uint64_t>(host.now()));
        }
        ros_driver.update(Time(time));
        uint32_t reasons = XGC2_STEP_INPUT;
        if (host.pendingDeadline() >= 0 && host.pendingDeadline() <= host.now())
            reasons |= XGC2_STEP_DEADLINE;
        if (host.wakeCount() != seen_wakes) {
            reasons |= XGC2_STEP_WAKE;
            seen_wakes = host.wakeCount();
        }
        EXPECT_EQ(host.step(reasons), XGC2_OK);
        EXPECT_EQ(ros_driver.controller().flightStateName(),
                  host.lastReportDetail())
            << "at t=" << time;
        ros_driver.statistics().resetNewFlags();
    };
    tick(100.0, true);
    tick(100.02, true);
    EXPECT_EQ(host.lastReportDetail(), "Ready");
    tick(101.0, false);  // Ground admission follows pose_stale_timeout_s (2.0 s).
    EXPECT_EQ(host.lastReportDetail(), "Ready");
    tick(102.0, false);
    EXPECT_EQ(host.lastReportDetail(), "Ready");
    tick(102.1, false);
    EXPECT_EQ(host.lastReportDetail(), "SelfCheck");
    tick(102.6, false);
    EXPECT_EQ(host.lastReportDetail(), "SelfCheck");
    tick(103.0, false);
    EXPECT_EQ(host.lastReportDetail(), "SelfCheck");
    ASSERT_EQ(host.stop(), XGC2_OK);
    ros_driver.stop();
    EXPECT_EQ(host.step(), XGC2_ERR_STATE);
}

TEST(ControllerTransports, EachDeliveredImuIsConsumedOnceEvenInOneCallbackBatch) {
    ros::Time::setNow(ros::Time(100.0));
    ros::CallbackQueue queue;
    ros::NodeHandle nh("fresh_imu_receipts");
    nh.setCallbackQueue(&queue);
    SensorData data;
    data.fcu_connected = true;
    ControllerDriver driver(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    config.safety.acc_saturation_xy = 1.0;
    config.safety.emergency_acc_xy = 1.0;
    driver.controller().setConfig(config);
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
    producer.start();
    driver.start(Time(100.0));
    for (const auto stream : {SensorStream::LocalPose, SensorStream::LocalVelocity,
                              SensorStream::Imu, SensorStream::State, SensorStream::Pose})
        driver.statistics().observe(stream, Time(100.0));
    driver.update(Time(100.0));
    ASSERT_EQ(driver.controller().flightState(), FlightState::Ready);
    ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, 100.0));
    driver.update(Time(100.005));
    ASSERT_EQ(driver.controller().flightState(), FlightState::TakeoffInit);
    driver.statistics().resetNewFlags();

    auto imu = nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 20);
    const auto connect_deadline = ros::WallTime::now() + ros::WallDuration(3.0);
    while (!imu.getNumSubscribers() && ros::WallTime::now() < connect_deadline)
        queue.callAvailable(ros::WallDuration(0.01));
    ASSERT_EQ(imu.getNumSubscribers(), 1U);
    driver.controller().getSetpoint().type_mask = kDefaultPvaLocalTypeMask;
    driver.controller().getSetpoint().ax = 2.0;
    sensor_msgs::Imu message;
    message.orientation.w = 1.0;
    imu.publish(message);
    imu.publish(message);
    ASSERT_EQ(queue.callOne(ros::WallDuration(2.0)), ros::CallbackQueue::Called);
    ASSERT_EQ(queue.callOne(ros::WallDuration(2.0)), ros::CallbackQueue::Called);
    driver.update(Time(100.01));
    EXPECT_EQ(driver.controller().flightState(), FlightState::Landing);
    EXPECT_EQ(driver.controller().flightDiagnosticEvents(),
              (std::vector<uint32_t>{event_type::SAFE_CONTROL_SATURATION_XY,
                                     event_type::SAFE_CONTROL_SATURATION_XY}));
    driver.statistics().resetNewFlags();
    driver.update(Time(100.02));  // A solver/timer wake cannot consume either sample twice.
    EXPECT_TRUE(driver.controller().flightDiagnosticEvents().empty());
    driver.stop();
}

TEST(ControllerTransports, ConcreteWorkerPreservesQueuedOrderAndDoesNotBlockSetpoints) {
    ros::CallbackQueue subscriber_queue;
    ros::CallbackQueue service_queue;
    ros::NodeHandle nh("ordered_controller_output");
    ros::NodeHandle subscriber_nh(nh), service_nh(nh);
    subscriber_nh.setCallbackQueue(&subscriber_queue);
    service_nh.setCallbackQueue(&service_queue);
    std::vector<uint32_t> events;
    size_t setpoints = 0;
    std::vector<std::string> statuses;
    std::mutex mutex;
    std::condition_variable condition;
    bool release = false;
    std::atomic<bool> first_seen{false};
    std::atomic<bool> mode_after_first{false};
    auto event_sub = subscriber_nh.subscribe<std_msgs::UInt32MultiArray>(
        "events", 10, [&](const std_msgs::UInt32MultiArray::ConstPtr& m) {
            events.insert(events.end(), m->data.begin(), m->data.end());
            if (std::find(m->data.begin(), m->data.end(), 11U) != m->data.end()) {
                first_seen.store(true);
                condition.notify_all();
            }
        });
    auto setpoint_sub = subscriber_nh.subscribe<mavros_msgs::PositionTarget>(
        "mavros/setpoint_raw/local", 10, [&](const mavros_msgs::PositionTarget::ConstPtr&) {
            ++setpoints;
        });
    auto status_sub = subscriber_nh.subscribe<std_msgs::String>(
        "custom/statustext", 10, [&](const std_msgs::String::ConstPtr& m) {
            statuses.push_back(m->data);
        });
    auto event_pub = nh.advertise<std_msgs::UInt32MultiArray>("events", 10);
    SensorData data;
    DroneController controller(data);
    ControlOutputConsumer control(nh, controller, 10);

    std::promise<void> arm_entered;
    std::atomic<unsigned> mode_calls{0};
    boost::function<bool(mavros_msgs::CommandLong::Request&, mavros_msgs::CommandLong::Response&)>
        arm_callback = [&](auto& request, auto& response) {
            EXPECT_EQ(request.command, 400);
            EXPECT_DOUBLE_EQ(request.param1, 1.0);
            arm_entered.set_value();
            std::unique_lock<std::mutex> lock(mutex);
            condition.wait(lock, [&] { return release; });
            response.success = true;
            return true;
        };
    boost::function<bool(mavros_msgs::SetMode::Request&, mavros_msgs::SetMode::Response&)>
        mode_callback = [&](auto& request, auto& response) {
            EXPECT_EQ(request.custom_mode, "OFFBOARD");
            // The fixture observes the preceding ROS publication before
            // completing this RPC. Production does not wait on a subscriber.
            std::unique_lock<std::mutex> lock(mutex);
            mode_after_first.store(condition.wait_for(
                lock, std::chrono::seconds(2), [&] { return first_seen.load(); }));
            ++mode_calls;
            response.mode_sent = true;
            return true;
        };
    auto arm_server = service_nh.advertiseService("mavros/cmd/command", arm_callback);
    auto mode_server = service_nh.advertiseService("mavros/set_mode", mode_callback);
    ros::AsyncSpinner service_spinner(1, &service_queue);
    service_spinner.start();
    auto arm_client = nh.serviceClient<mavros_msgs::CommandLong>("mavros/cmd/command");
    auto mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    ControllerOutputWorker worker;
    ros1_utils::PositionQualityStats quality;
    const bool debug_print = false;
    DebugOutputConsumer debug(nh, worker, controller, data, quality, debug_print, 10);
    struct Release {
        std::mutex& mutex;
        std::condition_variable& condition;
        bool& release;
        ~Release() {
            { std::lock_guard<std::mutex> lock(mutex); release = true; }
            condition.notify_all();
        }
    } release_on_exit{mutex, condition, release};
    const auto connected = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!event_sub.getNumPublishers() || !setpoint_sub.getNumPublishers() ||
            !status_sub.getNumPublishers()) &&
           ros::WallTime::now() < connected)
        subscriber_queue.callAvailable(ros::WallDuration(0.01));
    ASSERT_TRUE(event_sub.getNumPublishers() && setpoint_sub.getNumPublishers() &&
                status_sub.getNumPublishers());

    worker.start();
    auto entered = arm_entered.get_future();
    auto epoch = std::make_shared<GroundArmEpoch>();
    worker.post(OutputArm{true, &arm_client, {},
        {epoch, 1, GroundArmAuthorization::Clock::now() + std::chrono::seconds(3)}});
    ASSERT_EQ(entered.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    std_msgs::UInt32MultiArray first, second;
    first.data = {11};
    second.data = {22};
    worker.post(OutputEvents{event_pub, first});
    worker.post(OutputMode{"OFFBOARD", &mode_client});
    worker.post(OutputEvents{event_pub, second});
    ASSERT_TRUE(control.handle(FlightSetpoint{100.0}));
    ASSERT_TRUE(debug.handle(FlightStatus{100.0}));
    const auto direct_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while ((!setpoints || statuses.empty()) && ros::WallTime::now() < direct_deadline)
        subscriber_queue.callAvailable(ros::WallDuration(0.01));
    EXPECT_EQ(setpoints, 1U);
    EXPECT_EQ(statuses, (std::vector<std::string>{"SelfCheck"}));
    EXPECT_TRUE(events.empty());
    EXPECT_EQ(mode_calls.load(), 0U);
    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    condition.notify_all();
    const auto drain_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while ((events.size() < 2 || mode_calls.load() != 1) && ros::WallTime::now() < drain_deadline)
        subscriber_queue.callAvailable(ros::WallDuration(0.01));
    EXPECT_EQ(events, (std::vector<uint32_t>{11, 22}));
    EXPECT_EQ(mode_calls.load(), 1U);
    EXPECT_TRUE(mode_after_first.load());
    worker.stop();
    service_spinner.stop();
}

TEST(ControllerTransports, QueuedPositiveArmIsRevokedBeforeServiceDispatchAndDisarmSurvives) {
    ros::NodeHandle nh("revoked_ground_arm");
    ros::CallbackQueue queue;
    ros::NodeHandle service_nh(nh);
    service_nh.setCallbackQueue(&queue);
    std::promise<void> entered, release;
    auto unblock = release.get_future().share();
    std::atomic<unsigned> armed{0}, disarmed{0};
    boost::function<bool(mavros_msgs::SetMode::Request&, mavros_msgs::SetMode::Response&)> mode =
        [&](auto&, auto& response) {
            entered.set_value();
            unblock.wait_for(std::chrono::seconds(4));
            response.mode_sent = true;
            return true;
        };
    boost::function<bool(mavros_msgs::CommandLong::Request&, mavros_msgs::CommandLong::Response&)> arm =
        [&](auto& request, auto& response) {
            if (request.param1 == 1.0) ++armed;
            else ++disarmed;
            response.success = true;
            return true;
        };
    auto mode_service = service_nh.advertiseService("mavros/set_mode", mode);
    auto arm_service = service_nh.advertiseService("mavros/cmd/command", arm);
    ros::AsyncSpinner spinner(1, &queue);
    spinner.start();
    ControllerOutputWorker worker;
    Px4ServiceOutputConsumer consumer(nh, worker);
    struct DrainBeforeClientsDestruct {
        ControllerOutputWorker& worker;
        std::promise<void>& release;
        bool released{false};
        void unblock() { if (!released) { release.set_value(); released = true; } }
        ~DrainBeforeClientsDestruct() { unblock(); worker.stop(); }
    } drain{worker, release};
    consumer.initializeClientsIfNeeded();
    worker.start();
    ASSERT_TRUE(consumer.handle(FlightModeRequest{100., "OFFBOARD"}));
    ASSERT_EQ(entered.get_future().wait_for(std::chrono::seconds(3)), std::future_status::ready);

    SensorData data;
    data.fcu_connected = true;
    data.local_pos_stats.is_active = data.vrpn_pose_stats.is_active = true;
    data.local_velocity_stats.is_active = data.imu_stats.is_active = data.state_stats.is_active = true;
    DroneController controller(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PX4_LOCAL;
    config.skip_takeoff_init_disarm = true;
    controller.setConfig(config);
    int tick = 0;
    const auto step = [&](double local_x = 0.0) {
        const Time t(100.0 + 0.01 * tick++);
        ingestLocalPoseSample(data, t.sec, t.nsec, t.toSec(), local_x, 0, 0, 0, 0, 0, 1);
        ingestVrpnPoseSample(data, t.sec, t.nsec, t.toSec(), 0, 0, 0, 0, 0, 0, 1);
        data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = data.state_stats.is_new = true;
        test::receiveGroundBackendInputs(data, t.toSec());
        controller.update(t.toSec());
    };
    step();
    ASSERT_EQ(controller.flightState(), FlightState::Ready);
    controller.postCommand(FlightCommand::Takeoff, 100.0);
    step();
    step();
    data.fcu_mode = "OFFBOARD";
    step();
    ASSERT_EQ(controller.flightState(), FlightState::TakeoffArmRequest);
    std::optional<FlightArmRequest> queued;
    for (int i = 0; i < 305 && !queued; ++i) {
        step();
        for (const auto& effect : controller.flightEffects())
            if (auto* request = std::get_if<FlightArmRequest>(&effect); request && request->arm)
                queued = *request;
    }
    ASSERT_TRUE(queued && queued->authorization.valid());
    ASSERT_TRUE(consumer.handle(*queued));
    step();
    EXPECT_TRUE(queued->authorization.valid());  // Healthy sensor traffic keeps queued ARM valid.
    for (int i = 1; i <= 40; ++i) step(i * 0.02);
    ASSERT_EQ(controller.flightState(), FlightState::SelfCheck);
    EXPECT_FALSE(queued->authorization.valid());
    EXPECT_EQ(armed.load(), 0u);
    ASSERT_TRUE(consumer.handle(FlightArmRequest{104., false}));
    drain.unblock();
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!disarmed && std::chrono::steady_clock::now() < end)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    worker.stop();
    EXPECT_EQ(disarmed.load(), 1u);
    EXPECT_EQ(armed.load(), 0u);
}

class RosLocalPvFrames : public testing::TestWithParam<bool> {};

TEST_P(RosLocalPvFrames, UsesActualExactTimePairs) {
    ros::CallbackQueue queue;
    ros::NodeHandle nh("controller_exact_pair");
    nh.setCallbackQueue(&queue);
    SensorData data;
    ControllerDriver driver(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PVA_SMC;
    config.hover_thrust.source = HoverThrustSource::INTERNAL;
    config.pose_source = GetParam() ? "physical" : "simulation";
    driver.controller().setConfig(config);
    driver.start(Time(200.0));
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
    producer.start();
    auto local = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto velocity = nh.advertise<geometry_msgs::TwistStamped>(
        "mavros/local_position/velocity_local", 20);
    auto fcu = nh.advertise<mavros_msgs::State>("mavros/state", 20);
    const auto connected = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!local.getNumSubscribers() || !velocity.getNumSubscribers() || !fcu.getNumSubscribers()) &&
           ros::WallTime::now() < connected) {
        queue.callAvailable();
        ros::WallDuration(0.002).sleep();
    }
    ASSERT_EQ(local.getNumSubscribers(), 1U);
    ASSERT_EQ(velocity.getNumSubscribers(), 1U);
    ASSERT_EQ(fcu.getNumSubscribers(), 1U);
    RecordProperty("pose_publisher_connections", std::to_string(local.getNumSubscribers()));
    RecordProperty("velocity_publisher_connections", std::to_string(velocity.getNumSubscribers()));

    // The private ROS callback queue measures subscription callbacks rather than
    // publisher links, which roscpp may share for same-node subscriptions.
    auto callbacksForOneMessage = [&] {
        unsigned calls = 0;
        const auto deadline = ros::WallTime::now() + ros::WallDuration(2.0);
        while (ros::WallTime::now() < deadline) {
            const auto result = queue.callOne(ros::WallDuration(0.05));
            if (result == ros::CallbackQueue::Called) {
                ++calls;
            } else if (calls && result == ros::CallbackQueue::Empty) {
                break;
            }
        }
        return calls;
    };

    geometry_msgs::PoseStamped position;
    position.header.stamp = ros::Time(100, 20);
    position.pose.position.x = 3.0;
    position.pose.position.z = 1.2;
    position.pose.orientation.w = 1.0;
    geometry_msgs::TwistStamped speed;
    speed.header.stamp = ros::Time(100, 21);
    speed.twist.linear.x = 9.0;
    ros::Time::setNow(ros::Time(201, 0));
    mavros_msgs::State heartbeat;
    heartbeat.connected = true;
    fcu.publish(heartbeat);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    local.publish(position);
    EXPECT_EQ(callbacksForOneMessage(), 1U);
    velocity.publish(speed);
    EXPECT_EQ(callbacksForOneMessage(), 1U);
    ASSERT_TRUE(data.local_pos_stats.is_new && data.local_velocity_stats.is_new);
    EXPECT_FALSE(data.paired_local_pv.has_value());
    EXPECT_DOUBLE_EQ(data.local_x, 3.0);
    EXPECT_DOUBLE_EQ(data.local_vx, 9.0);

    speed.header.stamp = position.header.stamp;
    speed.twist.linear.x = 5.0;
    ros::Time::setNow(ros::Time(201, 20000000));
    velocity.publish(speed);
    EXPECT_EQ(callbacksForOneMessage(), 1U);
    ASSERT_TRUE(data.paired_local_pv);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->position.x(), 3.0);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->velocity.x(), 5.0);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->pair_receipt_monotonic_s, 201.0);
    EXPECT_DOUBLE_EQ(data.local_vx, 5.0);

    ros::Time::setNow(ros::Time(201, 40000000));
    position.header.stamp = ros::Time(100, 22);
    position.pose.position.x = 4.0;
    position.pose.position.z = 1.4;
    local.publish(position);
    EXPECT_EQ(callbacksForOneMessage(), 1U);
    EXPECT_DOUBLE_EQ(data.local_x, 4.0);
    EXPECT_DOUBLE_EQ(driver.hoverThrustRuntime()->input().altitude.value, 1.4);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->position.x(), 3.0);
    driver.statistics().advance(Time(201.2));
    EXPECT_NEAR(data.local_pos_stats.frequency_hz, 25.0, 1e-6);
    EXPECT_NEAR(data.local_velocity_stats.frequency_hz, 50.0, 1e-6);

    // Stalled velocity completion cannot grant a fresh lifetime to an expired pose
    // (exceeding paired_local_pv_timeout_s = 0.50 s from pose at 201.04).
    ros::Time::setNow(ros::Time(201.55));
    speed.header.stamp = position.header.stamp;
    velocity.publish(speed);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    ASSERT_TRUE(data.paired_local_pv);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->pair_receipt_monotonic_s, 201.0);

    // Conversely, an old velocity buffered before a disconnect must never pair with
    // a fresh pose received after reconnect, even inside the TTL with an equal stamp.
    speed.header.stamp = ros::Time(100, 23);
    velocity.publish(speed);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    heartbeat.connected = false;
    fcu.publish(heartbeat);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    EXPECT_TRUE(data.state_stats.is_active);
    EXPECT_DOUBLE_EQ(data.state_stats.last_message_time.toSec(), 201.55);
    ASSERT_TRUE(data.last_fcu_connected_rx_monotonic_s);
    EXPECT_DOUBLE_EQ(*data.last_fcu_connected_rx_monotonic_s, 201.0);
    EXPECT_FALSE(data.paired_local_pv);
    heartbeat.connected = true;
    fcu.publish(heartbeat);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    position.header.stamp = speed.header.stamp;
    local.publish(position);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    EXPECT_FALSE(data.paired_local_pv);

    position.header.stamp = ros::Time(100, 24);
    speed.header.stamp = position.header.stamp;
    position.header.frame_id = "map";
    speed.header.frame_id = "base_link";
    local.publish(position);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    velocity.publish(speed);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    ASSERT_EQ(data.paired_local_pv.has_value(), GetParam());
    if (data.paired_local_pv) {
        EXPECT_DOUBLE_EQ(data.paired_local_pv->velocity.x(), speed.twist.linear.x);
    }

    position.header.stamp = ros::Time(100, 25);
    speed.header.stamp = position.header.stamp;
    speed.header.frame_id = "unrelated";
    local.publish(position);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    velocity.publish(speed);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    EXPECT_FALSE(data.paired_local_pv);

    position.header.stamp = ros::Time(100, 26);
    speed.header.stamp = position.header.stamp;
    speed.header.frame_id = "/map";
    local.publish(position);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    velocity.publish(speed);
    ASSERT_EQ(callbacksForOneMessage(), 1U);
    ASSERT_TRUE(data.paired_local_pv);
    EXPECT_EQ(data.paired_local_pv->clock_generation, data.local_pv_generation);
    driver.stop();
}

INSTANTIATE_TEST_SUITE_P(PhysicalAndSimulation, RosLocalPvFrames, testing::Bool());

TEST(ControllerTransports, ExactTimeRejectsDelayedFirstVelocityFromRetiredEpoch) {
    ros::CallbackQueue queue;
    ros::NodeHandle nh("controller_pair_epoch");
    nh.setCallbackQueue(&queue);
    SensorData data;
    ControllerDriver driver(data);
    ControllerConfig config;
    config.tracking_backend = TrackingBackend::PVA_PD;
    driver.controller().setConfig(config);
    driver.start(Time(201.0));
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
    producer.start();
    auto pose_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto velocity_pub = nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 20);
    auto fcu_pub = nh.advertise<mavros_msgs::State>("mavros/state", 20);
    const auto end = ros::WallTime::now() + ros::WallDuration(3);
    while (!(pose_pub.getNumSubscribers() && velocity_pub.getNumSubscribers() &&
             fcu_pub.getNumSubscribers()) && ros::WallTime::now() < end) {
        queue.callAvailable(ros::WallDuration(0.005));
    }
    ASSERT_TRUE(pose_pub.getNumSubscribers() && velocity_pub.getNumSubscribers() && fcu_pub.getNumSubscribers());
    ros::Time arrival(201, 0);
    auto deliver = [&](ros::Publisher& pub, const auto& message) {
        arrival += ros::Duration(0, 10000000);
        ros::Time::setNow(arrival);
        pub.publish(message);
        ASSERT_EQ(queue.callOne(ros::WallDuration(2)), ros::CallbackQueue::Called);
    };
    auto pose = [&](unsigned ms) {
        geometry_msgs::PoseStamped p;
        p.header.stamp = ros::Time(100, ms * 1000000u);
        p.header.frame_id = "map";
        p.pose.orientation.w = 1;
        p.pose.position.z = 1;
        deliver(pose_pub, p);
    };
    auto velocity = [&](unsigned ms, double vx) {
        geometry_msgs::TwistStamped v;
        v.header.stamp = ros::Time(100, ms * 1000000u);
        v.twist.linear.x = vx;  // Empty velocity frame uses the local topic convention.
        deliver(velocity_pub, v);
    };
    mavros_msgs::State state;
    state.connected = true;
    deliver(fcu_pub, state);
    pose(60); velocity(60, 1); pose(80);
    ASSERT_TRUE(data.paired_local_pv);
    pose(0); pose(10); pose(20);
    ASSERT_EQ(data.local_clock_reset_count, 1u);
    ASSERT_FALSE(data.paired_local_pv);
    pose(70);
    velocity(70, 7);  // First delivery, still advancing in the old velocity epoch.
    EXPECT_FALSE(data.paired_local_pv);
    velocity(70, 0);  // An equal header alone cannot resolve which epoch owns it.
    EXPECT_FALSE(data.paired_local_pv);

    // The missing velocity reset can safely recover beyond the ambiguous range.
    pose(210);
    const double older_half = arrival.toSec();
    velocity(210, 0);
    ASSERT_TRUE(data.paired_local_pv);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->velocity.x(), 0);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->pair_receipt_monotonic_s, older_half);
    EXPECT_DOUBLE_EQ(data.paired_local_pv->rx_s, older_half);
    EXPECT_EQ(data.paired_local_pv->clock_generation, data.local_pv_generation);
    driver.stop();
}

TEST(ControllerTransports, RosDiagnosticsKeepDistinctFactsWithoutEmptyTurns) {
    ros::CallbackQueue queue;
    ros::NodeHandle nh("controller_diagnostic_facts");
    nh.setCallbackQueue(&queue);
    std::vector<std::vector<uint32_t>> received;
    auto subscriber = nh.subscribe<std_msgs::UInt32MultiArray>(
        "alg/state_machine_events", 20,
        [&](const std_msgs::UInt32MultiArray::ConstPtr& msg) { received.push_back(msg->data); });

    SensorData data;
    data.local_pos_stats.is_active = data.local_velocity_stats.is_active = true;
    data.imu_stats.is_active = data.state_stats.is_active = true;
    data.vrpn_pose_stats.is_active = true;
    data.local_pos_stats.is_new = data.vrpn_pose_stats.is_new = true;
    data.local_z = data.vrpn_z = 1.0;
    data.fcu_connected = true;
    DroneController controller(data);
    ControllerConfig config;
    config.takeoff_altitude = 1.0;
    controller.setConfig(config);
    ros1_utils::PositionQualityStats quality;
    const bool debug_print = false;
    ControllerOutputWorker worker;
    DebugOutputConsumer consumer(nh, worker, controller, data, quality, debug_print, 20);
    worker.start();

    const auto connect_deadline = ros::WallTime::now() + ros::WallDuration(3.0);
    while (!subscriber.getNumPublishers() && ros::WallTime::now() < connect_deadline) {
        queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_EQ(subscriber.getNumPublishers(), 1U);
    // Wait for the actual TCPROS link, rather than sending a duplicate command
    // while the publisher is still establishing its subscriber connection.
    ros::WallDuration(0.05).sleep();

    auto publishEffects = [&] {
        for (const auto& effect : controller.flightEffects()) {
            if (std::holds_alternative<FlightEvents>(effect))
                EXPECT_TRUE(consumer.handle(effect));
        }
    };
    auto waitForCount = [&](size_t count) {
        const auto deadline = ros::WallTime::now() + ros::WallDuration(2.0);
        while (received.size() < count && ros::WallTime::now() < deadline)
            queue.callAvailable(ros::WallDuration(0.01));
        ASSERT_EQ(received.size(), count);
    };

    test::receiveGroundBackendInputs(data, 100.0);
    controller.update(100.0);  // The real SelfCheck -> Ready guard.
    publishEffects();
    ASSERT_NO_FATAL_FAILURE(waitForCount(1));
    EXPECT_EQ(received[0], (std::vector<uint32_t>{0}));

    ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, 100.01));
    ASSERT_TRUE(controller.postCommand(FlightCommand::Takeoff, 100.01));
    controller.update(100.01);
    publishEffects();
    ASSERT_NO_FATAL_FAILURE(waitForCount(2));
    EXPECT_EQ(received[1], (std::vector<uint32_t>{event_type::TAKEOFF_REQUESTED,
                                                  event_type::TAKEOFF_REQUESTED}));

    data.fcu_mode = "ALTCTL";
    data.state_stats.is_new = true;
    controller.update(100.02);  // First of the original two ALTCTL frames.
    publishEffects();
    queue.callAvailable(ros::WallDuration(0.05));
    EXPECT_EQ(received.size(), 2U);

    data.state_stats.is_new = true;
    controller.update(100.03);  // The actual ALTCTL_READY completion.
    publishEffects();
    ASSERT_NO_FATAL_FAILURE(waitForCount(3));
    EXPECT_EQ(received[2], (std::vector<uint32_t>{event_type::ALTCTL_READY}));

    ASSERT_TRUE(controller.postCommand(FlightCommand::Land, 100.04));
    ASSERT_TRUE(controller.postCommand(FlightCommand::Track, 100.04));
    controller.update(100.04);
    publishEffects();
    ASSERT_NO_FATAL_FAILURE(waitForCount(4));
    EXPECT_EQ(received[3], (std::vector<uint32_t>{event_type::LANDING_REQUESTED,
                                                  event_type::TRAJECTORY_TRACKING_REQUESTED}));
    worker.stop();
}

TEST(ControllerTransports, VisionPoseNoFallbackAndSingleCanonicalInvalidIsQuarantined) {
    ros::CallbackQueue queue;
    ros::NodeHandle nh("vision_pose_invalid_e2e");
    ros::Time::setNow(ros::Time(200.0));
    nh.setCallbackQueue(&queue);

    SensorData data;
    ControllerDriver driver(data);
    ControllerParameters parameters([](const std::string& key, ControllerParameterValue& out) {
        if (key == "world_boundary_json") {
            out = std::string("null");
            return true;
        }
        if (key == "tracking_backend") {
            out = std::string("px4_local");
            return true;
        }
        if (key == "pose_source") {
            out = std::string("physical");
            return true;
        }
        return false;
    });
    const auto cfg = readControllerConfig(parameters);
    EXPECT_EQ(cfg.vrpn_pose_topic, "mavros/vision_pose/pose");
    EXPECT_DOUBLE_EQ(cfg.safety.localization_delay_s, 0.050);
    driver.controller().setConfig(cfg);
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
    producer.setVrpnPoseTopic(cfg.vrpn_pose_topic);
    producer.start();
    driver.start(Time(200.0));

    auto local = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto pose = nh.advertise<geometry_msgs::PoseStamped>("pose", 20);
    auto vision = nh.advertise<geometry_msgs::PoseStamped>("mavros/vision_pose/pose", 20);
    auto velocity =
        nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 20);
    auto imu = nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 20);
    auto state = nh.advertise<mavros_msgs::State>("mavros/state", 20);
    const auto deadline = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!local.getNumSubscribers() || !vision.getNumSubscribers() ||
            !velocity.getNumSubscribers() || !imu.getNumSubscribers() ||
            !state.getNumSubscribers()) &&
           ros::WallTime::now() < deadline) {
        queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_TRUE(local.getNumSubscribers() && vision.getNumSubscribers() &&
                velocity.getNumSubscribers() && imu.getNumSubscribers() &&
                state.getNumSubscribers());
    EXPECT_EQ(pose.getNumSubscribers(), 0U);  // Zero hidden subscription on "pose".

    geometry_msgs::PoseStamped lp;
    lp.header.stamp = ros::Time(200.0);
    lp.pose.position.x = 1.0;
    lp.pose.position.y = 2.0;
    lp.pose.position.z = 1.0;
    lp.pose.orientation.w = 1.0;
    geometry_msgs::TwistStamped lv;
    lv.header.stamp = lp.header.stamp;
    sensor_msgs::Imu im;
    im.header.stamp = lp.header.stamp;
    im.orientation.w = 1.0;
    im.linear_acceleration.z = 9.8066;
    mavros_msgs::State st;
    st.header.stamp = lp.header.stamp;
    st.connected = true;
    st.mode = "MANUAL";

    local.publish(lp);
    velocity.publish(lv);
    imu.publish(im);
    state.publish(st);
    pose.publish(lp);  // Silent vision_pose must NOT fall back to "pose".
    const auto rx_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (!(data.local_pos_stats.is_new && data.local_velocity_stats.is_new &&
             data.imu_stats.is_new && data.state_stats.is_new) &&
           ros::WallTime::now() < rx_deadline) {
        queue.callAvailable(ros::WallDuration(0.01));
    }
    driver.update(Time(200.0));
    EXPECT_EQ(driver.controller().flightState(), FlightState::SelfCheck);
    EXPECT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, 200.0));
    driver.update(Time(200.01));
    EXPECT_EQ(driver.controller().flightState(), FlightState::SelfCheck);

    // Now supply valid mavros/vision_pose/pose -> Ready -> TakeoffInit -> Hover.
    auto vp = lp;
    vp.header.stamp = ros::Time(200.05);
    ros::Time::setNow(ros::Time(200.05));
    vision.publish(vp);
    const auto v_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (!data.vrpn_pose_stats.is_new && ros::WallTime::now() < v_deadline) {
        queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_TRUE(data.vrpn_pose_stats.is_new);
    driver.update(Time(200.05));
    ASSERT_EQ(driver.controller().flightState(), FlightState::Ready);
    ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, 200.05));
    driver.update(Time(200.06));
    ASSERT_EQ(driver.controller().flightState(), FlightState::TakeoffInit);

    // Emit ONE Canonical Invalid all-7 qNaN PoseStamped on mavros/vision_pose/pose.
    ros::Time::setNow(ros::Time(200.10));
    driver.statistics().resetNewFlags();
    geometry_msgs::PoseStamped qnan_pose;
    qnan_pose.header.stamp = ros::Time(200.10);
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    qnan_pose.pose.position.x = qnan;
    qnan_pose.pose.position.y = qnan;
    qnan_pose.pose.position.z = qnan;
    qnan_pose.pose.orientation.x = qnan;
    qnan_pose.pose.orientation.y = qnan;
    qnan_pose.pose.orientation.z = qnan;
    qnan_pose.pose.orientation.w = qnan;
    vision.publish(qnan_pose);
    const auto bad_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
    while (data.vrpn_pose_invalid_count == 0 && ros::WallTime::now() < bad_deadline) {
        queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_EQ(data.vrpn_pose_invalid_count, 1U);
    EXPECT_TRUE(data.vrpn_pose_invalid);
    EXPECT_FALSE(data.vrpn_pose_stats.is_new);
    // Preserved last_valid vrpn coordinates!
    EXPECT_DOUBLE_EQ(data.vrpn_x, 1.0);
    EXPECT_DOUBLE_EQ(data.vrpn_y, 2.0);
    EXPECT_DOUBLE_EQ(data.vrpn_z, 1.0);
    EXPECT_DOUBLE_EQ(data.vrpn_qw, 1.0);

    driver.update(Time(200.10));
    EXPECT_NE(driver.controller().flightState(), FlightState::Landing);
    EXPECT_FALSE(driver.controller().getLastSafetyTrigger().triggered);

    // Also prove an invalid (qNaN) -> valid 2-frame burst coalesced before ONE turn
    // also stays in the active state via the real ROS producer + pose_source=physical.
    driver.stop();
    SensorData burst_data;
    ControllerDriver burst_driver(burst_data);
    burst_driver.controller().setConfig(cfg);
    ros1_utils::PositionQualityStats burst_quality;
    ros::CallbackQueue burst_queue;
    ros::NodeHandle burst_nh("vision_pose_invalid_valid_batch");
    burst_nh.setCallbackQueue(&burst_queue);
    SensorInputProducer burst_producer(burst_nh, burst_data, burst_quality,
                                       burst_driver.statistics(), 20, [] {}, &burst_driver);
    burst_producer.setVrpnPoseTopic(cfg.vrpn_pose_topic);
    burst_producer.start();
    burst_driver.start(Time(300.0));
    auto b_local = burst_nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto b_vision = burst_nh.advertise<geometry_msgs::PoseStamped>("mavros/vision_pose/pose", 20);
    auto b_vel = burst_nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 20);
    auto b_imu = burst_nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 20);
    auto b_state = burst_nh.advertise<mavros_msgs::State>("mavros/state", 20);
    const auto b_conn = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!b_local.getNumSubscribers() || !b_vision.getNumSubscribers() ||
            !b_vel.getNumSubscribers() || !b_imu.getNumSubscribers() ||
            !b_state.getNumSubscribers()) &&
           ros::WallTime::now() < b_conn) {
        burst_queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_TRUE(b_local.getNumSubscribers() && b_vision.getNumSubscribers() &&
                b_vel.getNumSubscribers() && b_imu.getNumSubscribers() &&
                b_state.getNumSubscribers());

    ros::Time::setNow(ros::Time(300.0));
    lp.header.stamp = ros::Time(300.0);
    lv.header.stamp = lp.header.stamp;
    im.header.stamp = lp.header.stamp;
    st.header.stamp = lp.header.stamp;
    vp = lp;
    vp.header.stamp = ros::Time(300.05);
    b_local.publish(lp);
    b_vel.publish(lv);
    b_imu.publish(im);
    b_state.publish(st);
    b_vision.publish(vp);
    const auto b_rx = ros::WallTime::now() + ros::WallDuration(2.0);
    while (!(burst_data.local_pos_stats.is_new && burst_data.vrpn_pose_stats.is_new &&
             burst_data.local_velocity_stats.is_new && burst_data.imu_stats.is_new &&
             burst_data.state_stats.is_new) &&
           ros::WallTime::now() < b_rx) {
        burst_queue.callAvailable(ros::WallDuration(0.01));
    }
    burst_driver.update(Time(300.05));
    ASSERT_EQ(burst_driver.controller().flightState(), FlightState::Ready);
    ASSERT_TRUE(burst_driver.controller().postCommand(FlightCommand::Takeoff, 300.05));
    burst_driver.update(Time(300.06));
    ASSERT_EQ(burst_driver.controller().flightState(), FlightState::TakeoffInit);

    // Burst: qNaN invalid frame followed immediately by a good valid frame BEFORE update().
    ros::Time::setNow(ros::Time(300.10));
    burst_driver.statistics().resetNewFlags();
    qnan_pose.header.stamp = ros::Time(300.10);
    auto good_after_bad = lp;
    good_after_bad.header.stamp = ros::Time(300.11);
    b_vision.publish(qnan_pose);
    b_vision.publish(good_after_bad);
    const auto b_burst_rx = ros::WallTime::now() + ros::WallDuration(2.0);
    while ((burst_data.vrpn_pose_invalid_count == 0 || !burst_data.vrpn_pose_stats.is_new) &&
           ros::WallTime::now() < b_burst_rx) {
        burst_queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_EQ(burst_data.vrpn_pose_invalid_count, 1U);
    ASSERT_FALSE(burst_data.vrpn_pose_invalid);
    burst_driver.update(Time(300.11));
    EXPECT_NE(burst_driver.controller().flightState(), FlightState::Landing);
    EXPECT_FALSE(burst_driver.controller().getLastSafetyTrigger().triggered);
    burst_driver.stop();
}

TEST(ControllerTransports, RegB_HighRateHealthySensorTrafficNeverDropsQueuedArm) {
    ros::CallbackQueue sensor_queue;
    ros::NodeHandle sensor_nh("reg_b_arm_traffic");
    sensor_nh.setCallbackQueue(&sensor_queue);

    ros::CallbackQueue service_queue;
    ros::NodeHandle service_nh("reg_b_arm_traffic_srv");
    service_nh.setCallbackQueue(&service_queue);

    std::atomic<unsigned> armed_calls{0};
    std::atomic<bool> block_mode{false};
    std::promise<void> mode_entered;
    std::promise<void> mode_release;
    auto unblock_mode = mode_release.get_future().share();
    boost::function<bool(mavros_msgs::CommandLong::Request&, mavros_msgs::CommandLong::Response&)>
        arm_cb = [&](auto& req, auto& resp) {
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
            if (req.command == 400 && req.param1 == 1.0) ++armed_calls;
            resp.success = true;
            return true;
        };
    boost::function<bool(mavros_msgs::SetMode::Request&, mavros_msgs::SetMode::Response&)>
        mode_cb = [&](auto&, auto& resp) {
            if (block_mode.load()) {
                mode_entered.set_value();
                unblock_mode.wait_for(std::chrono::seconds(4));
            }
            resp.mode_sent = true;
            return true;
        };
    auto arm_srv = service_nh.advertiseService("mavros/cmd/command", arm_cb);
    auto mode_srv = service_nh.advertiseService("mavros/set_mode", mode_cb);
    ros::AsyncSpinner service_spinner(1, &service_queue);
    service_spinner.start();

    SensorData data;
    ControllerDriver driver(data);
    ControllerConfig cfg;
    cfg.pose_source = "simulation";
    cfg.tracking_backend = TrackingBackend::PVA_SMC;
    cfg.feedback_source = FeedbackSource::MAVROS_LOCAL;
    cfg.skip_takeoff_init_disarm = true;
    driver.controller().setConfig(cfg);
    ros::Time::setNow(ros::Time(400.0));
    driver.start(Time(400.0));

    std::atomic<unsigned> sensor_callbacks{0};
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(sensor_nh, data, quality, driver.statistics(), 64, [] {}, &driver,
                                 [&] { ++sensor_callbacks; });
    producer.start();

    auto local_pub = sensor_nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 64);
    auto vel_pub = sensor_nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 64);
    auto imu_pub = sensor_nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 64);
    auto vrpn_pub = sensor_nh.advertise<geometry_msgs::PoseStamped>("pose", 64);
    auto state_pub = sensor_nh.advertise<mavros_msgs::State>("mavros/state", 64);

    const auto conn_deadline = ros::WallTime::now() + ros::WallDuration(3.0);
    while ((!local_pub.getNumSubscribers() || !vel_pub.getNumSubscribers() ||
            !imu_pub.getNumSubscribers() || !vrpn_pub.getNumSubscribers() ||
            !state_pub.getNumSubscribers()) &&
           ros::WallTime::now() < conn_deadline) {
        sensor_queue.callAvailable(ros::WallDuration(0.01));
    }
    ASSERT_TRUE(local_pub.getNumSubscribers() && vel_pub.getNumSubscribers() &&
                imu_pub.getNumSubscribers() && vrpn_pub.getNumSubscribers() &&
                state_pub.getNumSubscribers());

    const auto publish_healthy = [&](double stamp_s, const std::string& mode) {
        const ros::Time stamp(stamp_s);
        geometry_msgs::PoseStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = "map";
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;
        geometry_msgs::TwistStamped vel;
        vel.header.stamp = stamp;
        sensor_msgs::Imu imu;
        imu.header.stamp = stamp;
        imu.orientation.w = 1.0;
        imu.linear_acceleration.z = 9.80665;
        mavros_msgs::State st;
        st.header.stamp = stamp;
        st.connected = true;
        st.armed = false;
        st.mode = mode;
        local_pub.publish(pose);
        vel_pub.publish(vel);
        imu_pub.publish(imu);
        vrpn_pub.publish(pose);
        state_pub.publish(st);
    };

    double sim_t = 400.0;
    const auto pump_step = [&](double dt_s, const std::string& mode) {
        sim_t += dt_s;
        ros::Time::setNow(ros::Time(sim_t));
        const unsigned before = sensor_callbacks.load();
        publish_healthy(sim_t, mode);
        const auto rx_deadline = ros::WallTime::now() + ros::WallDuration(2.0);
        while (sensor_callbacks.load() < before + 5 && ros::WallTime::now() < rx_deadline) {
            sensor_queue.callAvailable(ros::WallDuration(0.005));
        }
        driver.update(Time(sim_t));
    };

    pump_step(0.02, "ALTCTL");
    ASSERT_EQ(driver.controller().flightState(), FlightState::Ready);
    ASSERT_TRUE(driver.controller().postCommand(FlightCommand::Takeoff, sim_t));
    pump_step(0.02, "ALTCTL");
    pump_step(0.02, "OFFBOARD");
    pump_step(0.02, "OFFBOARD");
    ASSERT_EQ(driver.controller().flightState(), FlightState::TakeoffArmRequest);

    std::optional<FlightArmRequest> arm_req;
    for (int i = 0; i < 35 && !arm_req; ++i) {
        pump_step(0.10, "OFFBOARD");
        for (const auto& effect : driver.controller().flightEffects()) {
            if (const auto* req = std::get_if<FlightArmRequest>(&effect); req && req->arm) {
                arm_req = *req;
            }
        }
    }
    ASSERT_TRUE(arm_req && arm_req->authorization.valid());
    // Lease must reflect pose_stale_timeout_s (~2.0 s), not the old 200 ms pairing-gap ceiling.
    const double lease_remaining_s =
        std::chrono::duration<double>(arm_req->authorization.expires -
                                      GroundArmAuthorization::Clock::now())
            .count();
    EXPECT_GT(lease_remaining_s, 1.0);

    ControllerOutputWorker worker;
    Px4ServiceOutputConsumer consumer(service_nh, worker);
    bool released = false;
    struct Cleanup {
        ControllerOutputWorker& worker;
        ros::AsyncSpinner& service_spinner;
        std::promise<void>& mode_release;
        bool& released;
        ~Cleanup() {
            if (!released) {
                mode_release.set_value();
                released = true;
            }
            worker.stop();
            service_spinner.stop();
        }
    } cleanup{worker, service_spinner, mode_release, released};
    consumer.initializeClientsIfNeeded();
    worker.start();

    // Stress: pump 250 Hz healthy sensor traffic concurrently via SensorInputProducer
    // while 20 ARM requests traverse the async ControllerOutputWorker queue.
    std::atomic<bool> stop_traffic{false};
    ros::AsyncSpinner sensor_spinner(1, &sensor_queue);
    sensor_spinner.start();
    struct SensorTrafficGuard {
        std::atomic<bool>& stop;
        ros::AsyncSpinner& spinner;
        std::thread thread;
        void joinTraffic() {
            stop.store(true);
            if (thread.joinable()) thread.join();
        }
        ~SensorTrafficGuard() {
            joinTraffic();
            spinner.stop();
        }
    } traffic{stop_traffic, sensor_spinner, {}};
    const unsigned callbacks_before = sensor_callbacks.load();
    traffic.thread = std::thread([&] {
        double stamp = sim_t;
        while (!stop_traffic.load()) {
            stamp += 0.004;
            publish_healthy(stamp, "OFFBOARD");
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
    });

    constexpr unsigned kDispatchCount = 20;
    for (unsigned i = 0; i < kDispatchCount; ++i) {
        ASSERT_TRUE(consumer.handle(*arm_req));
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
    const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (armed_calls.load() < kDispatchCount && std::chrono::steady_clock::now() < wait_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    traffic.joinTraffic();
    EXPECT_GE(sensor_callbacks.load() - callbacks_before, 50u);
    EXPECT_EQ(armed_calls.load(), kDispatchCount);

    // Safety check: a real FCU OFFBOARD exit on mavros/state still revokes queued ARM
    // synchronously before service dispatch.
    block_mode.store(true);
    ASSERT_TRUE(consumer.handle(FlightModeRequest{sim_t, "OFFBOARD"}));
    ASSERT_EQ(mode_entered.get_future().wait_for(std::chrono::seconds(3)), std::future_status::ready);
    ASSERT_TRUE(consumer.handle(*arm_req));
    mavros_msgs::State exit_state;
    exit_state.header.stamp = ros::Time(sim_t + 1.0);
    exit_state.connected = true;
    exit_state.armed = false;
    exit_state.mode = "ALTCTL";
    const unsigned cb_before_exit = sensor_callbacks.load();
    state_pub.publish(exit_state);
    const auto revoke_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((sensor_callbacks.load() == cb_before_exit || arm_req->authorization.valid()) &&
           std::chrono::steady_clock::now() < revoke_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_FALSE(arm_req->authorization.valid());
    mode_release.set_value();
    released = true;
    worker.stop();
    sensor_spinner.stop();
    service_spinner.stop();
    EXPECT_EQ(armed_calls.load(), kDispatchCount);
    driver.stop();
}

TEST(RosInputTransport, ShippedProfileOpticalSpikeRejectedAndPoseSourcePolicyUnified) {
    // (A1-2) Explicit pose_source=simulation + vision_pose topic keeps requires_calibrated_imu=false
    // and localization_delay_s=0.0 (zero split policy between controller_config and SensorInputProducer).
    {
        ros::CallbackQueue queue;
        ros::NodeHandle nh("pose_source_explicit_sim");
        nh.setCallbackQueue(&queue);
        auto getter = [](const std::string& key, ControllerParameterValue& value) {
            if (key == "world_boundary_json") { value = std::string("null"); return true; }
            if (key == "pose_source") { value = std::string("simulation"); return true; }
            if (key == "vrpn_pose_topic") { value = std::string("mavros/vision_pose/pose"); return true; }
            return false;
        };
        const ControllerConfig cfg = readControllerConfig(
            ControllerParameters(getter), "",
            [&](const std::string& topic) { return nh.resolveName(topic); });
        EXPECT_EQ(cfg.pose_source, "simulation");
        EXPECT_DOUBLE_EQ(cfg.safety.localization_delay_s, 0.0);
        EXPECT_DOUBLE_EQ(cfg.safety.position_jump_threshold, 1.5);

        SensorData data;
        ControllerDriver driver(data);
        driver.controller().setConfig(cfg);
        ros1_utils::PositionQualityStats quality;
        SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
        producer.setVrpnPoseTopic(cfg.vrpn_pose_topic);
        producer.start();
        EXPECT_FALSE(data.requires_calibrated_imu);
    }

    // (A1-1 + A1-2) Omitted pose_source + vision_pose topic infers physical + 0.050s + calibrated IMU;
    // shipped position_jump_threshold=1.5 m rejects an isolated 3.0 m ROS optical spike while
    // accepting 2-frame post-occlusion recovery!
    {
        ros::CallbackQueue queue;
        ros::NodeHandle nh("pose_source_inferred_phys");
        nh.setCallbackQueue(&queue);
        auto getter = [](const std::string& key, ControllerParameterValue& value) {
            if (key == "world_boundary_json") { value = std::string("null"); return true; }
            if (key == "vrpn_pose_topic") { value = std::string("mavros/vision_pose/pose"); return true; }
            return false;
        };
        const ControllerConfig cfg = readControllerConfig(
            ControllerParameters(getter), "",
            [&](const std::string& topic) { return nh.resolveName(topic); });
        EXPECT_EQ(cfg.pose_source, "physical");
        EXPECT_DOUBLE_EQ(cfg.safety.localization_delay_s, 0.050);
        EXPECT_DOUBLE_EQ(cfg.safety.position_jump_threshold, 1.5);

        SensorData data;
        ControllerDriver driver(data);
        driver.controller().setConfig(cfg);
        ros1_utils::PositionQualityStats quality;
        SensorInputProducer producer(nh, data, quality, driver.statistics(), 20, [] {}, &driver);
        producer.setVrpnPoseTopic(cfg.vrpn_pose_topic);
        producer.start();
        EXPECT_TRUE(data.requires_calibrated_imu);

        auto pose_pub = nh.advertise<geometry_msgs::PoseStamped>(cfg.vrpn_pose_topic, 20);
        const auto connect_deadline = ros::WallTime::now() + ros::WallDuration(3.0);
        while (!pose_pub.getNumSubscribers() && ros::WallTime::now() < connect_deadline)
            queue.callAvailable(ros::WallDuration(0.01));
        ASSERT_EQ(pose_pub.getNumSubscribers(), 1U);

        auto send_pose = [&](double stamp_s, double x) {
            ros::Time::setNow(ros::Time(stamp_s));
            geometry_msgs::PoseStamped msg;
            msg.header.stamp = ros::Time(stamp_s);
            msg.pose.position.x = x;
            msg.pose.position.z = 1.0;
            msg.pose.orientation.w = 1.0;
            pose_pub.publish(msg);
            ASSERT_EQ(queue.callOne(ros::WallDuration(2.0)), ros::CallbackQueue::Called);
        };
        send_pose(200.00, 0.0);
        EXPECT_DOUBLE_EQ(data.vrpn_x, 0.0);
        // Isolated 3.0 m optical spike at dt=20 ms MUST be rejected under shipped 1.5 m threshold.
        send_pose(200.02, 3.0);
        EXPECT_DOUBLE_EQ(data.vrpn_x, 0.0);
        EXPECT_GT(data.mocap_rejection.count, 0U);
        // After a > 0.40 s optical gap, 2 consistent frames at 3.00 / 3.02 m re-anchor cleanly.
        send_pose(200.62, 3.00);
        EXPECT_DOUBLE_EQ(data.vrpn_x, 0.0);
        send_pose(200.64, 3.02);
        EXPECT_DOUBLE_EQ(data.vrpn_x, 3.02);
        EXPECT_EQ(data.mocap_rejection.count, 0U);
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_transport_parity");
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
