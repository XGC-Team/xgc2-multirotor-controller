#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <gtest/gtest.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/State.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt32MultiArray.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

#include "px4_multirotor_controller/drone_ros_node.h"

namespace {
void exerciseScheduler(bool simulated_time) {
    ros::NodeHandle private_nh("~");
    private_nh.setParam("world_boundary_json", std::string("null"));
    private_nh.setParam("feedback_source", std::string("mavros_local"));
    private_nh.setParam("tracking_backend", std::string("px4_local"));
    private_nh.setParam("skip_takeoff_init_disarm", true);
    private_nh.setParam("debug_print", false);
    // NodeHandle starts roscpp and initializes its clock, so set the test's
    // simulated clock after that initialization rather than before it.
    if (simulated_time) {
        ros::Time::setNow(ros::Time(100.0));
    } else {
        ASSERT_TRUE(ros::Time::isSystemTime());
    }
    const std::string test_ns = simulated_time ? "scheduler" : "steady_scheduler";

    std::promise<void> constructed;
    auto ready = constructed.get_future();
    std::thread node_thread([&] {
        try {
            ros::NodeHandle node_nh(test_ns);
            px4_multirotor_controller::DroneRosNode node(node_nh);
            constructed.set_value();
            node.run();
        } catch (...) {
            constructed.set_exception(std::current_exception());
        }
    });
    struct Join {
        std::thread& thread;
        ~Join() { ros::shutdown(); if (thread.joinable()) thread.join(); }
    } join{node_thread};
    ASSERT_EQ(ready.wait_for(std::chrono::seconds(4)), std::future_status::ready);
    ASSERT_NO_THROW(ready.get());

    ros::NodeHandle nh(test_ns);
    ros::CallbackQueue observation_queue;
    ros::NodeHandle observer(nh);
    observer.setCallbackQueue(&observation_queue);
    std::vector<uint32_t> events;
    std::vector<mavros_msgs::PositionTarget> setpoints;
    auto events_sub = observer.subscribe<std_msgs::UInt32MultiArray>(
        "alg/state_machine_events", 20, [&](const std_msgs::UInt32MultiArray::ConstPtr& m) {
            events.insert(events.end(), m->data.begin(), m->data.end());
        });
    auto setpoint_sub = observer.subscribe<mavros_msgs::PositionTarget>(
        "mavros/setpoint_raw/local", 20, [&](const mavros_msgs::PositionTarget::ConstPtr& m) {
            setpoints.push_back(*m);
        });
    auto local = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 20);
    auto pose = nh.advertise<geometry_msgs::PoseStamped>("pose", 20);
    auto velocity = nh.advertise<geometry_msgs::TwistStamped>(
        "mavros/local_position/velocity_local", 20);
    auto imu = nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 20);
    auto state = nh.advertise<mavros_msgs::State>("mavros/state", 20);
    auto command = nh.advertise<std_msgs::String>("/command", 20);
    auto wait = [&](const auto& condition, double seconds) {
        const auto deadline = ros::WallTime::now() + ros::WallDuration(seconds);
        while (!condition() && ros::ok() && ros::WallTime::now() < deadline)
            observation_queue.callAvailable(ros::WallDuration(0.01));
        return condition();
    };
    ASSERT_TRUE(wait([&] {
        return local.getNumSubscribers() && pose.getNumSubscribers() &&
               velocity.getNumSubscribers() && imu.getNumSubscribers() &&
               state.getNumSubscribers() && command.getNumSubscribers() &&
               events_sub.getNumPublishers() && setpoint_sub.getNumPublishers();
    }, 4.0));

    geometry_msgs::PoseStamped p;
    p.pose.orientation.w = 1.0;
    geometry_msgs::TwistStamped v;
    sensor_msgs::Imu sample;
    sample.orientation.w = 1.0;
    sample.linear_acceleration.z = 9.8066;
    if (!simulated_time) {
        p.header.stamp = ros::Time::now();
        v.header.stamp = sample.header.stamp = p.header.stamp;
    }
    mavros_msgs::State fcu;
    fcu.connected = true;
    fcu.mode = "ALTCTL";
    const auto sent = std::chrono::steady_clock::now();
    local.publish(p);
    pose.publish(p);
    velocity.publish(v);
    imu.publish(sample);
    state.publish(fcu);
    ASSERT_TRUE(wait([&] { return std::find(events.begin(), events.end(), 0U) != events.end(); },
                     4.0));  // Real SelfCheck -> Ready.
    if (!simulated_time) {
        const uint32_t timeout = px4_multirotor_controller::event_type::SAFE_TIMEOUT_LOCAL_POS;
        ASSERT_TRUE(wait([&] { return std::find(events.begin(), events.end(), timeout) != events.end(); },
                         4.0));
        EXPECT_GE(std::chrono::steady_clock::now() - sent, std::chrono::seconds(2));
        return;
    }
    std_msgs::String takeoff;
    takeoff.data = "takeoff";
    command.publish(takeoff);
    ASSERT_TRUE(wait([&] { return setpoints.size() >= 2; }, 4.0));
    const size_t before = setpoints.size();
    for (int i = 0; i < 5; ++i) imu.publish(sample);
    ros::WallDuration(0.15).sleep();
    observation_queue.callAvailable(ros::WallDuration(0.01));
    EXPECT_EQ(setpoints.size(), before);  // No early numerical/publish turn.

    ros::Time::setNow(ros::Time(100.02));
    ros::WallDuration(0.15).sleep();
    observation_queue.callAvailable(ros::WallDuration(0.01));
    EXPECT_EQ(setpoints.size(), before);
    ros::Time::setNow(ros::Time(100.034));
    EXPECT_TRUE(wait([&] { return setpoints.size() > before; }, 3.0));
}
}  // namespace

TEST(ControllerRosScheduler, RealNodeUsesInputAndDeadlineWithoutPausedClockPump) {
    exerciseScheduler(true);
}

TEST(ControllerRosScheduler, SystemClockSilentPoseExpiresWithoutNewInputs) {
    exerciseScheduler(false);
}

TEST(ControllerRosScheduler, QueuedPhysicalSensorsKeepTransportReceiptThroughExactTime) {
    using namespace px4_multirotor_controller;
    // Count actual roscpp enqueues before withholding dispatch, independent of socket delays.
    struct Queue final : ros::CallbackQueue {
        std::atomic<unsigned> received{0};
        void addCallback(const ros::CallbackInterfacePtr& callback, uint64_t owner) override {
            ros::CallbackQueue::addCallback(callback, owner);
            ++received;
        }
    } queue;
    ros::NodeHandle nh("physical_input_backlog");  // Starts roscpp and initializes the clock.
    ASSERT_TRUE(ros::Time::isSystemTime());
    nh.setCallbackQueue(&queue);
    SensorData data;
    ControllerDriver driver(data);
    ControllerConfig cfg;
    cfg.pose_source = "physical";
    cfg.tracking_backend = TrackingBackend::PVA_PD;
    cfg.feedback_source = FeedbackSource::MAVROS_LOCAL;
    cfg.safety.localization_delay_s = 0.05;
    driver.controller().setConfig(cfg);
    auto domain = [] { return toCoreTime(ros::Time::now()); };
    driver.start(domain(), rosLivenessTime(domain()));
    ros1_utils::PositionQualityStats quality;
    SensorInputProducer producer(nh, data, quality, driver.statistics(), 5, []{}, &driver);
    producer.start();
    auto fcu = nh.advertise<mavros_msgs::State>("mavros/state", 5);
    auto pose = nh.advertise<geometry_msgs::PoseStamped>("pose", 5);
    auto local = nh.advertise<geometry_msgs::PoseStamped>("mavros/local_position/pose", 5);
    auto velocity = nh.advertise<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 5);
    auto imu = nh.advertise<sensor_msgs::Imu>("mavros/imu/data", 5);
    const auto wait = [&](const auto& predicate) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!predicate() && std::chrono::steady_clock::now() < end)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        return predicate();
    };
    ASSERT_TRUE(wait([&]{ return fcu.getNumSubscribers() && local.getNumSubscribers() &&
                                 pose.getNumSubscribers() && velocity.getNumSubscribers() &&
                                 imu.getNumSubscribers(); }));
    mavros_msgs::State state;
    state.connected = true;
    const unsigned initial = queue.received;
    fcu.publish(state);
    ASSERT_TRUE(wait([&]{ return queue.received > initial; }));
    queue.callAvailable();
    ASSERT_TRUE(data.fcu_connected);
    const auto publish = [&] {
        geometry_msgs::PoseStamped p;
        p.pose.orientation.w = 1.0;
        p.header.stamp = ros::Time::now();
        p.header.frame_id = "map";
        geometry_msgs::TwistStamped v;
        v.header.stamp = p.header.stamp;  // Established velocity topic, empty frame is supported.
        sensor_msgs::Imu sample;
        sample.header.stamp = p.header.stamp;
        sample.orientation.w = 1.0;
        sample.linear_acceleration.z = 9.80665;
        fcu.publish(state);
        local.publish(p);
        velocity.publish(v);
        imu.publish(sample);
        p.header.stamp += ros::Duration(0.05);
        pose.publish(p);
    };
    const unsigned before = queue.received;
    publish();
    ASSERT_TRUE(wait([&]{ return queue.received >= before + 5; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(3100));
    queue.callAvailable();
    const double now = rosLivenessTime(domain()).toSec();
    ASSERT_TRUE(data.last_fcu_connected_rx_monotonic_s);
    ASSERT_TRUE(data.calibrated_imu_monotonic_s);
    ASSERT_TRUE(data.last_valid_local_rx_monotonic_s);
    ASSERT_TRUE(data.last_valid_vrpn_rx_monotonic_s);
    for (double ingress : {*data.last_fcu_connected_rx_monotonic_s, *data.calibrated_imu_monotonic_s,
                           *data.last_valid_local_rx_monotonic_s, *data.last_valid_vrpn_rx_monotonic_s})
        EXPECT_GE(now - ingress, 3.09);
    EXPECT_FALSE(data.paired_local_pv);
    driver.update(domain(), rosLivenessTime(domain()));
    EXPECT_EQ(driver.controller().flightState(), FlightState::SelfCheck);

    // Restore the stream at its ordinary cadence so optical reacquisition
    // can corroborate the first post-gap observation in either callback order.
    for (int i = 0; i < 4 && driver.controller().flightState() != FlightState::Ready; ++i) {
        const unsigned drained = queue.received;
        publish();
        ASSERT_TRUE(wait([&]{ return queue.received >= drained + 5; }));
        queue.callAvailable();
        driver.update(domain(), rosLivenessTime(domain()));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(data.paired_local_pv);
    const auto& aligned = driver.controller().getPositionDistance();
    EXPECT_EQ(driver.controller().flightState(), FlightState::Ready)
        << "aligned=" << aligned.available << " paired optical seq=" << aligned.optical_seq
        << " received=" << data.vrpn_pose_seq << " inertial=" << data.mavros_inertial_valid
        << " last safety=" << driver.controller().getLastSafetyTrigger().reason;
    driver.stop();
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_ros_scheduler_test");
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
