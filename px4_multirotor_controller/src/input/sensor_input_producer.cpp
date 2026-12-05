#include "px4_multirotor_controller/input/sensor_input_producer.h"

#include <ros/ros.h>
#include <boost/bind/bind.hpp>

#include <algorithm>
#include <string_view>
#include <utility>

#include "px4_multirotor_controller/common/state_estimate_status.h"
#include "px4_multirotor_controller/driver/controller_config.h"
#include "px4_multirotor_controller/driver/controller_driver.h"
#include "px4_multirotor_controller/driver/pose_ingress.h"
#include "px4_multirotor_controller/ros_time_conversion.h"

namespace px4_multirotor_controller {
namespace {

std::string_view frameName(std::string_view frame) {
    if (!frame.empty() && frame.front() == '/') frame.remove_prefix(1);
    return frame;
}

}  // namespace

SensorInputProducer::SensorInputProducer(ros::NodeHandle& nh, SensorData& sensor_data,
                                         ros1_utils::PositionQualityStats& vrpn_quality_stats,
                                         SensorStatistics& statistics, uint32_t queue_size,
                                         std::function<void()> on_state_message,
                                         ControllerDriver* driver, std::function<void()> on_input)
    : driver_(driver),
      receipt_queue_(*nh.getCallbackQueue()),
      nh_(nh),
      sensor_data_(sensor_data),
      vrpn_quality_stats_(vrpn_quality_stats),
      queue_size_(queue_size),
      on_state_message_(std::move(on_state_message)),
      on_input_(std::move(on_input)),
      statistics_(statistics) {
    nh_.setCallbackQueue(&receipt_queue_);
    statistics_.setQualityOutput(SensorStream::Pose, &vrpn_quality_stats_.effective_frequency_hz);
}

void SensorInputProducer::setVrpnQualityConfig(const ros1_utils::PositionQualityConfig& config) {
    vrpn_quality_detector_.setConfig(config);
}

void SensorInputProducer::setStateEstimateTopic(std::string state_estimate_topic) {
    if (started_) {
        ROS_WARN(
            "[SensorInputProducer] Ignoring UAV state estimate topic change "
            "after start");
        return;
    }
    if (!state_estimate_topic.empty()) {
        state_estimate_topic_ = std::move(state_estimate_topic);
    }
}

void SensorInputProducer::setVrpnPoseTopic(std::string pose_topic) {
    if (started_) {
        ROS_WARN("[SensorInputProducer] Ignoring VRPN pose topic change after start");
        return;
    }
    if (!pose_topic.empty()) {
        vrpn_pose_topic_ = std::move(pose_topic);
    }
}

void SensorInputProducer::start() {
    if (started_) {
        return;
    }

    sensor_data_.requires_calibrated_imu =
        driver_ && driver_->controller().getConfig().pose_source == "physical";
    if (sensor_data_.feedback_source == FeedbackSource::RIGID_ESTIMATE) {
        using Estimate = rigid_state_estimator_msgs::RigidStateEstimate;
        subscribers_.push_back(nh_.subscribe<Estimate>(state_estimate_topic_, queue_size_,
            withRosReceipt<Estimate>([this](const auto& msg, const auto& times) {
                statistics_.observe(SensorStream::Estimate, times.domain, times.liveness);
                stateEstimateCallback(msg);
                if (on_input_) on_input_();
            })));
    }
    auto on_position = withRosReceipt<geometry_msgs::PoseStamped>([this](const auto& message, const auto& times) {
        localPosCallback(message, times);
        if (on_input_) on_input_();
    });
    auto on_velocity = withRosReceipt<geometry_msgs::TwistStamped>([this](const auto& message, const auto& times) {
        statistics_.observe(SensorStream::LocalVelocity, times.domain, times.liveness);
        velocityCallback(message);
        if (local_pv_sync_) {
            driver_->observeVelocityEpoch({message->twist.linear.x, message->twist.linear.y,
                                           message->twist.linear.z},
                                          message->header.stamp.toNSec(), times.liveness.toSec());
            rememberHalf(velocity_halves_, message, times.domain, times.liveness);
        }
        if (on_input_) on_input_();
    });
    if (driver_ && usesPairedPvaTracking(driver_->controller().getConfig().tracking_backend)) {
        if (driver_->controller().getConfig().pose_source == "physical") {
            nh_.param<std::string>("mavros/local_position/frame_id", mavros_local_frame_, "map");
            nh_.param<std::string>("mavros/local_position/tf/child_frame_id", mavros_child_frame_, "base_link");
        }
        paired_position_ = std::make_unique<message_filters::Subscriber<geometry_msgs::PoseStamped>>(
            nh_, "mavros/local_position/pose", queue_size_);
        paired_velocity_ = std::make_unique<message_filters::Subscriber<geometry_msgs::TwistStamped>>(
            nh_, "mavros/local_position/velocity_local", queue_size_);
        // Keep each individual input and its statistics before the synchronizer
        // sees the same message; the filter owns the only ROS subscription.
        paired_position_->registerCallback(on_position);
        paired_velocity_->registerCallback(on_velocity);
        local_pv_sync_ = std::make_unique<message_filters::Synchronizer<LocalPvPolicy>>(
            LocalPvPolicy(queue_size_), *paired_position_, *paired_velocity_);
        local_pv_sync_->registerCallback(boost::bind(&SensorInputProducer::localPvCallback, this,
                                                    boost::placeholders::_1,
                                                    boost::placeholders::_2));
    } else {
        subscribers_.push_back(nh_.subscribe<geometry_msgs::PoseStamped>(
            "mavros/local_position/pose", queue_size_, on_position));
        subscribers_.push_back(nh_.subscribe<geometry_msgs::TwistStamped>(
            "mavros/local_position/velocity_local", queue_size_, on_velocity));
    }
    subscribers_.push_back(nh_.subscribe<sensor_msgs::Imu>(
        "mavros/imu/data", queue_size_, withRosReceipt<sensor_msgs::Imu>([this](const auto& msg, const auto& times) {
            if (imuCallback(msg, times.domain, times.liveness)) {
                statistics_.observe(SensorStream::Imu, times.domain, times.liveness);
                if (driver_) driver_->onFreshImu();
            }
            if (on_input_) on_input_();
        })));
    subscribers_.push_back(nh_.subscribe<mavros_msgs::State>(
        "mavros/state", queue_size_, withRosReceipt<mavros_msgs::State>([this](const auto& msg, const auto& times) {
            if (!msg) return;
            if (driver_) driver_->controller().observeGroundFcuStatus(msg->connected, msg->armed, msg->mode);
            statistics_.observe(SensorStream::State, times.domain, times.liveness);
            ingestFcuConnection(sensor_data_, msg->connected, times.domain.toSec(), times.liveness.toSec());
            stateCallback(msg);
            if (on_input_) on_input_();
        })));
    subscribers_.push_back(nh_.subscribe<sensor_msgs::BatteryState>(
        "mavros/battery", queue_size_, withRosReceipt<sensor_msgs::BatteryState>([this](const auto& msg, const auto& times) {
            statistics_.observe(SensorStream::Battery, times.domain, times.liveness);
            batteryCallback(msg);
        })));
    subscribers_.push_back(nh_.subscribe<geometry_msgs::PoseStamped>(
        vrpn_pose_topic_, queue_size_, withRosReceipt<geometry_msgs::PoseStamped>([this](const auto& msg, const auto& times) {
            vrpnPoseCallback(msg, times);
            if (on_input_) on_input_();
        })));
    if (driver_ && driver_->internalHoverThrust()) {
        subscribers_.push_back(nh_.subscribe<mavros_msgs::AttitudeTarget>(
            "mavros/setpoint_raw/target_attitude", queue_size_,
            withRosReceipt<mavros_msgs::AttitudeTarget>([this](const auto& msg, const auto& times) {
                if (!msg) return;
                const double now = times.domain.toSec();
                const bool ignored = (msg->type_mask & mavros_msgs::AttitudeTarget::IGNORE_THRUST) != 0;
                driver_->ingestThrust(msg->thrust, ignored,
                                      msg->header.stamp.isZero() ? now : msg->header.stamp.toSec(), now);
                if (on_input_) on_input_();
            })));
    }
    started_ = true;
}

void SensorInputProducer::resetNewFlags() {
    statistics_.resetNewFlags();
}

namespace {

using Rse = rigid_state_estimator_msgs::RigidStateEstimate;
static_assert(state_estimate::STATE_SELF_CHECK == Rse::STATE_SELF_CHECK, "estimator state");
static_assert(state_estimate::STATE_INITIALIZING == Rse::STATE_INITIALIZING, "estimator state");
static_assert(state_estimate::STATE_RUNNING == Rse::STATE_RUNNING, "estimator state");
static_assert(state_estimate::STATE_COASTING == Rse::STATE_COASTING, "estimator state");
static_assert(state_estimate::STATE_FAULT == Rse::STATE_FAULT, "estimator state");
static_assert(state_estimate::FLAG_IMU_MISSING == Rse::FLAG_IMU_MISSING, "estimator flag");
static_assert(state_estimate::FLAG_VRPN_MISSING == Rse::FLAG_VRPN_MISSING, "estimator flag");
static_assert(state_estimate::FLAG_IMU_STALE == Rse::FLAG_IMU_STALE, "estimator flag");
static_assert(state_estimate::FLAG_VRPN_STALE == Rse::FLAG_VRPN_STALE, "estimator flag");
static_assert(state_estimate::FLAG_IMU_RATE_LOW == Rse::FLAG_IMU_RATE_LOW, "estimator flag");
static_assert(state_estimate::FLAG_VRPN_RATE_LOW == Rse::FLAG_VRPN_RATE_LOW, "estimator flag");
static_assert(state_estimate::FLAG_TIME_JUMP == Rse::FLAG_TIME_JUMP, "estimator flag");
static_assert(state_estimate::FLAG_COASTING == Rse::FLAG_COASTING, "estimator flag");
static_assert(state_estimate::FLAG_FAULT == Rse::FLAG_FAULT, "estimator flag");
static_assert(state_estimate::FLAG_INNOVATION_REJECTED == Rse::FLAG_INNOVATION_REJECTED,
              "estimator flag");
static_assert(state_estimate::FLAG_EXTRINSIC_UNVERIFIED == Rse::FLAG_EXTRINSIC_UNVERIFIED,
              "estimator flag");
static_assert(state_estimate::FLAG_COVARIANCE_HIGH == Rse::FLAG_COVARIANCE_HIGH, "estimator flag");
static_assert(state_estimate::FLAG_INVALID_IMU == Rse::FLAG_INVALID_IMU, "estimator flag");
static_assert(state_estimate::FLAG_INVALID_VRPN == Rse::FLAG_INVALID_VRPN, "estimator flag");
static_assert(state_estimate::FLAG_POSE_TIME_ALIGNMENT_REJECTED ==
                  Rse::FLAG_POSE_TIME_ALIGNMENT_REJECTED,
              "estimator flag");
static_assert(state_estimate::FLAG_VRPN_SUSPECTED == Rse::FLAG_VRPN_SUSPECTED, "estimator flag");
static_assert(state_estimate::FLAG_VRPN_FAULT == Rse::FLAG_VRPN_FAULT, "estimator flag");
static_assert(state_estimate::FLAG_VRPN_RECOVERY == Rse::FLAG_VRPN_RECOVERY, "estimator flag");
static_assert(state_estimate::FLAG_FILTER_DEGRADED == Rse::FLAG_FILTER_DEGRADED, "estimator flag");
static_assert(state_estimate::FLAG_FILTER_IMU_ONLY == Rse::FLAG_FILTER_IMU_ONLY, "estimator flag");

}  // namespace

void SensorInputProducer::syncStats() {}  // Shared driver owns the actual stats slots.

void SensorInputProducer::localPosCallback(const geometry_msgs::PoseStamped::ConstPtr& msg,
        const SensorReceiptQueue::Receipt& times) {
    if (!msg) return;
    const auto& [receipt, liveness] = times;
    const double rx_s = receipt.toSec();
    const auto ingress = ingestLocalPoseSample(
        sensor_data_, msg->header.stamp.sec, msg->header.stamp.nsec, rx_s,
        msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, msg->pose.orientation.x,
        msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w, liveness.toSec());
    if (ingress == PoseIngressResult::RejectedInvalid) {
        ROS_WARN_THROTTLE(
            1.0,
            "[SensorInputProducer] Rejected invalid local_position SE(3) pose (count=%llu)",
            static_cast<unsigned long long>(sensor_data_.local_pose_invalid_count));
        return;
    }
    if (ingress == PoseIngressResult::AcceptedNonFreshStamp) {
        return;
    }
    if (ingress == PoseIngressResult::AcceptedClockReset) {
        ROS_WARN_THROTTLE(
            1.0,
            "[SensorInputProducer] Accepted local_position clock reset (count=%llu)",
            static_cast<unsigned long long>(sensor_data_.local_clock_reset_count));
    }
    statistics_.observe(SensorStream::LocalPose, receipt, liveness);
    if (local_pv_sync_) rememberHalf(pose_halves_, msg, receipt, liveness);
    if (driver_ && driver_->hoverThrustRuntime()) {
        const double now = rx_s;
        driver_->ingestAltitude(msg->pose.position.z,
                                msg->header.stamp.isZero() ? now : msg->header.stamp.toSec(), now);
    }
}

void SensorInputProducer::velocityCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    sensor_data_.local_vx = msg->twist.linear.x;
    sensor_data_.local_vy = msg->twist.linear.y;
    sensor_data_.local_vz = msg->twist.linear.z;
}

void SensorInputProducer::rememberHalf(std::deque<PairHalf>& halves,
                                       const boost::shared_ptr<const void>& message,
                                       const Time& receipt, const Time& liveness) {
    halves.push_back({message, receipt, liveness, sensor_data_.local_pv_generation});
    if (halves.size() > queue_size_) halves.pop_front();
}

void SensorInputProducer::localPvCallback(const geometry_msgs::PoseStamped::ConstPtr& position,
                                          const geometry_msgs::TwistStamped::ConstPtr& velocity) {
    const auto position_frame = position ? frameName(position->header.frame_id) : std::string_view{};
    const auto velocity_frame = velocity ? frameName(velocity->header.frame_id) : std::string_view{};
    // MAVROS 1.x publishes ENU velocity on velocity_local but labels it with its TF child frame.
    const bool mavros_local_velocity = position_frame == frameName(mavros_local_frame_) &&
                                       velocity_frame == frameName(mavros_child_frame_);
    const bool matching_frames = position_frame == velocity_frame || mavros_local_velocity;
    if (!position || !velocity || position->header.stamp != velocity->header.stamp ||
        position->header.stamp.isZero() ||
        (!position->header.frame_id.empty() && !velocity->header.frame_id.empty() && !matching_frames) ||
        !isValidSe3Pose(position->pose.position.x, position->pose.position.y,
                        position->pose.position.z, position->pose.orientation.x,
                        position->pose.orientation.y, position->pose.orientation.z,
                        position->pose.orientation.w)) {
        if (driver_) {
            driver_->invalidatePairedLocalPv();
        }
        return;
    }
    // ExactTime may hold either input across an FCU disconnect or a source clock reset.
    // Match the actual messages observed in this generation, and age the older half.
    const auto current_half = [this](const auto& halves, const auto& msg) {
        return std::find_if(halves.begin(), halves.end(), [&](const auto& half) {
            return half.message.get() == msg.get() && half.generation == sensor_data_.local_pv_generation;
        });
    };
    const auto pose = current_half(pose_halves_, position);
    const auto speed = current_half(velocity_halves_, velocity);
    if (pose == pose_halves_.end() || speed == velocity_halves_.end()) return;
    const PairHalf& first = pose->liveness <= speed->liveness ? *pose : *speed;
    const Time now = rosLivenessTime(toCoreTime(ros::Time::now()));
    const double age = (now - first.liveness).toSec();
    if (age < 0.0 || age > driver_->controller().getConfig().safety.paired_local_pv_timeout_s) return;
    const uint64_t stamp_ns = toCoreTime(position->header.stamp).toNSec();
    driver_->ingestPairedLocalPv(
        Eigen::Vector3d(position->pose.position.x, position->pose.position.y,
                        position->pose.position.z),
        Eigen::Vector3d(velocity->twist.linear.x, velocity->twist.linear.y,
                        velocity->twist.linear.z),
        first.receipt.toSec(), stamp_ns, first.liveness.toSec(), /*require_accepted_pose_match=*/true,
        now.toSec());
}

bool SensorInputProducer::imuCallback(const sensor_msgs::Imu::ConstPtr& msg, const Time& receipt,
                                      const Time& liveness) {
    if (!msg) return false;
    if (sensor_data_.requires_calibrated_imu &&
        (msg->header.stamp.isZero() || msg->orientation_covariance[0] < 0.0 ||
         msg->linear_acceleration_covariance[0] < 0.0 || msg->angular_velocity_covariance[0] < 0.0))
        return false;
    if (driver_ && driver_->usesNumericalImu()) {
        const double now = receipt.toSec();
        BodyInertialInput input;
        input.orientation = Eigen::Quaterniond(msg->orientation.w, msg->orientation.x,
                                               msg->orientation.y, msg->orientation.z);
        input.body_rate << msg->angular_velocity.x, msg->angular_velocity.y,
            msg->angular_velocity.z;
        input.specific_force << msg->linear_acceleration.x, msg->linear_acceleration.y,
            msg->linear_acceleration.z;
        input.stamp_sec = msg->header.stamp.isZero() ? now : msg->header.stamp.toSec();
        return driver_->ingestBodyImu(input, now, liveness.toSec());
    }
    return true;
}

void SensorInputProducer::stateEstimateCallback(
    const rigid_state_estimator_msgs::RigidStateEstimate::ConstPtr& msg) {
    sensor_data_.x = msg->position.x;
    sensor_data_.y = msg->position.y;
    sensor_data_.z = msg->position.z;
    sensor_data_.vx = msg->velocity.x;
    sensor_data_.vy = msg->velocity.y;
    sensor_data_.vz = msg->velocity.z;
    sensor_data_.qx = msg->orientation.x;
    sensor_data_.qy = msg->orientation.y;
    sensor_data_.qz = msg->orientation.z;
    sensor_data_.qw = msg->orientation.w;
    sensor_data_.wx = msg->angular_velocity.x;
    sensor_data_.wy = msg->angular_velocity.y;
    sensor_data_.wz = msg->angular_velocity.z;
    sensor_data_.ax = msg->linear_acceleration.x;
    sensor_data_.ay = msg->linear_acceleration.y;
    sensor_data_.az = msg->linear_acceleration.z;
    sensor_data_.gx = msg->gravity.x;
    sensor_data_.gy = msg->gravity.y;
    sensor_data_.gz = msg->gravity.z;
    sensor_data_.accel_bias_x = msg->accel_bias.x;
    sensor_data_.accel_bias_y = msg->accel_bias.y;
    sensor_data_.accel_bias_z = msg->accel_bias.z;
    sensor_data_.uav_state_estimator_state = msg->estimator_state;
    sensor_data_.uav_state_estimator_flags = msg->flags;
    sensor_data_.uav_state_estimate_stamp = msg->header.stamp.toSec();
    sensor_data_.uav_state_filter_inertial_stamp = msg->filter_inertial_stamp_sec;
    sensor_data_.uav_state_filter_pose_stamp = msg->filter_pose_stamp_sec;
    sensor_data_.uav_state_last_vrpn_pose_stamp = msg->last_vrpn_pose_stamp_sec;
}

void SensorInputProducer::stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    if (on_state_message_) {
        on_state_message_();
    }

    sensor_data_.fcu_armed = msg->armed;
    sensor_data_.fcu_guided = msg->guided;
    sensor_data_.fcu_manual_input = msg->manual_input;
    sensor_data_.fcu_mode = msg->mode;
    sensor_data_.fcu_system_status = msg->system_status;
}

void SensorInputProducer::batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg) {
    sensor_data_.battery_percentage = msg->percentage;
}

void SensorInputProducer::vrpnPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg,
        const SensorReceiptQueue::Receipt& times) {
    if (!msg) return;
    const auto& [receipt, liveness] = times;
    const double rx_s = receipt.toSec();
    const double position_jump_threshold =
        driver_ ? driver_->controller().getConfig().safety.position_jump_threshold : 1.0;
    const auto ingress = ingestVrpnPoseSample(
        sensor_data_, msg->header.stamp.sec, msg->header.stamp.nsec, rx_s,
        msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, msg->pose.orientation.x,
        msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w, liveness.toSec(),
        position_jump_threshold);
    if (ingress == PoseIngressResult::RejectedInvalid) {
        ROS_WARN_THROTTLE(
            1.0, "[SensorInputProducer] Rejected invalid vrpn_pose SE(3) pose (count=%llu)",
            static_cast<unsigned long long>(sensor_data_.vrpn_pose_invalid_count));
        return;
    }
    if (!isPoseIngressAccepted(ingress)) {
        return;
    }
    if (ingress == PoseIngressResult::AcceptedClockReset) {
        ROS_WARN_THROTTLE(
            1.0, "[SensorInputProducer] Accepted vrpn_pose clock reset (count=%llu)",
            static_cast<unsigned long long>(sensor_data_.vrpn_clock_reset_count));
    }
    statistics_.observe(SensorStream::Pose, receipt, liveness);
    vrpn_quality_stats_ = vrpn_quality_detector_.process(sensor_data_.vrpn_x, sensor_data_.vrpn_y,
                                                         sensor_data_.vrpn_z);
    if (vrpn_quality_stats_.frame_is_valid)
        statistics_.markValidFrame(SensorStream::Pose);
}

}  // namespace px4_multirotor_controller
