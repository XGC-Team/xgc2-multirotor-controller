#include "px4_multirotor_controller/input/trajectory_input_producer.h"

#include <ros/ros.h>

#include <cmath>
#include <utility>

#include "px4_multirotor_controller/driver/trajectory_ingress.h"
#include "px4_multirotor_controller/ros_reference_conversion.h"
#include "px4_multirotor_controller/ros_time_conversion.h"

namespace px4_multirotor_controller {

TrajectoryInputProducer::TrajectoryInputProducer(ros::NodeHandle& nh, DroneController& controller,
                                                 SensorData& sensor_data,
                                                 uint32_t queue_size,
                                                 std::function<void()> on_input)
    : controller_(controller), sensor_data_(sensor_data), on_input_(std::move(on_input)),
      receipt_queue_(*nh.getCallbackQueue()), receipt_node_(nh) {
    receipt_node_.setCallbackQueue(&receipt_queue_);
    alg_setpoint_sub_ = receipt_node_.subscribe<mavros_msgs::PositionTarget>(
        "alg/setpoint_raw/local", queue_size, withRosReceipt<mavros_msgs::PositionTarget>(
            [this](const auto& msg, const auto& times) { algSetpointCallback(msg, times); }));
    active_analytic_sub_ =
        nh.subscribe("alg/multirotor_reference_trajectory/active/analytic", queue_size,
                     &TrajectoryInputProducer::activeAnalyticCallback, this);
    active_sampled_sub_ =
        nh.subscribe("alg/multirotor_reference_trajectory/active/sampled", queue_size,
                     &TrajectoryInputProducer::activeSampledCallback, this);
    if (controller_.getConfig().hover_thrust.source == HoverThrustSource::EXTERNAL) {
        using Estimate = hover_thrust_estimator_msgs::HoverThrustEstimate;
        hover_thrust_sub_ = receipt_node_.subscribe<Estimate>(
            "hover_thrust/estimate_state", queue_size, withRosReceipt<Estimate>(
                [this](const auto& msg, const auto& times) { hoverThrustCallback(msg, times); }));
    }
}

void TrajectoryInputProducer::algSetpointCallback(
    const mavros_msgs::PositionTarget::ConstPtr& msg, const SensorReceiptQueue::Receipt& times) {
    if (!msg) {
        ROS_ERROR("[TrajectoryInputProducer] Received null alg setpoint message");
        return;
    }
    PositionTargetIngress ingress;
    ingress.position << msg->position.x, msg->position.y, msg->position.z;
    ingress.velocity << msg->velocity.x, msg->velocity.y, msg->velocity.z;
    ingress.acceleration << msg->acceleration_or_force.x, msg->acceleration_or_force.y,
        msg->acceleration_or_force.z;
    ingress.yaw = msg->yaw;
    ingress.yaw_rate = msg->yaw_rate;
    ingress.type_mask = msg->type_mask;
    ingress.coordinate_frame = msg->coordinate_frame;
    ingress.header_stamp = msg->header.stamp.isZero() ? Time() : toCoreTime(msg->header.stamp);
    ingress.receipt_time = times.domain;
    if (ros::Time::isSystemTime()) ingress.steady_receipt_s = times.liveness.toSec();
    ingress.delivery_delay_s = rosLivenessTime(toCoreTime(ros::Time::now())).toSec() -
                               times.liveness.toSec();
    switch (ingestPlannerSetpoint(controller_, ingress)) {
        case PlannerSetpointResult::kNotUsed:
            return;
        case PlannerSetpointResult::kRejectedCoordinateFrame:
            ROS_WARN_THROTTLE(1.0, "[TrajectoryInputProducer] unsupported PositionTarget coordinate frame");
            return;
        case PlannerSetpointResult::kRejectedSmcFrame:
            ROS_WARN_THROTTLE(1.0,
                              "[TrajectoryInputProducer] SMC rejected PositionTarget: need world "
                              "frame 1 and every P/V/A axis, with FORCE clear");
            return;
        case PlannerSetpointResult::kRejectedEffectiveTime:
            ROS_WARN_THROTTLE(1.0,
                              "[TrajectoryInputProducer] invalid, expired, duplicate, or excessively early planner stage");
            return;
        case PlannerSetpointResult::kRejectedOutOfBounds:
            ROS_WARN_THROTTLE(1.0,
                              "[TrajectoryInputProducer] rejected planner setpoint: non-finite, "
                              "outside control_bounds, or excessive velocity/acceleration");
            return;
        case PlannerSetpointResult::kCached:
            if (on_input_) on_input_();
            return;
    }
}

void TrajectoryInputProducer::activeAnalyticCallback(
    const multirotor_reference_trajectory_msgs::AnalyticReference::ConstPtr& msg) {
    if (!msg) {
        ROS_ERROR("[TrajectoryInputProducer] Received null active analytic trajectory");
        return;
    }
    if (!controller_.activeTrajectoryCache().updateAnalytic(toCoreReference(*msg),
                                                            toCoreTime(ros::Time::now()))) {
        ROS_WARN_THROTTLE(1.0, "[TrajectoryInputProducer] Rejected active analytic trajectory");
        return;
    }
    if (on_input_) on_input_();
}

void TrajectoryInputProducer::activeSampledCallback(
    const multirotor_reference_trajectory_msgs::SampledReference::ConstPtr& msg) {
    if (!msg) {
        ROS_ERROR("[TrajectoryInputProducer] Received null active sampled trajectory");
        return;
    }
    if (!controller_.activeTrajectoryCache().updateSampled(toCoreReference(*msg),
                                                           toCoreTime(ros::Time::now()))) {
        ROS_WARN_THROTTLE(1.0, "[TrajectoryInputProducer] Rejected active sampled trajectory");
        return;
    }
    if (on_input_) on_input_();
}

void TrajectoryInputProducer::hoverThrustCallback(
    const hover_thrust_estimator_msgs::HoverThrustEstimate::ConstPtr& msg,
    const SensorReceiptQueue::Receipt& times) {
    const double delay = rosLivenessTime(toCoreTime(ros::Time::now())).toSec() - times.liveness.toSec();
    if (delay > controller_.getConfig().nmpc.hover_thrust_timeout) return;
    // Unstamped estimates inherit their transport receipt, including time spent in the owner queue.
    ingestHoverThrust(
        sensor_data_, msg ? msg->hover_thrust : std::nan(""), msg ? msg->flags : 0U,
        msg ? msg->header.stamp.toSec() : 0.0, times.domain.toSec());
    if (on_input_) on_input_();
}

}  // namespace px4_multirotor_controller
