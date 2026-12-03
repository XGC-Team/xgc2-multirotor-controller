#pragma once

#include <ros/time.h>

#include <chrono>

#include "px4_multirotor_controller/common/time.h"

namespace px4_multirotor_controller {

// ROS edge only: the core uses px4_multirotor_controller::Time, whose
// representation is rostime's, so conversion is an exact field copy.
inline Time toCoreTime(const ros::Time& t) { return Time(t.sec, t.nsec); }
inline ros::Time toRosTime(const Time& t) { return ros::Time(t.sec, t.nsec); }

inline Time rosLivenessTime(const Time& domain_time) {
    if (ros::Time::isSimTime()) return domain_time;
    const auto ticks = std::chrono::steady_clock::now().time_since_epoch();
    return Time().fromNSec(std::chrono::duration_cast<std::chrono::nanoseconds>(ticks).count());
}

}  // namespace px4_multirotor_controller
