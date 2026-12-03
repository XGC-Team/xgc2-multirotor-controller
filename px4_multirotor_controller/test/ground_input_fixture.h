#pragma once

#include "px4_multirotor_controller/common/types.h"

namespace px4_multirotor_controller {
namespace test {

// Direct core fixtures synthesize active backend inputs without a transport.
inline void receiveGroundBackendInputs(SensorData& sensors, double now) {
    const Time domain(now);
    const Time liveness(sensors.current_monotonic_s > 0.0 ? sensors.current_monotonic_s : now);
    for (auto* stats : {&sensors.uav_state_estimate_stats, &sensors.local_velocity_stats,
                        &sensors.imu_stats, &sensors.local_pos_stats,
                        &sensors.vrpn_pose_stats, &sensors.state_stats}) {
        stats->last_message_time = domain;
        stats->last_liveness_time = liveness;
    }
}

}  // namespace test
}  // namespace px4_multirotor_controller
