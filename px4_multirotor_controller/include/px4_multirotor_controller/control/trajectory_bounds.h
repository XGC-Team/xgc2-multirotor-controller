#pragma once

#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"

namespace px4_multirotor_controller {

// Limits in the experiment contract are expressed in world axes.
inline bool outsideCommandBounds(const Setpoint& out, const WorldBoundary& boundary,
                                 const SensorData& sensor) {
    // Body velocity uses the current local heading; its z axis remains vertical.
    // Body/offset positions cannot be compared to the experiment's absolute box.
    if (out.coordinate_frame == 8U || out.coordinate_frame == 9U) {
        if (!boundary.control_velocity_bounds) return false;
        const auto& b = *boundary.control_velocity_bounds;
        if (!(out.type_mask & kIgnoreVzBit) && b.outsideZ(out.vz)) return true;
        if ((out.type_mask & (kIgnoreVxBit | kIgnoreVyBit)) == (kIgnoreVxBit | kIgnoreVyBit))
            return false;
        const double vx = (out.type_mask & kIgnoreVxBit) ? 0.0 : out.vx;
        const double vy = (out.type_mask & kIgnoreVyBit) ? 0.0 : out.vy;
        double heading;
        if (!tryQuaternionToYaw(sensor.local_qx, sensor.local_qy, sensor.local_qz,
                                sensor.local_qw, heading)) {
            const double speed = std::hypot(vx, vy);
            return b.outsideXY(-speed, -speed) || b.outsideXY(speed, speed);
        }
        const double c = std::cos(heading), s = std::sin(heading);
        return b.outsideXY(c * vx - s * vy, s * vx + c * vy);
    }
    if (out.coordinate_frame != 1U && out.coordinate_frame != 7U) return true;
    const auto outside = [&](uint16_t bit, double value, double lower, double upper) {
        return !(out.type_mask & bit) &&
               (!std::isfinite(value) || value < lower || value > upper);
    };
    if (boundary.control_bounds) {
        const auto& b = *boundary.control_bounds;
        const bool offset = out.coordinate_frame == 7U;
        if (outside(kIgnorePxBit, out.x + (offset ? sensor.local_x : 0.0), b.x_min, b.x_max) ||
            outside(kIgnorePyBit, out.y + (offset ? sensor.local_y : 0.0), b.y_min, b.y_max) ||
            outside(kIgnorePzBit, out.z + (offset ? sensor.local_z : 0.0), b.z_min, b.z_max)) return true;
    }
    if (boundary.control_velocity_bounds) {
        const auto& b = *boundary.control_velocity_bounds;
        return outside(kIgnoreVxBit, out.vx, b.vx_min, b.vx_max) ||
               outside(kIgnoreVyBit, out.vy, b.vy_min, b.vy_max) ||
               outside(kIgnoreVzBit, out.vz, b.vz_min, b.vz_max);
    }
    return false;
}

}  // namespace px4_multirotor_controller
