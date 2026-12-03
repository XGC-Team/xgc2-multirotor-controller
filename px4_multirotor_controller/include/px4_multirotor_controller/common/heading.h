#pragma once

#include <cmath>

namespace px4_multirotor_controller {

inline double wrapPi(double angle) {
    if (!std::isfinite(angle)) {
        return 0.0;
    }
    double wrapped = std::remainder(angle, 2.0 * M_PI);
    if (wrapped <= -M_PI) {
        wrapped += 2.0 * M_PI;
    } else if (wrapped > M_PI) {
        wrapped -= 2.0 * M_PI;
    }
    return wrapped == 0.0 ? 0.0 : wrapped;
}

// Extract world ENU yaw from a quaternion after normalizing and checking horizontal
// projection observability (sqrt(R11^2 + R21^2) > 1e-3, rejecting pitch +/-90 deg singularity).
inline bool tryQuaternionToYaw(double qx, double qy, double qz, double qw, double& yaw_out) {
    if (!std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)) {
        return false;
    }
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || norm <= 1.0e-9) {
        return false;
    }
    const double x = qx / norm;
    const double y = qy / norm;
    const double z = qz / norm;
    const double w = qw / norm;
    const double r11 = 1.0 - 2.0 * (y * y + z * z);
    const double r21 = 2.0 * (w * z + x * y);
    const double horiz = std::hypot(r11, r21);
    if (!std::isfinite(horiz) || horiz <= 1.0e-3) {
        return false;
    }
    yaw_out = wrapPi(std::atan2(r21, r11));
    return std::isfinite(yaw_out);
}

}  // namespace px4_multirotor_controller
