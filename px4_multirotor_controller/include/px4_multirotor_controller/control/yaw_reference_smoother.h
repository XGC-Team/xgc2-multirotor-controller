#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "px4_multirotor_controller/common/types.h"
#include "px4_multirotor_controller/nmpc/nmpc_math_utils.h"

namespace px4_multirotor_controller {

// Exact bounded-acceleration trapezoidal/triangular yaw reference smoother on a fixed
// unwrapped lift R -> S^1. Directly enforces |v| <= V and |dv/dt| <= A with continuous
// angle and rate, deterministic antipodal tie-break, phase-split analytic integration
// over actual elapsed controller dt (zero advance on dt == 0), and explicit braking to
// rest (g = s) on planner dropout.
class YawReferenceSmoother {
   public:
    void reset() {
        active_ = false;
        has_goal_ = false;
        x_ = 0.0;
        v_ = 0.0;
        g_ = 0.0;
        last_time_ = 0.0;
    }

    bool active() const { return active_; }
    bool hasGoal() const { return has_goal_; }
    double unwrappedAngle() const { return x_; }
    double wrappedAngle() const { return wrapPi(x_); }
    double rate() const { return v_; }
    double liftedGoal() const { return g_; }
    double lastTime() const { return last_time_; }

    // Seed from a validated, observable world-frame heading on acquisition from a
    // yaw-inhibited state or after a discontinuity/reset.
    bool seed(double trusted_yaw_rad, double now) {
        if (!std::isfinite(trusted_yaw_rad) || !std::isfinite(now)) {
            reset();
            return false;
        }
        x_ = wrapPi(trusted_yaw_rad);
        v_ = 0.0;
        g_ = x_;
        has_goal_ = false;
        active_ = true;
        last_time_ = now;
        return true;
    }

    // Advance the currently latched profile to `now`.
    // Returns false on backward time jump, non-finite timestamp, or stale gap (> max_step_dt_s),
    // signalling the caller to apply the C2 re-seed/mask discontinuity policy (zero catch-up burst).
    bool advance(double now, const ControllerConfig::YawSmootherParams& cfg) {
        if (!active_) {
            return false;
        }
        if (!std::isfinite(now) || !std::isfinite(cfg.max_rate_rad_s) ||
            cfg.max_rate_rad_s <= 0.0 || !std::isfinite(cfg.max_accel_rad_s2) ||
            cfg.max_accel_rad_s2 <= 0.0) {
            return false;
        }
        const double dt = now - last_time_;
        if (!std::isfinite(dt) || dt < -1.0e-9) {
            return false;
        }
        if (dt <= 0.0) {
            // Equal timestamp (e.g., same-turn exit/entry): strictly zero advance.
            return true;
        }
        const double max_gap =
            (std::isfinite(cfg.max_step_dt_s) && cfg.max_step_dt_s > 0.0) ? cfg.max_step_dt_s : 0.5;
        if (dt > max_gap) {
            return false;
        }
        if (has_goal_) {
            integrateExact(dt, cfg.max_rate_rad_s, cfg.max_accel_rad_s2);
        }
        last_time_ = now;
        return true;
    }

    // Latch a fresh absolute target (e.g., entering Hover or first/recovered Custom1 target).
    // Advances the old profile to `now` first, then chooses the nearest branch to x_ once
    // (antipodal tie-break: keep sign(v_) if |v_| > 1e-6, else +1 CCW).
    bool setFreshTarget(double target_yaw_rad, double now,
                        const ControllerConfig::YawSmootherParams& cfg) {
        if (!active_ || !std::isfinite(target_yaw_rad)) {
            return false;
        }
        if (!advance(now, cfg)) {
            return false;
        }
        double delta = wrapPi(target_yaw_rad - x_);
        if (std::abs(std::abs(delta) - M_PI) <= 1.0e-9) {
            if (v_ > 1.0e-6) {
                delta = M_PI;
            } else if (v_ < -1.0e-6) {
                delta = -M_PI;
            } else {
                delta = M_PI;
            }
        }
        g_ = x_ + delta;
        has_goal_ = true;
        return true;
    }

    // Continue tracking a target stream, preserving its winding across +/-pi wire wraps.
    bool updateContinuousTarget(double target_yaw_rad, double now,
                                const ControllerConfig::YawSmootherParams& cfg) {
        if (!active_ || !std::isfinite(target_yaw_rad)) {
            return false;
        }
        if (!has_goal_) {
            return setFreshTarget(target_yaw_rad, now, cfg);
        }
        if (!advance(now, cfg)) {
            return false;
        }
        const double step = wrapPi(target_yaw_rad - g_);
        if (std::abs(step) > 1.0e-12) {
            g_ += step;
        }
        return true;
    }

    // Planner dropout with valid heading: advance to `now`, then set g = s (stopping point)
    // so subsequent updates brake smoothly at -A*sign(v) to (s, 0) and hold rest.
    bool setBrakeToStop(double now, const ControllerConfig::YawSmootherParams& cfg) {
        if (!active_) {
            return false;
        }
        if (!advance(now, cfg)) {
            return false;
        }
        const double A = cfg.max_accel_rad_s2;
        g_ = x_ + v_ * std::abs(v_) / (2.0 * A);
        has_goal_ = true;
        return true;
    }

    // Write the smoothed heading (and optional coherent yaw_rate) into an owned world-frame
    // PositionTarget setpoint. If inactive/unseeded, strictly mask both yaw fields.
    void applyToSetpoint(Setpoint& sp, const ControllerConfig::YawSmootherParams& cfg) const {
        if (!active_) {
            sp.qx = 0.0;
            sp.qy = 0.0;
            sp.qz = 0.0;
            sp.qw = 1.0;
            sp.yaw_rate = 0.0;
            sp.type_mask |= kIgnoreYawBit | kIgnoreYawRateBit;
            return;
        }
        const Eigen::Quaterniond q = yawToQuaternion(wrapPi(x_));
        sp.qx = q.x();
        sp.qy = q.y();
        sp.qz = q.z();
        sp.qw = q.w();
        sp.type_mask &= static_cast<uint16_t>(~kIgnoreYawBit);
        if (cfg.publish_yaw_rate) {
            sp.yaw_rate = v_;
            sp.type_mask &= static_cast<uint16_t>(~kIgnoreYawRateBit);
        } else {
            sp.yaw_rate = 0.0;
            sp.type_mask |= kIgnoreYawRateBit;
        }
    }

   private:
    void integrateExact(double dt, double V, double A) {
        double rem = dt;
        // If max_rate_rad_s was lowered dynamically below current |v_|, decelerate smoothly
        // within [-V, V] before planning the minimum-time trapezoidal/triangular profile.
        if (std::abs(v_) > V + 1.0e-12) {
            const double excess = std::abs(v_) - V;
            const double t_slow = excess / A;
            const double a_slow = v_ > 0.0 ? -A : A;
            const double tau = std::min(rem, t_slow);
            x_ += v_ * tau + 0.5 * a_slow * tau * tau;
            v_ += a_slow * tau;
            rem -= tau;
            if (rem <= 0.0) {
                return;
            }
            v_ = std::clamp(v_, -V, V);
        }

        if (std::abs(g_ - x_) <= 1.0e-12 && std::abs(v_) <= 1.0e-12) {
            x_ = g_;
            v_ = 0.0;
            return;
        }

        const double s = x_ + v_ * std::abs(v_) / (2.0 * A);
        const double delta_s = g_ - s;
        if (std::abs(delta_s) <= 1.0e-12) {
            // Exact braking to rest at stopping point s == g_.
            const double t_stop = std::abs(v_) / A;
            if (rem >= t_stop - 1.0e-12) {
                x_ = g_;
                v_ = 0.0;
            } else {
                const double a_brake = v_ > 0.0 ? -A : (v_ < 0.0 ? A : 0.0);
                x_ += v_ * rem + 0.5 * a_brake * rem * rem;
                v_ += a_brake * rem;
            }
            return;
        }

        const double d = delta_s > 0.0 ? 1.0 : -1.0;
        const double u = d * v_;
        const double D = d * (g_ - x_);
        const double disc = std::max(0.0, A * D + 0.5 * u * u);
        const double p = std::min(V, std::sqrt(disc));
        if (p <= 1.0e-15) {
            x_ = g_;
            v_ = 0.0;
            return;
        }

        const double t_a = std::max(0.0, (p - u) / A);
        const double d_accel_brake = (2.0 * p * p - u * u) / (2.0 * A);
        const double t_c = (p >= V - 1.0e-12) ? std::max(0.0, (D - d_accel_brake) / p) : 0.0;
        const double t_b = std::max(0.0, p / A);

        auto stepPhase = [&](double seg_t, double accel) {
            const double tau = std::min(rem, seg_t);
            if (tau > 0.0) {
                x_ += v_ * tau + 0.5 * accel * tau * tau;
                v_ += accel * tau;
                rem -= tau;
            }
        };

        stepPhase(t_a, d * A);
        if (rem > 0.0 && t_a > 0.0) {
            v_ = d * p;
        }
        stepPhase(t_c, 0.0);
        if (rem >= t_b - 1.0e-12) {
            x_ = g_;
            v_ = 0.0;
        } else {
            stepPhase(t_b, -d * A);
            v_ = std::clamp(v_, -V, V);
        }
    }

    bool active_{false};
    bool has_goal_{false};
    double x_{0.0};
    double v_{0.0};
    double g_{0.0};
    double last_time_{0.0};
};

}  // namespace px4_multirotor_controller
