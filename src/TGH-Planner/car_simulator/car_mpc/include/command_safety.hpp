#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace car_mpc {
struct SteeringRange {
  double low;
  double high;
  double limit(double steering) const { return std::clamp(steering, low, high); }
};

inline SteeringRange reachableSteering(double previous, double dt, double angle_limit,
                                        double rate_limit) {
  previous = std::clamp(previous, -angle_limit, angle_limit);
  const double change = std::max(dt, 0.0) * rate_limit;
  return {std::max(-angle_limit, previous - change), std::min(angle_limit, previous + change)};
}

inline double brakingAcceleration(double speed, double period, double max_accel) {
  return std::clamp(-speed / period, -max_accel, max_accel);
}

// Clearance splines repeat the first and last controls three times to
// start and finish at rest. Each reverse arc chord opposes the midpoint
// body heading. Test the whole spline once to avoid changing gear mid-path.
inline bool isReverseTrajectory(const Eigen::MatrixXd& position, const Eigen::MatrixXd& yaw) {
  const Eigen::Index count = position.rows();
  if (count < 6 || position.cols() < 2 || yaw.rows() != count || yaw.cols() != 1 ||
      !position.allFinite() || !yaw.allFinite()) return false;

  constexpr double tolerance = 1e-8;
  for (Eigen::Index i = 1; i < count; ++i) {
    const double dx = position(i, 0) - position(i - 1, 0);
    const double dy = position(i, 1) - position(i - 1, 1);
    const double distance = std::hypot(dx, dy);
    const double turn = yaw(i, 0) - yaw(i - 1, 0);
    if (i <= 2 || i >= count - 2) {
      if (distance > tolerance || std::abs(turn) > tolerance) return false;
      continue;
    }
    // Yaw controls are continuous, including when crossing +/-pi.
    if (distance <= tolerance || std::abs(turn) >= std::acos(-1.0)) return false;
    const double midpoint = yaw(i - 1, 0) + 0.5 * turn;
    const double longitudinal = dx * std::cos(midpoint) + dy * std::sin(midpoint);
    if (longitudinal >= -0.999 * distance) return false;
  }
  return true;
}

inline double steeringReference(double speed, double yaw_rate, double wheelbase, double limit) {
  if (std::abs(speed) < 1e-3) return 0.0;
  return std::clamp(std::atan(wheelbase * yaw_rate / speed), -limit, limit);
}

// Release and a new trajectory can arrive in either order on the two ROS topics.
// A release alone must never restart a trajectory that ran out during a hold.
class HoldGate {
 public:
  void set(bool hold, double now) {
    if (hold && !holding_) {
      hold_start_ = now;
      waiting_ = true;
      replacement_ = false;
    }
    holding_ = hold;
  }

  void received(double start) { replacement_ = start >= hold_start_; }

  bool canTrack(double start, double duration, double now) {
    const double age = now - start;
    if (holding_ || age < 0.0 || age >= duration) return false;
    if (waiting_ && (!replacement_ || age > 0.3)) return false;
    waiting_ = false;
    return true;
  }

  bool braking() const { return holding_ || waiting_; }

 private:
  double hold_start_ = 0.0;
  bool holding_ = false;
  bool waiting_ = false;
  bool replacement_ = false;
};
}  // namespace car_mpc
