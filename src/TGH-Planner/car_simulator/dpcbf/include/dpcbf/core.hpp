#pragma once

#include <Eigen/Core>
#include <limits>
#include <optional>
#include <vector>

namespace dpcbf {
using Vec = Eigen::Vector2d;

struct Parameters {
  double robot_radius = 0.35;
  double safety_scale = 1.05;
  double k_lambda = 0.1;
  double k_mu = 0.5;
  double eps_d = 0.1;
  double eps_v = 0.05;
  double alpha = 1.5;
  double yaw_rate_weight = 1.0;
};

struct State {
  Vec position;
  double yaw, speed;
};

// Constant-curvature motion. Distance and heading change are signed.
State advanceArc(const State& state, double distance, double turn);

struct Track {
  Vec position, velocity;
  double radius;
};

// The TGH control vector is (longitudinal acceleration, yaw rate).
// A feasible input u satisfies normal.dot(u) + offset >= 0.
struct Constraint {
  Vec normal;
  double offset;
};

struct Barrier {
  double h;
  Constraint constraint;
};

std::optional<Barrier> barrier(const Parameters& params, const State& state,
                               const Track& track);

std::optional<Vec> project(const Vec& reference, const std::vector<Constraint>& constraints);

std::optional<Vec> filter(const Parameters& params, const State& state,
                          const std::vector<Track>& tracks, const Vec& reference,
                          const Vec& lower, const Vec& upper);

struct Limits {
  bool bicycle = true;
  double max_vel = 1.9;
  double max_acc = 1.5;
  double wheel_base = 0.5;
  double max_steering = 0.7853981633974483;  // rad
  double max_steering_rate = 2.5;            // rad/s
  double max_yaw_rate = 3.8;                 // differential drive only
};

struct StepResult {
  bool feasible = false;
  const char* reason = "invalid_input";
  Vec control = Vec::Zero();  // (acceleration, yaw rate at the start of the step)
  State next{Vec::Zero(), 0.0, 0.0};
  double steering = 0.0;
  double min_clearance = std::numeric_limits<double>::quiet_NaN();  // m
  double min_h = std::numeric_limits<double>::quiet_NaN();          // m/s
  double cost = std::numeric_limits<double>::infinity();
  // Joint derivative residuals, in m/s². NaN means unavailable, +inf no obstacles.
  double margin = std::numeric_limits<double>::quiet_NaN();
  double budget_margin = std::numeric_limits<double>::quiet_NaN();
  double applied_margin = std::numeric_limits<double>::quiet_NaN();
};

// Project reference=(a,omega) and roll one step with held steering or Twist.
// State and tracks must already be aligned at the beginning of the step.
// budget limits the diagnostic only. It never limits safety interventions.
// For a stationary bicycle supply nominal_steering (rad) to pre-position
// the wheels. On failure the caller chooses a fallback, not result.next.
StepResult preview(const Parameters& params, const Limits& limits, const State& state,
                   const std::vector<Track>& tracks, const Vec& reference,
                   double previous_steering, double dt, double budget = 1.0,
                   double nominal_steering = std::numeric_limits<double>::quiet_NaN(),
                   bool compute_margins = true);
}  // namespace dpcbf
