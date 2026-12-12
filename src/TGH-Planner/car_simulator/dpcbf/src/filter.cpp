#include "filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace dpcbf {
namespace {
Vec perpendicular(const Vec& v) { return {-v.y(), v.x()}; }
}  // namespace

State advanceArc(const State& state, double distance, double turn) {
  const double heading = state.yaw + turn * 0.5;
  const double sinc = std::abs(turn) < 1e-8 ? 1.0 : std::sin(turn * 0.5) / (turn * 0.5);
  return {state.position + distance * sinc * Vec(std::cos(heading), std::sin(heading)),
          std::remainder(state.yaw + turn, 2 * M_PI), state.speed};
}

// Continuous agent_barrier from safe_control/dynamic_env/kinematic_bicycle2D_dpcbf.py.
// Compute the derivatives in relative coordinates so the obstacle motion term
// in safe_control/position_control/cbf_qp.py is included exactly once.
std::optional<Barrier> barrier(const Parameters& p, const State& state, const Track& track) {
  const Vec r = track.position - state.position;
  const double distance = r.norm();
  const double radius = p.safety_scale * (p.robot_radius + track.radius);
  if (distance <= radius) return std::nullopt;

  const Vec e(std::cos(state.yaw), std::sin(state.yaw));
  const Vec w = track.velocity - state.speed * e;
  const Vec los = r / distance;
  const Vec lateral = perpendicular(los);
  const double radial_speed = los.dot(w);
  const double t = lateral.dot(w);
  const double speed = std::sqrt(w.squaredNorm() + p.eps_v * p.eps_v);
  const double root = std::sqrt(r.squaredNorm() - radius * radius + p.eps_d * p.eps_d);
  const double d = root - p.eps_d;
  const double scale = std::sqrt(p.safety_scale * p.safety_scale - 1.0) / radius;
  const double lambda = scale * p.k_lambda * d / speed;
  const double h = radial_speed + lambda * t * t + scale * p.k_mu * d;

  const Vec dh_dr = scale * (p.k_lambda * t * t / speed + p.k_mu) * r / root
                  + (1.0 - 2.0 * lambda * radial_speed) * t * lateral / distance;
  const Vec dh_dw = los + lambda * (2.0 * t * lateral - t * t * w / (speed * speed));
  // TGH uses the rear axle (no lateral slip): r_dot = w,
  // w_dot = -a * e - v * yaw_rate * perpendicular(e).
  const Vec normal(-dh_dw.dot(e), -state.speed * dh_dw.dot(perpendicular(e)));
  const double offset = dh_dr.dot(w) + p.alpha * h;
  if (!std::isfinite(h) || !normal.allFinite() || !std::isfinite(offset)) return std::nullopt;
  return Barrier{h, {normal, offset}};
}

// Exact 2D Euclidean projection. Whenever an added half-plane excludes the
// current optimum, the new optimum must lie on its boundary. Intersect that
// line with all previous half-planes, then project onto the remaining interval.
std::optional<Vec> project(const Vec& reference, const std::vector<Constraint>& constraints) {
  constexpr double tol = 1e-9;
  Vec result = reference;
  for (size_t i = 0; i < constraints.size(); ++i) {
    const auto& c = constraints[i];
    if (c.normal.dot(result) + c.offset >= -tol) continue;
    const double length = c.normal.norm();
    if (length < 1e-12) return std::nullopt;
    const Vec n = c.normal / length;
    const Vec direction = perpendicular(n);
    const Vec base = -(c.offset / length) * n;
    double high = std::numeric_limits<double>::infinity();
    double low = -high;
    for (size_t j = 0; j < i; ++j) {
      const auto& prev = constraints[j];
      const double slope = prev.normal.dot(direction);
      const double intercept = prev.normal.dot(base) + prev.offset;
      if (std::abs(slope) < 1e-12) {
        if (intercept < -tol) return std::nullopt;
      } else if (slope > 0.0) {
        low = std::max(low, -intercept / slope);
      } else {
        high = std::min(high, -intercept / slope);
      }
    }
    if (low > high + tol) return std::nullopt;
    result = base + direction * std::max(low, std::min(high, direction.dot(reference)));
  }
  if (!result.allFinite()) return std::nullopt;
  for (const auto& c : constraints) {
    if (!(c.normal.dot(result) + c.offset >= -tol)) return std::nullopt;
  }
  return result;
}

namespace {
constexpr size_t kBoxRows = 4;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

double minResidual(const std::vector<Constraint>& rows, const Vec& u) {
  double value = kInfinity;
  for (size_t i = kBoxRows; i < rows.size(); ++i)
    value = std::min(value, rows[i].normal.dot(u) + rows[i].offset);
  return value;
}

// In weighted coordinates the cost is squared Euclidean distance. A common
// residual z is reachable within budget B iff the nearest point in F(z)
// costs <= B. Only the obstacle rows move, never the actuator box.
double maxMargin(const Vec& ref, const Vec& lo, const Vec& hi,
                 const std::vector<Constraint>& rows, double budget,
                 double cost, double applied) {
  double lower = minResidual(rows, ref);
  if (budget == 0) return lower;
  if (std::isfinite(cost) && cost <= budget) lower = std::max(lower, applied);
  double upper = kInfinity;
  const double radius = std::sqrt(budget);
  for (size_t i = kBoxRows; i < rows.size(); ++i) {
    const auto& c = rows[i];
    // Each individual support value bounds the joint optimum from above.
    const Vec vertex = (c.normal.array() >= 0.0).select(hi, lo);
    upper = std::min(upper, c.normal.dot(vertex) + c.offset);
    if (std::isfinite(radius))
      upper = std::min(upper, c.normal.dot(ref) + c.offset + radius * c.normal.norm());
  }
  if (cost > budget || !std::isfinite(cost)) upper = std::min(upper, 0.0);
  auto shifted = rows;
  for (int iter = 0; iter < 22 && upper - lower > 1e-6; ++iter) {
    const double mid = lower + 0.5 * (upper - lower);
    for (size_t i = kBoxRows; i < rows.size(); ++i)
      shifted[i].offset = rows[i].offset - mid;
    const auto u = project(ref, shifted);
    if (u && (*u - ref).squaredNorm() <= budget) lower = mid;
    else upper = mid;
  }
  return lower;
}

StepResult solve(const Parameters& p, const State& state, const std::vector<Track>& tracks,
                 const Vec& reference, const Vec& lower, const Vec& upper,
                 double budget, bool compute_margins) {
  StepResult result;
  if (!lower.allFinite() || !upper.allFinite() || (lower.array() > upper.array()).any()) {
    result.reason = "invalid_bounds";
    return result;
  }
  // Scale both actuator bounds and barrier normals. This preserves the
  // original feasible set under z=(a,sqrt(weight)*omega).
  const double scale = std::sqrt(p.yaw_rate_weight);
  const Vec ref(reference.x(), scale * reference.y());
  const Vec lo(lower.x(), scale * lower.y()), hi(upper.x(), scale * upper.y());
  std::vector<Constraint> rows;
  rows.reserve(kBoxRows + tracks.size());
  for (int k = 0; k < 2; ++k) {
    rows.push_back({Vec::Unit(k), -lo[k]});
    rows.push_back({-Vec::Unit(k), hi[k]});
  }
  double clearance = kInfinity, min_h = kInfinity;
  for (const auto& track : tracks) {
    if (!track.position.allFinite() || !track.velocity.allFinite() ||
        !std::isfinite(track.radius) || track.radius <= 0.0) return result;
    clearance = std::min(clearance, (track.position - state.position).norm()
                                  - p.safety_scale * (p.robot_radius + track.radius));
    if (clearance <= 0.0) continue;
    auto b = barrier(p, state, track);
    if (!b) return result;
    min_h = std::min(min_h, b->h);
    b->constraint.normal.y() /= scale;
    rows.push_back(b->constraint);
  }
  result.min_clearance = clearance;
  if (clearance <= 0.0) {
    result.reason = "overlap";
    return result;
  }
  result.min_h = min_h;
  const auto u = project(ref, rows);
  if (u) {
    result.feasible = true;
    result.control = {u->x(), u->y() / scale};
    result.cost = (*u - ref).squaredNorm();
    result.applied_margin = minResidual(rows, *u);
    result.reason = result.cost > 1e-12 ? "corrected" : "nominal";
  } else {
    result.reason = "infeasible";
  }
  if (tracks.empty()) {
    result.margin = result.budget_margin = kInfinity;
  } else if (compute_margins) {
    result.margin = maxMargin(ref, lo, hi, rows, kInfinity, result.cost, result.applied_margin);
    result.budget_margin = std::min(result.margin,
        maxMargin(ref, lo, hi, rows, budget, result.cost, result.applied_margin));
  }
  return result;
}
}  // namespace

std::optional<Vec> filter(const Parameters& params, const State& state,
                          const std::vector<Track>& tracks, const Vec& reference,
                          const Vec& lower, const Vec& upper) {
  const auto result = solve(params, state, tracks, reference, lower, upper, 0.0, false);
  if (!result.feasible) return std::nullopt;
  return result.control;
}

StepResult preview(const Parameters& p, const Limits& limits, const State& state,
                   const std::vector<Track>& tracks, const Vec& reference,
                   double previous_steering, double dt, double budget,
                   double nominal_steering, bool compute_margins) {
  const double v = state.speed;
  if (!state.position.allFinite() || !std::isfinite(v) || !std::isfinite(state.yaw) ||
      !reference.allFinite() || !std::isfinite(previous_steering) ||
      std::isinf(nominal_steering) || !std::isfinite(budget) || budget < 0.0 ||
      !(p.safety_scale > 1.0) || !(limits.max_steering < M_PI / 2) ||
      !std::isfinite(limits.max_steering_rate) || limits.max_steering_rate < 0) return {};
  for (double value : {dt, p.robot_radius, p.safety_scale, p.eps_d, p.eps_v, p.alpha,
                       p.yaw_rate_weight, limits.max_vel, limits.max_acc, limits.wheel_base,
                       limits.max_steering, limits.max_yaw_rate})
    if (!std::isfinite(value) || value <= 0.0) return {};

  // A braking command must not start a reverse maneuver. Changing direction
  // occupies at least two samples: reach rest, then accelerate in the new gear.
  double amin = std::max(-limits.max_acc, (-limits.max_vel - v) / dt);
  double amax = std::min( limits.max_acc, ( limits.max_vel - v) / dt);
  if (v > 0 || (v == 0 && reference.x() >= 0)) amin = std::max(amin, -v / dt);
  if (v < 0 || (v == 0 && reference.x() <= 0)) amax = std::min(amax, -v / dt);
  if (!limits.bicycle) {
    // A Twist can request stronger slowing than our nominal acceleration
    // limit. Preserve that request and never accelerate past its target.
    const double target = v + dt * reference.x();
    if (v * target > 0.0 && std::abs(target) < std::abs(v) &&
        std::abs(target) <= limits.max_vel) {
      amin = std::min(amin, reference.x());
      amax = std::max(amax, reference.x());
    }
    if (target >= 0) amax = std::min(amax, reference.x());
    if (target <= 0) amin = std::max(amin, reference.x());
  }

  const double slew = limits.max_steering_rate * dt;
  const double left = std::max(-limits.max_steering, previous_steering - slew);
  const double right = std::min(limits.max_steering, previous_steering + slew);
  if (amin > amax || (limits.bicycle && left > right)) {
    StepResult invalid;
    invalid.reason = "invalid_bounds";
    return invalid;
  }
  double wmin = -limits.max_yaw_rate, wmax = limits.max_yaw_rate;
  if (limits.bicycle) {
    wmin = v * std::tan(left) / limits.wheel_base;
    wmax = v * std::tan(right) / limits.wheel_base;
    if (wmin > wmax) std::swap(wmin, wmax);  // signed speed in reverse
  }
  const Vec ref(std::clamp(reference.x(), amin, amax),
                std::clamp(reference.y(), wmin, wmax));
  StepResult result = solve(p, state, tracks, ref, {amin, wmin}, {amax, wmax},
                            budget, compute_margins);
  if (!result.feasible) return result;

  // Exact held-input step. With a fixed front wheel angle, curvature
  // remains constant even as the speed changes. Twist sets speed directly.
  double next_v = v + dt * result.control.x();
  if (std::abs(next_v) < 1e-10) next_v = 0;
  double distance = dt * next_v;
  double turn = dt * result.control.y();
  if (limits.bicycle) {
    double delta = std::isnan(nominal_steering) ? previous_steering : nominal_steering;
    if (std::abs(v) > 1e-8) delta = std::atan(limits.wheel_base * result.control.y() / v);
    result.steering = std::clamp(delta, left, right);
    distance = 0.5 * dt * (v + next_v);
    turn = distance * std::tan(result.steering) / limits.wheel_base;
  }
  result.next = advanceArc(state, distance, turn);
  result.next.speed = next_v;
  return result;
}
}  // namespace dpcbf
