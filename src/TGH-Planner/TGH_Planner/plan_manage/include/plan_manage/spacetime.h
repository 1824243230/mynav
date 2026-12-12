#pragma once

#include <dpcbf/core.hpp>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fast_planner::spacetime {
using dpcbf::Vec;
using dpcbf::Track;
using dpcbf::State;
constexpr double kNoLimit = std::numeric_limits<double>::infinity();

struct Settings {
  // 0 baseline, 1 occupancy, 2 filtered rollout, 3 budget, 4 adaptive FSM.
  int level = 0, max_candidates = 3;
  double horizon = 2.4, step = 0.08, timeout = 0.3;
  double uncertainty = 0.04, safety_time = 0.06, static_clearance = 0.30;
  double budget = 1.0, reserve = 0.15, effort_weight = 0.12, reserve_weight = 0.4;
  double nominal_speed = 1.0, recheck = 0.20, retry = 0.25;
  dpcbf::Parameters barrier;
  dpcbf::Limits limits;
  std::function<bool()> should_stop;
};

struct Interval { double enter, leave; };
// Times relative to the snapshot. A zero-width interval denotes tangency.
std::optional<Interval> occupied(const Vec& point, const Track& track,
                                 double radius, double horizon);

struct Forecast {
  double stamp=0, step=0;
  size_t count=0;
  std::vector<Track> samples;
  bool sample(double time, std::vector<Track>& out) const;
};

struct Frame {
  double stamp = -1;
  std::vector<Track> tracks;
  std::vector<Vec> accelerations;
  std::shared_ptr<const Forecast> forecast;
  std::vector<bool> matched;
  bool fresh(double now, double timeout) const;
  void predict(double time, std::vector<Track>& out) const;
};
// Match unambiguous continuations only. Array order is not an identity.
Frame observe(double stamp, std::vector<Track> tracks, const Frame& previous);

// Soft hint for a waiting vehicle. A recently traversed lane may be used
// again by an object that stopped at its far end.
double crossingExit(const Settings& cfg, const Frame& past, const Frame& now, State car);

struct Pose {
  Vec position;
  double yaw, speed;
};
using Reference = std::function<Pose(double)>;
using Clearance = std::function<double(const Vec&)>;
struct Result {
  bool valid = false;
  std::string reason = "no_reference";
  double seconds = kNoLimit, min_gap = kNoLimit, min_budget = kNoLimit, effort = 0, low_reserve = 0;
  double first_conflict = kNoLimit, distance = 0, scale = 1, delay = 0;
  Vec end = Vec::Zero();
};
// The input epoch is the expected execution time, not the sensor timestamp.
Result evaluate(const Settings& cfg, const Frame& frame, double epoch, State state,
                double steering, const Reference& target, const Clearance& esdf,
                double horizon, double dt, bool verify_stop = false, double dwell = 0.25);
Result guide(const Settings& cfg, const Frame& frame, double epoch, const State& start,
             double steering, const std::vector<Eigen::Vector3d>& path,
             const Clearance& esdf = {});
bool canWait(const Settings& cfg, const Frame& frame, double epoch, State state,
             double steering, const Clearance& esdf, double offset=0., Vec* stopped=nullptr);
}  // namespace fast_planner::spacetime
