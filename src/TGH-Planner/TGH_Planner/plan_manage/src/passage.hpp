#pragma once

#include <plan_manage/spacetime.h>

// Internal to plan_manage. A suggested time is never a substitute for sweeping
// the actual nominal and filtered trajectories (including the braking tail).
namespace fast_planner::spacetime {
// A preference is only a ranking hint. Try the ordinary direct shot once
// if a replacement failed downstream and the start is still safe.
template<class Attempt,class Ready>
bool tryTurn(Attempt plan,Ready ready) {
  bool changed=false;
  if (plan(&changed)) return true;
  return changed && ready() && plan(nullptr);
}

struct Gate {
  Vec center, tangent;
  double half, arc;
  Interval gap;
  double stop_limit;
};

struct Timing {
  double scale;
  std::optional<Gate> crossing{};
  int leader=-1;
  double stop_limit=kNoLimit;
};

using Schedule = std::function<Reference(double)>;

// Across callbacks retain the intended manoeuvre, never a track array index.
struct TimingRequest {
  Reference full;
  bool following;
  std::optional<Gate> crossing;
  double stop_limit=kNoLimit;
};

std::optional<Timing> rebuildTiming(const Settings& cfg, const Frame& frame, double epoch,
                                    const State& start, const TimingRequest& request);

template<class Preview>
Result checkedPreview(const Frame& live, const Frame& guard, bool use_forecast,
                      const Preview& preview) {
  auto result=preview(live);
  if (!result.valid || !use_forecast || !guard.forecast) return result;
  auto forecast=preview(guard);
  return forecast.valid?result:forecast;
}

std::vector<Interval> openings(std::vector<Interval> blocked, double horizon,
                               double duration);
bool approaching(const Settings& cfg, const Frame& frame, double epoch, const State& start,
                 const Reference& reference, double horizon);
std::vector<Timing> timings(const Settings& cfg, const Frame& frame, double epoch,
                            const State& start, const Schedule& schedule, double horizon);
Result evaluateTiming(const Settings& cfg, const Frame& frame, double epoch, State state,
                      double steering, const Reference& target, const Clearance& esdf,
                      double horizon, double step, bool verify_stop, double dwell,
                      const Timing& timing);
}  // namespace fast_planner::spacetime
