// Offline counterexample for route timing. Link the project's DPCBF core.
// This scalar speed servo isolates time shifts from steering and MPC tracking.
#include "filter.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

namespace {
constexpr double gate = 6.0, end = 8.4, cruise = 1.2;
constexpr double vmax = 1.9, amax = 1.5, obstacle_radius = 0.35;
struct Result {
  // Times are the first sample at or beyond each marker. -1 means unreached.
  double center = -1, finish = -1, margin = std::numeric_limits<double>::infinity();
  double effort = 0, failure = -1;
};

Result run(double crossing, double speed, double approach, bool use_filter, int hz) {
  const double dt = 1.0 / hz;
  dpcbf::Parameters p;
  p.yaw_rate_weight = 9.0;
  const double radius = p.safety_scale * (p.robot_radius + obstacle_radius);
  Result r;
  double x = 0, v = cruise;
  for (int k = 0; k <= 20 * hz; ++k) {
    const double t = k * dt;
    const dpcbf::Track obs{{gate, speed * (t - crossing)}, {0, speed}, obstacle_radius};
    const dpcbf::State state{{x, 0}, 0, v};
    r.margin = std::min(r.margin, (state.position - obs.position).norm() - radius);
    if (x >= gate - 1e-10 && r.center < 0) r.center = t;
    if (x >= end - 1e-10) {
      r.finish = t;
      break;
    }
    if (k == 20 * hz) break;
    const double lo = std::max(-amax, -v / dt);
    const double hi = std::min(amax, (vmax - v) / dt);
    const double setpoint = t < crossing ? approach : cruise;
    const double ref = std::clamp(3 * (setpoint - v), lo, hi);
    double a = ref;
    if (use_filter) {
      // omega = 0 in both runs. No lateral escape in this timing experiment.
      const auto u = dpcbf::filter(p, state, {obs}, {ref, 0}, {lo, 0}, {hi, 0});
      if (!u) {
        r.failure = t;
        break;
      }
      a = u->x();
      r.effort += dt * (a - ref) * (a - ref);
    }
    x += v * dt + 0.5 * a * dt * dt;
    v += a * dt;
  }
  return r;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string frequency = argc > 1 ? argv[1] : "100";
  if (argc > 2 || (frequency != "50" && frequency != "100" && frequency != "200")) {
    std::cerr << "Usage: " << argv[0] << " [50|100|200]\n";
    return 2;
  }
  const int hz = std::stoi(frequency);
  std::cout << "speed,crossing,approach,nominal_center,nominal_finish,nominal_margin,"
               "filtered_center,filtered_finish,filtered_margin,effort,failure\n";
  std::cout << std::fixed << std::setprecision(4);
  for (double speed : {0.5, 0.7, 1.0}) {
    for (int i = 0; i <= 18; ++i) {
      for (double approach : {1.2, 0.8, 0.48}) {
        const auto n = run(i * 0.5, speed, approach, false, hz);
        const auto f = run(i * 0.5, speed, approach, true, hz);
        std::cout << speed << ',' << i * 0.5 << ',' << approach << ',' << n.center << ','
                  << n.finish << ',' << n.margin << ',' << f.center << ',' << f.finish
                  << ',' << f.margin << ',' << f.effort << ',' << f.failure << '\n';
      }
    }
  }
}
