// Offline candidate selection only. Run from TGH_Planner/plan_manage:
// g++ -O2 -std=c++17 -Iinclude -I../../car_simulator/dpcbf/include -I/usr/include/eigen3 src/spacetime.cpp ../../car_simulator/dpcbf/src/filter.cpp ../../../../docs/dpcbf/ablation.cpp -o /tmp/ablation
// /tmp/ablation > /tmp/candidates.csv
// /tmp/ablation --fine > /tmp/fine.csv   # match guide dt to audit dt
//
// One snapshot per scene, two fixed collision-free polylines. guide() ranks
// three speeds on each route. The same finer rollout audits every chosen
// route, including the static baseline. No ROS, graph search, MPC or FSM.
#include <plan_manage/spacetime.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace {
using namespace fast_planner::spacetime;
constexpr double epoch = 10.0;
const State start{{0, 0}, 0, 1};

double islandClearance(const Vec& p) {
  return (p - Vec(2.6, 0)).norm() - 0.30;
}

struct Route {
  const char* name;
  std::vector<Eigen::Vector3d> path;
  std::vector<double> length;

  Route(const char* label, double height) : name(label) {
    for (int i = 0; i <= 130; ++i) {
      const double u = i / 130.0;
      const double y = height * std::pow(std::sin(std::acos(-1.) * u), 2);
      path.emplace_back(5.2 * u, y, 0);
      length.push_back(i ? length.back() + (path[i] - path[i - 1]).norm() : 0.);
    }
  }

  // Replay the selected scale, including guide()'s initial acceleration ramp.
  Pose at(const Settings& cfg, double scale, double t) const {
    const double dv = scale * std::min(cfg.nominal_speed, cfg.limits.max_vel) - start.speed;
    const double ramp = std::min(t, std::abs(dv) / cfg.limits.max_acc);
    const double speed = start.speed + std::copysign(ramp * cfg.limits.max_acc, dv);
    const double s = std::min(length.back(), ramp * (start.speed + speed) / 2 + (t - ramp) * speed);
    const size_t i = std::min<size_t>(length.size() - 1,
        std::upper_bound(length.begin(), length.end(), s) - length.begin());
    const Vec d = (path[i] - path[i - 1]).head<2>();
    const double f = (s - length[i - 1]) / (length[i] - length[i - 1]);
    return {path[i - 1].head<2>() + f * d, std::atan2(d.y(), d.x()),
            s >= length.back() ? 0. : speed};
  }
};

struct Scene {
  std::string name;
  std::vector<Track> tracks;
};

// Vertical crossings are outside the island at all times.
Track crossing(double x, double vy, double center_time) {
  return {{x, -vy * center_time}, {0, vy}, 0.25};
}

struct Choice {
  const Route* route = nullptr;
  double scale = 1, score = kNoLimit;
};

Choice select(const Settings& c, const Frame& f, const std::array<Route, 2>& routes) {
  Choice best;
  for (const auto& route : routes) {
    const double static_time = route.length.back() / c.nominal_speed;
    if (c.level == 0 || f.tracks.empty()) {
      if (static_time < best.score) best = {&route, 1, static_time};
      continue;
    }
    const Result r = guide(c, f, epoch, start, 0, route.path, islandClearance);
    if (r.valid && static_time + r.seconds < best.score)
      best = {&route, r.scale, static_time + r.seconds};
  }
  return best;
}

struct Counts {
  int chosen = 0, lower = 0, slower = 0, nominal_ok = 0, filtered_ok = 0, both_ok = 0;
  std::map<std::string, int> failures;
};
}  // namespace

int main(int argc, char** argv) {
  if (argc > 2 || (argc == 2 && std::string(argv[1]) != "--fine")) {
    std::cerr << "usage: " << argv[0] << " [--fine]\n";
    return 2;
  }
  const std::array<Route, 2> routes{{{"upper", 1.0}, {"lower", -1.15}}};
  std::vector<Scene> scenes{
      {"empty", {}},
      {"parked_upper", {{{1.8, 0.9}, {0, 0}, 0.25}}},
      {"parked_lower", {{{1.8, -0.9}, {0, 0}, 0.25}}},
      {"early_crossing", {crossing(1.8, 0.85, -0.5)}},
      {"upper_crossing", {crossing(1.8, 0.85, 1.0)}},
      {"lower_crossing", {crossing(1.8, -0.85, 1.0)}},
      {"late_crossing", {crossing(1.8, 0.85, 3.0)}},
      {"fast_crossing", {crossing(1.8, 1.4, 2.0)}},
      {"dual_same", {crossing(1.8, 0.85, 1.0), crossing(3.4, 0.65, 2.2)}},
      {"dual_opposite", {crossing(1.8, 0.85, 1.0), crossing(3.4, -0.65, 2.2)}},
      {"dual_staggered", {crossing(1.8, -0.85, 1.7), crossing(3.4, 0.9, 3.0)}},
      {"blocked", {{{1.2, 0.55}, {0, 0}, 0.30}, {{1.2, -0.55}, {0, 0}, 0.30}}}};
  // Factorial sweep over crossing position, signed speed and time at y = 0.
  for (double x : {1.8, 3.4}) {
    for (double vy : {-1.0, -0.5, 0.5, 1.0}) {
      for (int t = 0; t <= 3; ++t) {
        const std::string name = "x" + std::to_string(int(10 * x)) + "_vy" +
                                 std::to_string(int(10 * vy)) + "_t" + std::to_string(t);
        scenes.push_back({name, {crossing(x, vy, t)}});
      }
    }
  }
  const char* names[] = {"static", "windows", "filtered", "margin"};
  std::array<Counts, 4> counts{};
  Settings cfg;
  cfg.horizon = 3.5;
  constexpr double audit_step = 0.02;
  if (argc == 2) cfg.step = audit_step;
  std::cout << std::fixed << std::setprecision(4)
            << "scene,level,method,route,scale,score_s,nominal_audit,filtered_audit,"
               "filtered_gap_m,budget_margin,effort,low_reserve_s,delay_s\n";
  for (const auto& scene : scenes) {
    const Frame frame = observe(epoch, scene.tracks, {});
    for (int level = 0; level <= 3; ++level) {
      cfg.level = level;
      const auto choice = select(cfg, frame, routes);
      std::cout << scene.name << ',' << level << ',' << names[level] << ',';
      if (!choice.route) {
        std::cout << "none,,,skipped,skipped,,,,,\n";
        continue;
      }
      const auto ref = [&](double t) { return choice.route->at(cfg, choice.scale, t); };
      Settings audit = cfg;
      audit.level = 1;
      const auto nominal = evaluate(audit, frame, epoch, start, 0, ref, islandClearance,
                                    cfg.horizon, audit_step);
      audit.level = 3;
      const auto filtered = evaluate(audit, frame, epoch, start, 0, ref, islandClearance,
                                     cfg.horizon, audit_step, true);
      auto& n = counts[level];
      ++n.chosen;
      n.lower += choice.route == &routes[1];
      n.slower += choice.scale < 1;
      n.nominal_ok += nominal.valid;
      n.filtered_ok += filtered.valid;
      n.both_ok += nominal.valid && filtered.valid;
      if (!filtered.valid) ++n.failures[filtered.reason];
      std::cout << choice.route->name << ',' << choice.scale << ',' << choice.score << ','
                << nominal.reason << ',' << filtered.reason;
      // Failed rollouts end early. Their partial statistics are not comparable.
      if (filtered.valid) {
        std::cout << ',' << filtered.min_gap << ',' << filtered.min_budget << ','
                  << filtered.effort << ',' << filtered.low_reserve << ',' << filtered.delay;
      } else {
        std::cout << ",,,,,";
      }
      std::cout << '\n';
    }
  }
  std::cerr << "Offline candidate audit only, " << scenes.size() << " snapshots, horizon "
            << cfg.horizon << " s, guide dt " << cfg.step << " s, audit dt " << audit_step
            << " s. Filtered audit includes braking and dwell. Rejections count separately.\n"
            << "method selected rejected lower slowed nominal_ok filtered_ok both_ok filtered_failures\n";
  for (size_t i = 0; i < counts.size(); ++i) {
    const auto& n = counts[i];
    std::cerr << names[i] << ' ' << n.chosen << ' ' << scenes.size() - n.chosen << ' '
              << n.lower << ' ' << n.slower << ' ' << n.nominal_ok << ' ' << n.filtered_ok
              << ' ' << n.both_ok;
    for (const auto& [reason, count] : n.failures) std::cerr << ' ' << reason << '=' << count;
    std::cerr << '\n';
  }
}
