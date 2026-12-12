#include <gtest/gtest.h>
#include <plan_manage/spacetime.h>
#include "../src/passage.hpp"

#include <cmath>

namespace fast_planner::spacetime {
namespace {
const State stopped{{0, 0}, 0, 0};
const State cruising{{0, 0}, 0, 1};
Pose rest(double) { return {{0, 0}, 0, 0}; }
Pose straight(double t) { return {{t, 0}, 0, 1}; }

TEST(Occupied, StationaryAndClippedWindows) {
  const Vec point = Vec::Zero();
  const auto inside = occupied(point, {{0.2, 0}, {0, 0}, 0.3}, 1, 4);
  ASSERT_TRUE(inside);
  EXPECT_DOUBLE_EQ(inside->enter, 0);
  EXPECT_DOUBLE_EQ(inside->leave, 4);
  EXPECT_FALSE(occupied(point, {{2, 0}, {0, 0}, 0.3}, 1, 4));
  const Track moving{{-2, 0}, {1, 0}, 0.3};
  EXPECT_FALSE(occupied(point, moving, 1, 0.9));
  const auto clipped = occupied(point, moving, 1, 2);
  ASSERT_TRUE(clipped);
  EXPECT_DOUBLE_EQ(clipped->enter, 1);
  EXPECT_DOUBLE_EQ(clipped->leave, 2);
  const auto exiting = occupied(point, {{0, 0}, {1, 0}, 0.3}, 1, 4);
  ASSERT_TRUE(exiting);
  EXPECT_DOUBLE_EQ(exiting->enter, 0);
  EXPECT_DOUBLE_EQ(exiting->leave, 1);
}

TEST(Occupied, TangencyCountsAsContact) {
  const auto hit = occupied(Vec::Zero(), {{-2, 1}, {1, 0}, 0.3}, 1, 4);
  ASSERT_TRUE(hit);
  EXPECT_DOUBLE_EQ(hit->enter, 2);
  EXPECT_DOUBLE_EQ(hit->leave, 2);
  EXPECT_FALSE(occupied(Vec::Zero(), {{-2, 1.01}, {1, 0}, 0.3}, 1, 4));
}

TEST(Frame, EmptySnapshotIsDistinctFromMissingStaleOrFutureData) {
  Settings c;
  c.level = 2;
  auto run = [&](const Frame& f) {
    return evaluate(c, f, 10, cruising, 0, straight, {}, 0.5, c.step);
  };
  EXPECT_TRUE(run(observe(10, {}, {})).valid);
  for (const auto& f : {Frame{}, observe(9.69, {}, {}), observe(10.03, {}, {})}) {
    const Result r = run(f);
    EXPECT_FALSE(r.valid);
    EXPECT_EQ(r.reason, "stale");
    EXPECT_FALSE(canWait(c, f, 10, stopped, 0, {}));
  }
}

TEST(Frame, AssociationIgnoresOrderAndRejectsAmbiguousMatches) {
  const Track a{{0, 0}, {1, 0}, 0.3}, b{{3, 0}, {0, 0}, 0.3};
  const Track updated{{0.1, 0}, {1.1, 0}, 0.3};
  const Frame f = observe(10.1, {b, updated}, observe(10, {a, b}, {}));
  ASSERT_EQ(f.accelerations.size(), 2u);
  EXPECT_TRUE(f.accelerations[0].isZero());
  EXPECT_NEAR(f.accelerations[1].x(), 0.55, 1e-9);
  std::vector<Track> predicted;
  f.predict(11.1, predicted);
  ASSERT_EQ(predicted.size(), 2u);
  // Acceleration ends after 0.6 s, followed by 0.4 s at constant speed.
  EXPECT_NEAR(predicted[1].velocity.x(), 1.1 + 0.55 * 0.6, 1e-9);
  EXPECT_NEAR(predicted[1].position.x(), 0.1 + 1.1 + 0.55 * 0.6 * 0.7, 1e-9);
  const auto ambiguous = observe(10.1, {updated}, observe(10, {a, a}, {}));
  EXPECT_TRUE(ambiguous.accelerations.at(0).isZero());
  const auto split = observe(10.1, {updated, updated}, observe(10, {a}, {}));
  EXPECT_TRUE(split.accelerations.at(0).isZero());
  EXPECT_TRUE(split.accelerations.at(1).isZero());
}

TEST(Frame, BrakingPredictionStopsWithoutReversing) {
  const Frame f{10, {{{0, 0}, {0.2, 0}, 0.3}}, {{-1, 0}}};
  std::vector<Track> predicted;
  f.predict(12, predicted);
  ASSERT_EQ(predicted.size(), 1u);
  EXPECT_NEAR(predicted[0].position.x(), 0.02, 1e-9);
  EXPECT_TRUE(predicted[0].velocity.isZero(1e-9));
}

TEST(Waiting, RecentCrossingPredictsRiskBeforeObjectStartsReturning) {
  Settings cfg;
  // Regression for a diagonal crossing at the edge of the stopping point.
  const Frame earlier=observe(10, {{{10.4,0.},{.3,-1.4},.3}}, {});
  const Frame paused=observe(14.8, {{{11.1,-3.2},{0,0},.3}}, {});
  const State car{{10.99,0.03},0,0};
  EXPECT_TRUE(canWait(cfg,paused,14.8,car,0,{}));
  const double advance=crossingExit(cfg,earlier,paused,car);
  EXPECT_GT(advance,0.15);
  EXPECT_LT(advance,0.35);
  EXPECT_EQ(crossingExit(cfg,earlier,paused,{{11.34,0.03},0,0}),0.);
  EXPECT_EQ(crossingExit(cfg,earlier,paused,{{10.2,0.03},0,0}),0.);
  EXPECT_EQ(crossingExit(cfg,earlier,paused,{{10.99,0.03},M_PI/2,0}),0.);
  EXPECT_EQ(crossingExit(cfg,earlier,observe(17,paused.tracks,{}),car),0.);
  EXPECT_EQ(crossingExit(cfg,earlier,observe(14.8,{},{}),car),0.);
  EXPECT_EQ(crossingExit(cfg,earlier,observe(14.8,{{{13,-3.2},{0,0},.3}},{}),car),0.);
}

TEST(Waiting, TimedForecastChecksBetweenSamplesAndRejectsExtrapolation) {
  Settings c;
  auto f=observe(10,{{{0,-3},{0,0},0.35}},{});
  auto grid=std::make_shared<Forecast>();
  grid->stamp=10.;
  grid->step=.1;
  grid->count=1;
  for (int i=0;i<=60;++i)
    grid->samples.push_back({{0,-3+std::max(0.,.1*i-2.)},{0,i>20?1.:0.},.35});
  f.forecast=grid;
  EXPECT_TRUE(canWait(c,f,10,stopped,0.,{}));
  c.horizon=5.5;
  EXPECT_FALSE(canWait(c,f,10,stopped,0.,{}));
  std::vector<Track> out;
  ASSERT_TRUE(grid->sample(13.55,out));
  EXPECT_NEAR(out.front().position.y(),-1.45,1.e-8);
  EXPECT_FALSE(grid->sample(16.1,out));
  EXPECT_FALSE(grid->sample(9.9,out));
  EXPECT_FALSE(canWait(c,f,11,stopped,0.,{}));
}

TEST(Sweep, CrossingBetweenClearEndpointsAndSnapshotAge) {
  Settings c;
  c.level = 1;
  c.uncertainty = c.safety_time = 0;
  const auto f = observe(10, {{{-1, 0}, {2, 0}, 0.35}}, {});
  const double radius = c.barrier.safety_scale * (c.barrier.robot_radius + 0.35);
  const auto r = evaluate(c, f, 10, stopped, 0, rest, {}, 1, 1);
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, "window");
  EXPECT_NEAR(r.min_gap, -radius, 1e-9);
  EXPECT_NEAR(r.first_conflict, (1 - radius) / 2, 1e-9);
  EXPECT_TRUE(evaluate(c, f, 10, stopped, 0, rest, {}, 0.1, 0.1).valid);
  EXPECT_FALSE(evaluate(c, f, 10.2, stopped, 0, rest, {}, 0.1, 0.1).valid);
}

TEST(Sweep, ChecksStaticWallBetweenClearEndpoints) {
  Settings c;
  c.level = 1;
  const auto wall = [](const Vec& p) { return std::abs(p.x() - 0.5); };
  const auto r = evaluate(c, observe(10, {}, {}), 10, cruising, 0, straight, wall, 1, 1);
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, "static");
}

TEST(StopTail, BrakingDistanceAndStationaryDwellMustBothBeClear) {
  Settings c;
  c.level = 2;
  const auto empty = observe(10, {}, {});
  const auto wall = [](const Vec& p) { return std::abs(p.x() - 1.0); };
  EXPECT_TRUE(canWait(c, empty, 10, stopped, 0, wall));
  EXPECT_FALSE(canWait(c, empty, 10, {{0, 0}, 0, 1.5}, 0, wall));
  const auto crossing = observe(10, {{{0, 1.5}, {0, -1}, 0.3}}, {});
  EXPECT_FALSE(canWait(c, crossing, 10, stopped, 0, {}));
  c.horizon = 0.2;
  EXPECT_TRUE(canWait(c, crossing, 10, stopped, 0, {}));
  // Predict braking in the future without using that future time to
  // decide whether the sensor snapshot was fresh at the time of planning.
  EXPECT_FALSE(canWait(c, crossing, 10, stopped, 0, {}, 0.8));
  EXPECT_TRUE(canWait(c, crossing, 10, stopped, 0, {}, 3.0));
  EXPECT_FALSE(canWait(c, crossing, 10.5, stopped, 0, {}, 3.0));
}

TEST(StopTail, RejectsSafePrefixWithoutRoomToBrake) {
  Settings c;
  c.level = 2;
  const auto wall = [](const Vec& p) { return std::abs(p.x() - 0.7); };
  const auto run = [&](bool check_stop) {
    return evaluate(c, observe(10, {}, {}), 10, cruising, 0, straight, wall, 0.2, 0.04,
                    check_stop);
  };
  EXPECT_TRUE(run(false).valid);
  const auto checked = run(true);
  EXPECT_FALSE(checked.valid);
  EXPECT_EQ(checked.reason, "no_stop_tail");
}

TEST(Guide, EmptySnapshotUsesFullSpeedAndSkipsDuplicateWaypoints) {
  Settings c;
  c.level = 1;
  const auto empty = observe(10, {}, {});
  EXPECT_FALSE(guide(c, empty, 10, cruising, 0, {{0, 0, 0}}).valid);
  const auto r = guide(c, empty, 10, cruising, 0, {{0, 0, 0}, {1, 0, 0}, {4, 0, 0}});
  ASSERT_TRUE(r.valid);
  EXPECT_DOUBLE_EQ(r.scale, 1);
  EXPECT_NEAR(r.end.x(), c.horizon * c.nominal_speed, 1e-9);
}

// A compact lab model separates arrival timing from the steering test cases.
// Both crossings have finished by the end of the independent stop-tail check.
Settings passageSettings() {
  Settings c;
  c.level = 4;
  c.barrier.robot_radius = .08;
  c.barrier.k_mu = 4;
  c.barrier.alpha = 10;
  c.uncertainty = c.safety_time = 0;
  return c;
}

TEST(Passage, KeepClearSchedule) {
  const auto c = passageSettings();
  const auto f = observe(10, {{{.9, 1.35}, {0, 1}, .08}}, {});
  auto r = guide(c, f, 10, cruising, 0, {{4, 0, 0}});
  ASSERT_TRUE(r.valid);
  EXPECT_DOUBLE_EQ(r.scale, 1.);
  EXPECT_NEAR(r.end.x(), c.horizon, .02);
}

TEST(Passage, RollBehindCrossing) {
  auto c = passageSettings();
  const auto f = observe(10, {{{.9, -1.35}, {0, 1}, .08}, {{.9, -2.38}, {0, 1}, .08}}, {});
  // At x=.9 the three original arrival times are 1.23, 1.55 and 2.38 s.
  // Each overlaps a protection interval. Roll through between the two tracks.
  for (int level : {1, 2, 3}) {
    c.level = level;
    EXPECT_FALSE(guide(c, f, 10, stopped, 0, {{4, 0, 0}}).valid);
  }
  c.level = 4;
  const auto r = guide(c, f, 10, stopped, 0, {{4, 0, 0}});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_GT(r.scale, .4);
  EXPECT_LT(r.scale, .68);
  EXPECT_GT(r.min_gap, 0.);
  EXPECT_GT(r.end.x(), .9 + c.barrier.robot_radius);
  const auto late = observe(10, {{{.9, -1.35}, {0, 1}, .08}, {{.9, -2.1}, {0, 1}, .08}}, {});
  EXPECT_FALSE(guide(c, late, 10, stopped, 0, {{4, 0, 0}}).valid);
}

TEST(Passage, MergeAndRejectShortGap) {
  EXPECT_TRUE(openings({{1.8,2.4},{0.,1.2},{1.0,1.4}},2.4,.45).empty());
  EXPECT_TRUE(openings({{0.,1.4},{1.85,2.4}},2.4,.45).empty());
  EXPECT_TRUE(openings({{.2,.2}},.4,.25).empty());
  auto c = passageSettings();
  // The last track blocks the exit beyond the horizon.
  const auto f = observe(10, {{{.9, -1.35}, {0, 1}, .08}, {{.9, -1.45}, {0, 1}, .08},
                              {{.9, -1.9}, {0, 1}, .45}}, {});
  EXPECT_FALSE(guide(c, f, 10, stopped, 0, {{4, 0, 0}}).valid);
}

TEST(Passage, FollowWithoutClosing) {
  auto c = passageSettings();
  const auto a = observe(9.9, {{{1.345,0},{.55,0},.08}}, {});
  const auto front = observe(10., {{{1.4,0},{.55,0},.08}}, a);
  const auto r = guide(c, front, 10, cruising, 0, {{4,0,0}});
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_GT(r.scale,.4);
  EXPECT_LE(r.scale,.55);
  EXPECT_GT(r.min_gap,0.);
  EXPECT_GT(1.4+.55*c.horizon-r.end.x(), .168+.55*.2+.55*.55/3.);
  const auto stopped_front = observe(10., {{{.4,0},{0,0},.08}}, a);
  EXPECT_FALSE(guide(c, stopped_front, 10, cruising, 0, {{4,0,0}}).valid);
}

TEST(Passage, MatchedSpeedStillRequiresEmergencyGap) {
  Settings c;
  c.level=4;
  const auto before=observe(9.9,{{{.797,0},{.53,0},.30}},{});
  const auto live=observe(10.,{{{.85,0},{.53,0},.30}},before);
  const auto pace=[](double t) {return Pose{{.54*t,0.},0.,.54};};
  const State car{{0.,0.},0.,.54};
  auto timing=rebuildTiming(c,live,10.,car,{pace,false,{}});
  ASSERT_TRUE(timing);
  EXPECT_EQ(timing->leader,0);
  EXPECT_EQ(evaluateTiming(c,live,10.,car,0.,pace,{},2.4,.02,false,.25,*timing).reason,
            "following_gap");
}

TEST(Passage, StableFollowingCannotCloseAndMatchSpeedOnlyAtEnd) {
  auto c=passageSettings();
  c.level=1;
  const auto f=observe(10.,{{{1.4,0},{.55,0},.08}}, {});
  const auto pulse=[](double t) {
    return Pose{{.55*t+.1*std::clamp(t-.5,0.,.5),0},0,
                .55+(t>.5 && t<=1. ? .1 : 0.)};
  };
  const auto result=evaluateTiming(c,f,10.,{{0,0},0,.55},0,pulse,{},2.,.05,false,.25,
                                   {.55,{},0});
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason,"following_gap");
}

TEST(Passage, RebuildBeforeCommitUsesFreshGapAndLeader) {
  const auto c=passageSettings();
  const Track one{{1.,-1.},{0.,1.},.08}, two{{1.,-1.9},{0.,1.},.08};
  const auto f=observe(10.,{one,two},{});
  TimingRequest request{straight,false,Gate{{1.,0},{1.,0},.084,1.,{1.084,1.816},0.}};
  auto fresh=rebuildTiming(c,f,10.1,cruising,request);
  ASSERT_TRUE(fresh && fresh->crossing);
  EXPECT_NEAR(fresh->crossing->gap.leave,1.716,1.e-6);
  const auto slowed=[](double t){return Pose{{.61*t,0},0,.61};};
  auto nominal=c;
  nominal.level=1;
  EXPECT_FALSE(evaluateTiming(nominal,f,10.1,cruising,0,slowed,{},2.,.02,false,.25,*fresh).valid);
  request={straight,true,{}};
  const Track old{{1.345,0},{.55,0},.08}, front{{1.4,0},{.55,0},.08};
  const auto reordered=observe(10.,{one,front},observe(9.9,{old},{}));
  fresh=rebuildTiming(c,reordered,10.,cruising,request);
  ASSERT_TRUE(fresh);
  EXPECT_EQ(fresh->leader,1);
  const auto ambiguous=observe(10.,{front},observe(9.9,{old,old},{}));
  EXPECT_FALSE(rebuildTiming(c,ambiguous,10.,cruising,request));
  request={straight,false,{},.7};
  fresh=rebuildTiming(c,f,10.,cruising,request);
  ASSERT_TRUE(fresh);
  EXPECT_LE(fresh->stop_limit,.7);
  EXPECT_EQ(evaluateTiming(nominal,f,10.,cruising,0,slowed,{},1.,.02,false,.25,*fresh).reason,
            "approach_overrun");
}

TEST(Passage, SafeForecastCannotOverrideLiveConflict) {
  const auto c=passageSettings();
  const auto live=observe(10.,{{{1.,-1.},{0.,1.},.08}},{});
  auto guard=live;
  auto forecast=std::make_shared<Forecast>();
  forecast->stamp=10.;
  forecast->count=1;
  forecast->step=.1;
  forecast->samples.assign(26,{{1.,-1.},{0.,0.},.08});
  forecast->samples.front()=live.tracks.front();
  guard.forecast=forecast;
  auto preview=[&](const Frame& frame) {
    return evaluate(c,frame,10.,cruising,0,straight,{},2.,.01,true,.25);
  };
  ASSERT_TRUE(preview(guard).valid);
  EXPECT_FALSE(checkedPreview(live,guard,true,preview).valid);
  auto veto=[&](const Frame& frame) {
    Result r;
    r.valid=!frame.forecast;
    return r;
  };
  EXPECT_FALSE(checkedPreview(live,guard,true,veto).valid);
  EXPECT_TRUE(checkedPreview(live,guard,false,veto).valid);
}

TEST(Passage, BrakeBeforeUnresolvedCrossing) {
  Settings c;
  c.level=4;
  c.barrier.yaw_rate_weight=100.;
  const State car{{0.,0.},0,.4};
  const auto f=observe(10.,{{{2.25,-1.125},{0.,.5},.3}}, {});
  const auto braking=timings(c,f,10.,car,[](double k) {
    return [k](double t) { return Pose{{k*t,0},0,k}; };
  },c.horizon);
  ASSERT_GT(braking.size(),3u);
  EXPECT_LE(braking.size(),5u);
  EXPECT_FALSE(braking.back().crossing);
  EXPECT_LT(braking.back().scale*c.horizon+.5*std::pow(braking.back().scale,2)/c.limits.max_acc,
            2.25-c.barrier.robot_radius);
}

TEST(Passage, FilteredProgressAndStopBeforeGate) {
  Settings c;
  c.level=4;
  c.barrier.yaw_rate_weight=100.;
  const auto f=observe(10,{{{2.3,-.8},{0,.5},.3}}, {});
  const auto r=guide(c,f,10,cruising,0,{{4,0,0}});
  c.level=3;
  const auto baseline=guide(c,f,10,cruising,0,{{4,0,0}});
  ASSERT_TRUE(r.valid && baseline.valid);
  EXPECT_DOUBLE_EQ(baseline.scale,.4);
  EXPECT_GT(r.scale,baseline.scale);
  EXPECT_GT(r.end.x(),baseline.end.x());
  EXPECT_GT(r.min_gap,0.);
  EXPECT_LT(r.seconds,baseline.seconds);
}

TEST(Passage, AmbiguousAndCrossingTracksCannotAuthorizeFollowing) {
  const auto c=passageSettings();
  const Track prior{{1.345,0},{.55,0},.08};
  const Track now{{1.4,0},{.55,0},.08};
  auto f=observe(10,{now},observe(9.9,{prior,prior},{}));
  EXPECT_FALSE(approaching(c,f,10,cruising,straight,c.horizon));
  f=observe(10,{now},observe(9.9,{prior},{}));
  EXPECT_TRUE(approaching(c,f,10,cruising,straight,c.horizon));
  EXPECT_FALSE(approaching(c,f,10.4,cruising,straight,c.horizon));
  const auto schedule=[](double k) {
    return [k](double t) { return Pose{{k*t,0},0,k}; };
  };
  for (const Vec& velocity:{Vec(-.55,0),Vec(.55,.3)}) {
    const Track t{{1.4,0},velocity,.08};
    f=observe(10,{t},observe(9.9,{{t.position-.1*velocity,velocity,.08}},{}));
    for (const auto& opt:timings(c,f,10,cruising,schedule,c.horizon))
      EXPECT_EQ(opt.leader,-1);
  }
}

TEST(Passage, TurnPreferenceCannotDiscardAValidOriginal) {
  for (bool changed:{true,false}) for (bool allowed:{true,false}) {
    int candidates=0;
    const bool ok=tryTurn([&](bool* replaced) {
      ++candidates;
      if (replaced) {
        *replaced=changed;
        return false;
      }
      return true;
    },[&] {return allowed;});
    EXPECT_EQ(ok,changed && allowed);
    EXPECT_EQ(candidates,ok?2:1);
  }
  int accepted=0;
  EXPECT_TRUE(tryTurn([&](bool* replaced) {
    ++accepted;
    *replaced=true;
    return true;
  },[] {return true;}));
  EXPECT_EQ(accepted,1);
}

TEST(Passage, DeadlineCancelsSearchAndSweep) {
  auto c=passageSettings();
  int calls=0;
  const auto f=observe(10,{{{.9,-1.35},{0,1},.08}}, {});
  c.should_stop=[&] { return ++calls>=3; };
  const auto r=guide(c,f,10,stopped,0,{{4,0,0}});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason,"deadline");
  EXPECT_FALSE(canWait(c,f,10,stopped,0,{}));
  EXPECT_EQ(evaluate(c,f,10,cruising,0,straight,{},1.,.02).reason,"deadline");
}

TEST(Passage, RepeatedPositionUsesOwnArcCoordinate) {
  auto c=passageSettings();
  c.horizon=4.;
  const auto f=observe(10.,{{{1.,-3.},{0.,1.},.08}},{});
  // Same crossing at t = 1 (eastbound) and t = 3 (westbound).
  const auto candidates=timings(c,f,10.,cruising,[](double k) {
    return [k](double t) {
      return Pose{{2.-std::abs(2.-k*t),0},k*t<2 ? 0. : M_PI,k};
    };
  },4.);
  ASSERT_GT(candidates.size(),3u);
  ASSERT_TRUE(candidates[3].crossing);
  EXPECT_NEAR(candidates[3].crossing->arc,3.,1.e-7);
  EXPECT_LT(candidates[3].crossing->tangent.x(),0.);
  EXPECT_GT(candidates[3].crossing->gap.enter,3.);
}

TEST(Passage, FilteredVehicleMustClearBeforeGapCloses) {
  auto c=passageSettings();
  const auto f=observe(10.,{},{});
  const Timing timing{.6,Gate{{1.,0},{1.,0},.084,1.,{.6,1.2},0.}};
  c.level=1;
  EXPECT_TRUE(evaluateTiming(c,f,10.,stopped,0,straight,{},2.,.02,false,.25,timing).valid);
  c.level=4;
  // From rest at 1.5 m/s², even maximum acceleration cannot clear x=1.084
  // before 1.2 seconds. The nominal reference alone would allow passage.
  const auto r=evaluateTiming(c,f,10.,stopped,0,straight,{},2.,.01,true,.25,timing);
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason,"missed_gap");
}

TEST(Rollout, ReservePenaltyChangesScoreWithoutChangingControl) {
  Settings c;
  const auto f = observe(10, {{{2, -1}, {0, 0.2}, 0.25}}, {});
  auto run = [&]() { return evaluate(c, f, 10, cruising, 0, straight, {}, 0.4, 0.04); };
  c.level = 2;
  const auto filtered = run();
  c.level = 3;
  c.reserve = 100;
  const auto margin = run();
  ASSERT_TRUE(filtered.valid) << filtered.reason;
  ASSERT_TRUE(margin.valid) << margin.reason;
  EXPECT_TRUE(std::isfinite(margin.min_budget));
  EXPECT_TRUE(filtered.end.isApprox(margin.end));
  EXPECT_NEAR(margin.low_reserve, 0.4, 1e-9);
  EXPECT_NEAR(margin.seconds - filtered.seconds, c.reserve_weight * 0.4, 1e-9);
}
}  // namespace
}  // namespace fast_planner::spacetime

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
