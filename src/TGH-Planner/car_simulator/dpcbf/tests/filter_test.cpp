#include <dpcbf/core.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

namespace dpcbf {
namespace {
TEST(Dpcbf, OdomExtrapolationHandlesTurningAndReverse) {
  const State start{{0, 0}, 0, -1.0};
  auto straight = advanceArc(start, -0.2, 0);
  EXPECT_NEAR(straight.position.x(), -0.2, 1.e-12);
  EXPECT_EQ(straight.speed, start.speed);
  auto turn = advanceArc(start, -M_PI/2, M_PI/2);
  EXPECT_NEAR(turn.position.x(), -1., 1.e-12);
  EXPECT_NEAR(turn.position.y(), -1., 1.e-12);
  EXPECT_NEAR(turn.yaw, M_PI/2, 1.e-12);
}

TEST(Dpcbf, MatchesSafeControlBicycleBarrierAndMovingObstacleDrift) {
  // Reference values from agent_barrier and cbf_qp.py (TGH yaw rate input).
  Parameters p;
  p.robot_radius = 0.3;
  State state{{0.3, -0.4}, 0.5, 1.2};
  Track track{{2.5, 1.0}, {-0.3, 0.7}, 0.4};
  auto b = barrier(p, state, track);
  ASSERT_TRUE(b);
  EXPECT_NEAR(b->h, -0.4977887679275117, 1e-10);
  EXPECT_NEAR(b->constraint.normal.x(), -1.0217182587644, 1e-10);
  EXPECT_NEAR(b->constraint.normal.y(), -0.2071713274617, 1e-10);
  EXPECT_NEAR(b->constraint.offset, -0.7060932947213692, 1e-10);
  auto u = filter(p, state, {track}, {0.5, 0.3}, {-1.5, -2}, {1.5, 2});
  ASSERT_TRUE(u);
  EXPECT_NEAR(u->x(), -0.7024750362435, 1e-10);
  EXPECT_NEAR(u->y(), 0.0561770602011, 1e-10);
}

TEST(Dpcbf, SamePositionDifferentSpeed) {
  const State state{{0, 0}, 0, 1};
  const Track approaching{{3, 0}, {-0.2, 0}, 0.3};
  const Track receding{{3, 0}, {1, 0}, 0.3};
  auto run = [&](const std::vector<Track>& tracks) {
    return filter({}, state, tracks, {0.2, 0}, {-1.5, -2}, {1.5, 2});
  };
  const auto braking = run({receding, approaching});
  ASSERT_TRUE(braking);
  EXPECT_LT(braking->x(), -0.9);
  const auto nominal = run({receding});
  ASSERT_TRUE(nominal);
  EXPECT_DOUBLE_EQ(nominal->x(), 0.2);
  EXPECT_FALSE(run({{{0, 0}, {0, 0}, 0.4}}));
  EXPECT_FALSE(run({{{1, 0}, {-2, 0}, 0.4}}));
}

TEST(Dpcbf, SteeringWeightPreservesBarrierAndBounds) {
  Parameters p;
  const State car{{0.3, -0.4}, 0.5, 1.2};
  const Track crossing{{2.5, 1.0}, {-0.3, 0.7}, 0.4};
  const Vec ref(0.5, 0.3);
  const auto run = [&]() {
    return filter(p, car, {crossing}, ref, {-1.5, -0.2}, {1.5, 0.25});
  };
  const auto baseline = run();
  p.yaw_rate_weight = 9.0;
  const auto weighted = run();
  const auto b = barrier(p, car, crossing);
  ASSERT_TRUE(baseline && weighted && b);
  EXPECT_LT(weighted->x(), baseline->x());
  EXPECT_GT(weighted->y(), baseline->y());
  EXPECT_NEAR(weighted->y(), 0.25, 1e-9);
  EXPECT_NEAR(b->constraint.normal.dot(*weighted) + b->constraint.offset, 0.0, 1e-9);
}

TEST(Dpcbf, IntersectingAndParallelConstraints) {
  std::vector<Constraint> c{{{1, 0}, 0}, {{1, 1}, -1}, {{0, -1}, 0.3}};
  auto u = project({-1, -1}, c);
  ASSERT_TRUE(u);
  EXPECT_NEAR(u->x(), 0.7, 1e-10);
  EXPECT_NEAR(u->y(), 0.3, 1e-10);
  c.push_back({{0, 1}, -0.4});
  EXPECT_FALSE(project({0, 0}, c));
  EXPECT_FALSE(project({0, 0}, {{{0, 0}, -1}}));
}

TEST(Dpcbf, JointMarginAndCorrectionBudget) {
  const State state{{0, 0}, 0, 1};
  const Track front{{3, 0}, {0, 0}, 0.35};
  const Track rear{{-3, 0}, {2, 0}, 0.35};
  // Along the x axis both barriers have the same negative offset and
  // opposite normals. Their individual feasible sets do not intersect.
  const auto b = barrier({}, state, front);
  ASSERT_TRUE(b);
  const double offset = b->constraint.offset;
  ASSERT_NEAR(offset, -0.80641406417, 1e-9);
  for (double budget : {0.0, 0.25, 1.0, 4.0}) {
    const auto step = preview({}, {}, state, {front}, {0, 0}, 0, 0.01, budget);
    ASSERT_TRUE(step.feasible);
    EXPECT_STREQ(step.reason, "corrected");
    EXPECT_NEAR(step.cost, offset * offset, 1e-9);
    EXPECT_NEAR(step.applied_margin, 0.0, 1e-9);
    EXPECT_NEAR(step.margin, offset + 1.5, 2e-6);
    EXPECT_NEAR(step.budget_margin, offset + std::min(std::sqrt(budget), 1.5), 2e-6);
  }
  const auto joint = preview({}, {}, state, {front, rear}, {0, 0}, 0, 0.01);
  EXPECT_FALSE(joint.feasible);
  EXPECT_STREQ(joint.reason, "infeasible");
  EXPECT_TRUE(std::isinf(joint.cost));
  EXPECT_NEAR(joint.margin, offset, 2e-6);
  EXPECT_NEAR(joint.budget_margin, offset, 2e-6);
}

TEST(Dpcbf, StoppedBicycleAndOverlap) {
  const State state{{0, 0}, 0, 0};
  // With v=0 a directly lateral approach has zero control derivative.
  const auto blocked = preview({}, {}, state, {{{0, 3}, {0, -1}, 0.35}},
                               {1, 0}, 0, 0.01);
  EXPECT_FALSE(blocked.feasible);
  EXPECT_STREQ(blocked.reason, "infeasible");
  EXPECT_NEAR(blocked.margin, -0.80641406417, 1e-9);
  const auto close = preview({}, {}, state, {{{0, 0.4}, {0, 0}, 0.35}},
                             {1, 0}, 0, 0.01);
  EXPECT_FALSE(close.feasible);
  EXPECT_STREQ(close.reason, "overlap");
  EXPECT_NEAR(close.min_clearance, -0.335, 1e-12);
  const auto start = preview({}, {}, state, {}, {1, 0}, 0, 0.1, 1, 0.5);
  ASSERT_TRUE(start.feasible);
  EXPECT_DOUBLE_EQ(start.control.y(), 0);
  EXPECT_DOUBLE_EQ(start.steering, 0.25);
  EXPECT_NEAR(start.next.yaw, 0.005 * std::tan(0.25) / 0.5, 1e-12);
  EXPECT_TRUE(std::isinf(start.margin));
}

TEST(Dpcbf, ReverseSteeringSlewAndDirectionChange) {
  const State reverse{{0, 0}, 0, -1};
  const auto step = preview({}, {}, reverse, {}, {0, -1.5}, 0.1, 0.01);
  ASSERT_TRUE(step.feasible);
  EXPECT_NEAR(step.steering, 0.125, 1e-12);
  EXPECT_NEAR(step.control.y(), -2 * std::tan(0.125), 1e-12);
  EXPECT_LT(step.next.yaw, 0);
  EXPECT_LT(step.next.position.x(), 0);
  const auto brake = preview({}, {}, {{0, 0}, 0, -0.01}, {}, {1.5, 0}, 0, 0.01);
  ASSERT_TRUE(brake.feasible);
  EXPECT_DOUBLE_EQ(brake.next.speed, 0);
  Limits diff;
  diff.bicycle = false;
  const auto rotate = preview({}, diff, brake.next, {}, {0, 0.7}, 0, 0.01);
  ASSERT_TRUE(rotate.feasible);
  EXPECT_NEAR(rotate.next.yaw, 0.007, 1e-12);
  EXPECT_DOUBLE_EQ((rotate.next.position - brake.next.position).norm(), 0);
}

TEST(Dpcbf, PreviewMatchesBoundedFilterWithoutMarginSearch) {
  Parameters p;
  p.yaw_rate_weight = 9;
  const State car{{0, 0}, 0, 1};
  const Track crossing{{2, 1}, {0, -0.5}, 0.35};
  const double bound = 2 * std::tan(0.025);
  const auto expected = filter(p, car, {crossing}, {0.5, 0}, {-1.5, -bound}, {1.5, bound});
  const auto fast = preview(p, {}, car, {crossing}, {0.5, 0}, 0, 0.01, 1, 0, false);
  ASSERT_TRUE(fast.feasible && expected);
  EXPECT_NEAR((fast.control - *expected).norm(), 0.0, 1e-10);
  EXPECT_NEAR(fast.steering, -0.025, 1e-10);
  EXPECT_TRUE(std::isnan(fast.margin));
  EXPECT_NEAR(fast.applied_margin, 0, 1e-9);
}

TEST(Dpcbf, CrossingClosedLoop) {
  // The two centers would coincide at t=3 without a correction.
  Parameters p;
  State car{{0, 0}, 0, 1.5};
  Track crossing{{4.5, -2.4}, {0, 0.8}, 0.35};
  double minimum = 10.0;
  constexpr double dt = 0.01;
  for (int i = 0; i < 600; ++i) {
    const double limit = car.speed * 2.0;  // 45 degrees, 0.5 m wheelbase
    const Vec nominal(std::clamp(3.0 * (1.5 - car.speed), -1.5, 1.5), -2 * car.yaw);
    auto u = filter(p, car, {crossing}, nominal,
                    {std::max(-1.5, -car.speed / dt), -limit}, {1.5, limit});
    ASSERT_TRUE(u) << "step " << i;
    car.position += dt * car.speed * Vec(std::cos(car.yaw), std::sin(car.yaw));
    car.yaw += dt * u->y();
    car.speed += dt * u->x();
    crossing.position += dt * crossing.velocity;
    minimum = std::min(minimum, (car.position - crossing.position).norm());
  }
  EXPECT_GT(minimum, p.safety_scale * (p.robot_radius + crossing.radius));
  EXPECT_GT(car.position.x(), 5);
}
}  // namespace
}  // namespace dpcbf

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
