#include <gtest/gtest.h>

#include <path_searching/risk_aware_path_selector.h>

#include <cmath>
#include <limits>

namespace fast_planner {
namespace {

std::vector<PathSelectionCandidate> makeReliabilityCandidates() {
  PathSelectionCandidate low_reliability;
  low_reliability.path = {Eigen::Vector3d(0.0, 0.0, 0.0),
                          Eigen::Vector3d(1.0, 0.0, 0.0)};
  low_reliability.length = 1.0;
  low_reliability.risk = 1.0;
  low_reliability.prs_score = 0.1;

  PathSelectionCandidate high_reliability = low_reliability;
  high_reliability.prs_score = 0.9;
  return {low_reliability, high_reliability};
}

TEST(PathReliabilityRankingTest, RewardsHigherPrsWhenEnabled) {
  RiskAwarePathSelector::Parameters parameters;
  parameters.reliability_enabled = true;
  parameters.lambda_length = 1.0;
  parameters.lambda_risk = 1.0;
  parameters.lambda_prs = 1.0;
  parameters.orientation_tie_threshold = 0.0;
  RiskAwarePathSelector selector(parameters);

  const PathSelectionResult result =
      selector.selectBestPath(makeReliabilityCandidates(), 0.0);

  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.best_index, 1U);
  EXPECT_NEAR(result.prs_score, 0.9, 1e-12);
  EXPECT_TRUE(result.reliability_enabled);
}

TEST(PathReliabilityRankingTest, IgnoresPrsAndUsesLegacyRankingWhenDisabled) {
  RiskAwarePathSelector::Parameters parameters;
  parameters.reliability_enabled = false;
  parameters.orientation_tie_threshold = 0.0;
  RiskAwarePathSelector selector(parameters);

  const PathSelectionResult result =
      selector.selectBestPath(makeReliabilityCandidates(), 0.0);

  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.best_index, 0U);
  EXPECT_DOUBLE_EQ(result.prs_score, 0.0);
  EXPECT_FALSE(result.reliability_enabled);
}

TEST(PathReliabilityRankingTest, SkipsInfeasibleRisk) {
  RiskAwarePathSelector selector;
  auto candidates = makeReliabilityCandidates();
  candidates[0].risk = std::numeric_limits<double>::infinity();

  const PathSelectionResult result = selector.selectBestPath(candidates, 0.0);

  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.best_index, 1U);
}

TEST(PathReliabilityRankingTest, ReportsFailureWhenAllRisksAreInfeasible) {
  RiskAwarePathSelector selector;
  auto candidates = makeReliabilityCandidates();
  for (auto& candidate : candidates) {
    candidate.risk = std::numeric_limits<double>::infinity();
  }

  EXPECT_FALSE(selector.selectBestPath(candidates, 0.0).success);
}

PathSelectionCandidate route(std::uint64_t id, double midpoint_y, double risk) {
  PathSelectionCandidate c;
  c.topology_id = id;
  c.path = {{0., 0., 0.}, {5., midpoint_y, 0.}, {10., 0., 0.}};
  c.length = 2.0 * std::hypot(5.0, midpoint_y);
  c.risk = risk;
  return c;
}

TEST(TemporalRanking, FixedCostInSecondsIsIndependentOfOtherRoutes) {
  RiskAwarePathSelector::Parameters p;
  p.reliability_enabled = true;
  p.lambda_length = 2.0;
  p.lambda_risk = 1.0;
  p.lambda_prs = 0.5;
  p.nominal_speed = 2.0;
  p.high_risk_threshold = 15.0;
  RiskAwarePathSelector selector(p);
  std::vector<PathSelectionCandidate> routes = {route(1, 0.0, 12.), route(2, 0.2, 1.)};
  routes[1].prs_score = 0.8;
  EXPECT_EQ(selector.selectGuidePath(routes, 0., false).best_index, 0U);
  selector.setTemporalEvaluator([](auto, const auto&) { return 0.25; });
  const auto selected = selector.selectGuidePath(routes, 0., false);
  ASSERT_TRUE(selected.success);
  EXPECT_EQ(selected.best_index, 1U);
  EXPECT_NEAR(selected.cost, (routes[1].length - 10.) / 2. + 2. / 15. + 0.1 + 0.25, 1e-9);
  routes.push_back(route(3, 50., 0.));
  selector.beginCycle();
  const auto with_outlier = selector.selectGuidePath(routes, 0., false);
  EXPECT_EQ(with_outlier.best_index, selected.best_index);
  EXPECT_DOUBLE_EQ(with_outlier.cost, selected.cost);
  selector.setTemporalEvaluator({});
  routes.pop_back();
  EXPECT_EQ(selector.selectGuidePath(routes, 0., false).best_index, 0U);
}

TEST(TemporalRanking, InvalidTimingNeverFallsBackToFirstRoute) {
  RiskAwarePathSelector selector;
  std::vector<PathSelectionCandidate> routes = {
      route(1, 0., 0.), route(2, 1., 0.), route(3, -1., 0.),
      route(4, 0., std::numeric_limits<double>::infinity())};
  selector.setTemporalEvaluator([](std::uint64_t id, const auto&) {
    if (id == 1) return std::numeric_limits<double>::quiet_NaN();
    if (id == 2) return std::numeric_limits<double>::infinity();
    return id == 3 ? -1.0 : 0.0;
  }, 4);
  EXPECT_FALSE(selector.selectGuidePath(routes, 0., false).success);
  selector.setTemporalEvaluator([](auto, const auto&) { return 0.0; }, 0);
  EXPECT_FALSE(selector.selectGuidePath(routes, 0., false).success);
}

TEST(TemporalRanking, ReservesCurrentAndSharesBudgetAcrossRetries) {
  RiskAwarePathSelector selector;
  std::vector<PathSelectionCandidate> routes = {
      route(1, 0., 0.), route(2, 1., 0.), route(3, 2., 0.)};
  routes[2].is_keep = true;
  std::vector<std::uint64_t> evaluated;
  selector.setTemporalEvaluator([&](std::uint64_t id, const auto&) {
    evaluated.push_back(id);
    return id == 1 ? 2.0 : 0.0;
  }, 2);
  const auto first = selector.selectGuidePath(routes, 0., true);
  ASSERT_TRUE(first.success);
  EXPECT_EQ(first.best_index, 2U);
  EXPECT_EQ(evaluated, (std::vector<std::uint64_t>{3, 1}));
  EXPECT_TRUE(selector.excludeTemporalCandidate(3));
  const auto retry = selector.selectGuidePath(routes, 0., true);
  ASSERT_TRUE(retry.success);
  EXPECT_EQ(retry.best_index, 0U);
  EXPECT_TRUE(selector.excludeTemporalCandidate(1));
  EXPECT_FALSE(selector.selectGuidePath(routes, 0., true).success);
  EXPECT_EQ(evaluated.size(), 2U);
  selector.beginCycle();
  EXPECT_EQ(selector.selectGuidePath(routes, 0., true).best_index, 2U);
  EXPECT_EQ(evaluated.size(), 4U);
}

TEST(TemporalRanking, BaselineCanTakeASlightlyFasterDetour) {
  RiskAwarePathSelector selector;
  auto routes = std::vector<PathSelectionCandidate>{route(1, 0., 0.), route(2, .25, 0.)};
  routes[0].is_keep = true;
  selector.setTemporalEvaluator([](std::uint64_t id, const auto&) {
    return id == 1 ? 1.0 : .92;
  });
  const auto result = selector.selectGuidePath(routes, 0., true);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.best_index, 1u);
}

TEST(TemporalRanking, AppliesTcbsHysteresisToTemporalCosts) {
  RiskAwarePathSelector selector;
  selector.enableTCBSHysteresis(0.15);
  std::vector<PathSelectionCandidate> routes = {route(1, 0., 0.), route(2, 0., 0.)};
  routes[0].is_keep = true;
  double alternative = 0.85;
  selector.setTemporalEvaluator([&](std::uint64_t id, const auto&) {
    return id == 1 ? 1.0 : alternative;
  });
  const auto keep = selector.selectGuidePath(routes, 0., true);
  EXPECT_EQ(keep.decision, TCBSPendingDecision::KEEP);
  EXPECT_EQ(keep.best_index, 0U);
  alternative = 0.84;
  selector.beginCycle();
  const auto change = selector.selectGuidePath(routes, 0., true);
  EXPECT_EQ(change.decision, TCBSPendingDecision::SWITCH);
  EXPECT_EQ(change.best_index, 1U);
  EXPECT_TRUE(selector.excludeTemporalCandidate(1));
  EXPECT_EQ(selector.selectGuidePath(routes, 0., true).decision, TCBSPendingDecision::FORCE_SWITCH);
  selector.beginCycle();
  EXPECT_EQ(selector.selectGuidePath(routes, 0., true).decision, TCBSPendingDecision::SWITCH);
}

TEST(TemporalRanking, PreservesTcbsBottleneckWhenTemporalModeIsOff) {
  RiskAwarePathSelector selector;
  selector.enableTCBSHysteresis(0.15);
  std::vector<PathSelectionCandidate> routes = {route(1, 0., 2.), route(2, 0., 1.8)};
  routes[0].is_keep = true;
  const auto keep = selector.selectGuidePath(routes, 0., true);
  EXPECT_EQ(keep.decision, TCBSPendingDecision::KEEP);
  EXPECT_DOUBLE_EQ(keep.cost, 0.4);
  routes[0].risk = routes[1].risk = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(selector.selectGuidePath(routes, 0., true).success);
}

TEST(TopologyStability, KeepsCurrentUntilGainExceedsThreshold) {
  ros::Time::init();
  RiskAwarePathSelector selector;
  auto candidates = makeReliabilityCandidates();
  candidates[0].topology_id = 11;
  candidates[0].path_cost = 1.0;
  candidates[1].topology_id = 22;
  candidates[1].path_cost = 0.85;

  EXPECT_EQ(selector.selectStablePath(candidates).best_index, 1U);
  EXPECT_EQ(selector.currentTopologyId(), 0U);
  selector.commitTopology(11);
  const PathSelectionResult keep = selector.selectStablePath(candidates);
  EXPECT_EQ(keep.best_index, 0U);
  EXPECT_STREQ(keep.switch_decision, "KEEP");
  EXPECT_NEAR(keep.gain, 0.05, 1e-9);

  candidates[1].path_cost = 0.8;
  const PathSelectionResult boundary = selector.selectStablePath(candidates);
  EXPECT_EQ(boundary.best_index, 0U);
  EXPECT_STREQ(boundary.switch_decision, "KEEP");
  EXPECT_LE(boundary.gain, 0.1);

  candidates[1].path_cost = 0.7;
  const PathSelectionResult change = selector.selectStablePath(candidates);
  EXPECT_EQ(change.best_index, 1U);
  EXPECT_STREQ(change.switch_decision, "SWITCH");
  EXPECT_NEAR(change.gain, 0.2, 1e-9);
  EXPECT_EQ(selector.currentTopologyId(), 11U);
}

TEST(TopologyStability, ForcesSwitchWhenCurrentCandidateIsMissing) {
  ros::Time::init();
  RiskAwarePathSelector selector;
  selector.commitTopology(11);
  auto candidates = makeReliabilityCandidates();
  candidates[0].topology_id = 22;
  candidates[0].path_cost = 2.0;
  candidates[1].topology_id = 33;
  candidates[1].path_cost = 1.0;

  const PathSelectionResult result = selector.selectStablePath(candidates);

  EXPECT_EQ(result.best_index, 1U);
  EXPECT_STREQ(result.switch_decision, "FORCE_SWITCH");
  selector.commitTopology(33);
  EXPECT_EQ(selector.currentTopologyId(), 33U);
  selector.resetTopology();
  EXPECT_EQ(selector.currentTopologyId(), 0U);
}

}  // namespace
}  // namespace fast_planner
