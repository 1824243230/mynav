#include <path_searching/risk_aware_path_selector.h>
#include <path_searching/topo_prm.h>

#include <gtest/gtest.h>

#include <limits>

namespace fast_planner {

// Seed a scored route without creating a ROS node or a map. Identical paths
// exercise the same common-prefix fast path as a rolling update.
class TopologyDeadlineTest : public ::testing::Test {
 protected:
  std::vector<Eigen::Vector3d> guide;
  TopologyPRM topology;

  void SetUp() override {
    topology.resolution_=.1;
    for (int i=0; i<16; ++i) guide.emplace_back(i, 0., 0.);
    topology.path_container_back_.emplace_back(guide, 15.);
    route().path_id=7;
    route().state=TopoPath::VALID;
    topology.pending_path_id_=7;
  }
  TopoPath& route() { return topology.path_container_back_.front(); }
  void enableTCBS() { topology.risk_aware_path_selector_->enableTCBSHysteresis(.1); }
  bool unchanged() const {
    return topology.last_best_path_.empty() && topology.pendingPathId()==7 &&
           !topology.path_container_back_.front().selected &&
           topology.topologySwitchCount()==0 && topology.topologyReversalCount()==0;
  }
};

TEST_F(TopologyDeadlineTest, ExpiredSelectionDoesNotStartScoring) {
  int scores=0;
  topology.setTemporalEvaluator([&](std::uint64_t, const auto&) { ++scores; return 0.; });
  auto sparse=guide;
  EXPECT_TRUE(topology.findGuidePath(Eigen::Vector3d::Zero(),sparse,[] { return true; }).empty());
  EXPECT_TRUE(sparse.empty());
  EXPECT_EQ(0u,topology.pendingPathId());
  EXPECT_EQ(0,scores);
}

TEST_F(TopologyDeadlineTest, InterruptedDensificationDiscardsPartialGuide) {
  int scores=0, polls=0;
  topology.setTemporalEvaluator([&](std::uint64_t, const auto&) { ++scores; return 0.; });
  auto sparse=guide;
  EXPECT_TRUE(topology.findGuidePath(Eigen::Vector3d::Zero(),sparse,[&] {
    return scores && ++polls==8;
  }).empty());
  EXPECT_EQ(1,scores);
  EXPECT_EQ(8,polls);
  EXPECT_TRUE(sparse.empty());
  EXPECT_EQ(0u,topology.pendingPathId());
  EXPECT_FALSE(topology.findGuidePath(Eigen::Vector3d::Zero(),sparse,[] { return false; }).empty());
  EXPECT_EQ(7u,topology.pendingPathId());
  EXPECT_EQ(guide,sparse);
}

TEST_F(TopologyDeadlineTest, RecheckGeometryAndValidityAfterCallbacks) {
  EXPECT_TRUE(topology.currentGuideMatches(7,guide));
  EXPECT_FALSE(topology.currentGuideMatches(7,guide,[] {return true;}));
  EXPECT_FALSE(topology.currentGuideMatches(0,guide));
  EXPECT_FALSE(topology.currentGuideMatches(8,guide));
  route().state=TopoPath::AFFECTED;
  EXPECT_FALSE(topology.currentGuideMatches(7,guide));
  route().state=TopoPath::VALID;
  route().safty=false;
  EXPECT_FALSE(topology.currentGuideMatches(7,guide));
  route().safty=true;
  route().path.front().y()=.1;
  EXPECT_FALSE(topology.currentGuideMatches(7,guide));
  route().path=guide;
  route().path[8].y()=.1;
  EXPECT_FALSE(topology.currentGuideMatches(7,guide));
  route().path.clear();
  EXPECT_FALSE(topology.currentGuideMatches(7,guide));
}

TEST_F(TopologyDeadlineTest, RevokedFinalAuthorizationKeepsBothModesUnchanged) {
  int authorizations=0;
  auto reject=[&] {++authorizations; return false;};
  EXPECT_FALSE(topology.tryCommitGuidePath(guide, [] {return false;}, reject));
  EXPECT_TRUE(unchanged());
  enableTCBS();
  EXPECT_FALSE(topology.tryCommitGuidePath(guide, [] {return false;}, reject));
  EXPECT_TRUE(unchanged());
  EXPECT_EQ(authorizations,2);
}

TEST_F(TopologyDeadlineTest, InterruptedBaselineKeepsProposalUncommitted) {
  int polls=0;
  EXPECT_FALSE(topology.tryCommitGuidePath(guide, [&] { return ++polls==2; }));
  EXPECT_TRUE(unchanged());
  EXPECT_TRUE(topology.tryCommitGuidePath(guide));
  EXPECT_EQ(0u,topology.pendingPathId());
}

TEST_F(TopologyDeadlineTest, InterruptedTCBSDoesNotCommitDuringProjection) {
  enableTCBS();
  int polls=0;
  EXPECT_FALSE(topology.tryCommitGuidePath(guide, [&] { return ++polls==9; }));
  EXPECT_EQ(9,polls);
  EXPECT_TRUE(unchanged());
  EXPECT_TRUE(topology.tryCommitGuidePath(guide, [] { return false; }));
  EXPECT_TRUE(route().selected);
}

namespace {

TEST(TCBSScoreTest, InvalidRiskScaleFallsBackToFixedDefault) {
  RiskAwarePathSelector::Parameters parameters;
  parameters.high_risk_threshold =
      std::numeric_limits<double>::quiet_NaN();
  RiskAwarePathSelector selector(parameters);
  const std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(1.0, 0.0, 0.0)};

  const TCBSScore score = selector.evaluateTCBSScore(path, 1.0, 2.5);
  EXPECT_TRUE(score.feasible);
  EXPECT_NEAR(score.efficiency, 0.0, 1e-8);
  EXPECT_NEAR(score.risk, 0.5, 1e-8);
  EXPECT_NEAR(score.bottleneck, 0.5, 1e-8);
}

TEST(TCBSScoreTest, NonFinitePathIsInfeasible) {
  RiskAwarePathSelector selector;
  const std::vector<Eigen::Vector3d> path = {
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(std::numeric_limits<double>::infinity(), 0.0, 0.0)};

  EXPECT_FALSE(selector.evaluateTCBSScore(path, 1.0, 0.0).feasible);
}

}  // namespace
}  // namespace fast_planner
