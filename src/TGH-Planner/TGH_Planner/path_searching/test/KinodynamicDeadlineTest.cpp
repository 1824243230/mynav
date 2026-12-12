#include <gtest/gtest.h>
#include <path_searching/kinodynamic_astar_2D.h>

namespace fast_planner {
namespace {

using Planner = KinodynamicAstar2D;
const Eigen::Vector3d kStart = Eigen::Vector3d::Zero();
const Eigen::Vector3d kGoal(5., 0., 0.);

TEST(KinodynamicDeadline, ExpiredBeforeWorkIsNotNoPath) {
  Planner planner;
  for (const bool init : {true, false}) {
    planner.reset();
    int polls = 0;
    EXPECT_EQ(Planner::TIMED_OUT,
              planner.searchUntil(kStart, kStart, kStart, 0., kGoal, kStart, 0., init,
                                  [&] { ++polls; return true; }));
    EXPECT_EQ(1, polls);
    double dt = 0.1;
    EXPECT_TRUE(planner.getKinoTraj(dt).empty());
    EXPECT_TRUE(planner.getVisitedNodes().empty());
  }
}

TEST(KinodynamicDeadline, CancelsDuringGuidePreparation) {
  // Deadline expires while computing the cost-to-go, before touching the map.
  Planner planner;
  std::vector<Eigen::Vector3d> guide;
  for (int i = 0; i < 1024; ++i) guide.emplace_back(0.01 * i, 0., 0.);
  planner.setGuidePath(guide);
  int polls = 0;
  EXPECT_EQ(Planner::TIMED_OUT,
            planner.searchUntil(kStart, kStart, kStart, 0., kGoal, kStart, 0., true,
                                [&] { return ++polls == 10; }));
  EXPECT_EQ(10, polls);
  EXPECT_TRUE(planner.getVisitedNodes().empty());
}

TEST(KinodynamicDeadline, CancellationDoesNotLeakIntoLegacySearch) {
  Planner planner;
  ASSERT_EQ(Planner::TIMED_OUT,
            planner.searchUntil(kStart, kStart, kStart, 0., kGoal, kStart, 0., true,
                                [] { return true; }));
  // No map is available. An ordinary failure must remain distinct from timeout.
  planner.reset();
  EXPECT_EQ(Planner::NO_PATH,
            planner.search(kStart, kStart, kStart, 0., kGoal, kStart, 0., true));
  planner.reset();
  EXPECT_EQ(Planner::NO_PATH,
            planner.searchUntil(kStart, kStart, kStart, 0., kGoal, kStart, 0., false,
                                [] { return false; }));
}

}  // namespace
}  // namespace fast_planner
