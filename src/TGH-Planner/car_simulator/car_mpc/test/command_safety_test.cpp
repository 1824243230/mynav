#include <gtest/gtest.h>
#include <limits>

#include "command_safety.hpp"
#include "iosqp.hpp"

namespace car_mpc {
TEST(CommandSafety, StraightRetreatRequiresRestAtBothEnds) {
  Eigen::MatrixXd pos = Eigen::MatrixXd::Zero(6, 3);
  pos.bottomRows(3).col(0).setConstant(-0.3);
  pos.bottomRows(3).col(1).setConstant(-0.4);
  Eigen::MatrixXd yaw = Eigen::MatrixXd::Constant(6, 1, std::atan2(4.0, 3.0));
  EXPECT_TRUE(isReverseTrajectory(pos, yaw));
  EXPECT_FALSE(isReverseTrajectory(-pos, yaw));
  EXPECT_FALSE(isReverseTrajectory(pos, yaw.topRows(5)));
  EXPECT_FALSE(isReverseTrajectory(pos.topRows(5), yaw.topRows(5)));
  pos(0, 0) = 0.01;
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
  pos(0, 0) = 0;
  yaw(5, 0) += 0.01;
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
}

TEST(CommandSafety, ReverseArcUsesContinuousYawAcrossPi) {
  Eigen::MatrixXd pos = Eigen::MatrixXd::Zero(8, 3);
  Eigen::MatrixXd yaw(8, 1);
  for (int i = 0; i < 8; ++i) {
    const double angle = 2.9 + 0.4 * std::clamp(i - 2, 0, 3);
    yaw(i, 0) = angle;
    pos(i, 0) = std::sin(2.9) - std::sin(angle);
    pos(i, 1) = std::cos(angle) - std::cos(2.9);
  }
  EXPECT_TRUE(isReverseTrajectory(pos, yaw));
  EXPECT_FALSE(isReverseTrajectory(-pos, yaw));
  EXPECT_LT(steeringReference(-0.5, 0.2, 0.5, 0.785), 0.0);
  yaw.bottomRows(5).array() -= 2 * std::acos(-1.0);
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
}

TEST(CommandSafety, LocalReversalOrLateralDeviationKeepsForwardConvention) {
  Eigen::MatrixXd pos = Eigen::MatrixXd::Zero(8, 3);
  const Eigen::MatrixXd yaw = Eigen::MatrixXd::Zero(8, 1);
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
  pos.col(0) << 0, 0, 0, 0.4, 0.8, 0.7, 0.7, 0.7;
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
  pos.col(0) << 0, 0, 0, -0.4, -0.8, -1.2, -1.2, -1.2;
  EXPECT_TRUE(isReverseTrajectory(pos, yaw));
  pos(4, 1) = 0.1;
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
  pos(4, 1) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(isReverseTrajectory(pos, yaw));
}

TEST(CommandSafety, SteeringUsesAppliedCommandAndElapsedTime) {
  const auto limits = reachableSteering(0.20, 0.01, 0.785, 2.5);
  EXPECT_NEAR(0.175, limits.limit(-0.3), 1e-12);
  EXPECT_NEAR(0.225, limits.limit(0.4), 1e-12);
  EXPECT_DOUBLE_EQ(0.785, reachableSteering(0.78, 0.012, 0.785, 2.5).high);
  EXPECT_DOUBLE_EQ(0.0, steeringReference(0, 0, 0.5, 0.785));
  EXPECT_DOUBLE_EQ(0.0, steeringReference(1e-6, 0.2, 0.5, 0.785));
  EXPECT_DOUBLE_EQ(0.785, steeringReference(0.01, 2.0, 0.5, 0.785));
}

TEST(CommandSafety, BrakeOpposesMotionWithoutReversing) {
  for (double v : {-1.9, -0.003, 0.0, 0.003, 1.9}) {
    const double a = brakingAcceleration(v, 0.01, 1.5);
    EXPECT_LE(std::abs(a), 1.5);
    EXPECT_NEAR(v + 0.01 * a, std::copysign(std::max(0.0, std::abs(v) - 0.015), v), 1e-12);
  }
}

TEST(CommandSafety, HoldRequiresReleaseAndFreshReplacementInEitherOrder) {
  HoldGate gate;
  EXPECT_TRUE(gate.canTrack(1, 10, 1.1));
  gate.set(true, 2);
  EXPECT_FALSE(gate.canTrack(1, 10, 2.1));
  gate.set(false, 3);
  EXPECT_FALSE(gate.canTrack(1, 10, 3.1));
  gate.received(3.2);
  EXPECT_FALSE(gate.canTrack(3.2, 2, 3.1));
  EXPECT_TRUE(gate.canTrack(3.2, 2, 3.25));
  gate.set(true, 4);
  gate.received(4.2);
  EXPECT_FALSE(gate.canTrack(4.2, 2, 4.25));
  gate.set(false, 5);
  EXPECT_FALSE(gate.canTrack(4.2, 2, 5.01));
  gate.set(true, 5.1);
  gate.received(5.2);
  gate.set(false, 5.21);
  EXPECT_TRUE(gate.canTrack(5.2, 2, 5.22));
  EXPECT_FALSE(gate.canTrack(5.2, 2, 7.3));
}

TEST(CommandSafety, SolverNeverReturnsPreviousInputAfterFailure) {
  osqp::IOSQP solver;
  Eigen::SparseMatrix<double> p(1, 1), a(2, 1);
  p.insert(0, 0) = a.insert(0, 0) = a.insert(1, 0) = 1.0;
  Eigen::VectorXd q(1), lo(2), hi(2);
  q << -1;
  lo << -2, -2;
  hi << 2, 2;
  ASSERT_EQ(0, solver.setMats(p, q, a, lo, hi));
  ASSERT_EQ(0, solver.solve());
  ASSERT_EQ(OSQP_SOLVED, solver.getStatus());
  ASSERT_EQ(1, solver.getPrimalSol().size());
  EXPECT_NEAR(1.0, solver.getPrimalSol()(0), 0.005);
  lo << 1, -2;
  hi << 2, -1;
  ASSERT_EQ(0, solver.setMats(p, q, a, lo, hi));
  ASSERT_EQ(0, solver.solve());
  EXPECT_NE(OSQP_SOLVED, solver.getStatus());
  EXPECT_EQ(0, solver.getPrimalSol().size());
  lo(0) = 3;
  EXPECT_NE(0, solver.setMats(p, q, a, lo, hi));
  EXPECT_EQ(0, solver.getPrimalSol().size());
}
}  // namespace car_mpc

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
