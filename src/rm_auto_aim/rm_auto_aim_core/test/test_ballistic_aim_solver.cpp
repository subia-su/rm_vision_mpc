// Copyright 2026 rm_vision contributors

#include <gtest/gtest.h>

#include <cmath>

#include "rm_auto_aim_core/ballistic_aim_solver.hpp"

namespace
{
using rm_auto_aim_core::AimConfig;
using rm_auto_aim_core::BallisticAimSolver;
using rm_auto_aim_core::TargetState;

TargetState levelTarget()
{
  TargetState target;
  target.center = Eigen::Vector3d(3.0, 0.0, 0.3);
  target.yaw = 0.0;
  target.radius = 0.20;
  target.armors_num = 4;
  return target;
}
}  // namespace

TEST(BallisticAimSolver, SolvesLowArcAndPreservesWorldPitchSign)
{
  AimConfig config;
  config.system_delay_s = 0.0;
  BallisticAimSolver solver;

  const auto solution = solver.solve(levelTarget(), 0.0, 25.0, config);

  ASSERT_TRUE(solution.accepted) << solution.reason;
  EXPECT_EQ(solution.armor_index, 0);
  EXPECT_NEAR(solution.target_position.x(), 2.8, 1.0e-6);
  EXPECT_NEAR(solution.target_position.y(), 0.0, 1.0e-6);
  EXPECT_NEAR(solution.target_position.z(), 0.3, 1.0e-6);
  EXPECT_NEAR(solution.yaw, 0.0, 1.0e-9);
  EXPECT_LT(solution.pitch, 0.0);
  EXPECT_GT(solution.elevation_rad, 0.0);
  EXPECT_NEAR(solution.fly_time_s, 0.1129349131, 2.0e-4);
}

TEST(BallisticAimSolver, IteratesFlightTimeAgainstMovingTarget)
{
  auto target = levelTarget();
  target.velocity.x() = 3.0;
  target.center.z() = 0.80;
  AimConfig config;
  config.system_delay_s = 0.03;
  BallisticAimSolver solver;

  const auto solution = solver.solve(target, 0.02, 23.0, config);

  ASSERT_TRUE(solution.accepted) << solution.reason;
  EXPECT_GE(solution.iterations, 2);
  const double horizontal = std::hypot(solution.target_position.x(), solution.target_position.y());
  const double predicted_horizontal = 23.0 * solution.fly_time_s * std::cos(solution.elevation_rad);
  EXPECT_NEAR(predicted_horizontal, horizontal, 1.0e-9);
  EXPECT_GT(solution.target_position.x(), 2.8);
}

TEST(BallisticAimSolver, RejectsUnreachableHighTarget)
{
  auto target = levelTarget();
  target.center.z() = 100.0;
  BallisticAimSolver solver;

  const auto solution = solver.solve(target, 0.0, 25.0, AimConfig{});

  EXPECT_FALSE(solution.accepted);
  EXPECT_EQ(solution.reason, "unsolvable_trajectory");
}

TEST(BallisticAimSolver, ChoosesIncomingArmorForHighSpinTarget)
{
  auto target = levelTarget();
  target.yaw = 0.70;
  target.yaw_rate = 3.0;
  AimConfig config;
  config.system_delay_s = 0.0;
  BallisticAimSolver solver;

  const auto positive = solver.solve(target, 0.0, 25.0, config);
  ASSERT_TRUE(positive.accepted) << positive.reason;
  EXPECT_EQ(positive.armor_index, 3);

  target.yaw_rate = -3.0;
  const auto negative = solver.solve(target, 0.0, 25.0, config);
  ASSERT_TRUE(negative.accepted) << negative.reason;
  EXPECT_EQ(negative.armor_index, 0);
}
