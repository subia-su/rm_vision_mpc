// Copyright 2026 rm_vision contributors

#include <gtest/gtest.h>

#include <cmath>

#include "rm_auto_aim_core/target_estimator.hpp"

namespace
{
using rm_auto_aim_core::TargetEstimator;
using rm_auto_aim_core::TargetEstimatorConfig;
using rm_auto_aim_core::WorldArmor;

WorldArmor armorAt(
  double yaw, int plate_index, int plate_count,
  const Eigen::Vector3d & center = Eigen::Vector3d(3.0, 0.5, 0.42), double stamp_seconds = 10.0)
{
  constexpr double radius = 0.20;
  const double angle = yaw + plate_index * 2.0 * M_PI / plate_count;
  WorldArmor armor;
  armor.id = "three";
  armor.position = Eigen::Vector3d(
    center.x() - radius * std::cos(angle), center.y() - radius * std::sin(angle), center.z());
  armor.yaw = angle;
  armor.stamp_seconds = stamp_seconds;
  armor.position_std_m = 0.01;
  armor.yaw_std_rad = 0.01;
  return armor;
}
}  // namespace

TEST(TargetEstimator, InitializesCircularTargetAndEnumeratesArmors)
{
  TargetEstimatorConfig config;
  config.armors_num = 4;
  config.initial_radius_m = 0.20;
  TargetEstimator estimator(config);

  estimator.init(armorAt(0.0, 0, 4), 10.0);

  const auto state = estimator.state();
  EXPECT_NEAR(state.center.x(), 3.0, 1.0e-9);
  EXPECT_NEAR(state.center.y(), 0.5, 1.0e-9);
  EXPECT_NEAR(state.center.z(), 0.42, 1.0e-9);
  EXPECT_NEAR(state.yaw, 0.0, 1.0e-9);
  EXPECT_NEAR(state.radius, 0.20, 1.0e-9);

  estimator.predict(0.1);
  const auto armors = estimator.armors();
  ASSERT_EQ(armors.size(), 4U);
  EXPECT_NEAR(armors[0].position.x(), 3.0 - 0.20 * std::cos(0.0), 1.0e-9);
  EXPECT_NEAR(armors[0].position.y(), 0.5 - 0.20 * std::sin(0.0), 1.0e-9);
  EXPECT_NEAR(armors[1].position.x(), 3.0, 1.0e-9);
  EXPECT_NEAR(armors[1].position.y(), 0.5 - 0.20, 1.0e-9);
  EXPECT_NEAR(armors[1].yaw, M_PI / 2.0, 1.0e-9);
}

TEST(TargetEstimator, TracksPlateHandoffsWithoutResettingCenter)
{
  TargetEstimator estimator(TargetEstimatorConfig{});
  const Eigen::Vector3d center(3.0, 0.5, 0.42);
  estimator.init(armorAt(0.0, 0, 4, center, 10.0), 10.0);

  constexpr double dt = 0.01;
  constexpr double yaw_rate = 1.5;
  for (int frame = 1; frame <= 101; ++frame) {
    const double time = frame * dt;
    const int plate = (frame / 20) % 4;
    estimator.predict(dt);
    estimator.update(armorAt(yaw_rate * time, plate, 4, center, 10.0 + time));
  }

  const auto state = estimator.state();
  const auto health = estimator.health();
  EXPECT_TRUE(health.measurement_accepted);
  EXPECT_NEAR(state.center.x(), center.x(), 0.05);
  EXPECT_NEAR(state.center.y(), center.y(), 0.05);
  EXPECT_NEAR(state.center.z(), center.z(), 0.03);
  EXPECT_NEAR(state.yaw_rate, yaw_rate, 0.20);
  EXPECT_NEAR(state.radius, 0.20, 0.03);
}

TEST(TargetEstimator, ModelsTwoAndThreeArmorTargets)
{
  for (const std::size_t armors_num : {2U, 3U}) {
    TargetEstimatorConfig config;
    config.armors_num = armors_num;
    TargetEstimator estimator(config);
    estimator.init(armorAt(0.3, 0, static_cast<int>(armors_num)), 4.0);

    const auto armors = estimator.armors();
    ASSERT_EQ(armors.size(), armors_num);
    for (std::size_t index = 0; index < armors_num; ++index) {
      const double expected_yaw = std::remainder(0.3 + index * 2.0 * M_PI / armors_num, 2.0 * M_PI);
      EXPECT_NEAR(armors[index].yaw, expected_yaw, 1.0e-9);
      EXPECT_NEAR(armors[index].position.z(), 0.42, 1.0e-9);
    }
  }
}

TEST(TargetEstimator, RejectsAnIsolatedHeightSpikeWithoutResettingState)
{
  TargetEstimator estimator(TargetEstimatorConfig{});
  estimator.init(armorAt(0.0, 0, 4), 10.0);

  estimator.predict(0.01);
  auto spike = armorAt(0.0, 0, 4);
  spike.position.z() += 0.80;
  spike.stamp_seconds = 10.01;
  estimator.update(spike);

  const auto after_spike = estimator.state();
  const auto rejected_health = estimator.health();
  EXPECT_FALSE(rejected_health.measurement_accepted);
  EXPECT_GT(rejected_health.nis, 9.487729036781154);
  EXPECT_NEAR(after_spike.center.z(), 0.42, 0.03);

  estimator.predict(0.01);
  auto healthy = armorAt(0.0, 0, 4);
  healthy.stamp_seconds = 10.02;
  estimator.update(healthy);
  EXPECT_TRUE(estimator.health().measurement_accepted);
  EXPECT_NEAR(estimator.state().center.z(), 0.42, 0.03);
}

TEST(TargetEstimator, DampsVerticalVelocityAfterRejectedMeasurement)
{
  TargetEstimator estimator(TargetEstimatorConfig{});
  const Eigen::Vector3d center(3.0, 0.5, 0.42);
  estimator.init(armorAt(0.0, 0, 4, center, 10.0), 10.0);

  constexpr double dt = 0.02;
  for (int frame = 1; frame <= 20; ++frame) {
    Eigen::Vector3d moving_center = center;
    moving_center.z() += 0.005 * frame;
    estimator.predict(dt);
    estimator.update(armorAt(0.0, 0, 4, moving_center, 10.0 + frame * dt));
  }
  const double before_rejection = std::abs(estimator.state().velocity.z());
  ASSERT_GT(before_rejection, 0.05);

  estimator.predict(dt);
  Eigen::Vector3d spike_center = center;
  spike_center.z() += 1.0;
  estimator.update(armorAt(0.0, 0, 4, spike_center, 10.0 + 21 * dt));

  ASSERT_FALSE(estimator.health().measurement_accepted);
  EXPECT_LT(std::abs(estimator.state().velocity.z()), 0.5 * before_rejection);
  EXPECT_LT(std::abs(estimator.state().velocity.z()), 0.5);
}

TEST(TargetEstimator, HysteresisRejectsMarginalArmorSwitchAndConfirmsClearSwitch)
{
  TargetEstimator estimator(TargetEstimatorConfig{});
  const Eigen::Vector3d center(3.0, 0.0, 0.42);
  estimator.init(armorAt(0.0, 0, 4, center, 10.0), 10.0);

  WorldArmor marginal;
  marginal.id = "three";
  marginal.position = Eigen::Vector3d(2.9, -0.1, 0.42);
  marginal.yaw = 0.8;
  marginal.stamp_seconds = 10.02;
  marginal.position_std_m = 1.0;
  marginal.yaw_std_rad = 1.0;
  estimator.predict(0.02);
  estimator.update(marginal);
  ASSERT_TRUE(estimator.health().measurement_accepted);
  EXPECT_EQ(estimator.health().armor_index, 0);

  auto clear_switch = armorAt(0.0, 1, 4, center, 10.04);
  clear_switch.position_std_m = 1.0;
  clear_switch.yaw_std_rad = 1.0;
  estimator.predict(0.02);
  estimator.update(clear_switch);
  EXPECT_EQ(estimator.health().armor_index, 0);

  clear_switch = armorAt(0.0, 1, 4, center, 10.06);
  clear_switch.position_std_m = 1.0;
  clear_switch.yaw_std_rad = 1.0;
  estimator.predict(0.02);
  estimator.update(clear_switch);
  EXPECT_EQ(estimator.health().armor_index, 1);
}

TEST(TargetEstimator, AmbiguousMeasurementCannotApplyAnUnboundedYawJump)
{
  TargetEstimator estimator(TargetEstimatorConfig{});
  auto initial = armorAt(0.0, 0, 4);
  initial.position_std_m = 0.17;
  initial.yaw_std_rad = 1.00;
  initial.quality = 0.24;
  estimator.init(initial, 10.0);
  const double yaw_before = estimator.state().yaw;

  for (int frame = 1; frame <= 8; ++frame) {
    estimator.predict(0.02);
    auto rejected = armorAt(0.0, 0, 4);
    rejected.position.z() += 0.8;
    rejected.stamp_seconds = 10.0 + 0.02 * frame;
    estimator.update(rejected);
    ASSERT_FALSE(estimator.health().measurement_accepted);
  }

  estimator.predict(0.02);
  auto ambiguous = armorAt(0.7, 0, 4);
  ambiguous.stamp_seconds = 10.18;
  ambiguous.position_std_m = 0.17;
  ambiguous.yaw_std_rad = 1.00;
  ambiguous.quality = 0.24;
  ambiguous.ambiguous = true;
  estimator.update(ambiguous);

  ASSERT_TRUE(estimator.health().measurement_accepted);
  const double yaw_correction =
    std::abs(std::remainder(estimator.state().yaw - yaw_before, 2.0 * M_PI));
  EXPECT_LE(yaw_correction, 0.10);
}
