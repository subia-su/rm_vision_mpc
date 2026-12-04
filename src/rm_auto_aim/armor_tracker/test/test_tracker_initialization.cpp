// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>

#include "armor_tracker/tracker.hpp"

namespace
{
auto_aim_interfaces::msg::Armors::SharedPtr matchingArmor()
{
  auto message = std::make_shared<auto_aim_interfaces::msg::Armors>();
  auto_aim_interfaces::msg::Armor armor;
  armor.number = "1";
  armor.type = "small";
  armor.confidence = 1.0F;
  armor.distance_to_image_center = 0.0F;
  armor.pose.position.x = 0.0;
  armor.pose.position.y = 0.0;
  armor.pose.position.z = 0.0;
  armor.pose.orientation.w = 1.0;
  message->armors.push_back(armor);
  return message;
}

auto_aim_interfaces::msg::Armors::SharedPtr armorAt(
  double x, std::uint32_t stamp_ns, double z = 0.0)
{
  auto message = matchingArmor();
  message->header.stamp.sec = 0;
  message->header.stamp.nanosec = stamp_ns;
  auto & armor = message->armors[0];
  armor.pose.position.x = x;
  armor.pose.position.z = z;
  armor.pnp_quality = 0.9F;
  armor.pnp_position_std_m = 0.05F;
  armor.pnp_yaw_std_rad = 0.05F;
  return message;
}

auto_aim_interfaces::msg::Armors::SharedPtr circularArmorAt(
  const Eigen::Vector2d & center, double z, int armor_index, double yaw, std::uint32_t stamp_ns)
{
  constexpr double radius = 0.20;
  const double plate_yaw = yaw + armor_index * M_PI / 2.0;
  auto message = matchingArmor();
  message->header.stamp.sec = 0;
  message->header.stamp.nanosec = stamp_ns;
  auto & armor = message->armors[0];
  armor.pose.position.x = center.x() - radius * std::cos(plate_yaw);
  armor.pose.position.y = center.y() - radius * std::sin(plate_yaw);
  armor.pose.position.z = z;
  armor.pose.orientation.x = 0.0;
  armor.pose.orientation.y = 0.0;
  armor.pose.orientation.z = std::sin(plate_yaw / 2.0);
  armor.pose.orientation.w = std::cos(plate_yaw / 2.0);
  armor.pnp_quality = 0.90F;
  armor.pnp_position_std_m = 0.05F;
  armor.pnp_yaw_std_rad = 0.05F;
  return message;
}

rm_auto_aim::Tracker configuredTracker()
{
  rm_auto_aim::Tracker tracker(1.0, 2.0);
  tracker.lost_thres = 100;
  auto f = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd next = x;
    next(0) += x(1) * 0.01;
    next(2) += x(3) * 0.01;
    next(4) += x(5) * 0.01;
    next(6) += x(7) * 0.01;
    return next;
  };
  auto j_f = [](const Eigen::VectorXd &) {
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Identity(9, 9);
    matrix(0, 1) = matrix(2, 3) = matrix(4, 5) = matrix(6, 7) = 0.01;
    return matrix;
  };
  auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd measurement(4);
    measurement << x(0) - x(8) * std::cos(x(6)), x(2) - x(8) * std::sin(x(6)), x(4), x(6);
    return measurement;
  };
  auto j_h = [](const Eigen::VectorXd & x) {
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(4, 9);
    matrix(0, 0) = 1;
    matrix(0, 6) = x(8) * std::sin(x(6));
    matrix(0, 8) = -std::cos(x(6));
    matrix(1, 2) = 1;
    matrix(1, 6) = -x(8) * std::cos(x(6));
    matrix(1, 8) = -std::sin(x(6));
    matrix(2, 4) = 1;
    matrix(3, 6) = 1;
    return matrix;
  };
  auto q = []() { return Eigen::MatrixXd::Identity(9, 9) * 1.0e-4; };
  auto r = [](const Eigen::VectorXd &) { return Eigen::MatrixXd::Identity(4, 4) * 1.0e-2; };
  tracker.ekf =
    rm_auto_aim::ExtendedKalmanFilter(f, h, j_f, j_h, q, r, Eigen::MatrixXd::Identity(9, 9));
  return tracker;
}
}  // namespace

TEST(TrackerInitialization, DetectionCounterStartsAtZero)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 3;

  const auto message = matchingArmor();
  tracker.init(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  tracker.update(message);
  tracker.update(message);
  tracker.update(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  tracker.update(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);
}

TEST(TrackerInitialization, ConfirmsConsistentLargePositionJump)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 1;

  tracker.init(armorAt(0.0, 0U));
  tracker.update(armorAt(0.0, 20'000'000U));
  tracker.update(armorAt(0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  tracker.update(armorAt(2.0, 60'000'000U));
  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);

  tracker.update(armorAt(2.02, 80'000'000U));
  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);

  tracker.update(armorAt(2.01, 100'000'000U));
  tracker.update(armorAt(2.03, 120'000'000U));
  EXPECT_TRUE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);
}

TEST(TrackerInitialization, HoldsSingleFrameHeightSpike)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 1;

  tracker.init(armorAt(0.0, 0U));
  tracker.update(armorAt(0.0, 20'000'000U));
  tracker.update(armorAt(0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  tracker.update(armorAt(0.0, 60'000'000U, 0.40));
  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
  EXPECT_LT(std::abs(tracker.target_state(4)), 0.05);

  tracker.update(armorAt(0.0, 80'000'000U, 0.42));
  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
  EXPECT_LT(std::abs(tracker.target_state(4)), 0.05);

  tracker.update(armorAt(0.0, 100'000'000U, 0.41));
  tracker.update(armorAt(0.0, 120'000'000U, 0.43));
  EXPECT_TRUE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);
  EXPECT_NEAR(tracker.target_state(4), 0.42, 0.02);
}

TEST(TrackerInitialization, RejectsAmbiguousPendingPositionJump)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 1;

  tracker.init(armorAt(0.0, 0U));
  tracker.update(armorAt(0.0, 20'000'000U));
  tracker.update(armorAt(0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  const double initial_z = tracker.target_state(4);
  auto first = armorAt(2.0, 60'000'000U);
  first->armors[0].pnp_ambiguous = true;
  tracker.update(first);
  auto second = armorAt(2.02, 80'000'000U);
  second->armors[0].pnp_ambiguous = true;
  tracker.update(second);

  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
  EXPECT_NEAR(tracker.target_state(4), initial_z, 0.05);
}

TEST(TrackerInitialization, RejectsLowQualityPendingPositionJump)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 1;

  tracker.init(armorAt(0.0, 0U));
  tracker.update(armorAt(0.0, 20'000'000U));
  tracker.update(armorAt(0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  const double initial_z = tracker.target_state(4);
  for (std::uint32_t index = 3; index < 7; ++index) {
    auto message = armorAt(2.0, index * 20'000'000U);
    message->armors[0].pnp_quality = 0.30F;
    tracker.update(message);
  }

  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
  EXPECT_NEAR(tracker.target_state(4), initial_z, 0.05);
}

TEST(TrackerInitialization, RejectsLowQualityHeightJump)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 1;

  tracker.init(armorAt(0.0, 0U));
  tracker.update(armorAt(0.0, 20'000'000U));
  tracker.update(armorAt(0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  for (std::uint32_t index = 3; index < 7; ++index) {
    auto message = armorAt(0.0, index * 20'000'000U, 0.40 + 0.01 * index);
    message->armors[0].pnp_quality = 0.30F;
    tracker.update(message);
  }

  EXPECT_FALSE(tracker.measurement_accepted);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TEMP_LOST);
  EXPECT_LT(std::abs(tracker.target_state(4)), 0.05);
}

TEST(TrackerInitialization, CoreEstimatorKeepsCenterHeightAcrossPlateSwitch)
{
  rm_auto_aim::Tracker tracker(
    0.5, 0.8, 0.7, 0.25, 4.0, 4, 0.25, 0.15, 0.10, 0.10, 0.12, 0.45, true);
  tracker.tracking_thres = 1;
  tracker.lost_thres = 100;
  const Eigen::Vector2d center(3.0, 0.0);

  tracker.init(circularArmorAt(center, 0.40, 0, 0.0, 0U));
  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 20'000'000U));
  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 40'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);

  for (std::uint32_t index = 1; index <= 20; ++index) {
    tracker.update(circularArmorAt(center, 0.48, 1, 0.0, (2 + index) * 20'000'000U));
  }

  EXPECT_TRUE(tracker.measurement_accepted);
  EXPECT_NEAR(tracker.target_state(4), 0.44, 0.04);
  EXPECT_GT(std::abs(tracker.dz), 0.03);
}

TEST(TrackerInitialization, CoreDetectingSurvivesShortDetectionGap)
{
  rm_auto_aim::Tracker tracker(
    0.5, 0.8, 0.7, 0.25, 4.0, 4, 0.25, 0.15, 0.10, 0.10, 0.12, 0.45, true);
  tracker.tracking_thres = 2;
  tracker.lost_thres = 5;
  const Eigen::Vector2d center(3.0, 0.0);

  tracker.init(circularArmorAt(center, 0.40, 0, 0.0, 0U));
  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 20'000'000U));
  ASSERT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  auto missing = matchingArmor();
  missing->header.stamp.sec = 0;
  missing->header.stamp.nanosec = 40'000'000U;
  missing->armors.clear();
  tracker.update(missing);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 60'000'000U));
  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 80'000'000U));
  tracker.update(circularArmorAt(center, 0.40, 0, 0.0, 100'000'000U));
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);
}
