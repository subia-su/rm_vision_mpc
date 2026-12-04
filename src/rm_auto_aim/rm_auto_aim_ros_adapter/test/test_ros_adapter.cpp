// Copyright 2026 rm_vision contributors

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <vector>

#include "rm_auto_aim_core/pnp_solver.hpp"
#include "rm_auto_aim_core/target_estimator.hpp"
#include "rm_auto_aim_ros_adapter/messages.hpp"

namespace
{
using rm_auto_aim_core::ArmorGeometry;
using rm_auto_aim_core::ArmorSize;
using rm_auto_aim_core::CameraCalibration;
using rm_auto_aim_core::PnpObservation;
using rm_auto_aim_core::PnpSolver;
using rm_auto_aim_core::TargetEstimator;
using rm_auto_aim_core::TargetEstimatorConfig;
using rm_auto_aim_core::Transform3d;
using rm_auto_aim_ros_adapter::ArmorMapping;

Eigen::Matrix3d armorRotation(double yaw, double incline)
{
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const double cp = std::cos(incline);
  const double sp = std::sin(incline);
  Eigen::Matrix3d rotation;
  rotation << cy * cp, -sy, cy * sp, sy * cp, cy, sy * sp, -sp, 0.0, cp;
  return rotation;
}

std::vector<cv::Point3f> objectPoints(const ArmorGeometry & geometry)
{
  const float half_width = static_cast<float>(geometry.width / 2.0);
  const float half_height = static_cast<float>(geometry.height / 2.0);
  return {
    {0.0F, half_width, -half_height},
    {0.0F, half_width, half_height},
    {0.0F, -half_width, half_height},
    {0.0F, -half_width, -half_height},
  };
}
}  // namespace

TEST(RosAdapter, MapsArmorPnpEkfTargetAndA6WorldAim)
{
  CameraCalibration camera;
  camera.camera_matrix =
    (cv::Mat_<double>(3, 3) << 800.0, 0.0, 640.0, 0.0, 800.0, 360.0, 0.0, 0.0, 1.0);
  camera.distortion = cv::Mat::zeros(1, 5, CV_64F);

  ArmorGeometry small;
  small.width = 0.135;
  small.height = 0.055;
  small.incline = 15.0 * M_PI / 180.0;
  ArmorGeometry large = small;
  large.width = 0.225;

  Transform3d gimbal_from_camera;
  gimbal_from_camera.rotation << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
  Transform3d world_from_gimbal;
  PnpSolver pnp(camera, gimbal_from_camera, world_from_gimbal, small, large);

  const Eigen::Vector3d world_position(3.0, 0.2, 0.5);
  const double true_yaw = 0.45;
  const Eigen::Matrix3d world_from_armor = armorRotation(true_yaw, small.incline);
  const cv::Mat rotation_matrix =
    (cv::Mat_<double>(3, 3) << world_from_armor(0, 0), world_from_armor(0, 1),
     world_from_armor(0, 2), world_from_armor(1, 0), world_from_armor(1, 1), world_from_armor(1, 2),
     world_from_armor(2, 0), world_from_armor(2, 1), world_from_armor(2, 2));
  cv::Mat rotation_vector;
  cv::Rodrigues(rotation_matrix, rotation_vector);
  const Eigen::Vector3d camera_position = gimbal_from_camera.rotation.transpose() * world_position;
  const cv::Mat translation =
    (cv::Mat_<double>(3, 1) << camera_position.x(), camera_position.y(), camera_position.z());
  std::vector<cv::Point2f> projected;
  cv::projectPoints(
    objectPoints(small), rotation_vector, translation, camera.camera_matrix, camera.distortion,
    projected);

  auto_aim_interfaces::msg::YoloBox box;
  box.class_name = "red_infantry_3";
  box.number = "3";
  box.confidence = 0.95F;
  for (std::size_t index = 0; index < projected.size(); ++index) {
    box.corners[index].x = projected[index].x;
    box.corners[index].y = projected[index].y;
  }

  const PnpObservation observation =
    rm_auto_aim_ros_adapter::makePnpObservation(box, ArmorSize::SMALL);
  const auto pnp_result = pnp.solve(observation);
  ASSERT_TRUE(pnp_result.accepted) << pnp_result.reason;

  ArmorMapping mapping;
  mapping.id = "3";
  mapping.type = "small";
  mapping.confidence = 0.95F;
  const auto armor_message = rm_auto_aim_ros_adapter::makeArmorMessage(pnp_result, mapping);
  EXPECT_EQ(armor_message.number, "3");
  EXPECT_NEAR(armor_message.pose.position.x, camera_position.x(), 0.02);

  auto world_message = armor_message;
  world_message.pose.position.x = pnp_result.world_t_armor.x();
  world_message.pose.position.y = pnp_result.world_t_armor.y();
  world_message.pose.position.z = pnp_result.world_t_armor.z();
  const Eigen::Quaterniond world_orientation(pnp_result.world_from_armor);
  world_message.pose.orientation.x = world_orientation.x();
  world_message.pose.orientation.y = world_orientation.y();
  world_message.pose.orientation.z = world_orientation.z();
  world_message.pose.orientation.w = world_orientation.w();
  const auto world_armor = rm_auto_aim_ros_adapter::makeWorldArmor(world_message, 100.0);
  EXPECT_NEAR(world_armor.position.x(), world_position.x(), 0.02);
  TargetEstimatorConfig estimator_config;
  estimator_config.initial_radius_m = 0.20;
  TargetEstimator estimator(estimator_config);
  estimator.init(world_armor, 100.0);
  estimator.predict(0.01);
  auto next_armor = world_armor;
  next_armor.stamp_seconds = 100.01;
  estimator.update(next_armor);
  ASSERT_TRUE(estimator.health().measurement_accepted);

  std_msgs::msg::Header header;
  header.frame_id = "odom";
  const auto target_message = rm_auto_aim_ros_adapter::makeTargetMessage(
    estimator.state(), header, "3", true, true, armor_message.pnp_quality);
  EXPECT_EQ(target_message.armors_num, 4);
  EXPECT_NEAR(target_message.position.x, estimator.state().center.x(), 1.0e-9);

  const auto aim = rm_auto_aim_ros_adapter::solveTargetAim(
    target_message, 0.0, 25.0, rm_auto_aim_core::AimConfig{});
  ASSERT_TRUE(aim.accepted) << aim.reason;
  EXPECT_LT(aim.pitch, 0.0);
  EXPECT_TRUE(std::isfinite(aim.yaw));
}
