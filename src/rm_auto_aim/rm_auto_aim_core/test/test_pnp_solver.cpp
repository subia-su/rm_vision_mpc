#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <array>
#include <opencv2/calib3d.hpp>
#include <vector>

#include "rm_auto_aim_core/pnp_solver.hpp"

namespace
{
using rm_auto_aim_core::ArmorGeometry;
using rm_auto_aim_core::ArmorSize;
using rm_auto_aim_core::CameraCalibration;
using rm_auto_aim_core::PnpObservation;
using rm_auto_aim_core::PnpSolver;
using rm_auto_aim_core::Transform3d;

std::vector<cv::Point3f> objectPoints(const ArmorGeometry & geometry)
{
  const float half_width = geometry.width / 2.0;
  const float half_height = geometry.height / 2.0;
  return {
    {0.0F, half_width, -half_height},
    {0.0F, half_width, half_height},
    {0.0F, -half_width, half_height},
    {0.0F, -half_width, -half_height},
  };
}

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
}  // namespace

TEST(PnpSolver, RecoversWorldPoseAndOptimizesYaw)
{
  CameraCalibration camera;
  camera.camera_matrix =
    (cv::Mat_<double>(3, 3) << 800.0, 0.0, 320.0, 0.0, 800.0, 320.0, 0.0, 0.0, 1.0);
  camera.distortion = cv::Mat::zeros(1, 5, CV_64F);

  ArmorGeometry small;
  small.width = 0.135;
  small.height = 0.055;
  small.incline = 15.0 * CV_PI / 180.0;
  ArmorGeometry large = small;
  large.width = 0.225;

  Transform3d gimbal_from_camera;
  Transform3d world_from_gimbal;
  PnpSolver solver(camera, gimbal_from_camera, world_from_gimbal, small, large);

  const double true_yaw = 0.45;
  const Eigen::Matrix3d world_from_armor = armorRotation(true_yaw, small.incline);
  const Eigen::Vector3d world_point(3.0, 0.8, 0.5);
  const cv::Mat rotation_matrix =
    (cv::Mat_<double>(3, 3) << world_from_armor(0, 0), world_from_armor(0, 1),
     world_from_armor(0, 2), world_from_armor(1, 0), world_from_armor(1, 1), world_from_armor(1, 2),
     world_from_armor(2, 0), world_from_armor(2, 1), world_from_armor(2, 2));
  cv::Mat rotation_vector;
  cv::Rodrigues(rotation_matrix, rotation_vector);
  const cv::Mat translation =
    (cv::Mat_<double>(3, 1) << world_point.x(), world_point.y(), world_point.z());
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(
    objectPoints(small), rotation_vector, translation, camera.camera_matrix, camera.distortion,
    image_points);

  PnpObservation observation;
  observation.key = "three";
  observation.size = ArmorSize::SMALL;
  for (std::size_t index = 0; index < image_points.size(); ++index) {
    observation.image_points[index] = image_points[index];
  }

  const auto result = solver.solve(observation);

  ASSERT_TRUE(result.accepted) << result.reason;
  EXPECT_NEAR(result.world_t_armor.x(), world_point.x(), 0.02);
  EXPECT_NEAR(result.world_t_armor.y(), world_point.y(), 0.02);
  EXPECT_NEAR(result.world_t_armor.z(), world_point.z(), 0.02);
  EXPECT_NEAR(result.world_yaw, true_yaw, 0.03);
  EXPECT_LT(result.reprojection_error_px, 0.5);
}
