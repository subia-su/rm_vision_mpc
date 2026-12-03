// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <limits>
#include <vector>

#include "yolo26_dnn_detector/pnp_filter.hpp"

namespace
{
std::vector<cv::Point3f> objectPoints()
{
  return {
    {0.0F, 0.0675F, -0.0275F},
    {0.0F, 0.0675F, 0.0275F},
    {0.0F, -0.0675F, 0.0275F},
    {0.0F, -0.0675F, -0.0275F},
  };
}

cv::Mat cameraMatrix()
{
  return (cv::Mat_<double>(3, 3) <<
    500.0, 0.0, 320.0,
    0.0, 500.0, 320.0,
    0.0, 0.0, 1.0);
}

cv::Mat faceOnRotation()
{
  const cv::Mat axis = (cv::Mat_<double>(3, 1) << 0.0, CV_PI / 2.0, 0.0);
  cv::Mat rotation_vector;
  cv::Rodrigues(axis, rotation_vector);
  return rotation_vector;
}

std::vector<cv::Point2f> project(
  const std::vector<cv::Point3f> & object_points,
  const cv::Mat & rvec, const cv::Mat & tvec)
{
  std::vector<cv::Point2f> points;
  cv::projectPoints(object_points, rvec, tvec, cameraMatrix(), cv::Mat(), points);
  return points;
}
}  // namespace

TEST(PnpFilter, AcceptsValidProjectionAndReportsQuality)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  const auto image_points = project(objects, rvec, tvec);

  const auto result = filter.evaluate(
    "red_infantry_1", 10.0, 70.0, 28.0,
    cameraMatrix(), cv::Mat(), objects, image_points);

  EXPECT_TRUE(result.accepted);
  EXPECT_GE(result.solution_count, 1U);
  EXPECT_LT(result.reprojection_error_px, 1e-6);
  EXPECT_GT(result.quality, 0.5);
  EXPECT_GT(result.position_std_m, 0.0);
  EXPECT_TRUE(std::isfinite(result.position_std_m));
}

TEST(PnpFilter, AspectOutlierIsSoftByDefaultAndCanBeStrict)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  const auto image_points = project(objects, rvec, tvec);

  const auto aspect = filter.evaluate(
    "red_infantry_1", 10.0, 20.0, 18.0,
    cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_TRUE(aspect.accepted);
  EXPECT_TRUE(aspect.aspect_outlier);
  EXPECT_NEAR(aspect.box_aspect, 20.0 / 18.0, 1e-6);
  EXPECT_LT(aspect.quality, 0.7);

  rm_auto_aim::PnpFilterConfig strict_config;
  strict_config.reject_invalid_aspect = true;
  rm_auto_aim::PnpFilter strict_filter(strict_config);
  const auto strict_aspect = strict_filter.evaluate(
    "red_infantry_1", 10.0, 20.0, 18.0,
    cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(strict_aspect.accepted);
  EXPECT_EQ(strict_aspect.reason, "box_aspect");

  rm_auto_aim::PnpFilterConfig quality_config;
  quality_config.min_quality = 0.95;
  rm_auto_aim::PnpFilter quality_filter(quality_config);
  const auto low_quality = quality_filter.evaluate(
    "low_quality", 10.0, 20.0, 18.0,
    cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(low_quality.accepted);
  EXPECT_EQ(low_quality.reason, "low_pnp_quality");
}

TEST(PnpFilter, ComputesGeometryAwareDepthUncertainty)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat near_tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  cv::Mat far_tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 8.0);
  const auto near_points = project(objects, rvec, near_tvec);
  const auto far_points = project(objects, rvec, far_tvec);

  const auto near_result = filter.evaluate(
    "near", 10.0, 70.0, 28.0, cameraMatrix(), cv::Mat(), objects, near_points);
  const auto far_result = filter.evaluate(
    "far", 10.0, 30.0, 12.0, cameraMatrix(), cv::Mat(), objects, far_points);

  ASSERT_TRUE(near_result.accepted);
  ASSERT_TRUE(far_result.accepted);
  EXPECT_GT(far_result.position_std_m, near_result.position_std_m);
  EXPECT_LT(far_result.quality, near_result.quality);
}

TEST(PnpFilter, RejectsNonfiniteAndTooSmallObservations)
{
  rm_auto_aim::PnpFilter filter(rm_auto_aim::PnpFilterConfig{});
  const auto objects = objectPoints();
  const cv::Mat rvec = faceOnRotation();
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 2.0);
  auto image_points = project(objects, rvec, tvec);

  const auto tiny = filter.evaluate(
    "tiny", 10.0, 1.5, 1.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(tiny.accepted);
  EXPECT_EQ(tiny.reason, "box_too_small");

  image_points[0].x = std::numeric_limits<float>::quiet_NaN();
  const auto nonfinite = filter.evaluate(
    "nonfinite", 10.0, 70.0, 28.0, cameraMatrix(), cv::Mat(), objects, image_points);
  EXPECT_FALSE(nonfinite.accepted);
  EXPECT_FALSE(nonfinite.reason.empty());
}
