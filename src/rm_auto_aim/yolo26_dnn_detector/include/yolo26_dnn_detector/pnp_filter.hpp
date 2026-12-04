// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#ifndef YOLO26_DNN_DETECTOR__PNP_FILTER_HPP_
#define YOLO26_DNN_DETECTOR__PNP_FILTER_HPP_

#include <cstddef>
#include <limits>
#include <opencv2/core.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace rm_auto_aim
{

struct PnpFilterConfig
{
  double max_reprojection_error_px = 5.0;
  double min_box_aspect = 1.2;
  double max_box_aspect = 12.0;
  double min_depth_m = 0.05;
  double max_depth_m = 12.0;
  double min_projected_short_edge_px = 2.0;
  double min_quality = 0.01;
  double reprojection_sigma_px = 1.5;
  double good_short_edge_px = 12.0;
  double good_incidence_cos = 0.15;
  double ambiguous_rotation_rad = 0.35;
  double ambiguity_quality_floor = 0.35;
  double aspect_outlier_quality_scale = 0.35;
  double continuity_window_seconds = 0.25;
  bool reject_invalid_aspect = false;
};

struct PnpFilterResult
{
  bool accepted = false;
  double reprojection_error_px = 0.0;
  double box_aspect = 0.0;
  double projected_short_edge_px = 0.0;
  double incidence_cos = 0.0;
  double ambiguity_rad = 0.0;
  double position_std_m = 0.0;
  double yaw_std_rad = 0.0;
  double quality = 0.0;
  bool aspect_outlier = false;
  bool ambiguous = false;
  std::size_t solution_count = 0;
  std::string reason;
  cv::Mat rotation_vector;
  cv::Mat translation_vector;
};

class PnpFilter
{
public:
  explicit PnpFilter(const PnpFilterConfig & config);

  PnpFilterResult evaluate(
    const std::string & key, double stamp_seconds, double box_width, double box_height,
    const cv::Mat & camera_matrix, const cv::Mat & distortion,
    const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points);

  std::size_t rejectedCount() const { return rejected_count_; }

private:
  struct PreviousState
  {
    double stamp_seconds = 0.0;
    cv::Point3d position;
    cv::Mat rotation;
  };

  PnpFilterConfig config_;
  std::unordered_map<std::string, PreviousState> previous_;
  std::size_t rejected_count_ = 0;
};

}  // namespace rm_auto_aim

#endif  // YOLO26_DNN_DETECTOR__PNP_FILTER_HPP_
