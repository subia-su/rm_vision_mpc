// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include "yolo26_dnn_detector/pnp_filter.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

namespace rm_auto_aim
{
namespace
{
double clamped(double value, double minimum, double maximum)
{
  return std::max(minimum, std::min(maximum, value));
}

bool finiteMatrix(const cv::Mat & matrix)
{
  if (matrix.empty()) {
    return false;
  }
  for (int row = 0; row < matrix.rows; ++row) {
    for (int column = 0; column < matrix.cols; ++column) {
      if (!std::isfinite(matrix.at<double>(row, column))) {
        return false;
      }
    }
  }
  return true;
}

double maximumReprojectionError(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  const cv::Mat & rotation_vector, const cv::Mat & translation_vector,
  const cv::Mat & camera_matrix, const cv::Mat & distortion)
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(
    object_points, rotation_vector, translation_vector, camera_matrix, distortion, projected);
  if (projected.size() != image_points.size()) {
    return std::numeric_limits<double>::infinity();
  }

  double maximum_error = 0.0;
  for (std::size_t index = 0; index < projected.size(); ++index) {
    const double error = cv::norm(projected[index] - image_points[index]);
    if (!std::isfinite(error)) {
      return std::numeric_limits<double>::infinity();
    }
    maximum_error = std::max(maximum_error, error);
  }
  return maximum_error;
}

double rotationAngle(const cv::Mat & left, const cv::Mat & right)
{
  const cv::Mat relative = left * right.t();
  const double trace =
    relative.at<double>(0, 0) + relative.at<double>(1, 1) + relative.at<double>(2, 2);
  return std::acos(clamped((trace - 1.0) * 0.5, -1.0, 1.0));
}

double projectedShortEdge(const std::vector<cv::Point2f> & points)
{
  double short_edge = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < points.size(); ++index) {
    const double edge = cv::norm(points[index] - points[(index + 1) % points.size()]);
    if (!std::isfinite(edge)) {
      return 0.0;
    }
    short_edge = std::min(short_edge, edge);
  }
  return std::isfinite(short_edge) ? short_edge : 0.0;
}
}  // namespace

PnpFilter::PnpFilter(const PnpFilterConfig & config) : config_(config)
{
  if (
    !std::isfinite(config_.min_box_aspect) || !std::isfinite(config_.max_box_aspect) ||
    !std::isfinite(config_.max_reprojection_error_px) || !std::isfinite(config_.min_depth_m) ||
    !std::isfinite(config_.max_depth_m) || !std::isfinite(config_.min_projected_short_edge_px) ||
    !std::isfinite(config_.min_quality) || !std::isfinite(config_.reprojection_sigma_px) ||
    !std::isfinite(config_.good_short_edge_px) || !std::isfinite(config_.good_incidence_cos) ||
    !std::isfinite(config_.ambiguous_rotation_rad) ||
    !std::isfinite(config_.ambiguity_quality_floor) ||
    !std::isfinite(config_.aspect_outlier_quality_scale) ||
    !std::isfinite(config_.continuity_window_seconds) || config_.min_box_aspect <= 0.0 ||
    config_.max_box_aspect <= config_.min_box_aspect || config_.max_reprojection_error_px <= 0.0 ||
    config_.min_depth_m <= 0.0 || config_.max_depth_m <= config_.min_depth_m ||
    config_.min_projected_short_edge_px <= 0.0 || config_.min_quality <= 0.0 ||
    config_.min_quality > 1.0 || config_.reprojection_sigma_px <= 0.0 ||
    config_.good_short_edge_px <= 0.0 || config_.good_incidence_cos <= 0.0 ||
    config_.good_incidence_cos > 1.0 || config_.ambiguous_rotation_rad <= 0.0 ||
    config_.ambiguity_quality_floor <= 0.0 || config_.ambiguity_quality_floor > 1.0 ||
    config_.aspect_outlier_quality_scale <= 0.0 || config_.aspect_outlier_quality_scale > 1.0 ||
    config_.continuity_window_seconds < 0.0) {
    throw std::invalid_argument("Invalid PnP filter geometry thresholds");
  }
}

PnpFilterResult PnpFilter::evaluate(
  const std::string & key, double stamp_seconds, double box_width, double box_height,
  const cv::Mat & camera_matrix, const cv::Mat & distortion,
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points)
{
  PnpFilterResult result;
  if (
    key.empty() || !std::isfinite(stamp_seconds) || object_points.size() != image_points.size() ||
    object_points.size() < 4 || camera_matrix.rows != 3 || camera_matrix.cols != 3 ||
    !finiteMatrix(camera_matrix)) {
    result.reason = "invalid_input";
    ++rejected_count_;
    return result;
  }

  const double short_edge = std::min(box_width, box_height);
  const double long_edge = std::max(box_width, box_height);
  if (
    !std::isfinite(short_edge) || !std::isfinite(long_edge) ||
    short_edge <= config_.min_projected_short_edge_px) {
    result.reason = "box_too_small";
    ++rejected_count_;
    return result;
  }
  const double aspect = long_edge / short_edge;
  result.box_aspect = aspect;
  result.projected_short_edge_px = projectedShortEdge(image_points);
  if (result.projected_short_edge_px <= config_.min_projected_short_edge_px) {
    result.reason = "box_too_small";
    ++rejected_count_;
    return result;
  }
  if (aspect < config_.min_box_aspect || aspect > config_.max_box_aspect) {
    result.aspect_outlier = true;
    if (config_.reject_invalid_aspect) {
      result.reason = "box_aspect";
      ++rejected_count_;
      return result;
    }
  }

  std::vector<cv::Mat> rotation_vectors;
  std::vector<cv::Mat> translation_vectors;
  int solution_count = 0;
  try {
    solution_count = cv::solvePnPGeneric(
      object_points, image_points, camera_matrix, distortion, rotation_vectors, translation_vectors,
      false, cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    result.reason = "solve_error";
    ++rejected_count_;
    return result;
  }
  result.solution_count = static_cast<std::size_t>(std::max(solution_count, 0));
  if (
    solution_count <= 0 || rotation_vectors.size() != translation_vectors.size() ||
    rotation_vectors.size() != static_cast<std::size_t>(solution_count)) {
    result.reason = "solve_failed";
    ++rejected_count_;
    return result;
  }

  struct Solution
  {
    cv::Mat rotation_vector;
    cv::Mat translation_vector;
    cv::Mat rotation;
    double reprojection_error = std::numeric_limits<double>::infinity();
    double selection_score = std::numeric_limits<double>::infinity();
  };
  std::vector<Solution> solutions;
  solutions.reserve(rotation_vectors.size());
  bool any_finite_reprojection = false;
  const auto previous = previous_.find(key);
  const bool has_continuity =
    previous != previous_.end() && config_.continuity_window_seconds > 0.0 &&
    std::isfinite(stamp_seconds - previous->second.stamp_seconds) &&
    stamp_seconds >= previous->second.stamp_seconds &&
    stamp_seconds - previous->second.stamp_seconds <= config_.continuity_window_seconds;

  for (std::size_t index = 0; index < rotation_vectors.size(); ++index) {
    Solution solution;
    solution.rotation_vector = rotation_vectors[index];
    solution.translation_vector = translation_vectors[index];
    if (
      !finiteMatrix(solution.rotation_vector) || !finiteMatrix(solution.translation_vector) ||
      solution.translation_vector.total() != 3) {
      continue;
    }

    const double depth = solution.translation_vector.at<double>(2);
    if (!std::isfinite(depth)) {
      continue;
    }
    cv::Rodrigues(solution.rotation_vector, solution.rotation);
    if (!finiteMatrix(solution.rotation)) {
      continue;
    }
    try {
      solution.reprojection_error = maximumReprojectionError(
        object_points, image_points, solution.rotation_vector, solution.translation_vector,
        camera_matrix, distortion);
    } catch (const cv::Exception &) {
      continue;
    }
    if (!std::isfinite(solution.reprojection_error)) {
      continue;
    }
    any_finite_reprojection = true;
    if (solution.reprojection_error > config_.max_reprojection_error_px) {
      continue;
    }

    solution.selection_score = solution.reprojection_error;
    if (has_continuity) {
      const cv::Point3d current_position(
        solution.translation_vector.at<double>(0), solution.translation_vector.at<double>(1),
        depth);
      const cv::Point3d position_delta = current_position - previous->second.position;
      const double distance = std::sqrt(position_delta.dot(position_delta));
      const double angle = rotationAngle(solution.rotation, previous->second.rotation);
      solution.selection_score += 0.02 * angle * 180.0 / CV_PI + 0.08 * std::min(distance, 3.0);
    }
    solutions.emplace_back(std::move(solution));
  }

  if (solutions.empty()) {
    result.reason = any_finite_reprojection ? "reprojection_error" : "nonfinite_solution";
    ++rejected_count_;
    return result;
  }

  const auto selected_iterator = std::min_element(
    solutions.begin(), solutions.end(), [](const Solution & left, const Solution & right) {
      return left.selection_score < right.selection_score;
    });
  const std::size_t selected_index =
    static_cast<std::size_t>(std::distance(solutions.begin(), selected_iterator));
  const Solution & selected = solutions[selected_index];
  result.rotation_vector = selected.rotation_vector;
  result.translation_vector = selected.translation_vector;
  result.reprojection_error_px = selected.reprojection_error;
  for (std::size_t index = 0; index < solutions.size(); ++index) {
    if (index == selected_index) {
      continue;
    }
    const double reprojection_penalty = std::exp(
      -std::max(0.0, solutions[index].reprojection_error - selected.reprojection_error) /
      std::max(0.5, config_.reprojection_sigma_px));
    result.ambiguity_rad = std::max(
      result.ambiguity_rad,
      reprojection_penalty * rotationAngle(selected.rotation, solutions[index].rotation));
  }
  result.ambiguous = result.ambiguity_rad > config_.ambiguous_rotation_rad;

  const double x = selected.translation_vector.at<double>(0);
  const double y = selected.translation_vector.at<double>(1);
  const double z = selected.translation_vector.at<double>(2);
  if (
    !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z < config_.min_depth_m ||
    z > config_.max_depth_m) {
    result.reason = "invalid_depth";
    ++rejected_count_;
    return result;
  }

  const double ray_norm = std::sqrt(x * x + y * y + z * z);
  if (!std::isfinite(ray_norm) || ray_norm <= 1.0e-9) {
    result.reason = "invalid_solution";
    ++rejected_count_;
    return result;
  }
  const cv::Vec3d ray(x / ray_norm, y / ray_norm, z / ray_norm);
  const cv::Vec3d normal(
    selected.rotation.at<double>(0, 0), selected.rotation.at<double>(1, 0),
    selected.rotation.at<double>(2, 0));
  result.incidence_cos = std::abs(normal.dot(ray));

  const double relative_depth_sigma =
    std::max(result.reprojection_error_px, 0.5) / std::max(result.projected_short_edge_px, 1.0);
  const double incidence_penalty =
    1.0 + std::min(
            4.0, std::max(0.0, config_.good_incidence_cos - result.incidence_cos) /
                   config_.good_incidence_cos);
  const double ambiguity_penalty =
    1.0 + std::min(3.0, result.ambiguity_rad / config_.ambiguous_rotation_rad);
  const double aspect_penalty = result.aspect_outlier ? 1.5 : 1.0;
  result.position_std_m = clamped(
    z * relative_depth_sigma * incidence_penalty * ambiguity_penalty * aspect_penalty, 0.01, 5.0);
  result.yaw_std_rad = clamped(
    std::atan2(std::max(result.reprojection_error_px, 0.5), result.projected_short_edge_px) +
      0.5 * result.ambiguity_rad + (result.aspect_outlier ? 0.05 : 0.0),
    0.02, 1.0);

  const double reprojection_confidence =
    std::exp(-0.5 * std::pow(result.reprojection_error_px / config_.reprojection_sigma_px, 2.0));
  const double size_confidence =
    clamped(result.projected_short_edge_px / config_.good_short_edge_px, 0.0, 1.0);
  const double incidence_confidence =
    clamped(result.incidence_cos / config_.good_incidence_cos, 0.0, 1.0);
  const double ambiguity_confidence = std::max(
    config_.ambiguity_quality_floor,
    std::exp(-0.5 * std::pow(result.ambiguity_rad / config_.ambiguous_rotation_rad, 2.0)));
  const double aspect_confidence =
    result.aspect_outlier ? config_.aspect_outlier_quality_scale : 1.0;
  result.quality = clamped(
    reprojection_confidence * (0.25 + 0.75 * size_confidence) *
      (0.30 + 0.70 * incidence_confidence) * ambiguity_confidence * aspect_confidence,
    0.0, 1.0);

  if (result.quality < config_.min_quality) {
    result.reason = "low_pnp_quality";
    ++rejected_count_;
    return result;
  }

  previous_[key] = PreviousState{stamp_seconds, cv::Point3d(x, y, z), selected.rotation};
  result.accepted = true;
  return result;
}

}  // namespace rm_auto_aim
