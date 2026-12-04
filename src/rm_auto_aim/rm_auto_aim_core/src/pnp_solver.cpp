#include "rm_auto_aim_core/pnp_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <utility>
#include <vector>

namespace rm_auto_aim_core
{
namespace
{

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

cv::Mat toCv(const Eigen::Matrix3d & matrix)
{
  cv::Mat output(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      output.at<double>(row, column) = matrix(row, column);
    }
  }
  return output;
}

Eigen::Matrix3d fromCv(const cv::Mat & matrix)
{
  Eigen::Matrix3d output;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      output(row, column) = matrix.at<double>(row, column);
    }
  }
  return output;
}

double reprojectionError(
  const std::vector<cv::Point3f> & object_points, const std::array<cv::Point2f, 4> & image_points,
  const Eigen::Matrix3d & camera_from_armor, const Eigen::Vector3d & camera_t_armor,
  const CameraCalibration & camera)
{
  cv::Mat rotation_vector;
  cv::Rodrigues(toCv(camera_from_armor), rotation_vector);
  const cv::Mat translation =
    (cv::Mat_<double>(3, 1) << camera_t_armor.x(), camera_t_armor.y(), camera_t_armor.z());
  std::vector<cv::Point2f> projected;
  cv::projectPoints(
    object_points, rotation_vector, translation, camera.camera_matrix, camera.distortion,
    projected);
  if (projected.size() != image_points.size()) {
    return std::numeric_limits<double>::infinity();
  }
  double maximum = 0.0;
  for (std::size_t index = 0; index < projected.size(); ++index) {
    const double error = cv::norm(projected[index] - image_points[index]);
    if (!std::isfinite(error)) {
      return std::numeric_limits<double>::infinity();
    }
    maximum = std::max(maximum, error);
  }
  return maximum;
}

double rotationAngle(const Eigen::Matrix3d & left, const Eigen::Matrix3d & right)
{
  return std::acos(std::max(-1.0, std::min(1.0, ((left * right.transpose()).trace() - 1.0) / 2.0)));
}

bool finite(const Eigen::Vector3d & value) { return value.array().isFinite().all(); }

double minimumImageEdge(const std::array<cv::Point2f, 4> & points)
{
  double minimum = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < points.size(); ++index) {
    const double edge = cv::norm(points[index] - points[(index + 1) % points.size()]);
    if (!std::isfinite(edge)) {
      return 0.0;
    }
    minimum = std::min(minimum, edge);
  }
  return std::isfinite(minimum) ? minimum : 0.0;
}

}  // namespace

PnpSolver::PnpSolver(
  CameraCalibration camera, Transform3d gimbal_from_camera, Transform3d world_from_gimbal,
  ArmorGeometry small_armor, ArmorGeometry large_armor, PnpConfig config)
: camera_(std::move(camera)),
  gimbal_from_camera_(std::move(gimbal_from_camera)),
  world_from_gimbal_(std::move(world_from_gimbal)),
  small_armor_(std::move(small_armor)),
  large_armor_(std::move(large_armor)),
  config_(std::move(config))
{
}

PnpResult PnpSolver::solve(const PnpObservation & observation) const
{
  PnpResult result;
  if (
    camera_.camera_matrix.rows != 3 || camera_.camera_matrix.cols != 3 ||
    observation.image_points.size() != 4 ||
    !std::all_of(
      observation.image_points.begin(), observation.image_points.end(),
      [](const cv::Point2f & point) { return std::isfinite(point.x) && std::isfinite(point.y); })) {
    result.reason = "invalid_input";
    return result;
  }

  const ArmorGeometry & geometry =
    observation.size == ArmorSize::LARGE ? large_armor_ : small_armor_;
  const auto objects = objectPoints(geometry);
  const std::vector<cv::Point2f> image_points(
    observation.image_points.begin(), observation.image_points.end());

  std::vector<cv::Mat> rotation_vectors;
  std::vector<cv::Mat> translation_vectors;
  int solution_count = 0;
  try {
    solution_count = cv::solvePnPGeneric(
      objects, image_points, camera_.camera_matrix, camera_.distortion, rotation_vectors,
      translation_vectors, false, cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    result.reason = "solve_error";
    return result;
  }
  if (solution_count <= 0 || rotation_vectors.size() != translation_vectors.size()) {
    result.reason = "solve_failed";
    return result;
  }

  double best_error = std::numeric_limits<double>::infinity();
  Eigen::Matrix3d best_camera_from_armor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d best_camera_t_armor = Eigen::Vector3d::Zero();
  std::vector<Eigen::Matrix3d> rotations;
  for (int index = 0; index < solution_count; ++index) {
    cv::Mat rotation_matrix;
    cv::Rodrigues(rotation_vectors[index], rotation_matrix);
    Eigen::Matrix3d camera_from_armor = fromCv(rotation_matrix);
    Eigen::Vector3d camera_t_armor(
      translation_vectors[index].at<double>(0), translation_vectors[index].at<double>(1),
      translation_vectors[index].at<double>(2));
    const double error = reprojectionError(
      objects, observation.image_points, camera_from_armor, camera_t_armor, camera_);
    rotations.push_back(camera_from_armor);
    if (error < best_error) {
      best_error = error;
      best_camera_from_armor = camera_from_armor;
      best_camera_t_armor = camera_t_armor;
    }
  }
  if (!std::isfinite(best_error)) {
    result.reason = "nonfinite_solution";
    return result;
  }
  for (const auto & rotation : rotations) {
    result.ambiguity_rad =
      std::max(result.ambiguity_rad, rotationAngle(best_camera_from_armor, rotation));
  }

  Eigen::Matrix3d camera_from_world =
    world_from_gimbal_.rotation.transpose() * gimbal_from_camera_.rotation.transpose();
  Eigen::Vector3d world_t_armor =
    world_from_gimbal_.rotation *
      (gimbal_from_camera_.rotation * best_camera_t_armor + gimbal_from_camera_.translation) +
    world_from_gimbal_.translation;
  if (
    !finite(world_t_armor) || world_t_armor.z() < 0.0 ||
    best_camera_t_armor.z() < config_.min_depth_m ||
    best_camera_t_armor.z() > config_.max_depth_m) {
    result.reason = "invalid_depth";
    return result;
  }

  Eigen::Matrix3d world_from_armor =
    world_from_gimbal_.rotation * gimbal_from_camera_.rotation * best_camera_from_armor;
  double best_yaw = std::atan2(world_from_armor(1, 0), world_from_armor(0, 0));
  double best_yaw_error = best_error;
  if (geometry.optimize_yaw && config_.yaw_search_degrees > 0) {
    const double gimbal_yaw =
      std::atan2(world_from_gimbal_.rotation(1, 0), world_from_gimbal_.rotation(0, 0));
    const double half_range = config_.yaw_search_degrees * CV_PI / 360.0;
    const double step = config_.yaw_search_step_degrees * CV_PI / 180.0;
    for (double offset = -half_range; offset <= half_range + 1e-9; offset += step) {
      const double candidate_yaw = std::remainder(gimbal_yaw + offset, 2.0 * CV_PI);
      const Eigen::Matrix3d candidate_world_from_armor =
        armorRotation(candidate_yaw, geometry.incline);
      const Eigen::Matrix3d candidate_camera_from_armor =
        camera_from_world * candidate_world_from_armor;
      const double error = reprojectionError(
        objects, observation.image_points, candidate_camera_from_armor, best_camera_t_armor,
        camera_);
      double continuity_penalty = 0.0;
      if (observation.has_previous_world_yaw) {
        continuity_penalty = 0.02 * std::abs(std::remainder(
                                      candidate_yaw - observation.previous_world_yaw, 2.0 * CV_PI));
      }
      if (error + continuity_penalty < best_yaw_error) {
        best_yaw_error = error + continuity_penalty;
        best_yaw = candidate_yaw;
        world_from_armor = candidate_world_from_armor;
      }
    }
  }

  result.camera_from_armor = camera_from_world * world_from_armor;
  result.camera_t_armor = best_camera_t_armor;
  result.world_from_armor = world_from_armor;
  result.world_t_armor = world_t_armor;
  result.world_yaw = best_yaw;
  result.reprojection_error_px = reprojectionError(
    objects, observation.image_points, result.camera_from_armor, result.camera_t_armor, camera_);
  result.accepted = std::isfinite(result.reprojection_error_px) &&
                    result.reprojection_error_px <= config_.max_reprojection_error_px;
  result.reason = result.accepted ? "" : "reprojection_error";
  const double short_edge_px = minimumImageEdge(observation.image_points);
  const double relative_depth_sigma =
    std::max(result.reprojection_error_px, 0.5) / std::max(short_edge_px, 1.0);
  const double ambiguity_penalty =
    1.0 + std::min(3.0, result.ambiguity_rad / std::max(0.01, config_.ambiguity_rad));
  result.position_std_m = std::max(
    0.01, std::min(5.0, result.camera_t_armor.z() * relative_depth_sigma * ambiguity_penalty));
  result.yaw_std_rad = std::max(
    0.02,
    std::min(
      1.0, std::atan2(std::max(0.5, result.reprojection_error_px), std::max(short_edge_px, 1.0)) +
             0.5 * result.ambiguity_rad));
  result.ambiguous = result.ambiguity_rad > config_.ambiguity_rad;
  const double ambiguity_confidence = std::max(
    0.35,
    std::exp(-0.5 * std::pow(result.ambiguity_rad / std::max(0.01, config_.ambiguity_rad), 2.0)));
  result.quality =
    ambiguity_confidence *
    std::exp(
      -0.5 *
      std::pow(
        result.reprojection_error_px / std::max(0.1, config_.max_reprojection_error_px), 2.0));
  return result;
}

}  // namespace rm_auto_aim_core
