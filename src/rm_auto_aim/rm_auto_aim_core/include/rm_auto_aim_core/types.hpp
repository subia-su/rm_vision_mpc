#ifndef RM_AUTO_AIM_CORE__TYPES_HPP_
#define RM_AUTO_AIM_CORE__TYPES_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace rm_auto_aim_core
{

struct Transform3d
{
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
};

struct CameraCalibration
{
  cv::Mat camera_matrix;
  cv::Mat distortion;
};

enum class ArmorSize {
  SMALL,
  LARGE,
};

struct ArmorGeometry
{
  double width = 0.135;
  double height = 0.055;
  double incline = 15.0 * CV_PI / 180.0;
  bool optimize_yaw = true;
};

struct PnpObservation
{
  std::string key;
  ArmorSize size = ArmorSize::SMALL;
  std::array<cv::Point2f, 4> image_points;
  bool has_previous_world_yaw = false;
  double previous_world_yaw = 0.0;
};

struct PnpConfig
{
  double max_reprojection_error_px = 5.0;
  double min_depth_m = 0.05;
  double max_depth_m = 12.0;
  double ambiguity_rad = 0.35;
  int yaw_search_degrees = 140;
  double yaw_search_step_degrees = 1.0;
};

struct PnpResult
{
  bool accepted = false;
  std::string reason;
  Eigen::Matrix3d camera_from_armor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d camera_t_armor = Eigen::Vector3d::Zero();
  Eigen::Matrix3d world_from_armor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d world_t_armor = Eigen::Vector3d::Zero();
  double world_yaw = 0.0;
  double reprojection_error_px = 0.0;
  double ambiguity_rad = 0.0;
  double quality = 0.0;
  double position_std_m = 0.0;
  double yaw_std_rad = 0.0;
  bool ambiguous = false;
};

// One observed plate after the PnP result has been expressed in world/odom.
// `id` identifies the tracked robot; the plate index is inferred geometrically
// by TargetEstimator and must not be confused with the robot classification.
struct WorldArmor
{
  std::string id;
  ArmorSize size = ArmorSize::SMALL;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  double stamp_seconds = 0.0;
  double position_std_m = 0.10;
  double yaw_std_rad = 0.10;
  double quality = 1.0;
  bool ambiguous = false;
};

}  // namespace rm_auto_aim_core

#endif  // RM_AUTO_AIM_CORE__TYPES_HPP_
