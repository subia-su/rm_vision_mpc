// Copyright 2026 rm_vision contributors
// Target model adapted from TongjiSuperPower/sp_vision_25 (MIT), target.cpp.

#ifndef RM_AUTO_AIM_CORE__TARGET_ESTIMATOR_HPP_
#define RM_AUTO_AIM_CORE__TARGET_ESTIMATOR_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

#include "rm_auto_aim_core/types.hpp"

namespace rm_auto_aim_core
{

struct TargetState
{
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  std::size_t armors_num = 4;
  double yaw = 0.0;
  double yaw_rate = 0.0;
  double radius = 0.20;
  double radius_delta = 0.0;
  double z_delta = 0.0;
};

struct TrackingHealth
{
  bool initialized = false;
  bool converged = false;
  bool diverged = false;
  bool measurement_accepted = false;
  bool armor_switched = false;
  std::size_t accepted_frames = 0;
  std::size_t rejected_frames = 0;
  int armor_index = 0;
  double nis = 0.0;
  double rejection_rate = 0.0;
};

struct TargetEstimatorConfig
{
  std::size_t armors_num = 4;
  double initial_radius_m = 0.20;
  double min_radius_m = 0.05;
  double max_radius_m = 0.50;
  double process_accel_variance = 100.0;
  double process_yaw_accel_variance = 400.0;
  double process_radius_variance = 1.0;
  double default_position_std_m = 0.10;
  double default_yaw_std_rad = 0.10;
  double max_vertical_speed_mps = 0.50;
  double rejected_velocity_decay = 0.25;
  double armor_switch_score_margin = 0.25;
  std::size_t armor_switch_confirmations = 2;
  double ambiguous_yaw_correction_rad = 0.10;
  double ambiguous_yaw_rate_correction_rad_s = 0.50;
  double nis_threshold = 9.487729036781154;  // chi-square(4), 95%
  std::size_t health_window = 20;
  double max_rejection_rate = 0.50;
};

class TargetEstimator
{
public:
  using StateVector = Eigen::Matrix<double, 11, 1>;
  using StateCovariance = Eigen::Matrix<double, 11, 11>;

  explicit TargetEstimator(TargetEstimatorConfig config = {});

  void init(const WorldArmor & armor, double stamp_seconds);
  void predict(double dt);
  void update(const WorldArmor & armor);

  std::vector<WorldArmor> armors() const;
  TargetState state() const;
  TrackingHealth health() const;

private:
  using StateMatrix = Eigen::Matrix<double, 11, 11>;
  using MeasurementVector = Eigen::Matrix<double, 4, 1>;
  using MeasurementMatrix = Eigen::Matrix<double, 4, 11>;
  using MeasurementCovariance = Eigen::Matrix<double, 4, 4>;
  using GainMatrix = Eigen::Matrix<double, 11, 4>;

  Eigen::Vector3d armorPosition(const StateVector & state, std::size_t armor_index) const;
  double armorYaw(const StateVector & state, std::size_t armor_index) const;
  MeasurementVector measurement(const WorldArmor & armor) const;
  MeasurementMatrix measurementJacobian(std::size_t armor_index) const;
  MeasurementCovariance measurementCovariance(const WorldArmor & armor) const;
  std::size_t matchArmor(const WorldArmor & armor);
  void refreshHealth();

  TargetEstimatorConfig config_;
  StateVector x_ = StateVector::Zero();
  StateCovariance P_ = StateCovariance::Identity();
  TrackingHealth health_;
  std::deque<bool> recent_measurements_;
  double stamp_seconds_ = 0.0;
  std::size_t pending_armor_switch_ = 0;
  std::size_t pending_armor_switch_count_ = 0;
};

}  // namespace rm_auto_aim_core

#endif  // RM_AUTO_AIM_CORE__TARGET_ESTIMATOR_HPP_
