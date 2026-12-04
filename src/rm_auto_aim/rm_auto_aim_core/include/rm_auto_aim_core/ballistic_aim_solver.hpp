// Copyright 2026 rm_vision contributors
// Ballistic iteration adapted from TongjiSuperPower/sp_vision_25 (MIT), aimer.cpp.

#ifndef RM_AUTO_AIM_CORE__BALLISTIC_AIM_SOLVER_HPP_
#define RM_AUTO_AIM_CORE__BALLISTIC_AIM_SOLVER_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <string>

#include "rm_auto_aim_core/target_estimator.hpp"

namespace rm_auto_aim_core
{

struct AimConfig
{
  double gravity = 9.80665;
  double system_delay_s = 0.03;
  double yaw_offset_rad = 0.0;
  double pitch_offset_rad = 0.0;
  double min_horizontal_distance_m = 0.05;
  double fly_time_tolerance_s = 0.001;
  int max_iterations = 10;
  double normal_armor_angle_rad = 60.0 * M_PI / 180.0;
  double coming_angle_rad = 70.0 * M_PI / 180.0;
  double leaving_angle_rad = 30.0 * M_PI / 180.0;
  double high_spin_threshold_rad_s = 2.0;
  int locked_armor = -1;
};

struct AimSolution
{
  bool accepted = false;
  std::string reason;
  double yaw = 0.0;
  // World/5A pitch: positive is downward, negative is upward.
  double pitch = 0.0;
  double fly_time_s = 0.0;
  double elevation_rad = 0.0;
  Eigen::Vector3d target_position = Eigen::Vector3d::Zero();
  int armor_index = -1;
  int iterations = 0;
};

class BallisticAimSolver
{
public:
  AimSolution solve(
    const TargetState & target, double observation_age, double bullet_speed,
    const AimConfig & config = {}) const;
};

}  // namespace rm_auto_aim_core

#endif  // RM_AUTO_AIM_CORE__BALLISTIC_AIM_SOLVER_HPP_
