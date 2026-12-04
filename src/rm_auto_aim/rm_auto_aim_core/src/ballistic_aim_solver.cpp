// Copyright 2026 rm_vision contributors
// Ballistic iteration adapted from TongjiSuperPower/sp_vision_25 (MIT), aimer.cpp.

#include "rm_auto_aim_core/ballistic_aim_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace rm_auto_aim_core
{
namespace
{
struct ArmorPoint
{
  Eigen::Vector3d position;
  double yaw = 0.0;
};

struct BallisticSolution
{
  bool valid = false;
  double elevation = 0.0;
  double fly_time = 0.0;
};

double wrappedAngle(double angle) { return std::remainder(angle, 2.0 * M_PI); }

std::vector<ArmorPoint> armorsAt(const TargetState & target, double future)
{
  std::vector<ArmorPoint> armors;
  armors.reserve(target.armors_num);
  const Eigen::Vector3d center = target.center + target.velocity * future;
  const double base_yaw = target.yaw + target.yaw_rate * future;
  for (std::size_t index = 0; index < target.armors_num; ++index) {
    const double angle = wrappedAngle(
      base_yaw + static_cast<double>(index) * 2.0 * M_PI / static_cast<double>(target.armors_num));
    const bool alternate = target.armors_num == 4 && (index % 2 == 1);
    const double radius = target.radius + (alternate ? target.radius_delta : 0.0);
    armors.push_back(
      {Eigen::Vector3d(
         center.x() - radius * std::cos(angle), center.y() - radius * std::sin(angle),
         center.z() + (alternate ? target.z_delta : 0.0)),
       angle});
  }
  return armors;
}

int selectArmor(
  const Eigen::Vector3d & center, const TargetState & target,
  const std::vector<ArmorPoint> & armors, const AimConfig & config)
{
  if (config.locked_armor >= 0 && static_cast<std::size_t>(config.locked_armor) < armors.size()) {
    return config.locked_armor;
  }

  const double center_yaw = std::atan2(center.y(), center.x());
  std::vector<std::pair<std::size_t, double>> eligible;
  for (std::size_t index = 0; index < armors.size(); ++index) {
    eligible.emplace_back(index, wrappedAngle(armors[index].yaw - center_yaw));
  }

  if (std::abs(target.yaw_rate) <= config.high_spin_threshold_rad_s) {
    int selected = -1;
    double best_angle = std::numeric_limits<double>::infinity();
    for (const auto & candidate : eligible) {
      if (
        std::abs(candidate.second) <= config.normal_armor_angle_rad &&
        std::abs(candidate.second) < best_angle) {
        selected = static_cast<int>(candidate.first);
        best_angle = std::abs(candidate.second);
      }
    }
    return selected;
  }

  for (const auto & candidate : eligible) {
    if (std::abs(candidate.second) > config.coming_angle_rad) {
      continue;
    }
    if (target.yaw_rate > 0.0 && candidate.second < config.leaving_angle_rad) {
      return static_cast<int>(candidate.first);
    }
    if (target.yaw_rate < 0.0 && candidate.second > -config.leaving_angle_rad) {
      return static_cast<int>(candidate.first);
    }
  }
  return -1;
}

BallisticSolution solveLowArc(
  double bullet_speed, double horizontal, double height, double gravity, double min_horizontal)
{
  BallisticSolution result;
  if (
    !std::isfinite(bullet_speed) || bullet_speed <= 1.0 || !std::isfinite(gravity) ||
    gravity <= 0.0 || !std::isfinite(horizontal) || horizontal < min_horizontal ||
    !std::isfinite(height)) {
    return result;
  }

  const double speed_2 = bullet_speed * bullet_speed;
  const double speed_4 = speed_2 * speed_2;
  const double discriminant =
    speed_4 - gravity * (gravity * horizontal * horizontal + 2.0 * height * speed_2);
  if (!std::isfinite(discriminant) || discriminant <= 0.0) {
    return result;
  }

  result.elevation = std::atan((speed_2 - std::sqrt(discriminant)) / (gravity * horizontal));
  result.fly_time = horizontal / (bullet_speed * std::cos(result.elevation));
  result.valid =
    std::isfinite(result.elevation) && std::isfinite(result.fly_time) && result.fly_time > 0.0;
  return result;
}
}  // namespace

AimSolution BallisticAimSolver::solve(
  const TargetState & target, double observation_age, double bullet_speed,
  const AimConfig & config) const
{
  AimSolution result;
  if (
    target.armors_num < 2 || target.armors_num > 4 || !target.center.array().isFinite().all() ||
    !target.velocity.array().isFinite().all() || !std::isfinite(target.yaw) ||
    !std::isfinite(target.yaw_rate) || !std::isfinite(target.radius) || target.radius <= 0.0 ||
    !std::isfinite(target.radius_delta) || !std::isfinite(target.z_delta) ||
    !std::isfinite(observation_age) || observation_age < 0.0 ||
    !std::isfinite(config.system_delay_s) || config.system_delay_s < 0.0 ||
    config.max_iterations < 1) {
    result.reason = "invalid_input";
    return result;
  }
  if (
    config.locked_armor >= 0 &&
    static_cast<std::size_t>(config.locked_armor) >= target.armors_num) {
    result.reason = "invalid_locked_armor";
    return result;
  }

  double fly_time = 0.0;
  bool converged = false;
  int selected = config.locked_armor;
  for (int iteration = 0; iteration < config.max_iterations; ++iteration) {
    const double future = observation_age + config.system_delay_s + fly_time;
    const auto armors = armorsAt(target, future);
    if (selected < 0) {
      const Eigen::Vector3d predicted_center = target.center + target.velocity * future;
      selected = selectArmor(predicted_center, target, armors, config);
      if (selected < 0) {
        result.reason = "no_visible_armor";
        return result;
      }
    }

    const ArmorPoint & aim_point = armors.at(static_cast<std::size_t>(selected));
    const double horizontal = std::hypot(aim_point.position.x(), aim_point.position.y());
    const BallisticSolution ballistic = solveLowArc(
      bullet_speed, horizontal, aim_point.position.z(), config.gravity,
      config.min_horizontal_distance_m);
    if (!ballistic.valid) {
      result.reason = "unsolvable_trajectory";
      return result;
    }

    result.accepted = true;
    result.reason.clear();
    result.target_position = aim_point.position;
    result.armor_index = selected;
    result.elevation_rad = ballistic.elevation;
    result.fly_time_s = ballistic.fly_time;
    result.yaw = std::atan2(aim_point.position.y(), aim_point.position.x()) + config.yaw_offset_rad;
    // A6/5A use world/horizontal Pitch: upward is negative.
    result.pitch = -ballistic.elevation + config.pitch_offset_rad;
    result.iterations = iteration + 1;

    if (std::abs(ballistic.fly_time - fly_time) < config.fly_time_tolerance_s) {
      converged = true;
      break;
    }
    fly_time = ballistic.fly_time;
  }

  if (!converged) {
    result.accepted = false;
    result.reason = "fly_time_not_converged";
  }
  return result;
}

}  // namespace rm_auto_aim_core
