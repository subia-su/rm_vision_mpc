// Copyright 2026 rm_vision contributors
// Target model adapted from TongjiSuperPower/sp_vision_25 (MIT), target.cpp.

#include "rm_auto_aim_core/target_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rm_auto_aim_core
{
namespace
{
double wrappedAngle(double angle) { return std::remainder(angle, 2.0 * M_PI); }
}  // namespace

TargetEstimator::TargetEstimator(TargetEstimatorConfig config) : config_(config)
{
  if (
    config_.armors_num < 2 || config_.armors_num > 4 || !std::isfinite(config_.initial_radius_m) ||
    config_.initial_radius_m <= 0.0 || !std::isfinite(config_.min_radius_m) ||
    config_.min_radius_m <= 0.0 || !std::isfinite(config_.max_radius_m) ||
    config_.max_radius_m <= config_.min_radius_m ||
    !std::isfinite(config_.max_vertical_speed_mps) || config_.max_vertical_speed_mps <= 0.0 ||
    !std::isfinite(config_.rejected_velocity_decay) || config_.rejected_velocity_decay < 0.0 ||
    config_.rejected_velocity_decay >= 1.0 || !std::isfinite(config_.armor_switch_score_margin) ||
    config_.armor_switch_score_margin < 0.0 || config_.armor_switch_score_margin > 1.0 ||
    config_.armor_switch_confirmations == 0 || config_.armor_switch_confirmations > 10 ||
    !std::isfinite(config_.ambiguous_yaw_correction_rad) ||
    config_.ambiguous_yaw_correction_rad <= 0.0 || config_.ambiguous_yaw_correction_rad > M_PI ||
    !std::isfinite(config_.ambiguous_yaw_rate_correction_rad_s) ||
    config_.ambiguous_yaw_rate_correction_rad_s <= 0.0) {
    throw std::invalid_argument("invalid target estimator configuration");
  }
}

void TargetEstimator::init(const WorldArmor & armor, double stamp_seconds)
{
  if (
    !std::isfinite(stamp_seconds) || !armor.position.array().isFinite().all() ||
    !std::isfinite(armor.yaw)) {
    throw std::invalid_argument("invalid target initialization");
  }

  const double radius = config_.initial_radius_m;
  x_.setZero();
  x_(0) = armor.position.x() + radius * std::cos(armor.yaw);
  x_(2) = armor.position.y() + radius * std::sin(armor.yaw);
  x_(4) = armor.position.z();
  x_(6) = wrappedAngle(armor.yaw);
  x_(8) = radius;

  P_.setZero();
  const double position_variance =
    std::pow(std::max(armor.position_std_m, config_.default_position_std_m), 2.0);
  const double yaw_variance =
    std::pow(std::max(armor.yaw_std_rad, config_.default_yaw_std_rad), 2.0);
  P_.diagonal() << position_variance, 0.25, position_variance, 0.25, position_variance, 0.25,
    yaw_variance, 0.25, 0.01, 0.01, 0.01;

  stamp_seconds_ = stamp_seconds;
  health_ = {};
  health_.initialized = true;
  recent_measurements_.clear();
  pending_armor_switch_ = 0;
  pending_armor_switch_count_ = 0;
}

void TargetEstimator::predict(double dt)
{
  if (!health_.initialized) {
    throw std::logic_error("target estimator is not initialized");
  }
  if (!std::isfinite(dt)) {
    throw std::invalid_argument("non-finite prediction interval");
  }

  StateMatrix transition = StateMatrix::Identity();
  transition(0, 1) = dt;
  transition(2, 3) = dt;
  transition(4, 5) = dt;
  transition(6, 7) = dt;

  x_ = transition * x_;
  x_(6) = wrappedAngle(x_(6));
  x_(5) =
    std::max(-config_.max_vertical_speed_mps, std::min(config_.max_vertical_speed_mps, x_(5)));

  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  const double position_q = config_.process_accel_variance;
  const double yaw_q = config_.process_yaw_accel_variance;
  StateMatrix process = StateMatrix::Zero();
  for (int axis : {0, 2, 4}) {
    process(axis, axis) = dt4 * position_q / 4.0;
    process(axis, axis + 1) = dt3 * position_q / 2.0;
    process(axis + 1, axis) = dt3 * position_q / 2.0;
    process(axis + 1, axis + 1) = dt2 * position_q;
  }
  process(6, 6) = dt4 * yaw_q / 4.0;
  process(6, 7) = dt3 * yaw_q / 2.0;
  process(7, 6) = dt3 * yaw_q / 2.0;
  process(7, 7) = dt2 * yaw_q;
  process(8, 8) = dt2 * config_.process_radius_variance;
  process(9, 9) = dt2 * config_.process_radius_variance;
  process(10, 10) = dt2 * config_.process_radius_variance;
  P_ = transition * P_ * transition.transpose() + process;
  P_ = 0.5 * (P_ + P_.transpose());
}

void TargetEstimator::update(const WorldArmor & armor)
{
  if (!health_.initialized) {
    throw std::logic_error("target estimator is not initialized");
  }
  if (
    !armor.position.array().isFinite().all() || !std::isfinite(armor.yaw) ||
    !std::isfinite(armor.stamp_seconds)) {
    throw std::invalid_argument("invalid target measurement");
  }

  const std::size_t armor_index = matchArmor(armor);
  MeasurementVector residual = measurement(armor);
  residual(0) = armor.position.x() - armorPosition(x_, armor_index).x();
  residual(1) = armor.position.y() - armorPosition(x_, armor_index).y();
  residual(2) = armor.position.z() - armorPosition(x_, armor_index).z();
  residual(3) = wrappedAngle(armor.yaw - armorYaw(x_, armor_index));

  const MeasurementMatrix H = measurementJacobian(armor_index);
  const MeasurementCovariance R = measurementCovariance(armor);
  const MeasurementCovariance S = H * P_ * H.transpose() + R;
  const MeasurementVector solved = S.ldlt().solve(residual);
  const double nis = residual.dot(solved);

  health_.measurement_accepted = false;
  health_.armor_switched = health_.armor_index != static_cast<int>(armor_index);
  health_.armor_index = static_cast<int>(armor_index);
  health_.nis = nis;
  stamp_seconds_ = armor.stamp_seconds;

  if (
    std::isfinite(nis) && nis <= config_.nis_threshold &&
    std::isfinite(solved.array().abs().sum())) {
    const GainMatrix PHt = P_ * H.transpose();
    const GainMatrix K = PHt * S.inverse();
    const StateMatrix identity = StateMatrix::Identity();
    const StateMatrix correction = identity - K * H;

    const StateVector state_before = x_;
    MeasurementVector state_residual = residual;
    if (armor.ambiguous) {
      state_residual(3) = std::max(
        -config_.ambiguous_yaw_correction_rad,
        std::min(config_.ambiguous_yaw_correction_rad, state_residual(3)));
    }
    x_ = state_before + K * state_residual;
    if (armor.ambiguous) {
      const double yaw_delta = wrappedAngle(x_(6) - state_before(6));
      const double yaw_correction = std::max(
        -config_.ambiguous_yaw_correction_rad,
        std::min(config_.ambiguous_yaw_correction_rad, yaw_delta));
      x_(6) = wrappedAngle(state_before(6) + yaw_correction);
      const double yaw_rate_delta = x_(7) - state_before(7);
      const double yaw_rate_correction = std::max(
        -config_.ambiguous_yaw_rate_correction_rad_s,
        std::min(config_.ambiguous_yaw_rate_correction_rad_s, yaw_rate_delta));
      x_(7) = state_before(7) + yaw_rate_correction;
    }
    x_(6) = wrappedAngle(x_(6));
    P_ = correction * P_ * correction.transpose() + K * R * K.transpose();
    P_ = 0.5 * (P_ + P_.transpose());

    health_.measurement_accepted = true;
    ++health_.accepted_frames;
    recent_measurements_.push_back(true);
  } else {
    x_(5) *= config_.rejected_velocity_decay;
    ++health_.rejected_frames;
    recent_measurements_.push_back(false);
  }

  while (recent_measurements_.size() > config_.health_window) {
    recent_measurements_.pop_front();
  }
  refreshHealth();
}

std::vector<WorldArmor> TargetEstimator::armors() const
{
  if (!health_.initialized) {
    return {};
  }
  std::vector<WorldArmor> result;
  result.reserve(config_.armors_num);
  for (std::size_t index = 0; index < config_.armors_num; ++index) {
    WorldArmor armor;
    armor.id = "target";
    armor.position = armorPosition(x_, index);
    armor.yaw = armorYaw(x_, index);
    armor.stamp_seconds = stamp_seconds_;
    result.push_back(armor);
  }
  return result;
}

TargetState TargetEstimator::state() const
{
  if (!health_.initialized) {
    throw std::logic_error("target estimator is not initialized");
  }
  TargetState state;
  state.center = Eigen::Vector3d(x_(0), x_(2), x_(4));
  state.velocity = Eigen::Vector3d(x_(1), x_(3), x_(5));
  state.armors_num = config_.armors_num;
  state.yaw = x_(6);
  state.yaw_rate = x_(7);
  state.radius = x_(8);
  state.radius_delta = x_(9);
  state.z_delta = x_(10);
  return state;
}

TrackingHealth TargetEstimator::health() const { return health_; }

Eigen::Vector3d TargetEstimator::armorPosition(
  const StateVector & state, std::size_t armor_index) const
{
  const double angle = armorYaw(state, armor_index);
  const bool alternate = config_.armors_num == 4 && (armor_index % 2 == 1);
  const double radius = state(8) + (alternate ? state(9) : 0.0);
  return Eigen::Vector3d(
    state(0) - radius * std::cos(angle), state(2) - radius * std::sin(angle),
    state(4) + (alternate ? state(10) : 0.0));
}

double TargetEstimator::armorYaw(const StateVector & state, std::size_t armor_index) const
{
  return wrappedAngle(
    state(6) +
    static_cast<double>(armor_index) * 2.0 * M_PI / static_cast<double>(config_.armors_num));
}

TargetEstimator::MeasurementVector TargetEstimator::measurement(const WorldArmor & armor) const
{
  return MeasurementVector(armor.position.x(), armor.position.y(), armor.position.z(), armor.yaw);
}

TargetEstimator::MeasurementMatrix TargetEstimator::measurementJacobian(
  std::size_t armor_index) const
{
  const double angle = armorYaw(x_, armor_index);
  const bool alternate = config_.armors_num == 4 && (armor_index % 2 == 1);
  const double radius = x_(8) + (alternate ? x_(9) : 0.0);

  MeasurementMatrix jacobian = MeasurementMatrix::Zero();
  jacobian(0, 0) = 1.0;
  jacobian(0, 6) = radius * std::sin(angle);
  jacobian(0, 8) = -std::cos(angle);
  if (alternate) {
    jacobian(0, 9) = -std::cos(angle);
  }

  jacobian(1, 2) = 1.0;
  jacobian(1, 6) = -radius * std::cos(angle);
  jacobian(1, 8) = -std::sin(angle);
  if (alternate) {
    jacobian(1, 9) = -std::sin(angle);
  }

  jacobian(2, 4) = 1.0;
  if (alternate) {
    jacobian(2, 10) = 1.0;
  }

  jacobian(3, 6) = 1.0;
  return jacobian;
}

TargetEstimator::MeasurementCovariance TargetEstimator::measurementCovariance(
  const WorldArmor & armor) const
{
  const double position_std = std::max(
    {armor.position_std_m, config_.default_position_std_m,
     std::isfinite(armor.quality)
       ? config_.default_position_std_m * (1.0 - std::max(0.0, std::min(1.0, armor.quality)))
       : 0.0});
  const double yaw_std = std::max(
    {armor.yaw_std_rad, config_.default_yaw_std_rad,
     std::isfinite(armor.quality)
       ? config_.default_yaw_std_rad * (1.0 - std::max(0.0, std::min(1.0, armor.quality)))
       : 0.0});
  const double ambiguity_scale = armor.ambiguous ? 4.0 : 1.0;

  MeasurementCovariance covariance = MeasurementCovariance::Zero();
  covariance(0, 0) = position_std * position_std * ambiguity_scale;
  covariance(1, 1) = covariance(0, 0);
  covariance(2, 2) = covariance(0, 0);
  covariance(3, 3) = yaw_std * yaw_std * ambiguity_scale;
  return covariance;
}

std::size_t TargetEstimator::matchArmor(const WorldArmor & armor)
{
  std::size_t best_index = 0;
  double best_score = std::numeric_limits<double>::infinity();
  double current_score = std::numeric_limits<double>::infinity();
  const double position_scale =
    std::max(0.10, std::max(armor.position_std_m, config_.default_position_std_m));
  const double yaw_scale = std::max(0.10, std::max(armor.yaw_std_rad, config_.default_yaw_std_rad));
  for (std::size_t index = 0; index < config_.armors_num; ++index) {
    const double position_error =
      (armor.position - armorPosition(x_, index)).norm() / position_scale;
    const double yaw_error = std::abs(wrappedAngle(armor.yaw - armorYaw(x_, index))) / yaw_scale;
    const double score = position_error + yaw_error;
    if (index == static_cast<std::size_t>(health_.armor_index)) {
      current_score = score;
    }
    if (score < best_score) {
      best_score = score;
      best_index = index;
    }
  }

  const std::size_t current_index = static_cast<std::size_t>(health_.armor_index);
  if (current_index >= config_.armors_num || best_index == current_index) {
    pending_armor_switch_count_ = 0;
    return best_index;
  }
  const double improvement = std::isfinite(current_score)
                               ? (current_score - best_score) / std::max(current_score, 1.0e-9)
                               : 1.0;
  if (improvement < config_.armor_switch_score_margin) {
    pending_armor_switch_count_ = 0;
    return current_index;
  }
  if (pending_armor_switch_count_ > 0 && pending_armor_switch_ == best_index) {
    ++pending_armor_switch_count_;
  } else {
    pending_armor_switch_ = best_index;
    pending_armor_switch_count_ = 1;
  }
  if (pending_armor_switch_count_ >= config_.armor_switch_confirmations) {
    pending_armor_switch_count_ = 0;
    return best_index;
  }
  return current_index;
}

void TargetEstimator::refreshHealth()
{
  const double radius_2 = x_(8) + x_(9);
  health_.diverged = !x_.array().isFinite().all() || x_(8) < config_.min_radius_m ||
                     x_(8) > config_.max_radius_m || radius_2 < config_.min_radius_m ||
                     radius_2 > config_.max_radius_m;

  if (!recent_measurements_.empty()) {
    const std::size_t rejected = static_cast<std::size_t>(
      std::count(recent_measurements_.begin(), recent_measurements_.end(), false));
    health_.rejection_rate =
      static_cast<double>(rejected) / static_cast<double>(recent_measurements_.size());
  } else {
    health_.rejection_rate = 0.0;
  }
  health_.converged = !health_.diverged && health_.accepted_frames >= 4 &&
                      health_.rejection_rate <= config_.max_rejection_rate;
}

}  // namespace rm_auto_aim_core
