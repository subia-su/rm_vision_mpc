#ifndef RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_
#define RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <string>

namespace rm_serial_driver
{
struct TargetHeightGuardConfig
{
  double max_vertical_speed_mps = 0.35;
  double hold_timeout_s = 1.0;
  double filter_time_constant_s = 0.12;
  std::size_t median_window = 7;
};

struct TargetHeightState
{
  double z = 0.0;
  double dz = 0.0;
  double vz = 0.0;
};

class TargetHeightGuard
{
public:
  explicit TargetHeightGuard(const TargetHeightGuardConfig & config = {}) : config_(config)
  {
    if (
      !std::isfinite(config_.max_vertical_speed_mps) || config_.max_vertical_speed_mps <= 0.0 ||
      !std::isfinite(config_.hold_timeout_s) || config_.hold_timeout_s <= 0.0 ||
      !std::isfinite(config_.filter_time_constant_s) || config_.filter_time_constant_s <= 0.0 ||
      config_.median_window < 3 || config_.median_window > 15) {
      throw std::invalid_argument("invalid target height guard configuration");
    }
  }

  TargetHeightState update(
    const std::string & id, double stamp_seconds, double z, double dz, double vz)
  {
    if (
      id.empty() || !std::isfinite(stamp_seconds) || !std::isfinite(z) || !std::isfinite(dz) ||
      !std::isfinite(vz)) {
      reset();
      return {z, dz, clamp(vz)};
    }

    const bool discontinuous = !initialized_ || id != id_ || stamp_seconds <= stamp_seconds_ ||
                               stamp_seconds - stamp_seconds_ > config_.hold_timeout_s;
    if (discontinuous) {
      z_history_.clear();
      dz_history_.clear();
    } else {
      const double dt = stamp_seconds - stamp_seconds_;
      z_history_.push_back(z);
      dz_history_.push_back(dz);
      while (z_history_.size() > config_.median_window) {
        z_history_.pop_front();
        dz_history_.pop_front();
      }
      const double filtered_z =
        output_.z +
        (median(z_history_) - output_.z) * (1.0 - std::exp(-dt / config_.filter_time_constant_s));
      const double filtered_dz =
        output_.dz +
        (median(dz_history_) - output_.dz) * (1.0 - std::exp(-dt / config_.filter_time_constant_s));
      const double max_step = config_.max_vertical_speed_mps * dt;
      z = output_.z + std::max(-max_step, std::min(max_step, filtered_z - output_.z));
      dz = output_.dz + std::max(-max_step, std::min(max_step, filtered_dz - output_.dz));
    }
    if (discontinuous) {
      z_history_.push_back(z);
      dz_history_.push_back(dz);
    }
    vz = clamp(vz);
    output_ = {z, dz, vz};
    id_ = id;
    stamp_seconds_ = stamp_seconds;
    initialized_ = true;
    return output_;
  }

  void reset()
  {
    initialized_ = false;
    id_.clear();
    stamp_seconds_ = 0.0;
    output_ = {};
    z_history_.clear();
    dz_history_.clear();
  }

private:
  static double median(std::deque<double> values)
  {
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
  }

  double clamp(double value) const
  {
    return std::max(
      -config_.max_vertical_speed_mps, std::min(config_.max_vertical_speed_mps, value));
  }

  TargetHeightGuardConfig config_;
  bool initialized_ = false;
  std::string id_;
  double stamp_seconds_ = 0.0;
  TargetHeightState output_;
  std::deque<double> z_history_;
  std::deque<double> dz_history_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_
