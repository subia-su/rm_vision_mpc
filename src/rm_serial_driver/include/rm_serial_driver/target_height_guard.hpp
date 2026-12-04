#ifndef RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_
#define RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rm_serial_driver
{
struct TargetHeightGuardConfig
{
  double max_vertical_speed_mps = 0.35;
  double hold_timeout_s = 1.0;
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
      !std::isfinite(config_.hold_timeout_s) || config_.hold_timeout_s <= 0.0) {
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
    if (!discontinuous) {
      const double dt = stamp_seconds - stamp_seconds_;
      const double max_step = config_.max_vertical_speed_mps * dt;
      z = output_.z + std::max(-max_step, std::min(max_step, z - output_.z));
      dz = output_.dz + std::max(-max_step, std::min(max_step, dz - output_.dz));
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
  }

private:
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
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_HEIGHT_GUARD_HPP_
