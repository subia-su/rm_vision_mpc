#ifndef RM_SERIAL_DRIVER__AIM_REFERENCE_GUARD_HPP_
#define RM_SERIAL_DRIVER__AIM_REFERENCE_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace rm_serial_driver
{
struct AimReferenceGuardConfig
{
  double yaw_time_constant_s = 0.06;
  double pitch_time_constant_s = 0.06;
  double yaw_deadband_rad = 0.0015;
  double pitch_deadband_rad = 0.0008;
  double hold_timeout_s = 0.5;
};

struct AimReferenceState
{
  double yaw = 0.0;
  double pitch = 0.0;
};

class AimReferenceGuard
{
public:
  explicit AimReferenceGuard(const AimReferenceGuardConfig & config = {}) : config_(config)
  {
    if (
      !std::isfinite(config_.yaw_time_constant_s) || config_.yaw_time_constant_s <= 0.0 ||
      !std::isfinite(config_.pitch_time_constant_s) || config_.pitch_time_constant_s <= 0.0 ||
      !std::isfinite(config_.yaw_deadband_rad) || config_.yaw_deadband_rad < 0.0 ||
      !std::isfinite(config_.pitch_deadband_rad) || config_.pitch_deadband_rad < 0.0 ||
      !std::isfinite(config_.hold_timeout_s) || config_.hold_timeout_s <= 0.0) {
      throw std::invalid_argument("invalid aim reference guard configuration");
    }
  }

  AimReferenceState update(const std::string & id, double stamp_seconds, double yaw, double pitch)
  {
    if (
      id.empty() || !std::isfinite(stamp_seconds) || !std::isfinite(yaw) || !std::isfinite(pitch)) {
      reset();
      return {yaw, pitch};
    }

    const bool discontinuous = !initialized_ || id != id_ || stamp_seconds <= stamp_seconds_ ||
                               stamp_seconds - stamp_seconds_ > config_.hold_timeout_s;
    if (discontinuous) {
      output_ = {wrap(yaw), pitch};
    } else {
      const double dt = stamp_seconds - stamp_seconds_;
      const double yaw_delta = wrap(yaw - output_.yaw);
      if (std::abs(yaw_delta) >= config_.yaw_deadband_rad) {
        const double alpha = 1.0 - std::exp(-dt / config_.yaw_time_constant_s);
        output_.yaw = wrap(output_.yaw + alpha * yaw_delta);
      }
      const double pitch_delta = pitch - output_.pitch;
      if (std::abs(pitch_delta) >= config_.pitch_deadband_rad) {
        const double alpha = 1.0 - std::exp(-dt / config_.pitch_time_constant_s);
        output_.pitch += alpha * pitch_delta;
      }
    }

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

  static double wrap(double value) { return std::remainder(value, 2.0 * std::acos(-1.0)); }

private:
  AimReferenceGuardConfig config_;
  bool initialized_ = false;
  std::string id_;
  double stamp_seconds_ = 0.0;
  AimReferenceState output_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__AIM_REFERENCE_GUARD_HPP_
