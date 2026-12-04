#ifndef RM_SERIAL_DRIVER__TARGET_PLANAR_GUARD_HPP_
#define RM_SERIAL_DRIVER__TARGET_PLANAR_GUARD_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <string>

namespace rm_serial_driver
{
struct TargetPlanarGuardConfig
{
  double max_speed_mps = 2.0;
  double hold_timeout_s = 1.0;
  double filter_time_constant_s = 0.10;
  double deadband_m = 0.003;
  std::size_t median_window = 5;
};

struct TargetPlanarState
{
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

class TargetPlanarGuard
{
public:
  explicit TargetPlanarGuard(const TargetPlanarGuardConfig & config = {}) : config_(config)
  {
    if (
      !std::isfinite(config_.max_speed_mps) || config_.max_speed_mps <= 0.0 ||
      !std::isfinite(config_.hold_timeout_s) || config_.hold_timeout_s <= 0.0 ||
      !std::isfinite(config_.filter_time_constant_s) || config_.filter_time_constant_s <= 0.0 ||
      !std::isfinite(config_.deadband_m) || config_.deadband_m < 0.0 || config_.median_window < 3 ||
      config_.median_window > 15) {
      throw std::invalid_argument("invalid target planar guard configuration");
    }
  }

  TargetPlanarState update(
    const std::string & id, double stamp_seconds, double x, double y, double vx, double vy)
  {
    if (
      id.empty() || !std::isfinite(stamp_seconds) || !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(vx) || !std::isfinite(vy)) {
      reset();
      return {x, y, clamp(vx), clamp(vy)};
    }

    const bool discontinuous = !initialized_ || id != id_ || stamp_seconds <= stamp_seconds_ ||
                               stamp_seconds - stamp_seconds_ > config_.hold_timeout_s;
    if (discontinuous) {
      x_history_.clear();
      y_history_.clear();
      vx_history_.clear();
      vy_history_.clear();
      output_ = {x, y, clamp(vx), clamp(vy)};
    } else {
      const double dt = stamp_seconds - stamp_seconds_;
      x_history_.push_back(x);
      y_history_.push_back(y);
      vx_history_.push_back(vx);
      vy_history_.push_back(vy);
      while (x_history_.size() > config_.median_window) {
        x_history_.pop_front();
        y_history_.pop_front();
        vx_history_.pop_front();
        vy_history_.pop_front();
      }
      const double alpha = 1.0 - std::exp(-dt / config_.filter_time_constant_s);
      const double max_step = config_.max_speed_mps * dt;
      const double filtered_x = output_.x + alpha * (median(x_history_) - output_.x);
      const double filtered_y = output_.y + alpha * (median(y_history_) - output_.y);
      if (std::abs(filtered_x - output_.x) >= config_.deadband_m) {
        output_.x += std::max(-max_step, std::min(max_step, filtered_x - output_.x));
      }
      if (std::abs(filtered_y - output_.y) >= config_.deadband_m) {
        output_.y += std::max(-max_step, std::min(max_step, filtered_y - output_.y));
      }
      output_.vx += alpha * (median(vx_history_) - output_.vx);
      output_.vy += alpha * (median(vy_history_) - output_.vy);
      output_.vx = clamp(output_.vx);
      output_.vy = clamp(output_.vy);
    }
    if (discontinuous) {
      x_history_.push_back(output_.x);
      y_history_.push_back(output_.y);
      vx_history_.push_back(output_.vx);
      vy_history_.push_back(output_.vy);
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
    x_history_.clear();
    y_history_.clear();
    vx_history_.clear();
    vy_history_.clear();
  }

private:
  static double median(std::deque<double> values)
  {
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
  }

  double clamp(double value) const
  {
    return std::max(-config_.max_speed_mps, std::min(config_.max_speed_mps, value));
  }

  TargetPlanarGuardConfig config_;
  bool initialized_ = false;
  std::string id_;
  double stamp_seconds_ = 0.0;
  TargetPlanarState output_;
  std::deque<double> x_history_;
  std::deque<double> y_history_;
  std::deque<double> vx_history_;
  std::deque<double> vy_history_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_PLANAR_GUARD_HPP_
