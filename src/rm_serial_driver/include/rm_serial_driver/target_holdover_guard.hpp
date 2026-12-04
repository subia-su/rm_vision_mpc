#ifndef RM_SERIAL_DRIVER__TARGET_HOLDOVER_GUARD_HPP_
#define RM_SERIAL_DRIVER__TARGET_HOLDOVER_GUARD_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

namespace rm_serial_driver
{
struct TargetHoldoverConfig
{
  std::uint64_t holdover_ns = 250'000'000ULL;
};

struct TargetHoldoverDecision
{
  bool hold_previous = false;
  bool reset_continuity = false;
};

class TargetHoldoverGuard
{
public:
  explicit TargetHoldoverGuard(const TargetHoldoverConfig & config = {}) : config_(config)
  {
    if (config_.holdover_ns == 0) {
      throw std::invalid_argument("invalid target holdover configuration");
    }
  }

  TargetHoldoverDecision update(
    const std::string & id, int armors_num, bool tracking, std::uint64_t now_ns)
  {
    if (tracking) {
      if (id.empty() || armors_num <= 0) {
        reset();
        return {false, true};
      }
      const bool changed = seen_ && (id != id_ || armors_num != armors_num_);
      if (changed) {
        reset();
      }
      id_ = id;
      armors_num_ = armors_num;
      last_valid_ns_ = now_ns;
      seen_ = true;
      return {false, changed};
    }

    if (seen_ && now_ns >= last_valid_ns_ && now_ns - last_valid_ns_ <= config_.holdover_ns) {
      return {true, false};
    }
    const bool had_target = seen_;
    reset();
    return {false, had_target};
  }

  void reset()
  {
    seen_ = false;
    id_.clear();
    armors_num_ = 0;
    last_valid_ns_ = 0;
  }

private:
  TargetHoldoverConfig config_;
  bool seen_ = false;
  std::string id_;
  int armors_num_ = 0;
  std::uint64_t last_valid_ns_ = 0;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_HOLDOVER_GUARD_HPP_
