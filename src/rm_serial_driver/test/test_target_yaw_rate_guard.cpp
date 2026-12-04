#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "rm_serial_driver/target_yaw_rate_guard.hpp"

using rm_serial_driver::TargetYawRateGuard;
using rm_serial_driver::TargetYawRateGuardConfig;

int main()
{
  TargetYawRateGuardConfig config;
  config.reversal_window_ns = 500;
  config.unstable_hold_ns = 300;
  config.reversal_deadband_rad_s = 0.2;
  config.max_reversals = 2;
  TargetYawRateGuard guard(config);

  auto state = guard.update("3", 4, 0.5, 2.0, 1000);
  assert(!state.held && state.v_yaw == 2.0);
  state = guard.update("3", 4, 0.51, 2.1, 1100);
  assert(!state.held);
  state = guard.update("3", 4, 0.52, -2.0, 1200);
  state = guard.update("3", 4, 0.53, 2.0, 1300);
  assert(state.held && state.v_yaw == 0.0);
  state = guard.update("3", 4, 0.9, -2.0, 1400);
  assert(state.held && state.yaw == 0.52);
  state = guard.update("3", 4, 0.91, 2.0, 2101);
  assert(!state.held);

  guard.reset();
  state = guard.update("4", 4, 0.6, 0.0, 2000);
  assert(!state.held && state.yaw == 0.6);
  for (int i = 1; i <= 5; ++i) {
    state = guard.update("4", 4, 0.6 + 0.01 * i, 2.0, 2000 + 100 * i);
    assert(!state.held);
  }
  state = guard.update("5", 4, 0.7, 0.0, 3000);
  assert(!state.held);

  guard.reset();
  std::vector<double> stable_yaw;
  std::vector<double> stable_yaw_rate;
  for (int index = 0; index < 80; ++index) {
    const double raw_yaw = 0.5 + ((index % 2) ? 0.04 : -0.04);
    const double raw_yaw_rate = (index % 2) ? 0.30 : -0.30;
    state = guard.update("6", 4, raw_yaw, raw_yaw_rate, 4000 + index * 10'000'000);
    if (index >= 30) {
      stable_yaw.push_back(state.yaw);
      stable_yaw_rate.push_back(state.v_yaw);
    }
  }
  const auto bounds = std::minmax_element(stable_yaw.begin(), stable_yaw.end());
  assert(*bounds.second - *bounds.first < 0.01);
  const auto rate_bounds = std::minmax_element(stable_yaw_rate.begin(), stable_yaw_rate.end());
  assert(*rate_bounds.second - *rate_bounds.first < 0.10);

  std::cout << "Target yaw-rate guard: stable spin/reversal hold/reset PASS\n";
}
