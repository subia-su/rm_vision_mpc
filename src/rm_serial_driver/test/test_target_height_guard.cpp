#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "rm_serial_driver/target_height_guard.hpp"

int main()
{
  rm_serial_driver::TargetHeightGuardConfig config;
  config.max_vertical_speed_mps = 0.35;
  config.hold_timeout_s = 1.0;
  config.filter_time_constant_s = 0.12;
  config.median_window = 7;
  rm_serial_driver::TargetHeightGuard guard(config);

  auto state = guard.update("3", 10.0, 0.40, 0.08, 0.10);
  assert(std::abs(state.z - 0.40) < 1e-12);

  state = guard.update("3", 10.02, 0.60, 0.16, 0.40);
  assert(state.z <= 0.407 + 1e-12);
  assert(state.dz <= 0.087 + 1e-12);
  assert(std::abs(state.vz) <= 0.35 + 1e-12);

  state = guard.update("3", 10.04, 0.40, 0.08, -0.10);
  assert(state.z >= 0.386 - 1e-12);

  state = guard.update("4", 10.06, -0.20, 0.0, 0.0);
  assert(std::abs(state.z + 0.20) < 1e-12);

  state = guard.update("4", 11.20, 0.50, 0.10, 0.20);
  assert(std::abs(state.z - 0.50) < 1e-12);

  rm_serial_driver::TargetHeightGuard smooth_guard(config);
  std::vector<double> smooth_z;
  smooth_guard.update("3", 20.0, 0.40, 0.0, 0.0);
  for (int index = 1; index < 80; ++index) {
    const double raw_z = 0.40 + ((index % 2) ? 0.06 : -0.06);
    state = smooth_guard.update("3", 20.0 + index * 0.02, raw_z, 0.0, 0.0);
    if (index >= 40) {
      smooth_z.push_back(state.z);
    }
  }
  const auto bounds = std::minmax_element(smooth_z.begin(), smooth_z.end());
  assert(*bounds.second - *bounds.first < 0.015);

  std::cout << "Target height guard: rate limit/id/gap PASS\n";
}
