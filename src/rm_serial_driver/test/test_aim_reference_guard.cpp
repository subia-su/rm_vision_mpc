#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "rm_serial_driver/aim_reference_guard.hpp"

int main()
{
  rm_serial_driver::AimReferenceGuardConfig config;
  config.yaw_time_constant_s = 0.06;
  config.pitch_time_constant_s = 0.06;
  config.yaw_deadband_rad = 0.0015;
  config.pitch_deadband_rad = 0.0008;
  rm_serial_driver::AimReferenceGuard guard(config);

  std::vector<double> yaw;
  std::vector<double> pitch;
  for (int index = 0; index < 100; ++index) {
    const double raw_yaw = -1.6 + ((index % 2) ? 0.01 : -0.01);
    const double raw_pitch = -0.2 + ((index % 2) ? 0.004 : -0.004);
    const auto state = guard.update("3", 10.0 + index * 0.02, raw_yaw, raw_pitch);
    if (index >= 30) {
      yaw.push_back(state.yaw);
      pitch.push_back(state.pitch);
    }
  }

  const auto yaw_bounds = std::minmax_element(yaw.begin(), yaw.end());
  const auto pitch_bounds = std::minmax_element(pitch.begin(), pitch.end());
  assert(*yaw_bounds.second - *yaw_bounds.first < 0.004);
  assert(*pitch_bounds.second - *pitch_bounds.first < 0.002);

  auto state = guard.update("3", 12.1, -1.5, -0.15);
  assert(std::abs(rm_serial_driver::AimReferenceGuard::wrap(state.yaw + 1.5)) < 0.2);
  assert(std::abs(state.pitch + 0.15) < 0.2);

  std::cout << "Aim reference guard: deadband/smoothing/id PASS\n";
}
