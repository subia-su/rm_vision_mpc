#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "rm_serial_driver/target_planar_guard.hpp"

int main()
{
  rm_serial_driver::TargetPlanarGuardConfig config;
  config.max_speed_mps = 2.0;
  config.filter_time_constant_s = 0.10;
  config.deadband_m = 0.003;
  config.median_window = 5;
  rm_serial_driver::TargetPlanarGuard guard(config);

  std::vector<double> xs;
  std::vector<double> ys;
  std::vector<double> vxs;
  guard.update("3", 10.0, 0.5, -2.0, 0.0, 0.0);
  for (int index = 1; index < 100; ++index) {
    const double x = 0.5 + ((index % 2) ? 0.02 : -0.02);
    const double y = -2.0 + ((index % 2) ? 0.03 : -0.03);
    const double vx = (index % 2) ? 0.2 : -0.2;
    const auto state = guard.update("3", 10.0 + index * 0.02, x, y, vx, vx);
    if (index >= 50) {
      xs.push_back(state.x);
      ys.push_back(state.y);
      vxs.push_back(state.vx);
    }
  }

  const auto xb = std::minmax_element(xs.begin(), xs.end());
  const auto yb = std::minmax_element(ys.begin(), ys.end());
  const auto vb = std::minmax_element(vxs.begin(), vxs.end());
  assert(*xb.second - *xb.first < 0.012);
  assert(*yb.second - *yb.first < 0.018);
  assert(*vb.second - *vb.first < 0.12);

  const auto changed = guard.update("4", 12.0, -0.8, 1.2, 0.0, 0.0);
  assert(std::abs(changed.x + 0.8) < 1e-12);
  assert(std::abs(changed.y - 1.2) < 1e-12);

  std::cout << "Target planar guard: filtering/id/reset PASS\n";
}
