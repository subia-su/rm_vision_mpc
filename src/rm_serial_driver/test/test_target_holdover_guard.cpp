#include <cassert>
#include <iostream>

#include "rm_serial_driver/target_holdover_guard.hpp"

int main()
{
  rm_serial_driver::TargetHoldoverConfig config;
  config.holdover_ns = 250'000'000ULL;
  rm_serial_driver::TargetHoldoverGuard guard(config);

  auto decision = guard.update("3", 4, true, 100'000'000ULL);
  assert(!decision.hold_previous && !decision.reset_continuity);

  decision = guard.update("", 0, false, 150'000'000ULL);
  assert(decision.hold_previous && !decision.reset_continuity);

  decision = guard.update("3", 4, true, 200'000'000ULL);
  assert(!decision.hold_previous && !decision.reset_continuity);

  decision = guard.update("4", 4, true, 220'000'000ULL);
  assert(!decision.hold_previous && decision.reset_continuity);

  decision = guard.update("", 0, false, 240'000'000ULL);
  assert(decision.hold_previous && !decision.reset_continuity);

  decision = guard.update("", 0, false, 500'000'000ULL);
  assert(!decision.hold_previous && decision.reset_continuity);

  std::cout << "Target holdover: short loss/timeout/id-change PASS\n";
}
