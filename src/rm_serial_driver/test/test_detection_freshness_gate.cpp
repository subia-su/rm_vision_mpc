#include <cassert>
#include <iostream>

#include "rm_serial_driver/detection_freshness_gate.hpp"

using rm_serial_driver::DetectionFreshnessConfig;
using rm_serial_driver::DetectionFreshnessGate;

int main()
{
  DetectionFreshnessConfig config;
  config.timeout_ns = 100;
  config.required_consecutive_frames = 3;
  DetectionFreshnessGate gate(config);

  gate.observe(true, 200);
  assert(gate.consecutive_frames() == 1 && !gate.ready(200));
  gate.observe(true, 220);
  assert(gate.consecutive_frames() == 2 && !gate.ready(220));
  gate.observe(true, 240);
  assert(gate.consecutive_frames() == 3 && gate.ready(240));
  assert(!gate.ready(341));

  gate.observe(false, 260);
  assert(gate.consecutive_frames() == 0 && gate.ready(260));
  assert(gate.ready(300) && !gate.ready(341));
  gate.observe(true, 380);
  gate.observe(true, 400);
  assert(!gate.ready(400));
  gate.observe(true, 420);
  assert(gate.ready(420));

  gate.observe(true, 550);
  assert(gate.consecutive_frames() == 1 && !gate.ready(550));
  gate.observe(true, 540);
  assert(gate.consecutive_frames() == 1 && !gate.ready(540));

  gate.reset();
  assert(gate.consecutive_frames() == 0 && !gate.ready(600));
  assert(rm_serial_driver::detectionWithinImageRadius(200.0, 240.0));
  assert(rm_serial_driver::detectionWithinImageRadius(243.0, 300.0));
  assert(!rm_serial_driver::detectionWithinImageRadius(250.0, 240.0));
  assert(!rm_serial_driver::detectionWithinImageRadius(NAN, 240.0));
  assert(rm_serial_driver::detectionQualityAccepted(0.2F, 2.0F, 0.01));
  assert(!rm_serial_driver::detectionQualityAccepted(0.005F, 2.0F, 0.01));
  assert(rm_serial_driver::detectionQualityAccepted(0.0F, -1.0F, 0.01));
  assert(!rm_serial_driver::detectionQualityAccepted(0.0F, 2.0F, 0.01));
  std::cout << "Detection freshness gate: stale/reacquire/clock-wrap-safe PASS\n";
}
