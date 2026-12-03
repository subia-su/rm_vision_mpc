#!/usr/bin/env bash
set -eo pipefail

cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash

build_base=build/tinympc_adapter_stage_20261203
install_base=install/tinympc_adapter_stage_20261203

colcon build \
  --packages-select rm_serial_driver \
  --build-base "${build_base}" \
  --install-base "${install_base}" \
  --symlink-install \
  --event-handlers console_direct+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release

ctest --test-dir "${build_base}/rm_serial_driver" --output-on-failure
