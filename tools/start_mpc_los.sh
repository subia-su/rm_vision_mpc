#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if pgrep -u "$(id -u)" -x rm_serial_drive >/dev/null; then
  echo "serial_driver is already running. Stop the existing bringup first; do not open USB twice." >&2
  exit 2
fi
if [[ ! -f "$root/install/los_stage/local_setup.bash" ]]; then
  echo "Build the LOS staging overlay first (see docs/mpc_los_tuning.md)." >&2
  exit 2
fi
# ROS environment scripts may reference unset variables.
set +u
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
source "$root/install/los_stage/local_setup.bash"
set -u
cd "$root"
exec ros2 launch rm_vision_bringup yolo26_cpu_bringup.launch.py \
  aim_reference_mode:=line_of_sight "$@"
