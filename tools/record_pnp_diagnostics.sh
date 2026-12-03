#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
TIMESTAMP="$(date '+%Y%m%d-%H%M%S')"
BAG_DIR="${1:-${WORKSPACE_DIR}/logs/pnp_bags/pnp-${TIMESTAMP}}"

cd "${WORKSPACE_DIR}"
source tools/setup_local.sh
mkdir -p "$(dirname "${BAG_DIR}")"

echo "Recording PnP diagnostics to ${BAG_DIR}"
exec ros2 bag record \
  --output "${BAG_DIR}" \
  /camera_info \
  /detector/armors \
  /detector/pnp_candidates \
  /detector/yolo_boxes \
  /tracker/info \
  /tracker/target \
  /serial_driver/trajectory \
  /serial_driver/planner_status \
  /tf \
  /tf_static
