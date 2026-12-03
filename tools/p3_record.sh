#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LABEL=""
DURATION=10
OUTPUT_ROOT=""

usage() {
  echo "usage: $0 --label NAME [--duration SECONDS] [--output-root DIR]"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --label) LABEL="${2:?missing label}"; shift 2 ;;
    --duration) DURATION="${2:?missing duration}"; shift 2 ;;
    --output-root) OUTPUT_ROOT="${2:?missing output root}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n "$LABEL" ]] || { usage >&2; exit 2; }
[[ "$DURATION" =~ ^[1-9][0-9]*$ ]] || { echo "duration must be a positive integer" >&2; exit 2; }

SAFE_LABEL="${LABEL//[^A-Za-z0-9_.-]/_}"
TIMESTAMP="$(date '+%Y%m%d-%H%M%S')"
OUTPUT_ROOT="${OUTPUT_ROOT:-${WORKSPACE_DIR}/logs/p3_calibration/${TIMESTAMP}}"
BAG_DIR="${OUTPUT_ROOT}/${SAFE_LABEL}"

cd "$WORKSPACE_DIR"
set +u
source tools/setup_local.sh
set -u

if ! ros2 topic list 2>/dev/null | grep -qx "/image_raw"; then
  echo "required topic /image_raw is not available" >&2
  exit 1
fi
if [[ -e "$BAG_DIR" ]]; then
  echo "output already exists: $BAG_DIR" >&2
  exit 1
fi

mkdir -p "$OUTPUT_ROOT"
printf '{\n  "label": "%s",\n  "duration_s": %s,\n  "bag": "%s"\n}\n' \
  "$LABEL" "$DURATION" "$BAG_DIR" > "${OUTPUT_ROOT}/${SAFE_LABEL}.metadata.json"

echo "Recording ${LABEL} for ${DURATION}s: ${BAG_DIR}"
ros2 bag record \
  --output "$BAG_DIR" \
  /image_raw \
  /camera_info \
  /detector/armors \
  /detector/pnp_candidates \
  /detector/yolo_boxes \
  /tracker/target \
  /tracker/info \
  /serial_driver/trajectory \
  /serial_driver/planner_status \
  /tf \
  /tf_static &
RECORDER_PID=$!

cleanup_recorder() {
  if kill -0 "$RECORDER_PID" 2>/dev/null; then
    kill -INT "$RECORDER_PID" 2>/dev/null || true
  fi
}
trap cleanup_recorder INT TERM

sleep "$DURATION"
cleanup_recorder
for _ in $(seq 1 40); do
  if ! kill -0 "$RECORDER_PID" 2>/dev/null; then
    break
  fi
  sleep 0.25
done
if kill -0 "$RECORDER_PID" 2>/dev/null; then
  echo "ros2 bag record did not stop within 10 seconds" >&2
  kill -TERM "$RECORDER_PID" 2>/dev/null || true
fi
set +e
wait "$RECORDER_PID"
RECORD_RC=$?
set -e
trap - INT TERM
if [[ ! -f "${BAG_DIR}/metadata.yaml" ]]; then
  echo "ros2 bag record did not create a complete bag (exit ${RECORD_RC})" >&2
  exit 1
fi

python3 tools/p3_analyze_bag.py "$BAG_DIR" \
  --output "${OUTPUT_ROOT}/${SAFE_LABEL}.summary.json"
