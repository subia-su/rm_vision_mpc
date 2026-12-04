#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SIZE="9x7"
SQUARE="0.040"
OUTPUT_ROOT=""
CAMERA_PID=""
FRAME_RATE="10.0"
EXPOSURE_TIME_US="80000"

usage() {
  echo "usage: $0 [--size 9x7] [--square 0.040] [--output-root DIR]"
  echo "       [--frame-rate HZ] [--exposure-time-us MICROSECONDS]"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --size) SIZE="${2:?missing size}"; shift 2 ;;
    --square) SQUARE="${2:?missing square size}"; shift 2 ;;
    --output-root) OUTPUT_ROOT="${2:?missing output root}"; shift 2 ;;
    --frame-rate) FRAME_RATE="${2:?missing frame rate}"; shift 2 ;;
    --exposure-time-us) EXPOSURE_TIME_US="${2:?missing exposure time}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ "$SIZE" =~ ^[1-9][0-9]*x[1-9][0-9]*$ ]] || {
  echo "size must be NxM, for example 9x7" >&2
  exit 2
}
[[ "$SQUARE" =~ ^[0-9]+([.][0-9]+)?$ ]] || {
  echo "square size must be meters, for example 0.040" >&2
  exit 2
}
if [[ -z "${DISPLAY:-}" ]]; then
  echo "camera_calibration GUI requires DISPLAY; run this from the operator desktop" >&2
  exit 1
fi

cd "$WORKSPACE_DIR"
set +u
source tools/setup_local.sh
set -u
ros2 pkg executables camera_calibration | grep -q cameracalibrator || {
  echo "cameracalibrator is not installed" >&2
  exit 1
}
if ros2 node list 2>/dev/null | grep -qx "/armor_tracker"; then
  echo "autonomous vision is still running; stop the YOLO launch before calibration" >&2
  exit 1
fi

TIMESTAMP="$(date '+%Y%m%d-%H%M%S')"
OUTPUT_ROOT="${OUTPUT_ROOT:-${WORKSPACE_DIR}/logs/p3_calibration/${TIMESTAMP}}"
OUTPUT_DIR="${OUTPUT_ROOT}/intrinsics"
mkdir -p "$OUTPUT_DIR"

cleanup() {
  if [[ -n "$CAMERA_PID" ]] && kill -0 "$CAMERA_PID" 2>/dev/null; then
    kill -INT "$CAMERA_PID" 2>/dev/null || true
    wait "$CAMERA_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

if ! timeout 2 ros2 topic list 2>/dev/null | grep -qx "/image_raw"; then
  echo "Starting camera-only process for calibration"
  ros2 launch hik_camera hik_camera.launch.py \
    camera_info_url:=package://rm_vision_bringup/config/camera_info.yaml \
    use_sensor_data_qos:=false \
    > "${OUTPUT_DIR}/camera.log" 2>&1 &
  CAMERA_PID=$!
  for _ in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -qx "/image_raw"; then
      break
    fi
    sleep 0.5
  done
fi
if ! ros2 topic list 2>/dev/null | grep -qx "/image_raw"; then
  echo "/image_raw did not become available" >&2
  exit 1
fi

echo "Calibration brightness: frame_rate=${FRAME_RATE}Hz exposure=${EXPOSURE_TIME_US}us"
ros2 param set /hik_camera frame_rate "$FRAME_RATE" >/dev/null
ros2 param set /hik_camera exposure_time "$EXPOSURE_TIME_US" >/dev/null

echo "Board: ${SIZE} interior corners, square=${SQUARE}m"
echo "Collect at least 40 varied views, then click CALIBRATE, SAVE and close the window."
echo "Output will be copied to ${OUTPUT_DIR}; production calibration will not change."

ros2 run camera_calibration cameracalibrator \
  --size "$SIZE" \
  --square "$SQUARE" \
  --pattern chessboard \
  --no-service-check \
  --max-chessboard-speed 0.5 \
  -c narrow_stereo \
  --ros-args \
  -r image:=/image_raw \
  -r camera:=/camera_info

LATEST_ARCHIVE="$(find /tmp -maxdepth 1 -type f -name 'calibrationdata*.tar.gz' -printf '%T@ %p\n' 2>/dev/null |
  sort -nr | head -n1 | cut -d' ' -f2- || true)"
if [[ -z "$LATEST_ARCHIVE" ]]; then
  echo "No calibration archive found in /tmp; did you click SAVE?" >&2
  exit 1
fi

cp "$LATEST_ARCHIVE" "${OUTPUT_DIR}/calibrationdata.tar.gz"
tar -xzf "$LATEST_ARCHIVE" -C "$OUTPUT_DIR"
python3 tools/p3_analyze_intrinsics.py "$LATEST_ARCHIVE" --output-dir "$OUTPUT_DIR"
