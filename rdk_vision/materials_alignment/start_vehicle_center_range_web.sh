#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

PORT="${PORT:-8087}"
TOPIC="${TOPIC:-/image_combine_raw}"
EYE="${EYE:-left}"
MAX_FPS="${MAX_FPS:-15}"
CONFIG="${CONFIG:-$SCRIPT_DIR/vehicle_center_range_config.json}"
CAMERA_PID=""
APP_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$APP_PID" ]] || kill "$APP_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if pgrep -x mipi_cam >/dev/null 2>&1; then
  echo "Reusing existing mipi_cam."
else
  ros2 run mipi_cam mipi_cam --ros-args \
    -p device_mode:=dual \
    -p dual_combine:=1 \
    -p image_width:=1280 \
    -p image_height:=1088 \
    -p framerate:=30.0 \
    -p rotation:=90.0 \
    -p gdc_enable:=False \
    -p cal_rotation:=90.0 \
    -p lpwm_enable:=True \
    -p frame_ts_type:=realtime \
    -p out_format:=nv12 \
    -p channel:=2 \
    -p channel2:=0 \
    --log-level ERROR &
  CAMERA_PID=$!
  echo "Camera PID: $CAMERA_PID"
fi

python3 -u "$SCRIPT_DIR/vehicle_center_range_web.py" \
  --topic "$TOPIC" --eye "$EYE" --config "$CONFIG" \
  --max-fps "$MAX_FPS" --port "$PORT" &
APP_PID=$!

echo "Range calibration PID: $APP_PID"
echo "Open http://<RDK-IP>:$PORT"
echo "Drag L1/L2 and R1/R2; changes are saved to $CONFIG"

if [[ -n "$CAMERA_PID" ]]; then
  wait -n "$CAMERA_PID" "$APP_PID"
else
  wait "$APP_PID"
fi
