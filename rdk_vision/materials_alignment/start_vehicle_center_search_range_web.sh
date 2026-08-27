#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

CONFIG="${CONFIG:-$SCRIPT_DIR/vehicle_center_search_config.json}"
PORT="${PORT:-8089}"
CAMERA_PID=""
WEB_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$WEB_PID" ]] || kill "$WEB_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if pgrep -x mipi_cam >/dev/null 2>&1 || \
   pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "Stop the two-stage or other camera program before search calibration." >&2
  exit 1
fi

ros2 run mipi_cam mipi_cam --ros-args \
  -p device_mode:=dual -p dual_combine:=1 \
  -p image_width:=1280 -p image_height:=1088 -p framerate:=30.0 \
  -p rotation:=90.0 -p cal_rotation:=90.0 -p gdc_enable:=False \
  -p lpwm_enable:=True -p frame_ts_type:=realtime -p out_format:=nv12 \
  -p channel:=2 -p channel2:=0 --log-level ERROR &
CAMERA_PID=$!
sleep 3

python3 -u "$SCRIPT_DIR/vehicle_center_range_web.py" \
  --topic /image_combine_raw --combined --eye left \
  --config "$CONFIG" --max-fps 15 --port "$PORT" &
WEB_PID=$!

echo "Search-center calibration: http://<RDK-IP>:$PORT"
echo "Configuration: $CONFIG"
wait -n "$CAMERA_PID" "$WEB_PID"

