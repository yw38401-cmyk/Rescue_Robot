#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

PORT="${PORT:-8089}"
TOPIC="${TOPIC:-/image_raw}"
MAX_FPS="${MAX_FPS:-15}"
FPS="${FPS:-30.0}"
PROCESSING_WIDTH="${PROCESSING_WIDTH:-640}"
CENTER_CONFIG="${CENTER_CONFIG:-$SCRIPT_DIR/vehicle_center_search_config.json}"
CAPTURE_CONFIG="${CAPTURE_CONFIG:-$SCRIPT_DIR/vehicle_capture_range_config.json}"
CAMERA_PID=""
APP_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$APP_PID" ]] || kill "$APP_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ ! -f "$CENTER_CONFIG" ]]; then
  echo "Existing center-line config not found: $CENTER_CONFIG" >&2
  exit 1
fi

python3 -m py_compile \
  "$SCRIPT_DIR/camera_web.py" \
  "$SCRIPT_DIR/capture_range_config.py" \
  "$SCRIPT_DIR/vehicle_capture_range_web.py"

if pgrep -x mipi_cam >/dev/null 2>&1 || \
   pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "Stop the running vision/camera program before capture calibration." >&2
  echo "This calibrator must own the same single-left camera mode as capture." >&2
  exit 1
else
  ros2 run mipi_cam mipi_cam --ros-args \
    -p device_mode:=single -p channel:=2 \
    -p image_width:=1280 -p image_height:=1088 -p framerate:="$FPS" \
    -p rotation:=270.0 -p cal_rotation:=270.0 -p gdc_enable:=False \
    -p lpwm_enable:=True -p frame_ts_type:=realtime -p out_format:=nv12 \
    --log-level ERROR &
  CAMERA_PID=$!
  sleep 3
  if ! kill -0 "$CAMERA_PID" 2>/dev/null; then
    echo "Single-left MIPI camera failed during startup." >&2
    exit 1
  fi
fi

python3 -u "$SCRIPT_DIR/vehicle_capture_range_web.py" \
  --topic "$TOPIC" --eye left --no-combined --no-rotate-180 \
  --processing-width "$PROCESSING_WIDTH" \
  --center-config "$CENTER_CONFIG" --capture-config "$CAPTURE_CONFIG" \
  --max-fps "$MAX_FPS" --port "$PORT" &
APP_PID=$!

echo "Capture-range calibration PID: $APP_PID"
echo "Open http://<RDK-IP>:$PORT"
echo "Source: single left /image_raw, displayed as 640x544 (capture runtime coordinates)"
echo "Click order: top-left -> top-right -> bottom-right -> bottom-left"
echo "Saved capture config: $CAPTURE_CONFIG"

wait -n "$CAMERA_PID" "$APP_PID"
