#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

PORT="${PORT:-8087}"
TOPIC="${TOPIC:-/StereoNetNode/rectified_image}"
MAX_FPS="${MAX_FPS:-15}"
FPS="${FPS:-10.0}"
CONFIG="${CONFIG:-$SCRIPT_DIR/vehicle_center_range_config.json}"
STEREO_PID=""
APP_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$APP_PID" ]] || kill "$APP_PID" 2>/dev/null || true
  [[ -z "$STEREO_PID" ]] || kill "$STEREO_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "Reusing existing StereoNet rectified image."
elif pgrep -x mipi_cam >/dev/null 2>&1; then
  echo "A raw MIPI camera process is already running." >&2
  echo "Stop it first, or start the alignment program before this calibrator." >&2
  exit 1
else
  ros2 launch hobot_stereonet stereonet_model_web_visual_v2.4_int16.launch.py \
    use_mipi_cam:=True stereonet_pub_web:=False \
    mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:="$FPS" \
    mipi_frame_ts_type:=realtime mipi_gdc_enable:=True mipi_lpwm_enable:=True \
    mipi_rotation:=90.0 mipi_cal_rotation:=0.0 mipi_channel:=2 mipi_channel2:=0 \
    need_rectify:=False rectify_bgr:=True \
    camera_info_topic:=/image_right_raw/camera_info \
    camera_fx:=234.5592382 camera_fy:=234.5592382 \
    camera_cx:=321.7507877 camera_cy:=175.5910811 \
    base_line:=0.07997995 render_perf:=False log_level:=warn &
  STEREO_PID=$!
  sleep 7
  if ! kill -0 "$STEREO_PID" 2>/dev/null; then
    echo "StereoNet failed during startup." >&2
    exit 1
  fi
fi

python3 -u "$SCRIPT_DIR/vehicle_center_range_web.py" \
  --topic "$TOPIC" --eye left --no-combined --config "$CONFIG" \
  --max-fps "$MAX_FPS" --port "$PORT" &
APP_PID=$!

echo "Range calibration PID: $APP_PID"
echo "Open http://<RDK-IP>:$PORT"
echo "Calibration source: $TOPIC (same 640x352 frame as alignment)"
echo "Drag L1/L2 and R1/R2; changes are saved to $CONFIG"

if [[ -n "$STEREO_PID" ]]; then
  wait -n "$STEREO_PID" "$APP_PID"
else
  wait "$APP_PID"
fi
