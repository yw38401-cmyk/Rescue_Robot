#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

APP_SCRIPT="${APP_SCRIPT:-$SCRIPT_DIR/ordinary_core_nearest_align_web.py}"
OPERATION_MODE="${OPERATION_MODE:-depth}"
PORT="${PORT:-8086}"
FPS="${FPS:-10.0}"
TEMP_STOP_MILLIC="${TEMP_STOP_MILLIC:-82000}"
MODEL="${MODEL:-/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin}"
SCORE="${SCORE:-0.25}"
NMS="${NMS:-0.45}"
SAFE_ZONE_MATERIAL_SIDE="${SAFE_ZONE_MATERIAL_SIDE:-left}"
SAFE_ZONE_DIVIDER_X_RATIO="${SAFE_ZONE_DIVIDER_X_RATIO:-0.50}"
SAFE_ZONE_SCORE="${SAFE_ZONE_SCORE:-0.25}"
SAFE_ZONE_CONFIRM_FRAMES="${SAFE_ZONE_CONFIRM_FRAMES:-3}"
SAFE_ZONE_LOST_FRAMES="${SAFE_ZONE_LOST_FRAMES:-5}"
SAFE_ZONE_TRACK_IOU="${SAFE_ZONE_TRACK_IOU:-0.30}"
MAX_FPS="${MAX_FPS:-15}"
WEB_FPS="${WEB_FPS:-10}"
DEPTH_TARGETS="${DEPTH_TARGETS:-1}"
CENTER_CONFIG="${CENTER_CONFIG:-$SCRIPT_DIR/vehicle_center_range_config.json}"
ALIGN_CONFIRM_FRAMES="${ALIGN_CONFIRM_FRAMES:-2}"
ALIGN_BOX_INSIDE_RATIO="${ALIGN_BOX_INSIDE_RATIO:-0.90}"
ANGLE_WINDOW="${ANGLE_WINDOW:-5}"
FX="${FX:-234.5592382}"
FY="${FY:-234.5592382}"
CX="${CX:-321.7507877}"
CY="${CY:-175.5910811}"
BASELINE="${BASELINE:-0.07997995}"
STEREO_PID=""
APP_PID=""
WATCH_PID=""

# ROS 2 on the installed RDK image declares this parameter as a double and
# rejects an integer-looking override such as FPS=5.
if [[ "$FPS" =~ ^[0-9]+$ ]]; then
  FPS="${FPS}.0"
fi

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$WATCH_PID" ]] || kill "$WATCH_PID" 2>/dev/null || true
  [[ -z "$APP_PID" ]] || kill "$APP_PID" 2>/dev/null || true
  [[ -z "$STEREO_PID" ]] || kill "$STEREO_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if pgrep -x mipi_cam >/dev/null 2>&1 || pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo 'A MIPI camera or StereoNet process is already running.' >&2
  echo 'Stop the existing camera application before starting this demo.' >&2
  exit 1
fi

if [[ ! -f "$MODEL" ]]; then
  echo "YOLO model not found: $MODEL" >&2
  exit 1
fi

if [[ ! -f "$CENTER_CONFIG" ]]; then
  echo "Vehicle-center configuration not found: $CENTER_CONFIG" >&2
  exit 1
fi

if [[ ! -f "$APP_SCRIPT" ]]; then
  echo "Vision application not found: $APP_SCRIPT" >&2
  exit 1
fi

python3 -m py_compile \
  "$APP_SCRIPT" "$SCRIPT_DIR/continuous_target_selector.py"

ros2 launch hobot_stereonet stereonet_model_web_visual_v2.4_int16.launch.py \
  use_mipi_cam:=True stereonet_pub_web:=False \
  mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:="$FPS" \
  mipi_frame_ts_type:=realtime mipi_gdc_enable:=True mipi_lpwm_enable:=True \
  mipi_rotation:=90.0 mipi_cal_rotation:=0.0 mipi_channel:=2 mipi_channel2:=0 \
  need_rectify:=False rectify_bgr:=True \
  camera_info_topic:=/image_right_raw/camera_info \
  camera_fx:="$FX" camera_fy:="$FY" camera_cx:="$CX" camera_cy:="$CY" \
  base_line:="$BASELINE" render_perf:=False log_level:=warn &
STEREO_PID=$!

sleep 7
if ! kill -0 "$STEREO_PID" 2>/dev/null; then
  echo 'StereoNet failed during startup.' >&2
  exit 1
fi
if ! pgrep -x mipi_cam >/dev/null 2>&1; then
  echo 'MIPI camera failed during startup. Check the launch log above.' >&2
  exit 1
fi

python3 -u "$APP_SCRIPT" \
  --operation-mode "$OPERATION_MODE" \
  --model "$MODEL" --score "$SCORE" --nms "$NMS" \
  --safe-zone-score "$SAFE_ZONE_SCORE" \
  --safe-zone-confirm-frames "$SAFE_ZONE_CONFIRM_FRAMES" \
  --safe-zone-lost-frames "$SAFE_ZONE_LOST_FRAMES" \
  --safe-zone-track-iou "$SAFE_ZONE_TRACK_IOU" \
  --safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE" \
  --safe-zone-divider-x-ratio "$SAFE_ZONE_DIVIDER_X_RATIO" \
  --max-fps "$MAX_FPS" --depth-targets "$DEPTH_TARGETS" \
  --web-fps "$WEB_FPS" \
  --center-config "$CENTER_CONFIG" \
  --align-confirm-frames "$ALIGN_CONFIRM_FRAMES" \
  --align-box-inside-ratio "$ALIGN_BOX_INSIDE_RATIO" \
  --angle-window "$ANGLE_WINDOW" \
  --port "$PORT" --fx "$FX" --fy "$FY" --cx "$CX" --cy "$CY" &
APP_PID=$!

(
  while kill -0 "$STEREO_PID" 2>/dev/null && kill -0 "$APP_PID" 2>/dev/null; do
    hottest=0
    for f in /sys/class/hwmon/hwmon0/temp1_input /sys/class/hwmon/hwmon0/temp2_input /sys/class/hwmon/hwmon0/temp3_input; do
      [[ -r "$f" ]] || continue
      value="$(cat "$f" 2>/dev/null || echo 0)"
      [[ "$value" =~ ^[0-9]+$ ]] || value=0
      (( value > hottest )) && hottest="$value"
    done
    if (( hottest >= TEMP_STOP_MILLIC )); then
      echo "Thermal guard: ${hottest}mC >= ${TEMP_STOP_MILLIC}mC, stopping demo." >&2
      kill "$APP_PID" "$STEREO_PID" 2>/dev/null || true
      exit 0
    fi
    sleep 2
  done
) &
WATCH_PID=$!

echo "Nearest-target alignment: http://<RDK-IP>:$PORT"
echo "Operation mode: $OPERATION_MODE"
echo "Camera rate: $FPS FPS; center config: $CENTER_CONFIG"
echo "Latest-frame pipeline: inference max $MAX_FPS FPS; web JPEG max $WEB_FPS FPS"
echo "Materials: ordinary, core, lightblue danger, casualty (safe zone ignored)"
echo "Confirm frames: $ALIGN_CONFIRM_FRAMES; required box coverage: ${ALIGN_BOX_INSIDE_RATIO}; thermal stop: $((TEMP_STOP_MILLIC / 1000))C"
wait -n "$STEREO_PID" "$APP_PID" "$WATCH_PID"
