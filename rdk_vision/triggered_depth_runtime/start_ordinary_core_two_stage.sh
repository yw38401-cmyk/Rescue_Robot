#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

APP_SCRIPT="${APP_SCRIPT:-$SCRIPT_DIR/ordinary_core_nearest_align_web.py}"
MODEL="${MODEL:-/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin}"
PORT="${PORT:-8086}"
SCORE="${SCORE:-0.25}"
NMS="${NMS:-0.45}"
SAFE_ZONE_MATERIAL_SIDE="${SAFE_ZONE_MATERIAL_SIDE:-left}"
SAFE_ZONE_DIVIDER_X_RATIO="${SAFE_ZONE_DIVIDER_X_RATIO:-0.50}"
ALIGN_CONFIRM_FRAMES="${ALIGN_CONFIRM_FRAMES:-2}"
ALIGN_ANGLE_DEG="${ALIGN_ANGLE_DEG:-2.0}"
ANGLE_WINDOW="${ANGLE_WINDOW:-5}"

SEARCH_CONFIG="${SEARCH_CONFIG:-$SCRIPT_DIR/vehicle_center_search_config.json}"
SEARCH_CAMERA_FPS="${SEARCH_CAMERA_FPS:-30.0}"
SEARCH_MAX_FPS="${SEARCH_MAX_FPS:-30}"
SEARCH_WEB_FPS="${SEARCH_WEB_FPS:-5}"
SEARCH_PROCESSING_WIDTH="${SEARCH_PROCESSING_WIDTH:-640}"
SEARCH_MAX_DET="${SEARCH_MAX_DET:-12}"
SEARCH_JPEG_QUALITY="${SEARCH_JPEG_QUALITY:-70}"
# Search keeps the calibrated 1280x1088 left-eye field of view but processes
# an aspect-preserving 640x544 copy.  The normalized corridor is unchanged,
# while fx scales back to the 640-pixel value.
SEARCH_FX="${SEARCH_FX:-234.5592382}"

DEPTH_CONFIG="${DEPTH_CONFIG:-$SCRIPT_DIR/vehicle_center_range_config.json}"
DEPTH_CAMERA_FPS="${DEPTH_CAMERA_FPS:-10.0}"
DEPTH_MAX_FPS="${DEPTH_MAX_FPS:-15}"
DEPTH_WEB_FPS="${DEPTH_WEB_FPS:-10}"
DEPTH_TARGETS="${DEPTH_TARGETS:-1}"
FX="${FX:-234.5592382}"
FY="${FY:-234.5592382}"
CX="${CX:-321.7507877}"
CY="${CY:-175.5910811}"
BASELINE="${BASELINE:-0.07997995}"

POLL_SEC="${POLL_SEC:-0.20}"
DEPTH_WARMUP_SEC="${DEPTH_WARMUP_SEC:-3}"
DEPTH_LOST_POLLS="${DEPTH_LOST_POLLS:-8}"
STOP_SETTLE_SEC="${STOP_SETTLE_SEC:-1.0}"
REQUIRE_STOP_ACK="${REQUIRE_STOP_ACK:-1}"
PHASE_STATE_FILE="${PHASE_STATE_FILE:-/tmp/ordinary_core_two_stage.phase}"
STOP_ACK_FILE="${STOP_ACK_FILE:-/tmp/ordinary_core_two_stage.stop_ack}"
FORCE_SEARCH_FILE="${FORCE_SEARCH_FILE:-/tmp/ordinary_core_two_stage.force_search}"
TEMP_STOP_MILLIC="${TEMP_STOP_MILLIC:-82000}"

CAMERA_PID=""
STEREO_PID=""
APP_PID=""

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Run this supervisor with sudo so it can switch the MIPI owner safely." >&2
  exit 1
fi
for command_name in ros2 python3 curl pgrep pkill; do
  command -v "$command_name" >/dev/null 2>&1 || {
    echo "Required command not found: $command_name" >&2
    exit 1
  }
done
if [[ "$REQUIRE_STOP_ACK" != "0" && "$REQUIRE_STOP_ACK" != "1" ]]; then
  echo "REQUIRE_STOP_ACK must be 0 or 1." >&2
  exit 1
fi
if ! [[ "$DEPTH_LOST_POLLS" =~ ^[1-9][0-9]*$ ]]; then
  echo "DEPTH_LOST_POLLS must be a positive integer." >&2
  exit 1
fi
if [[ "$SEARCH_CAMERA_FPS" =~ ^[0-9]+$ ]]; then
  SEARCH_CAMERA_FPS="${SEARCH_CAMERA_FPS}.0"
fi
if [[ "$DEPTH_CAMERA_FPS" =~ ^[0-9]+$ ]]; then
  DEPTH_CAMERA_FPS="${DEPTH_CAMERA_FPS}.0"
fi

set_phase() {
  printf '%s\n' "$1" > "$PHASE_STATE_FILE"
  echo "PHASE: $1"
}

stop_phase() {
  [[ -z "$APP_PID" ]] || kill "$APP_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  [[ -z "$STEREO_PID" ]] || kill "$STEREO_PID" 2>/dev/null || true
  wait "$APP_PID" "$CAMERA_PID" "$STEREO_PID" 2>/dev/null || true
  APP_PID=""
  CAMERA_PID=""
  STEREO_PID=""

  # The ROS launch process can leave a child behind during rapid mode changes.
  # The startup precheck guarantees these processes belong to this demo.
  pkill -TERM -x mipi_cam 2>/dev/null || true
  pkill -TERM -f '/stereonet_model_node( |$)' 2>/dev/null || true
  sleep 2
}

cleanup() {
  trap - EXIT INT TERM
  set_phase "STOPPED"
  stop_phase
  rm -f "$STOP_ACK_FILE" "$FORCE_SEARCH_FILE"
}
trap cleanup EXIT INT TERM

temperature_safe() {
  local hottest=0 value=0 sensor
  for sensor in \
    /sys/class/hwmon/hwmon0/temp1_input \
    /sys/class/hwmon/hwmon0/temp2_input \
    /sys/class/hwmon/hwmon0/temp3_input; do
    [[ -r "$sensor" ]] || continue
    value="$(cat "$sensor" 2>/dev/null || echo 0)"
    [[ "$value" =~ ^[0-9]+$ ]] || value=0
    (( value > hottest )) && hottest="$value"
  done
  if (( hottest >= TEMP_STOP_MILLIC )); then
    echo "Thermal guard: ${hottest}mC >= ${TEMP_STOP_MILLIC}mC" >&2
    return 1
  fi
  return 0
}

read_alignment_field() {
  local field="$1"
  curl -fsS --max-time 1 "http://127.0.0.1:${PORT}/alignment.json" 2>/dev/null |
    python3 -c 'import json,sys
try:
    value=json.load(sys.stdin).get(sys.argv[1])
    if isinstance(value,bool): print("1" if value else "0")
    elif value is not None: print(value)
except Exception:
    pass' "$field"
}

wait_for_stop_ack() {
  local reason="$1"
  local verify_alignment="${2:-0}"
  local aligned=""
  rm -f "$STOP_ACK_FILE"
  set_phase "$reason"
  if [[ "$REQUIRE_STOP_ACK" == "1" ]]; then
    echo "Waiting for vehicle stop acknowledgement: $STOP_ACK_FILE"
    while [[ ! -e "$STOP_ACK_FILE" ]]; do
      temperature_safe || return 1
      [[ -n "$APP_PID" && -e "/proc/$APP_PID" ]] || return 1
      sleep "$POLL_SEC"
    done
    rm -f "$STOP_ACK_FILE"
  else
    echo "VISUAL TEST ONLY: no electrical stop acknowledgement is required." >&2
    sleep "$STOP_SETTLE_SEC"
  fi
  if [[ "$verify_alignment" == "1" ]]; then
    aligned="$(read_alignment_field aligned || true)"
    if [[ "$aligned" != "1" ]]; then
      echo "Alignment was lost before the stop acknowledgement; resume search." >&2
      set_phase "SEARCH"
      return 2
    fi
  fi
}

start_search_phase() {
  set_phase "SEARCH_STARTING"
  ros2 run mipi_cam mipi_cam --ros-args \
    -p device_mode:=dual -p dual_combine:=1 \
    -p image_width:=1280 -p image_height:=1088 \
    -p framerate:="$SEARCH_CAMERA_FPS" \
    -p rotation:=270.0 -p cal_rotation:=270.0 \
    -p gdc_enable:=False -p lpwm_enable:=True \
    -p frame_ts_type:=realtime -p out_format:=nv12 \
    -p channel:=2 -p channel2:=0 --log-level ERROR &
  CAMERA_PID=$!
  sleep 3
  kill -0 "$CAMERA_PID" 2>/dev/null || {
    echo "Search MIPI camera failed during startup." >&2
    return 1
  }

  python3 -u "$APP_SCRIPT" \
    --operation-mode search --topic /image_combine_raw \
    --combined --no-rotate-180 --eye left \
    --model "$MODEL" --score "$SCORE" --nms "$NMS" \
    --safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE" \
    --safe-zone-divider-x-ratio "$SAFE_ZONE_DIVIDER_X_RATIO" \
    --max-fps "$SEARCH_MAX_FPS" --web-fps "$SEARCH_WEB_FPS" \
    --processing-width "$SEARCH_PROCESSING_WIDTH" \
    --max-det "$SEARCH_MAX_DET" --quality "$SEARCH_JPEG_QUALITY" \
    --center-config "$SEARCH_CONFIG" --fx "$SEARCH_FX" \
    --align-confirm-frames "$ALIGN_CONFIRM_FRAMES" \
    --align-angle-deg "$ALIGN_ANGLE_DEG" --angle-window "$ANGLE_WINDOW" \
    --port "$PORT" &
  APP_PID=$!
  sleep 2
  kill -0 "$APP_PID" 2>/dev/null || {
    echo "Search YOLO application failed during startup." >&2
    return 1
  }
  kill -0 "$CAMERA_PID" 2>/dev/null || {
    echo "Search MIPI camera exited before publishing stable frames." >&2
    return 1
  }
  set_phase "SEARCH"
}

wait_for_search_alignment() {
  local aligned
  while kill -0 "$APP_PID" 2>/dev/null && kill -0 "$CAMERA_PID" 2>/dev/null; do
    temperature_safe || return 1
    aligned="$(read_alignment_field aligned || true)"
    [[ "$aligned" == "1" ]] && return 0
    sleep "$POLL_SEC"
  done
  kill -0 "$CAMERA_PID" 2>/dev/null || \
    echo "Search MIPI camera died; stop instead of waiting forever for frames." >&2
  return 1
}

start_depth_phase() {
  set_phase "DEPTH_STARTING"
  ros2 launch hobot_stereonet stereonet_model_web_visual_v2.4_int16.launch.py \
    use_mipi_cam:=True stereonet_pub_web:=False \
    mipi_image_width:=640 mipi_image_height:=352 \
    mipi_image_framerate:="$DEPTH_CAMERA_FPS" \
    mipi_frame_ts_type:=realtime mipi_gdc_enable:=True \
    mipi_lpwm_enable:=True mipi_rotation:=90.0 mipi_cal_rotation:=0.0 \
    mipi_channel:=2 mipi_channel2:=0 need_rectify:=False rectify_bgr:=True \
    camera_info_topic:=/image_right_raw/camera_info \
    camera_fx:="$FX" camera_fy:="$FY" camera_cx:="$CX" camera_cy:="$CY" \
    base_line:="$BASELINE" render_perf:=False log_level:=warn &
  STEREO_PID=$!
  sleep 7
  kill -0 "$STEREO_PID" 2>/dev/null || {
    echo "StereoNet failed during startup." >&2
    return 1
  }

  python3 -u "$APP_SCRIPT" \
    --operation-mode depth --topic /StereoNetNode/rectified_image \
    --depth-topic /StereoNetNode/stereonet_depth \
    --no-combined --rotate-180 --eye left \
    --model "$MODEL" --score "$SCORE" --nms "$NMS" \
    --safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE" \
    --safe-zone-divider-x-ratio "$SAFE_ZONE_DIVIDER_X_RATIO" \
    --max-fps "$DEPTH_MAX_FPS" --web-fps "$DEPTH_WEB_FPS" \
    --depth-targets "$DEPTH_TARGETS" --center-config "$DEPTH_CONFIG" \
    --align-confirm-frames "$ALIGN_CONFIRM_FRAMES" \
    --align-angle-deg "$ALIGN_ANGLE_DEG" --angle-window "$ANGLE_WINDOW" \
    --port "$PORT" --fx "$FX" --fy "$FY" --cx "$CX" --cy "$CY" &
  APP_PID=$!
  sleep 2
  kill -0 "$APP_PID" 2>/dev/null || {
    echo "Depth application failed during startup." >&2
    return 1
  }
  set_phase "DEPTH"
}

wait_for_depth_loss() {
  local state lost_polls=0
  sleep "$DEPTH_WARMUP_SEC"
  while kill -0 "$APP_PID" 2>/dev/null; do
    temperature_safe || return 1
    if [[ -e "$FORCE_SEARCH_FILE" ]]; then
      rm -f "$FORCE_SEARCH_FILE"
      return 0
    fi
    state="$(read_alignment_field state || true)"
    if [[ "$state" == "hazard_rejected" ]]; then
      echo "Centered light-blue hazard rejected; return to SEARCH." >&2
      return 0
    elif [[ "$state" == "waiting" ]]; then
      ((lost_polls += 1))
      (( lost_polls >= DEPTH_LOST_POLLS )) && return 0
    else
      lost_polls=0
    fi
    sleep "$POLL_SEC"
  done
  return 1
}

for required in "$APP_SCRIPT" "$MODEL" "$SEARCH_CONFIG" "$DEPTH_CONFIG"; do
  [[ -f "$required" ]] || {
    echo "Required file not found: $required" >&2
    exit 1
  }
done
python3 -m py_compile "$APP_SCRIPT" "$SCRIPT_DIR/search_nv12.py"

if pgrep -x mipi_cam >/dev/null 2>&1 || \
   pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "A MIPI camera or StereoNet process is already running." >&2
  exit 1
fi

rm -f "$STOP_ACK_FILE" "$FORCE_SEARCH_FILE"
echo "Two-stage visual page: http://<RDK-IP>:$PORT"
echo "Phase state: $PHASE_STATE_FILE"
echo "Stop acknowledgement: $STOP_ACK_FILE (required=$REQUIRE_STOP_ACK)"

while true; do
  start_search_phase || exit 1
  while true; do
    wait_for_search_alignment || exit 1
    if wait_for_stop_ack "SEARCH_ALIGNED_STOP_REQUIRED" 1; then
      break
    elif [[ "$?" -eq 2 ]]; then
      continue
    else
      exit 1
    fi
  done
  stop_phase

  start_depth_phase || exit 1
  wait_for_depth_loss || exit 1
  wait_for_stop_ack "TARGET_LOST_STOP_REQUIRED" || exit 1
  stop_phase
done
