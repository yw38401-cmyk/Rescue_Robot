#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

APP_SCRIPT="${APP_SCRIPT:-$SCRIPT_DIR/ordinary_core_nearest_align_web.py}"
GATE_SCRIPT="${GATE_SCRIPT:-$SCRIPT_DIR/stereo_frame_gate.py}"
SNAPSHOT_SCRIPT="${SNAPSHOT_SCRIPT:-$SCRIPT_DIR/depth_snapshot_client.py}"
TARGET_LOCK_SCRIPT="${TARGET_LOCK_SCRIPT:-$SCRIPT_DIR/capture_target_lock.py}"
MODEL="${MODEL:-/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin}"
SEARCH_CONFIG="${SEARCH_CONFIG:-$SCRIPT_DIR/vehicle_center_search_config.json}"
DEPTH_CONFIG="${DEPTH_CONFIG:-$SCRIPT_DIR/vehicle_center_range_config.json}"

PORT="${PORT:-8086}"
DEPTH_INTERNAL_PORT="${DEPTH_INTERNAL_PORT:-8087}"
RDK_IP="${RDK_IP:-172.20.10.6}"
SCORE="${SCORE:-0.25}"
NMS="${NMS:-0.45}"
# SEARCH publishes this value as the controller's final target distance.
# Keep it explicit so field capture geometry can be tuned without changing
# Python control code.  The 100 mm default is the user's field-selected
# capture geometry; it still remains overrideable for later calibration.
MATERIAL_STANDOFF_CM="${MATERIAL_STANDOFF_CM:-10.0}"
SAFE_ZONE_MATERIAL_SIDE="${SAFE_ZONE_MATERIAL_SIDE:-left}"
SAFE_ZONE_DIVIDER_X_RATIO="${SAFE_ZONE_DIVIDER_X_RATIO:-0.50}"
SAFE_ZONE_SCORE="${SAFE_ZONE_SCORE:-0.25}"
SAFE_ZONE_CONFIRM_FRAMES="${SAFE_ZONE_CONFIRM_FRAMES:-3}"
SAFE_ZONE_LOST_FRAMES="${SAFE_ZONE_LOST_FRAMES:-5}"
SAFE_ZONE_TRACK_IOU="${SAFE_ZONE_TRACK_IOU:-0.30}"
SEARCH_MAX_FPS="${SEARCH_MAX_FPS:-30}"
SEARCH_WEB_FPS="${SEARCH_WEB_FPS:-10}"
SEARCH_PROCESSING_WIDTH="${SEARCH_PROCESSING_WIDTH:-640}"
SEARCH_MAX_DET="${SEARCH_MAX_DET:-12}"
SEARCH_ACQUIRE_SCORE="${SEARCH_ACQUIRE_SCORE:-0.12}"
SEARCH_LOCK_IOU="${SEARCH_LOCK_IOU:-0.15}"
SEARCH_LOCK_LOST_FRAMES="${SEARCH_LOCK_LOST_FRAMES:-3}"
SEARCH_ALIGN_GAP_FRAMES="${SEARCH_ALIGN_GAP_FRAMES:-1}"
SEARCH_ALIGN_LATCH_SEC="${SEARCH_ALIGN_LATCH_SEC:-0.6}"
SEARCH_FAR_END_Y_RATIO="${SEARCH_FAR_END_Y_RATIO:-0.30}"
SEARCH_FAR_MIN_HALF_WIDTH_PX="${SEARCH_FAR_MIN_HALF_WIDTH_PX:-12.0}"
SEARCH_JPEG_QUALITY="${SEARCH_JPEG_QUALITY:-70}"
SEARCH_FX="${SEARCH_FX:-234.5592382}"
ALIGN_CONFIRM_FRAMES="${ALIGN_CONFIRM_FRAMES:-2}"
ALIGN_ANGLE_DEG="${ALIGN_ANGLE_DEG:-2.0}"
ALIGN_BOX_INSIDE_RATIO="${ALIGN_BOX_INSIDE_RATIO:-0.90}"
ANGLE_WINDOW="${ANGLE_WINDOW:-5}"

DEPTH_MAX_FPS="${DEPTH_MAX_FPS:-15}"
DEPTH_WEB_FPS="${DEPTH_WEB_FPS:--1}"
DEPTH_TARGETS="${DEPTH_TARGETS:-1}"
DEPTH_IMAGE_TOPIC="${DEPTH_IMAGE_TOPIC:-/StereoNetNode/rectified_image}"
DEPTH_TOPIC="${DEPTH_TOPIC:-/StereoNetNode/stereonet_depth}"
STEREO_INPUT_TOPIC="${STEREO_INPUT_TOPIC:-/stereo_trigger_input}"
STEREO_GATE_FRAMES="${STEREO_GATE_FRAMES:-6}"
STEREO_GATE_FPS="${STEREO_GATE_FPS:-5}"
STEREO_GATE_TIMEOUT="${STEREO_GATE_TIMEOUT:-10}"
DEPTH_REQUIRED_SAMPLES="${DEPTH_REQUIRED_SAMPLES:-3}"
DEPTH_ABS_SPREAD_M="${DEPTH_ABS_SPREAD_M:-0.10}"
DEPTH_REL_SPREAD="${DEPTH_REL_SPREAD:-0.08}"
DEPTH_SNAPSHOT_TIMEOUT="${DEPTH_SNAPSHOT_TIMEOUT:-12}"

FX="${FX:-234.5592382}"
FY="${FY:-234.5592382}"
CX="${CX:-321.7507877}"
CY="${CY:-175.5910811}"
BASELINE="${BASELINE:-0.07997995}"

POLL_SEC="${POLL_SEC:-0.20}"
VISUAL_SETTLE_SEC="${VISUAL_SETTLE_SEC:-0.50}"
CLEAR_CONFIRM_POLLS="${CLEAR_CONFIRM_POLLS:-3}"
PHASE_STATE_FILE="${PHASE_STATE_FILE:-/tmp/ordinary_core_triggered_depth.phase}"
DEPTH_RESULT_FILE="${DEPTH_RESULT_FILE:-/tmp/ordinary_core_triggered_depth.result.json}"
TARGET_LOCK_FILE="${TARGET_LOCK_FILE:-/tmp/ordinary_core_triggered_depth.target.json}"
SEARCH_PAUSE_FILE="${SEARCH_PAUSE_FILE:-/tmp/ordinary_core_triggered_depth.pause_search}"
VEHICLE_STOP_REQUEST_FILE="${VEHICLE_STOP_REQUEST_FILE:-/tmp/ordinary_core_triggered_depth.stop_request}"
VEHICLE_STOP_READY_FILE="${VEHICLE_STOP_READY_FILE:-/tmp/ordinary_core_triggered_depth.vehicle_stopped}"
VEHICLE_STOP_TIMEOUT="${VEHICLE_STOP_TIMEOUT:-5}"
TEMP_STOP_MILLIC="${TEMP_STOP_MILLIC:-82000}"

CAMERA_PID=""
STEREO_PID=""
SEARCH_PID=""
DEPTH_PID=""
GATE_PID=""
SNAPSHOT_PID=""
CURRENT_PHASE=""

set_phase() {
  [[ "$CURRENT_PHASE" == "$1" ]] && return
  CURRENT_PHASE="$1"
  printf '%s\n' "$1" > "$PHASE_STATE_FILE"
  echo "PHASE: $1"
}

stop_pid() {
  local variable="$1"
  local pid="${!variable:-}"
  local attempt
  [[ -n "$pid" ]] || return 0
  if kill -0 "$pid" 2>/dev/null; then
    kill -INT "$pid" 2>/dev/null || true
    for attempt in {1..30}; do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  if kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null || true
  fi
  wait "$pid" 2>/dev/null || true
  printf -v "$variable" '%s' ""
}

wait_http_ready() {
  local process_name="$1"
  local pid="$2"
  local port="$3"
  local attempt
  for attempt in {1..150}; do
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "$process_name exited before its HTTP status endpoint was ready." >&2
      return 1
    fi
    if curl -fsS --max-time 0.5 \
      "http://127.0.0.1:${port}/alignment.json" >/dev/null 2>&1; then
      echo "$process_name HTTP endpoint is ready on port $port."
      return 0
    fi
    sleep 0.1
  done
  echo "$process_name did not become ready on port $port within 15 seconds." >&2
  return 1
}

report_resident_failure() {
  local failed=0
  local name pid
  for name in CAMERA_PID STEREO_PID SEARCH_PID DEPTH_PID; do
    pid="${!name:-}"
    if [[ -z "$pid" ]] || ! kill -0 "$pid" 2>/dev/null; then
      echo "Resident process stopped unexpectedly: $name (pid=${pid:-unset})." >&2
      failed=1
    fi
  done
  (( failed == 0 )) && echo "Resident process health check failed for an unknown reason." >&2
}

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
  local port="$1"
  local field="$2"
  curl -fsS --max-time 1 "http://127.0.0.1:${port}/alignment.json" 2>/dev/null |
    python3 -c 'import json,sys
try:
    value=json.load(sys.stdin).get(sys.argv[1])
    if isinstance(value,bool): print("1" if value else "0")
    elif value is not None: print(value)
except Exception:
    pass' "$field"
}

cleanup() {
  trap - EXIT INT TERM
  set_phase "STOPPING"
  stop_pid SNAPSHOT_PID
  stop_pid GATE_PID
  rm -f "$SEARCH_PAUSE_FILE" "$VEHICLE_STOP_REQUEST_FILE" \
    "$VEHICLE_STOP_READY_FILE" "$TARGET_LOCK_FILE"
  stop_pid DEPTH_PID
  stop_pid SEARCH_PID
  stop_pid STEREO_PID
  # MIPI is deliberately stopped only here, never during a mode switch.
  stop_pid CAMERA_PID
  pkill -TERM -f '/stereonet_model_node( |$)' 2>/dev/null || true
  pkill -TERM -x mipi_cam 2>/dev/null || true
  set_phase "STOPPED"
}

wait_for_vehicle_stopped() {
  local deadline
  deadline=$((SECONDS + VEHICLE_STOP_TIMEOUT))
  set_phase "VEHICLE_STOPPING"
  rm -f "$VEHICLE_STOP_READY_FILE"
  : > "$VEHICLE_STOP_REQUEST_FILE"
  while (( SECONDS < deadline )); do
    temperature_safe || return 1
    if [[ -f "$VEHICLE_STOP_READY_FILE" ]]; then
      echo "STM32 wheel-speed stop acknowledgement received."
      return 0
    fi
    kill -0 "$SEARCH_PID" 2>/dev/null || return 1
    kill -0 "$CAMERA_PID" 2>/dev/null || return 1
    sleep 0.05
  done
  echo "Vehicle did not confirm zero wheel speed before depth trigger." >&2
  return 1
}
trap cleanup EXIT INT TERM

start_camera_once() {
  set_phase "CAMERA_STARTING"
  ros2 run mipi_cam mipi_cam --ros-args \
    -p device_mode:=dual -p dual_combine:=1 \
    -p image_width:=1280 -p image_height:=1088 \
    -p framerate:=30.0 \
    -p rotation:=270.0 -p cal_rotation:=270.0 \
    -p gdc_enable:=False -p lpwm_enable:=True \
    -p frame_ts_type:=realtime -p out_format:=nv12 \
    -p channel:=2 -p channel2:=0 --log-level ERROR &
  CAMERA_PID=$!
  sleep 4
  kill -0 "$CAMERA_PID" 2>/dev/null || {
    echo "Persistent MIPI camera failed during its only startup attempt." >&2
    return 1
  }
  echo "Persistent MIPI camera PID: $CAMERA_PID"
}

start_idle_stereonet() {
  set_phase "STEREONET_LOADING_IDLE"
  ros2 launch hobot_stereonet stereonet_model_web_visual_v2.4_int16.launch.py \
    use_mipi_cam:=False stereonet_pub_web:=False \
    stereo_image_topic:="$STEREO_INPUT_TOPIC" \
    need_rectify:=True rectify_bgr:=True \
    camera_info_topic:=/image_combine_raw/right/camera_info \
    left_camera_info_topic:=/image_combine_raw/left/camera_info \
    camera_fx:="$FX" camera_fy:="$FY" camera_cx:="$CX" camera_cy:="$CY" \
    base_line:="$BASELINE" render_perf:=False \
    publish_pcd_enabled:=False publish_visual_enabled:=False \
    log_level:=warn &
  STEREO_PID=$!
  sleep 7
  kill -0 "$STEREO_PID" 2>/dev/null || {
    echo "StereoNet cannot start with external gated MIPI input." >&2
    return 1
  }
  echo "StereoNet loaded idle; it receives no frames during SEARCH."
}

start_search_app() {
  set_phase "SEARCH_STARTING"
  python3 -u "$APP_SCRIPT" \
    --operation-mode search --topic /image_combine_raw \
    --combined --no-rotate-180 --eye left \
    --model "$MODEL" --score "$SCORE" --nms "$NMS" \
    --near-cm "$MATERIAL_STANDOFF_CM" \
    --safe-zone-score "$SAFE_ZONE_SCORE" \
    --safe-zone-confirm-frames "$SAFE_ZONE_CONFIRM_FRAMES" \
    --safe-zone-lost-frames "$SAFE_ZONE_LOST_FRAMES" \
    --safe-zone-track-iou "$SAFE_ZONE_TRACK_IOU" \
    --safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE" \
    --safe-zone-divider-x-ratio "$SAFE_ZONE_DIVIDER_X_RATIO" \
    --search-acquire-score "$SEARCH_ACQUIRE_SCORE" \
    --search-lock-iou "$SEARCH_LOCK_IOU" \
    --search-lock-lost-frames "$SEARCH_LOCK_LOST_FRAMES" \
    --search-align-gap-frames "$SEARCH_ALIGN_GAP_FRAMES" \
    --search-align-latch-sec "$SEARCH_ALIGN_LATCH_SEC" \
    --search-far-end-y-ratio "$SEARCH_FAR_END_Y_RATIO" \
    --search-far-min-half-width-px "$SEARCH_FAR_MIN_HALF_WIDTH_PX" \
    --max-fps "$SEARCH_MAX_FPS" --web-fps "$SEARCH_WEB_FPS" \
    --processing-width "$SEARCH_PROCESSING_WIDTH" \
    --max-det "$SEARCH_MAX_DET" --quality "$SEARCH_JPEG_QUALITY" \
    --center-config "$SEARCH_CONFIG" --fx "$SEARCH_FX" \
    --align-confirm-frames "$ALIGN_CONFIRM_FRAMES" \
    --align-box-inside-ratio "$ALIGN_BOX_INSIDE_RATIO" \
    --align-angle-deg "$ALIGN_ANGLE_DEG" --angle-window "$ANGLE_WINDOW" \
    --pause-inference-file "$SEARCH_PAUSE_FILE" \
    --external-depth-result-file "$DEPTH_RESULT_FILE" \
    --port "$PORT" &
  SEARCH_PID=$!
  wait_http_ready "SEARCH application" "$SEARCH_PID" "$PORT"
  kill -0 "$CAMERA_PID" 2>/dev/null || {
    echo "Persistent MIPI camera died; it will not be rapidly restarted." >&2
    return 1
  }
  set_phase "SEARCH"
}

wait_for_search_trigger() {
  local aligned
  while kill -0 "$SEARCH_PID" 2>/dev/null && \
        kill -0 "$DEPTH_PID" 2>/dev/null && \
        kill -0 "$STEREO_PID" 2>/dev/null && \
        kill -0 "$CAMERA_PID" 2>/dev/null; do
    temperature_safe || return 1
    set_phase "SEARCH"
    aligned="$(read_alignment_field "$PORT" aligned || true)"
    [[ "$aligned" == "1" ]] && return 0
    sleep "$POLL_SEC"
  done
  return 1
}

wait_for_target_clear() {
  local aligned clear_count=0
  set_phase "SEARCH_WAIT_TARGET_CLEAR"
  while kill -0 "$SEARCH_PID" 2>/dev/null && kill -0 "$CAMERA_PID" 2>/dev/null; do
    temperature_safe || return 1
    aligned="$(read_alignment_field "$PORT" aligned || true)"
    if [[ "$aligned" == "1" ]]; then
      clear_count=0
    else
      ((clear_count += 1))
      (( clear_count >= CLEAR_CONFIRM_POLLS )) && return 0
    fi
    sleep "$POLL_SEC"
  done
  return 1
}

start_depth_app() {
  set_phase "DEPTH_APP_STARTING"
  python3 -u "$APP_SCRIPT" \
    --operation-mode depth --topic "$DEPTH_IMAGE_TOPIC" \
    --depth-topic "$DEPTH_TOPIC" \
    --expected-target-file "$TARGET_LOCK_FILE" \
    --expected-target-max-age 10.0 \
    --no-combined --rotate-180 --eye left \
    --model "$MODEL" --score "$SEARCH_ACQUIRE_SCORE" --nms "$NMS" \
    --near-cm "$MATERIAL_STANDOFF_CM" \
    --safe-zone-score "$SAFE_ZONE_SCORE" \
    --safe-zone-confirm-frames "$SAFE_ZONE_CONFIRM_FRAMES" \
    --safe-zone-lost-frames "$SAFE_ZONE_LOST_FRAMES" \
    --safe-zone-track-iou "$SAFE_ZONE_TRACK_IOU" \
    --safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE" \
    --safe-zone-divider-x-ratio "$SAFE_ZONE_DIVIDER_X_RATIO" \
    --max-fps "$DEPTH_MAX_FPS" --web-fps "$DEPTH_WEB_FPS" \
    --depth-targets "$DEPTH_TARGETS" --center-config "$DEPTH_CONFIG" \
    --align-confirm-frames "$ALIGN_CONFIRM_FRAMES" \
    --align-box-inside-ratio "$ALIGN_BOX_INSIDE_RATIO" \
    --align-angle-deg "$ALIGN_ANGLE_DEG" --angle-window "$ANGLE_WINDOW" \
    --port "$DEPTH_INTERNAL_PORT" \
    --fx "$FX" --fy "$FY" --cx "$CX" --cy "$CY" &
  DEPTH_PID=$!
  wait_http_ready \
    "DEPTH confirmation application" "$DEPTH_PID" "$DEPTH_INTERNAL_PORT"
}

capture_search_target_lock() {
  rm -f "$TARGET_LOCK_FILE"
  python3 -u "$TARGET_LOCK_SCRIPT" \
    --url "http://127.0.0.1:${PORT}/alignment.json" \
    --output "$TARGET_LOCK_FILE" \
    --max-age 1.0 --timeout 1.0
}

capture_depth_snapshot() {
  local snapshot_status gate_status baseline_frame
  rm -f "$DEPTH_RESULT_FILE"
  set_phase "DEPTH_BURST"
  baseline_frame="$(
    read_alignment_field "$DEPTH_INTERNAL_PORT" completed_frames || true
  )"
  [[ "$baseline_frame" =~ ^[0-9]+$ ]] || baseline_frame=-1

  python3 -u "$SNAPSHOT_SCRIPT" \
    --url "http://127.0.0.1:${DEPTH_INTERNAL_PORT}/alignment.json" \
    --output "$DEPTH_RESULT_FILE" \
    --after-frame "$baseline_frame" \
    --required "$DEPTH_REQUIRED_SAMPLES" \
    --absolute-spread "$DEPTH_ABS_SPREAD_M" \
    --relative-spread "$DEPTH_REL_SPREAD" \
    --timeout "$DEPTH_SNAPSHOT_TIMEOUT" \
    --require-target-lock &
  SNAPSHOT_PID=$!

  python3 -u "$GATE_SCRIPT" \
    --input-topic /image_combine_raw \
    --output-topic "$STEREO_INPUT_TOPIC" \
    --frames "$STEREO_GATE_FRAMES" \
    --fps "$STEREO_GATE_FPS" \
    --timeout "$STEREO_GATE_TIMEOUT" &
  GATE_PID=$!

  set +e
  wait "$SNAPSHOT_PID"
  snapshot_status=$?
  SNAPSHOT_PID=""
  wait "$GATE_PID"
  gate_status=$?
  GATE_PID=""
  set -e

  if [[ ! -s "$DEPTH_RESULT_FILE" ]]; then
    printf '{"status":"pipeline_error","snapshot_exit":%d,"gate_exit":%d}\n' \
      "$snapshot_status" "$gate_status" > "$DEPTH_RESULT_FILE"
  fi
  echo "Depth burst result: $(cat "$DEPTH_RESULT_FILE")"
  return 0
}

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Run with sudo so the single MIPI owner can be managed safely." >&2
  exit 1
fi
if ! [[ "$CLEAR_CONFIRM_POLLS" =~ ^[1-9][0-9]*$ ]]; then
  echo "CLEAR_CONFIRM_POLLS must be a positive integer." >&2
  exit 1
fi
for required in \
  "$APP_SCRIPT" "$GATE_SCRIPT" "$SNAPSHOT_SCRIPT" \
  "$TARGET_LOCK_SCRIPT" "$MODEL" \
  "$SEARCH_CONFIG" "$DEPTH_CONFIG"; do
  [[ -f "$required" ]] || {
    echo "Required file not found: $required" >&2
    exit 1
  }
done
for command_name in ros2 python3 curl pgrep pkill; do
  command -v "$command_name" >/dev/null 2>&1 || {
    echo "Required command not found: $command_name" >&2
    exit 1
  }
done
python3 -m py_compile \
  "$APP_SCRIPT" "$GATE_SCRIPT" "$SNAPSHOT_SCRIPT" \
  "$TARGET_LOCK_SCRIPT" "$SCRIPT_DIR/search_nv12.py"

if pgrep -x mipi_cam >/dev/null 2>&1 || \
   pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "A MIPI camera or StereoNet process is already running." >&2
  exit 1
fi

rm -f "$DEPTH_RESULT_FILE" "$SEARCH_PAUSE_FILE" "$TARGET_LOCK_FILE" \
  "$VEHICLE_STOP_REQUEST_FILE" "$VEHICLE_STOP_READY_FILE"
echo "Triggered-depth page: http://$RDK_IP:$PORT"
echo "MIPI will remain alive across every SEARCH/DEPTH transition."
echo "Depth result: $DEPTH_RESULT_FILE"
echo "Depth is gated by three consecutive STM32 zero-wheel-speed reports."

start_camera_once
start_idle_stereonet
start_search_app
start_depth_app

while true; do
  if ! wait_for_search_trigger; then
    report_resident_failure
    exit 1
  fi
  if ! capture_search_target_lock; then
    echo "Aligned SEARCH target lock was invalid; depth burst blocked." >&2
    if ! wait_for_target_clear; then
      report_resident_failure
      exit 1
    fi
    continue
  fi
  # The alignment edge first requests an immediate gateway cancel.  StereoNet
  # receives no frame until the controller has observed three consecutive
  # zero-speed reports from STM32 and creates VEHICLE_STOP_READY_FILE.
  if ! wait_for_vehicle_stopped; then
    echo "Depth burst blocked because the chassis stop was not confirmed; keeping SEARCH alive and rearming the stop handshake." >&2
    rm -f "$SEARCH_PAUSE_FILE" "$VEHICLE_STOP_REQUEST_FILE" \
      "$VEHICLE_STOP_READY_FILE" "$TARGET_LOCK_FILE"
    # The visual service can see an already-centred target before the motion
    # controller starts.  The first stop request then times out because no
    # controller exists to acknowledge it.  Do not require the target to leave
    # the centre corridor: return to SEARCH and retry the same fail-closed
    # handshake.  Each retry still requires a fresh target lock and three
    # consecutive STM32 zero-wheel-speed reports before any depth frame is
    # released, so this cannot turn a timer into permission to move.
    sleep "$POLL_SEC"
    continue
  fi
  set_phase "SEARCH_ALIGNED_SETTLING"
  # Pause only SEARCH inference. Its ROS subscription, MJPEG server and raw
  # preview remain alive on PORT throughout the depth burst.
  : > "$SEARCH_PAUSE_FILE"
  sleep "$VISUAL_SETTLE_SEC"
  capture_depth_snapshot
  rm -f "$SEARCH_PAUSE_FILE"
  rm -f "$VEHICLE_STOP_REQUEST_FILE" "$VEHICLE_STOP_READY_FILE"
  rm -f "$TARGET_LOCK_FILE"
  # Do not repeatedly measure the same object while it remains centered.
  if ! wait_for_target_clear; then
    report_resident_failure
    exit 1
  fi
done
