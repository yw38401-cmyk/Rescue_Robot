#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  source /opt/tros/humble/setup.bash
fi
BASE_RUNTIME_DIR="${BASE_RUNTIME_DIR:-/home/sunrise/gs132_web}"

APP_SCRIPT="${APP_SCRIPT:-$SCRIPT_DIR/final_materials_switching_web.py}"
GATE_SCRIPT="${GATE_SCRIPT:-$SCRIPT_DIR/fresh_frame_gate.py}"
SNAPSHOT_SCRIPT="${SNAPSHOT_SCRIPT:-$BASE_RUNTIME_DIR/depth_snapshot_client.py}"
TARGET_LOCK_SCRIPT="${TARGET_LOCK_SCRIPT:-$BASE_RUNTIME_DIR/capture_target_lock.py}"
MODEL="${MODEL:-/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin}"
SEARCH_CONFIG="${SEARCH_CONFIG:-$BASE_RUNTIME_DIR/vehicle_center_search_config.json}"
DEPTH_CONFIG="${DEPTH_CONFIG:-$BASE_RUNTIME_DIR/vehicle_center_range_config.json}"

PORT="${PORT:-8086}"
DEPTH_INTERNAL_PORT="${DEPTH_INTERNAL_PORT:-8087}"
RDK_IP="${RDK_IP:-172.20.10.6}"
SCORE="${SCORE:-0.60}"
NMS="${NMS:-0.45}"
# SEARCH publishes this value as the controller's final target distance.
# Keep it explicit so field capture geometry can be tuned without changing
# Python control code.  The 100 mm default is the user's field-selected
# capture geometry; it still remains overrideable for later calibration.
MATERIAL_STANDOFF_CM="${MATERIAL_STANDOFF_CM:-10.0}"
SAFE_ZONE_MATERIAL_SIDE="${SAFE_ZONE_MATERIAL_SIDE:-left}"
SAFE_ZONE_DIVIDER_X_RATIO="${SAFE_ZONE_DIVIDER_X_RATIO:-0.50}"
SAFE_ZONE_SCORE="$SCORE"
SAFE_ZONE_CONFIRM_FRAMES="${SAFE_ZONE_CONFIRM_FRAMES:-3}"
SAFE_ZONE_LOST_FRAMES="${SAFE_ZONE_LOST_FRAMES:-5}"
SAFE_ZONE_TRACK_IOU="${SAFE_ZONE_TRACK_IOU:-0.30}"
SEARCH_MAX_FPS="${SEARCH_MAX_FPS:-0}"
SEARCH_WEB_FPS="${SEARCH_WEB_FPS:-5}"
SEARCH_PROCESSING_WIDTH="${SEARCH_PROCESSING_WIDTH:-640}"
SEARCH_MAX_DET="${SEARCH_MAX_DET:-50}"
SEARCH_ACQUIRE_SCORE="$SCORE"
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
# DEPTH确认本身要求3个独立样本。转发相同的3个新时间戳帧即可满足
# 身份、离散度和新鲜度门槛；继续等待6帧会在相机切换较慢时耗尽14秒总预算，
# 即使3样本深度已经确认也把本轮误判为pipeline_error。
STEREO_GATE_FRAMES="${STEREO_GATE_FRAMES:-3}"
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
CAMERA_MODE=""
CAMERA_EPOCH_FILE="${CAMERA_EPOCH_FILE:-/tmp/ordinary_core_triggered_depth.camera_epoch}"
DEPTH_CAPTURE_FILE="${DEPTH_RESULT_FILE}.switching_pending"
SEARCH_CAMERA_FPS="${SEARCH_CAMERA_FPS:-30.0}"
DEPTH_CAMERA_FPS="${DEPTH_CAMERA_FPS:-30.0}"
CYCLE_STARTED=0
CYCLE_ACTIVE=0
export CAMERA_EPOCH_FILE SEARCH_PAUSE_FILE

# Only this owned PID is signalled. No name-based/global camera killing.
stop_camera() {
  local attempt
  [[ -n "$CAMERA_PID" ]] || return 0
  kill -INT "$CAMERA_PID" 2>/dev/null || true
  for attempt in {1..20}; do
    kill -0 "$CAMERA_PID" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "$CAMERA_PID" 2>/dev/null; then
    kill -TERM "$CAMERA_PID" 2>/dev/null || true
    for attempt in {1..10}; do
      kill -0 "$CAMERA_PID" 2>/dev/null || break
      sleep 0.1
    done
  fi
  if kill -0 "$CAMERA_PID" 2>/dev/null; then
    echo "Owned camera did not exit; refusing to start another MIPI owner." >&2
    return 1
  fi
  wait "$CAMERA_PID" 2>/dev/null || true
  CAMERA_PID=""
  CAMERA_MODE=""
}

write_pipeline_error() {
  python3 -c 'import json,os,sys,time
path=sys.argv[1]
with open(path+".tmp","w") as f:
    json.dump({"status":"pipeline_error","timestamp":time.time(),"message":sys.argv[2]},f)
os.replace(path+".tmp",path)' "$DEPTH_RESULT_FILE" "$1"
}

cycle_is_live() {
  # Controller keeps cancel active while measuring; mode exit removes ready.
  if [[ ! -f "$VEHICLE_STOP_READY_FILE" ]]; then
    echo "Depth cycle interlock lost: vehicle stop-ready file disappeared." >&2
    return 1
  fi
  if (( SECONDS - CYCLE_STARTED >= 14 )); then
    echo "Depth cycle deadline exceeded: elapsed=$((SECONDS - CYCLE_STARTED))s." >&2
    return 1
  fi
  temperature_safe || return 1
  if ! kill -0 "$SEARCH_PID" 2>/dev/null; then
    echo "Depth cycle resident process died: SEARCH_PID=$SEARCH_PID." >&2
    return 1
  fi
  if ! kill -0 "$DEPTH_PID" 2>/dev/null; then
    echo "Depth cycle resident process died: DEPTH_PID=$DEPTH_PID." >&2
    return 1
  fi
  if ! kill -0 "$STEREO_PID" 2>/dev/null; then
    echo "Depth cycle resident process died: STEREO_PID=$STEREO_PID." >&2
    return 1
  fi
}


set_phase() {
  [[ "$CURRENT_PHASE" == "$1" ]] && return
  CURRENT_PHASE="$1"
  printf '%s\n' "$1" > "$PHASE_STATE_FILE"
  echo "PHASE: $1"
}

stop_pid() {
  local variable="$1" pid="${!1:-}" attempt
  [[ -n "$pid" ]] || return 0
  kill -INT "$pid" 2>/dev/null || true
  for attempt in {1..20}; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  kill -TERM "$pid" 2>/dev/null || true
  for attempt in {1..10}; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "$pid" 2>/dev/null; then
    echo "Process $variable did not exit after bounded stop." >&2
    return 1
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
  set +e
  set_phase "STOPPING"
  if [[ "$CYCLE_ACTIVE" == "1" ]]; then
    write_pipeline_error "Camera switching/depth cycle aborted"
  fi
  stop_pid SNAPSHOT_PID
  stop_pid GATE_PID
  stop_pid DEPTH_PID
  stop_pid SEARCH_PID
  stop_pid STEREO_PID
  stop_camera
  rm -f "$SEARCH_PAUSE_FILE" "$VEHICLE_STOP_REQUEST_FILE" \
    "$VEHICLE_STOP_READY_FILE" "$TARGET_LOCK_FILE" "$DEPTH_CAPTURE_FILE"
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

switch_camera() {
  local requested="$1" prefix camera_binary
  local mode_args=() probe_args=()
  stop_camera || return 1
  # A foreign process is never killed. Stop here if another owner appeared.
  if pgrep -x mipi_cam >/dev/null 2>&1; then
    echo "Another MIPI owner exists; camera switch blocked." >&2
    return 1
  fi
  prefix="$(ros2 pkg prefix mipi_cam)" || return 1
  camera_binary="$prefix/lib/mipi_cam/mipi_cam"
  [[ -x "$camera_binary" ]] || return 1
  if [[ "$requested" == "single" ]]; then
    set_phase "CAMERA_SINGLE_STARTING"
    mode_args=(-p device_mode:=single -p channel:=2 -p framerate:="$SEARCH_CAMERA_FPS")
    probe_args=(--input-topic /image_raw)
  elif [[ "$requested" == "dual" ]]; then
    set_phase "CAMERA_DUAL_STARTING"
    mode_args=(-p device_mode:=dual -p dual_combine:=1 -p channel:=2 -p channel2:=0 -p framerate:="$DEPTH_CAMERA_FPS")
    probe_args=(--input-topic /image_combine_raw --combined)
  else
    return 1
  fi
  # Set the epoch before starting the direct executable (no ros2-run wrapper PID).
  python3 -c 'import sys,time; print(time.time(),file=open(sys.argv[1],"w"))' "$CAMERA_EPOCH_FILE" || return 1
  "$camera_binary" --ros-args "${mode_args[@]}" \
    -p image_width:=1280 -p image_height:=1088 \
    -p rotation:=270.0 -p cal_rotation:=270.0 \
    -p gdc_enable:=False -p lpwm_enable:=True \
    -p frame_ts_type:=realtime -p out_format:=nv12 --log-level ERROR &
  CAMERA_PID=$!
  CAMERA_MODE="$requested"
  # A sleep or a live PID does not prove a usable camera. Require 3 distinct,
  # recent, correctly shaped NV12 frames captured after this startup epoch.
  timeout -k 1s 4s python3 -u "$GATE_SCRIPT" "${probe_args[@]}" \
    --epoch-file "$CAMERA_EPOCH_FILE" --frames 3 --fps 30 --timeout 3 || return 1
  kill -0 "$CAMERA_PID" 2>/dev/null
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
    --operation-mode search --topic /image_raw \
    --no-combined --no-rotate-180 --eye left \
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
  local snapshot_status gate_status baseline_frame remaining snapshot_timeout gate_timeout
  # Reserve time to restore the single camera. Never expand the controller's
  # existing 15-second measurement deadline to hide slow hardware switching.
  remaining=$((14 - (SECONDS - CYCLE_STARTED) - 6))
  (( remaining >= 2 )) || return 1
  snapshot_timeout="$remaining"
  gate_timeout="$remaining"
  rm -f "$DEPTH_CAPTURE_FILE"
  set_phase "DEPTH_BURST"
  baseline_frame="$(
    read_alignment_field "$DEPTH_INTERNAL_PORT" completed_frames || true
  )"
  [[ "$baseline_frame" =~ ^[0-9]+$ ]] || baseline_frame=-1

  timeout -k 1s "${snapshot_timeout}s" python3 -u "$SNAPSHOT_SCRIPT" \
    --url "http://127.0.0.1:${DEPTH_INTERNAL_PORT}/alignment.json" \
    --output "$DEPTH_CAPTURE_FILE" \
    --after-frame "$baseline_frame" \
    --required "$DEPTH_REQUIRED_SAMPLES" \
    --absolute-spread "$DEPTH_ABS_SPREAD_M" \
    --relative-spread "$DEPTH_REL_SPREAD" \
    --timeout "$snapshot_timeout" \
    --require-target-lock &
  SNAPSHOT_PID=$!

  timeout -k 1s "${gate_timeout}s" python3 -u "$GATE_SCRIPT" \
    --input-topic /image_combine_raw \
    --output-topic "$STEREO_INPUT_TOPIC" \
    --frames "$STEREO_GATE_FRAMES" \
    --fps "$STEREO_GATE_FPS" \
    --timeout "$gate_timeout" \
    --epoch-file "$CAMERA_EPOCH_FILE" --combined &
  GATE_PID=$!

  set +e
  wait "$SNAPSHOT_PID"
  snapshot_status=$?
  SNAPSHOT_PID=""
  wait "$GATE_PID"
  gate_status=$?
  GATE_PID=""
  set -e

  if [[ ! -s "$DEPTH_CAPTURE_FILE" ]]; then
    printf '{"status":"pipeline_error","snapshot_exit":%d,"gate_exit":%d}\n' \
      "$snapshot_status" "$gate_status" > "$DEPTH_CAPTURE_FILE"
  fi
  echo "Depth burst result: $(cat "$DEPTH_CAPTURE_FILE")"
  echo "Depth burst process status: snapshot=$snapshot_status, gate=$gate_status, elapsed=$((SECONDS - CYCLE_STARTED))s."
  [[ "$snapshot_status" == "0" && "$gate_status" == "0" ]]
}

wait_for_resumed_search() {
  local baseline="$1" deadline=$((SECONDS + 2)) current
  while (( SECONDS < deadline )); do
    cycle_is_live || return 1
    current="$(read_alignment_field "$PORT" completed_frames || true)"
    if [[ "$current" =~ ^[0-9]+$ ]] && (( current >= baseline + 2 )); then
      return 0
    fi
    sleep 0.05
  done
  return 1
}

run_depth_cycle() {
  local baseline
  # Refresh the actual observed target AFTER physical stop, never renew a stale
  # lock by fabricating its timestamp after the camera switch.
  capture_search_target_lock || return 1
  baseline="$(read_alignment_field "$PORT" completed_frames || true)"
  [[ "$baseline" =~ ^[0-9]+$ ]] || return 1
  : > "$SEARCH_PAUSE_FILE"
  cycle_is_live || return 1
  switch_camera dual || return 1
  cycle_is_live || return 1
  sleep "$VISUAL_SETTLE_SEC"
  # Snapshot is private until the left camera has resumed. No approach command
  # can be released while the camera is still restarting.
  capture_depth_snapshot || return 1
  cycle_is_live || return 1
  switch_camera single || return 1
  baseline="$(read_alignment_field "$PORT" completed_frames || true)"
  [[ "$baseline" =~ ^[0-9]+$ ]] || return 1
  rm -f "$SEARCH_PAUSE_FILE"
  wait_for_resumed_search "$baseline" || return 1
  cycle_is_live || return 1
  mv -f "$DEPTH_CAPTURE_FILE" "$DEPTH_RESULT_FILE" || return 1
}

main() {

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
for command_name in ros2 python3 curl pgrep timeout flock; do
  command -v "$command_name" >/dev/null 2>&1 || {
    echo "Required command not found: $command_name" >&2
    exit 1
  }
done
python3 -m py_compile \
  "$APP_SCRIPT" "$GATE_SCRIPT" "$SNAPSHOT_SCRIPT" \
  "$TARGET_LOCK_SCRIPT" "$BASE_RUNTIME_DIR/search_nv12.py"

if pgrep -x mipi_cam >/dev/null 2>&1 || \
   pgrep -f '/stereonet_model_node( |$)' >/dev/null 2>&1; then
  echo "A MIPI camera or StereoNet process is already running." >&2
  exit 1
fi

# The lock is acquired before trap installation: a second instance must not
# remove the first instance's handshake files on startup failure.
exec 9>/tmp/rescue-switching-vision.lock
flock -n 9 || { echo "Switching vision already running." >&2; exit 1; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
rm -f "$DEPTH_CAPTURE_FILE" "$DEPTH_RESULT_FILE" "$SEARCH_PAUSE_FILE" "$TARGET_LOCK_FILE" \
  "$VEHICLE_STOP_REQUEST_FILE" "$VEHICLE_STOP_READY_FILE"
echo "Triggered-depth page: http://$RDK_IP:$PORT"
echo "SEARCH opens left eye only; stereo capture is enabled only after chassis stop."
echo "Depth result: $DEPTH_RESULT_FILE"
echo "Depth is gated by three consecutive STM32 zero-wheel-speed reports."

switch_camera single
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
  CYCLE_STARTED=$SECONDS
  CYCLE_ACTIVE=1
  if ! run_depth_cycle; then
    write_pipeline_error "Camera switch, new frames, identity or depth cycle failed/expired"
    exit 1
  fi
  CYCLE_ACTIVE=0
  rm -f "$VEHICLE_STOP_REQUEST_FILE" "$VEHICLE_STOP_READY_FILE" "$TARGET_LOCK_FILE"
  if ! wait_for_target_clear; then
    report_resident_failure
    exit 1
  fi
done

}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  main "$@"
fi
