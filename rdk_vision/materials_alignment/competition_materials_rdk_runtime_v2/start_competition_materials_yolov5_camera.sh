#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

BOARD="${BOARD:-x5}"
PORT="${PORT:-8088}"
MODEL="${MODEL:-$SCRIPT_DIR/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin}"
SCORE="${SCORE:-0.25}"
NMS="${NMS:-0.45}"
MAX_FPS="${MAX_FPS:-15}"
EYE="${EYE:-left}"
QOS="${QOS:-reliable}"
MAX_DET="${MAX_DET:-20}"
DISTANCE_A="${DISTANCE_A:-0}"
DISTANCE_B="${DISTANCE_B:-0}"
NEAR_CM="${NEAR_CM:-30}"
CLEAR_MARGIN_CM="${CLEAR_MARGIN_CM:-5}"
CALIBRATION_CM="${CALIBRATION_CM:-0}"
CALIBRATION_LOG="${CALIBRATION_LOG:-$SCRIPT_DIR/distance_calibration.csv}"
CAMERA_LOG_LEVEL="${CAMERA_LOG_LEVEL:-ERROR}"
ROTATION="${ROTATION:-270.0}"
CAMERA_PID=""
DETECTOR_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$DETECTOR_PID" ]] || kill "$DETECTOR_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ "$BOARD" == "s100" ]]; then
  CHANNEL=0
  CHANNEL2=1
elif [[ "$BOARD" == "x5" ]]; then
  CHANNEL=2
  CHANNEL2=0
else
  echo "Unsupported BOARD=$BOARD. Use BOARD=x5 or BOARD=s100." >&2
  exit 2
fi

if [[ ! -f "$MODEL" ]]; then
  echo "YOLO model not found: $MODEL" >&2
  echo "Set MODEL to the four-class competition YOLOv5 X5 .bin path." >&2
  exit 1
fi

python3 -m py_compile \
  "$SCRIPT_DIR/camera_web.py" \
  "$SCRIPT_DIR/competition_materials_yolov5_camera_web.py"

if pgrep -x mipi_cam >/dev/null 2>&1; then
  echo "An existing mipi_cam process will be reused."
else
  if [[ "$(id -u)" -ne 0 ]]; then
    echo "Warning: starting the MIPI camera may require root permission." >&2
  fi

  ros2 run mipi_cam mipi_cam --ros-args \
    -p device_mode:=dual \
    -p dual_combine:=1 \
    -p image_width:=1280 \
    -p image_height:=1088 \
    -p framerate:=30.0 \
    -p rotation:="$ROTATION" \
    -p gdc_enable:=False \
    -p cal_rotation:="$ROTATION" \
    -p lpwm_enable:=True \
    -p frame_ts_type:=realtime \
    -p out_format:=nv12 \
    -p channel:="$CHANNEL" \
    -p channel2:="$CHANNEL2" \
    --log-level "$CAMERA_LOG_LEVEL" &
  CAMERA_PID=$!
  echo "Camera PID: $CAMERA_PID"
fi

python3 -u "$SCRIPT_DIR/competition_materials_yolov5_camera_web.py" \
  --model "$MODEL" \
  --eye "$EYE" \
  --qos "$QOS" \
  --score "$SCORE" \
  --nms "$NMS" \
  --max-det "$MAX_DET" \
  --distance-a "$DISTANCE_A" \
  --distance-b "$DISTANCE_B" \
  --near-cm "$NEAR_CM" \
  --clear-margin-cm "$CLEAR_MARGIN_CM" \
  --calibration-cm "$CALIBRATION_CM" \
  --calibration-log "$CALIBRATION_LOG" \
  --max-fps "$MAX_FPS" \
  --port "$PORT" &
DETECTOR_PID=$!

echo "Detector PID: $DETECTOR_PID"
echo "Open http://<RDK-IP>:$PORT"
echo "Camera rotation: ${ROTATION} degrees"
echo "Materials: ordinary, core, lightblue danger, casualty"
echo "Safe-zone output is intentionally ignored; use the independent Pose runtime."
echo "Calibration distance: ${CALIBRATION_CM} cm (0 means normal mode)"

if [[ -n "$CAMERA_PID" ]]; then
  wait -n "$CAMERA_PID" "$DETECTOR_PID"
else
  wait "$DETECTOR_PID"
fi
