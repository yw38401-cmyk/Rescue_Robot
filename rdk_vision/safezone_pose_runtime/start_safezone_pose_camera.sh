#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/tros/humble/setup.bash

PORT="${PORT:-8089}"
MODEL="${MODEL:-$SCRIPT_DIR/models/safezone_pose_far_aware_v2_640x640_nv12.bin}"
SCORE="${SCORE:-0.20}"
NMS="${NMS:-0.45}"
KEYPOINT_SCORE="${KEYPOINT_SCORE:-0.50}"
MIN_VISIBLE="${MIN_VISIBLE:-4}"
MAX_FPS="${MAX_FPS:-15}"
MAX_DET="${MAX_DET:-5}"
EYE="${EYE:-left}"
QOS="${QOS:-reliable}"
ROTATION="${ROTATION:-270.0}"
CAMERA_LOG_LEVEL="${CAMERA_LOG_LEVEL:-ERROR}"
CAMERA_PID=""
DETECTOR_PID=""

cleanup() {
  trap - EXIT INT TERM
  [[ -z "$DETECTOR_PID" ]] || kill "$DETECTOR_PID" 2>/dev/null || true
  [[ -z "$CAMERA_PID" ]] || kill "$CAMERA_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [[ ! -f "$MODEL" ]]; then
  echo "Safe-zone Pose model not found: $MODEL" >&2
  exit 1
fi

python3 -m py_compile \
  "$SCRIPT_DIR/camera_web.py" \
  "$SCRIPT_DIR/safezone_pose_camera_web.py"

if pgrep -x mipi_cam >/dev/null 2>&1; then
  echo "An existing mipi_cam process will be reused."
else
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
    -p channel:=2 \
    -p channel2:=0 \
    --log-level "$CAMERA_LOG_LEVEL" &
  CAMERA_PID=$!
  echo "Camera PID: $CAMERA_PID"
fi

python3 -u "$SCRIPT_DIR/safezone_pose_camera_web.py" \
  --model "$MODEL" \
  --eye "$EYE" \
  --qos "$QOS" \
  --score "$SCORE" \
  --nms "$NMS" \
  --keypoint-score "$KEYPOINT_SCORE" \
  --min-visible "$MIN_VISIBLE" \
  --max-det "$MAX_DET" \
  --max-fps "$MAX_FPS" \
  --port "$PORT" &
DETECTOR_PID=$!

echo "Detector PID: $DETECTOR_PID"
echo "Open http://<RDK-IP>:$PORT"
echo "Far view: bbox only; near view: bbox + 6 keypoints + two polygons"

if [[ -n "$CAMERA_PID" ]]; then
  wait -n "$CAMERA_PID" "$DETECTOR_PID"
else
  wait "$DETECTOR_PID"
fi
