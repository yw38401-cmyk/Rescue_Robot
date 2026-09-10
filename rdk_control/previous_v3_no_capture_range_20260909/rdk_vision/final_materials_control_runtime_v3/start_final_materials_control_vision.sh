#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# On the RDK the existing field-tested supervisor is installed here.  The
# repository fallback makes host-side inspection and shell tests convenient.
BASE_RUNTIME_DIR="${BASE_RUNTIME_DIR:-/home/sunrise/gs132_web}"
if [[ ! -f "$BASE_RUNTIME_DIR/start_ordinary_core_triggered_depth.sh" ]]; then
  BASE_RUNTIME_DIR="$SCRIPT_DIR/../triggered_depth_runtime"
fi

APP_SCRIPT="${APP_SCRIPT:-$SCRIPT_DIR/final_materials_fast_web.py}"
MODEL="${MODEL:-$SCRIPT_DIR/../final_materials_rdk_runtime_v1/models/final_materials_yolov5s_v1_640x640_nv12.bin}"

[[ -f "$BASE_RUNTIME_DIR/start_ordinary_core_triggered_depth.sh" ]] || {
  echo "Existing triggered-depth supervisor not found: $BASE_RUNTIME_DIR" >&2
  exit 1
}
[[ -f "$APP_SCRIPT" ]] || {
  echo "Final-material vision application not found: $APP_SCRIPT" >&2
  exit 1
}
[[ -f "$MODEL" ]] || {
  echo "Final-material BPU model not found: $MODEL" >&2
  exit 1
}

# One threshold is used for decoding, display, SEARCH acquisition/tracking and
# DEPTH identity confirmation.  No hidden low-score control path remains.
export RESCUE_BASE_VISION_DIR="$BASE_RUNTIME_DIR"
export RESCUE_TARGET_NAME_PREFIX="${RESCUE_TARGET_NAME_PREFIX:-ordinary_}"
export APP_SCRIPT
export MODEL
export SCORE="${SCORE:-0.60}"
export SEARCH_ACQUIRE_SCORE="$SCORE"
export SAFE_ZONE_SCORE="$SCORE"
export NMS="${NMS:-0.45}"

# SEARCH keeps the proven direct-NV12 640-wide fast path.  JPEG is deliberately
# slower than inference so browser rendering does not consume the FPS budget.
export SEARCH_MAX_FPS="${SEARCH_MAX_FPS:-0}"
export SEARCH_PROCESSING_WIDTH="${SEARCH_PROCESSING_WIDTH:-640}"
export SEARCH_WEB_FPS="${SEARCH_WEB_FPS:-5}"
export SEARCH_MAX_DET="${SEARCH_MAX_DET:-50}"

echo "Final four-material v3: fast single-eye SEARCH / dual-eye DEPTH"
echo "Model: $MODEL"
echo "Classes: ordinary, important/core, hazard, casualty"
echo "Classification: YOLO only; no HSV/OpenCV class remapping"
echo "SEARCH FPS cap: $SEARCH_MAX_FPS (0=unlimited); web FPS: $SEARCH_WEB_FPS (-1=disabled)"
echo "Control target prefix: $RESCUE_TARGET_NAME_PREFIX"
echo "Vehicle approach remains the existing STM32 DISTANCE_CMD"

export BASE_RUNTIME_DIR
exec python3 "$SCRIPT_DIR/vision_lock_owner.py" bash "$SCRIPT_DIR/start_switching_depth.sh"
