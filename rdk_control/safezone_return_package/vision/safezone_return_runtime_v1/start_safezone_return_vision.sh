#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
POSE_RUNTIME="${POSE_RUNTIME:-$SCRIPT_DIR/../safezone_pose_runtime}"

[[ -f "$SCRIPT_DIR/start_switching_depth.sh" && -f "$SCRIPT_DIR/vision_lock_owner.py" ]] || {
  echo "Bundled v3 camera supervisor or lock owner not found: $SCRIPT_DIR" >&2
  exit 1
}
[[ -f "$POSE_RUNTIME/models/safezone_pose_far_aware_v2_640x640_nv12.bin" ]] || {
  echo "Safe-zone Pose model not found under $POSE_RUNTIME/models" >&2
  exit 1
}

export APP_SCRIPT="$SCRIPT_DIR/safezone_return_web.py"
export GATE_SCRIPT="$SCRIPT_DIR/../final_materials_control_runtime_v2/fresh_frame_gate.py"
export MODEL="$POSE_RUNTIME/models/safezone_pose_far_aware_v2_640x640_nv12.bin"
export PORT="${PORT:-8090}"
export DEPTH_INTERNAL_PORT="${DEPTH_INTERNAL_PORT:-8091}"
export RDK_IP="${RDK_IP:-172.20.10.6}"
export SCORE="${SAFE_ZONE_SCORE:-0.20}"
export SEARCH_ACQUIRE_SCORE="$SCORE"
export SEARCH_MAX_DET="${SEARCH_MAX_DET:-5}"
export SEARCH_MAX_FPS="${SEARCH_MAX_FPS:-0}"
export SEARCH_WEB_FPS="${SEARCH_WEB_FPS:-5}"
export MATERIAL_STANDOFF_CM="${SAFE_ZONE_STANDOFF_CM:-30.0}"
export RESCUE_TARGET_NAME_PREFIX="safe_zone_material_area"

export PHASE_STATE_FILE="/tmp/safezone_return.phase"
export DEPTH_RESULT_FILE="/tmp/safezone_return.depth.result.json"
export TARGET_LOCK_FILE="/tmp/safezone_return.target.json"
export SEARCH_PAUSE_FILE="/tmp/safezone_return.pause_search"
export VEHICLE_STOP_REQUEST_FILE="/tmp/safezone_return.stop_request"
export VEHICLE_STOP_READY_FILE="/tmp/safezone_return.vehicle_stopped"
export CAMERA_EPOCH_FILE="/tmp/safezone_return.camera_epoch"

echo "Safe-zone return v1: left material-area centre alignment"
echo "Camera supervisor: bundled v3 ($SCRIPT_DIR)"
echo "SEARCH single eye -> stopped dual-eye depth -> single eye restore"
echo "Page: http://$RDK_IP:$PORT"
echo "Motion standoff candidate: $MATERIAL_STANDOFF_CM cm (must be field calibrated)"

exec python3 "$SCRIPT_DIR/vision_lock_owner.py" \
  bash "$SCRIPT_DIR/start_switching_depth.sh"
