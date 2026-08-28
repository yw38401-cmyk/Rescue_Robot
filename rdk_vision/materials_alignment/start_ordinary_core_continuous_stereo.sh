#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Keep StereoNet, YOLO and OpenCV HSV validation active together. The common
# launcher still owns cleanup, temperature protection and the single MIPI host.
export OPERATION_MODE="continuous"
export FPS="${FPS:-10.0}"
export MAX_FPS="${MAX_FPS:-12}"
export WEB_FPS="${WEB_FPS:-10}"
export DEPTH_TARGETS="${DEPTH_TARGETS:-3}"
export PORT="${PORT:-8086}"

exec "$SCRIPT_DIR/start_ordinary_core_nearest_align.sh"
