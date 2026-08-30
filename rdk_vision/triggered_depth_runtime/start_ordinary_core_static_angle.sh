#!/usr/bin/env bash
set -Eeo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export APP_SCRIPT="$SCRIPT_DIR/ordinary_core_static_angle_web.py"
export PORT="${PORT:-8088}"

exec bash "$SCRIPT_DIR/start_ordinary_core_nearest_align.sh"
