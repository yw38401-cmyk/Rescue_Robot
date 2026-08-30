#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
TARGET_DIR="/home/sunrise/gs132_web"
SERVICE_NAME="rescue-triggered-depth-verify.service"
APP_NAME="ordinary_core_nearest_align_web.py"
LAUNCHER_NAME="start_ordinary_core_triggered_depth.sh"
STAMP="$(date +%Y%m%d_%H%M%S)"
BACKUP_DIR="$TARGET_DIR/backups/safe_zone_stability_$STAMP"
INSTALL_STARTED=0

if [[ "$(id -u)" -ne 0 ]]; then
  echo "请使用 sudo bash $0" >&2
  exit 1
fi

for source_file in "$SCRIPT_DIR/$APP_NAME" "$SCRIPT_DIR/$LAUNCHER_NAME"; do
  if [[ ! -f "$source_file" ]]; then
    echo "部署包缺少文件：$source_file" >&2
    exit 1
  fi
done

if [[ ! -d "$TARGET_DIR" ]]; then
  echo "RDK目标目录不存在：$TARGET_DIR" >&2
  exit 1
fi

python3 -m py_compile "$SCRIPT_DIR/$APP_NAME"
bash -n "$SCRIPT_DIR/$LAUNCHER_NAME"

mkdir -p "$BACKUP_DIR"
for target_name in "$APP_NAME" "$LAUNCHER_NAME"; do
  if [[ -f "$TARGET_DIR/$target_name" ]]; then
    cp -a "$TARGET_DIR/$target_name" "$BACKUP_DIR/$target_name"
  fi
done

rollback() {
  local target_name
  echo "部署失败，恢复备份：$BACKUP_DIR" >&2
  for target_name in "$APP_NAME" "$LAUNCHER_NAME"; do
    if [[ -f "$BACKUP_DIR/$target_name" ]]; then
      cp -a "$BACKUP_DIR/$target_name" "$TARGET_DIR/$target_name"
    fi
  done
  systemctl restart "$SERVICE_NAME" || true
}

on_error() {
  local status=$?
  if [[ "$INSTALL_STARTED" -eq 1 ]]; then
    rollback
  fi
  exit "$status"
}
trap on_error ERR

systemctl stop "$SERVICE_NAME"
INSTALL_STARTED=1

install -m 0644 "$SCRIPT_DIR/$APP_NAME" "$TARGET_DIR/$APP_NAME.new"
install -m 0755 "$SCRIPT_DIR/$LAUNCHER_NAME" "$TARGET_DIR/$LAUNCHER_NAME.new"
mv -f "$TARGET_DIR/$APP_NAME.new" "$TARGET_DIR/$APP_NAME"
mv -f "$TARGET_DIR/$LAUNCHER_NAME.new" "$TARGET_DIR/$LAUNCHER_NAME"

python3 -m py_compile "$TARGET_DIR/$APP_NAME"
bash -n "$TARGET_DIR/$LAUNCHER_NAME"
systemctl start "$SERVICE_NAME"

for _attempt in $(seq 1 60); do
  if curl -fsS --max-time 1 \
      "http://127.0.0.1:8086/safe-zone.json" >/dev/null; then
    INSTALL_STARTED=0
    trap - ERR
    echo "安全区修复部署成功。"
    echo "备份目录：$BACKUP_DIR"
    systemctl --no-pager --full status "$SERVICE_NAME" | head -n 12
    curl -fsS "http://127.0.0.1:8086/safe-zone.json"
    echo
    exit 0
  fi
  sleep 0.5
done

echo "服务启动后30秒内未提供安全区接口。" >&2
exit 1
