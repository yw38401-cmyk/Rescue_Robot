#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
TARGET_USER="${SUDO_USER:-sunrise}"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "请执行：sudo ./install-terminal-shortcuts.sh" >&2
  exit 1
fi
if [[ -z "$TARGET_HOME" || ! -d "$TARGET_HOME" ]]; then
  echo "找不到用户主目录：$TARGET_USER" >&2
  exit 1
fi

install -m 0755 "$SCRIPT_DIR/rescue-terminal" \
  /usr/local/sbin/rescue-terminal
install -m 0644 "$SCRIPT_DIR/rescue-terminal-aliases.sh" \
  "$TARGET_HOME/.rescue-terminal-aliases.sh"
chown "$TARGET_USER:$TARGET_USER" \
  "$TARGET_HOME/.rescue-terminal-aliases.sh"

touch "$TARGET_HOME/.bash_aliases"
if ! grep -Fq '.rescue-terminal-aliases.sh' "$TARGET_HOME/.bash_aliases"; then
  printf '\n# Rescue Robot short commands\nsource "$HOME/.rescue-terminal-aliases.sh"\n' \
    >> "$TARGET_HOME/.bash_aliases"
fi
chown "$TARGET_USER:$TARGET_USER" "$TARGET_HOME/.bash_aliases"

echo "快捷命令安装完成。当前终端执行：source ~/.bash_aliases"
echo "之后可直接使用：remote mode、open camera、rescue stop all"
