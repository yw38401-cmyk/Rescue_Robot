#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
HEX_PATH="$SCRIPT_DIR/motor_four_full_speed_10s.hex"
MONITOR_PATH="$SCRIPT_DIR/motor_four_full_speed_uart_monitor.py"
SERIAL_PORT="${1:-/dev/ttyS1}"

if [ ! -f "$HEX_PATH" ]; then
  echo "找不到固件: $HEX_PATH" >&2
  exit 1
fi

if [ ! -f "$MONITOR_PATH" ]; then
  echo "找不到监视程序: $MONITOR_PATH" >&2
  exit 1
fi

echo "即将烧录四轮满PWM保持10秒测试。烧录前必须断开12 V动力并架空四轮。"
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program $HEX_PATH verify reset exit"

echo "烧录完成。固件保持停车；接通动力后按PB3才会启动。"
exec sudo python3 "$MONITOR_PATH" \
  --port "$SERIAL_PORT" \
  --output /home/sunrise/motor_four_full_speed_10s.log
