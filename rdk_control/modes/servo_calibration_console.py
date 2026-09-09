#!/usr/bin/env python3
"""RDK本机两路舵机有人值守标定控制台。

本脚本只作为robot_gateway的servo-test模式客户端运行，不直接打开USB CDC或UART4。
底盘始终发送零目标；退出、Ctrl+C或异常时停用两路舵机并释放控制租约。
"""

from __future__ import annotations

import argparse
from pathlib import Path
import select
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient


COMMAND_PERIOD_S = 0.02
SERVO_MIN_DEG = 105
SERVO_MAX_DEG = 162
SERVO_MIN_RATE_DEG_S = 1
SERVO_MAX_RATE_DEG_S = 60

ACTUATORS = {
    "box": 1,
    "camera": 2,
}


def parse_console_command(text: str) -> tuple[str, tuple[int, ...]]:
    fields = text.strip().lower().split()
    if not fields:
        return "empty", ()
    if fields[0] in ("quit", "exit") and len(fields) == 1:
        return "quit", ()
    if fields[0] in ("off", "disable") and len(fields) == 1:
        return "disable", ()
    if fields[0] == "status" and len(fields) == 1:
        return "status", ()
    if fields[0] not in ACTUATORS or len(fields) not in (2, 3):
        raise ValueError("使用: box|camera <105..162度> [1..60度/秒]")

    angle_deg = int(fields[1])
    rate_deg_s = int(fields[2]) if len(fields) == 3 else 1
    if not SERVO_MIN_DEG <= angle_deg <= SERVO_MAX_DEG:
        raise ValueError("角度必须在当前标定范围105..162度内")
    if not SERVO_MIN_RATE_DEG_S <= rate_deg_s <= SERVO_MAX_RATE_DEG_S:
        raise ValueError("速率必须在1..60度/秒内")
    return "actuator", (ACTUATORS[fields[0]], angle_deg, rate_deg_s)


def disable_all(client: GatewayClient) -> None:
    client.send_actuator(1, 0, 0, 0)
    client.send_actuator(2, 0, 0, 0)
    client.cancel()


def print_help() -> None:
    print("命令: box 角度 [速率] | camera 角度 [速率] | off | status | quit")
    print("示例: box 130 1    （方框舵机以1度/秒移动到130度）")


def main() -> int:
    parser = argparse.ArgumentParser(description="RDK local servo calibration console")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    args = parser.parse_args()

    client = GatewayClient("servo-test", args.gateway)
    latest_state = -1
    latest_fault = -1
    client.connect()
    print("已取得servo-test租约；底盘保持零目标。等待STM32 state=5。")
    print_help()

    next_command = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if now >= next_command:
                client.send_command(0, 0, False)
                next_command = now + COMMAND_PERIOD_S

            for message in client.receive_available():
                if message.get("type") == "stm32_status":
                    latest_state = int(message.get("stm_state", -1))
                    latest_fault = int(message.get("fault_code", -1))
                elif message.get("type") in ("fault", "error"):
                    raise RuntimeError(str(message.get("message", "gateway fault")))

            readable, _, _ = select.select([sys.stdin], [], [], 0)
            if readable:
                input_line = sys.stdin.readline()
                if input_line == "":
                    break
                try:
                    action, values = parse_console_command(input_line)
                except ValueError as exc:
                    print(f"命令无效：{exc}", flush=True)
                    continue
                if action == "quit":
                    break
                if action == "disable":
                    disable_all(client)
                    print("两路舵机脉冲已关闭。", flush=True)
                elif action == "status":
                    print(
                        f"STM32 state={latest_state}, fault={latest_fault}",
                        flush=True)
                elif action == "actuator":
                    if latest_state != 5 or latest_fault != 0:
                        print(
                            "拒绝动作："
                            f"STM32 state={latest_state}, fault={latest_fault}",
                            flush=True)
                    else:
                        actuator_id, angle_deg, rate_deg_s = values
                        client.send_actuator(
                            actuator_id, 1, angle_deg * 10, rate_deg_s * 10)
                        print("已发送: actuator={} angle={}deg rate={}deg/s".format(
                            actuator_id, angle_deg, rate_deg_s), flush=True)
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\n收到Ctrl+C。")
    finally:
        try:
            disable_all(client)
        except (OSError, RuntimeError):
            pass
        client.close()
        print("已零速、关闭两路舵机脉冲并释放租约。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
