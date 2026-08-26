#!/usr/bin/env python3
"""在RDK X5终端记录并稀疏显示四轮满PWM保持10秒测试遥测。"""

import argparse
import os
import select
import sys
import termios


def configure_serial(file_descriptor: int) -> None:
    attributes = termios.tcgetattr(file_descriptor)
    attributes[0] = 0
    attributes[1] = 0
    attributes[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
    attributes[3] = 0
    attributes[4] = termios.B115200
    attributes[5] = termios.B115200
    attributes[6][termios.VMIN] = 0
    attributes[6][termios.VTIME] = 0
    termios.tcsetattr(file_descriptor, termios.TCSANOW, attributes)
    termios.tcflush(file_descriptor, termios.TCIFLUSH)


def parse_line(line: str) -> dict[str, str] | None:
    fields = line.strip().split(",")
    if not fields or fields[0] != "FULL10":
        return None

    parsed: dict[str, str] = {}
    for field in fields[1:]:
        if "=" not in field:
            return None
        key, value = field.split("=", 1)
        parsed[key] = value

    required = {"tick", "state", "elapsed", "pwm"}
    required.update({f"e{i}" for i in range(1, 5)})
    required.update({f"d{i}" for i in range(1, 5)})
    if not required.issubset(parsed):
        return None
    return parsed


def show(fields: dict[str, str]) -> None:
    print(
        f"tick={fields['tick']:>8} ms  "
        f"state={fields['state']:<11}  "
        f"elapsed={fields['elapsed']:>4} ms  "
        f"pwm={fields['pwm']:>4}/1049  "
        f"M1 e={fields['e1']:>7} d={fields['d1']:>7} inv={fields.get('inv1', '0'):>3}  "
        f"M2 e={fields['e2']:>7} d={fields['d2']:>7}  "
        f"M3 e={fields['e3']:>7} d={fields['d3']:>7} inv={fields.get('inv3', '0'):>3}  "
        f"M4 e={fields['e4']:>7} d={fields['d4']:>7}  "
        f"bat={fields.get('bat', '0'):>5}mV blow={fields.get('blow', '0')} badcf={fields.get('badcf', '0')}",
        flush=True,
    )


def monitor(port: str, output: str) -> None:
    file_descriptor = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    log_file = open(output, "a", encoding="utf-8", buffering=1)
    try:
        configure_serial(file_descriptor)
        print(f"正在读取 {port}，115200 8N1；按 Ctrl+C 退出。", flush=True)
        pending = bytearray()

        while True:
            readable, _, _ = select.select([file_descriptor], [], [], 1.0)
            if not readable:
                continue

            chunk = os.read(file_descriptor, 512)
            if not chunk:
                continue
            pending.extend(chunk)

            while b"\n" in pending:
                raw_line, _, remainder = pending.partition(b"\n")
                pending = bytearray(remainder)
                line = raw_line.decode("ascii", errors="replace").rstrip("\r")
                log_file.write(line + "\n")
                fields = parse_line(line)
                if fields is not None:
                    show(fields)
                elif line:
                    print(f"未识别数据: {line}", file=sys.stderr, flush=True)
    finally:
        log_file.close()
        os.close(file_descriptor)


def main() -> int:
    parser = argparse.ArgumentParser(description="读取四轮满PWM保持10秒测试UART4遥测")
    parser.add_argument("--port", default="/dev/ttyS1", help="RDK串口设备")
    parser.add_argument(
        "--output",
        default="/home/sunrise/motor_four_full_speed_10s.log",
        help="保存完整遥测的日志路径",
    )
    arguments = parser.parse_args()

    try:
        monitor(arguments.port, arguments.output)
    except KeyboardInterrupt:
        print("\n监视已停止。")
        return 0
    except (OSError, termios.error) as error:
        print(f"无法读取 {arguments.port}: {error}", file=sys.stderr)
        print("可尝试使用 sudo 运行，并检查TX/RX/GND接线。", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
