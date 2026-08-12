#!/usr/bin/env python3
"""从RDK的UART4设备读取并显示STM32电机调试状态。"""

import argparse
import sys
from typing import Optional, TextIO


# 数值必须与motor_forward_20s_test.h中的MotorForward20sState一致。
STATE_NAMES = {
    0: "WAITING_CHECK",
    1: "CHECK_RUNNING",
    2: "WAITING_CONFIRM",
    3: "FULL_PWM_RUNNING",
    4: "COMPLETE",
    5: "ABORTED",
    6: "STALL_FAULT",
    7: "DIRECTION_FAULT",
    8: "INIT_FAULT",
}

# 数值必须与MotorForward20sAbortReason一致。
ABORT_NAMES = {
    0: "NONE",
    1: "PB3_REPRESS",
    2: "PB4_RED_LOW",
    3: "PB5_BLUE_LOW",
    4: "PB4_PB5_BOTH_LOW",
    5: "EXTERNAL_STOP",
}


def parse_line(line: str) -> dict[str, int]:
    """把一行'TEL key=value ...'文本转换成字典。"""

    if not line.startswith("TEL "):
        raise ValueError("这不是TEL遥测行")

    values: dict[str, int] = {}
    fields = line[4:].split()

    for field in fields:
        # 只在第一个等号处分割，左边是名称，右边是整数文本。
        name, value_text = field.split("=", 1)
        values[name] = int(value_text)

    return values


def lookup_name(names: dict[int, str], value: int, prefix: str) -> str:
    """查询状态名称；遇到新数值时仍显示原始编号。"""

    if value in names:
        return names[value]
    return f"{prefix}_{value}"


def format_telemetry(values: dict[str, int]) -> str:
    """将解析后的遥测字典整理成一行容易查看的文本。"""

    state_number = values.get("state", -1)
    abort_number = values.get("abort", 0)

    state_name = lookup_name(STATE_NAMES, state_number, "UNKNOWN_STATE")
    abort_name = lookup_name(ABORT_NAMES, abort_number, "UNKNOWN_ABORT")

    elapsed_ms = values.get("elapsed_ms", 0)
    battery_mv = values.get("battery_mv", 0)
    minimum_mv = values.get("min_mv", 0)
    m3_total = values.get("m3_total", 0)
    m4_total = values.get("m4_total", 0)
    m3_run = values.get("m3_run", 0)
    m4_run = values.get("m4_run", 0)
    buzzer = values.get("buzzer", -1)
    key_start = values.get("key_start", -1)
    key_red = values.get("key_red", -1)
    key_blue = values.get("key_blue", -1)

    battery_volts = battery_mv / 1000.0
    minimum_volts = minimum_mv / 1000.0

    return (
        f"{state_name:18s} "
        f"t={elapsed_ms:5d} ms  "
        f"V={battery_volts:5.3f}  "
        f"Vmin={minimum_volts:5.3f}  "
        f"M3={m3_total:8d}  "
        f"M4={m4_total:8d}  "
        f"run=({m3_run},{m4_run})  "
        f"abort={abort_name}  "
        f"buzzer={buzzer}  "
        f"keys=S{key_start} R{key_red} B{key_blue}"
    )


def open_log_file(output_path: Optional[str]) -> Optional[TextIO]:
    """用户指定--output时打开追加日志；未指定时返回None。"""

    if output_path is None:
        return None
    return open(output_path, "a", encoding="utf-8")


def main() -> int:
    # 只在真正读取串口时导入，便于在没有pyserial的电脑上测试解析函数。
    import serial

    parser = argparse.ArgumentParser(
        description="读取STM32双电机调试遥测"
    )
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", help="可选的原始遥测日志文件")
    args = parser.parse_args()

    log_file = open_log_file(args.output)

    try:
        with serial.Serial(args.port, args.baud, timeout=1.0) as uart:
            print(f"reading {args.port} at {args.baud}; Ctrl-C to stop")

            while True:
                raw_bytes = uart.readline()

                # 一秒内没有收到完整行时继续等待，不打印空行。
                if not raw_bytes:
                    continue

                line = raw_bytes.decode("ascii", errors="replace").strip()

                if log_file is not None:
                    log_file.write(line + "\n")
                    log_file.flush()

                try:
                    values = parse_line(line)
                except (ValueError, KeyError):
                    # 非TEL行仍原样显示，便于发现波特率或线路问题。
                    print(f"RAW {line}")
                    continue

                print(format_telemetry(values))

    except KeyboardInterrupt:
        # Ctrl-C属于正常停止，不作为程序错误处理。
        return 0
    finally:
        if log_file is not None:
            log_file.close()


if __name__ == "__main__":
    sys.exit(main())
