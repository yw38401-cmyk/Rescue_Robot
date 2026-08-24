#!/usr/bin/env python3
"""保存VIB10串口原始日志，并在结束后生成一行摘要。"""

import argparse
import pathlib
import time

import serial


def parse_line(text: str) -> dict[str, str]:
    fields = text.strip().split(",")
    if not fields or fields[0] != "VIB10":
        return {}
    result: dict[str, str] = {}
    for field in fields[1:]:
        if "=" in field:
            key, value = field.split("=", 1)
            result[key] = value
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS3")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=25.0)
    parser.add_argument("--output", default="motor_imu_vibration.log")
    args = parser.parse_args()

    deadline = time.monotonic() + args.seconds
    last: dict[str, str] = {}
    output = pathlib.Path(args.output)
    with serial.Serial(args.port, args.baud, timeout=0.2) as uart, output.open(
        "w", encoding="utf-8"
    ) as log:
        while time.monotonic() < deadline:
            raw = uart.readline()
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace").strip()
            print(text, flush=True)
            log.write(text + "\n")
            parsed = parse_line(text)
            if parsed:
                last = parsed

    if last:
        print(
            "SUMMARY state={state} elapsed={elapsed} "
            "d=[{d1},{d2},{d3},{d4}] acmag={acmag} "
            "yaw={yaw} gap={gap} i2c={i2c} uerr={uerr}".format(**last)
        )
    else:
        raise SystemExit("没有收到VIB10遥测")


if __name__ == "__main__":
    main()
