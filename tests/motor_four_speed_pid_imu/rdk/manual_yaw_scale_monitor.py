#!/usr/bin/env python3
"""电机不启动时记录人工定角旋转，用物理角检查板载IMU yaw比例。"""

import argparse
import pathlib
import statistics
import time

try:
    import serial
except ModuleNotFoundError:
    serial = None


def parse_line(text: str) -> dict[str, int]:
    index = text.find("SPD4,")
    if index < 0:
        return {}
    result: dict[str, int] = {}
    for part in text[index + 5 :].strip().split(","):
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            result[key] = int(value, 0)
        except ValueError:
            continue
    return result


def calculate_yaw_scale(
    rows: list[dict[str, int]], expected_deg: float, window_ms: int = 2500
) -> tuple[float, float, float, float]:
    if not rows:
        raise ValueError("没有SPD4遥测")
    if any(row.get("state") == 2 for row in rows):
        raise ValueError("检测到state=2，电机曾运行，拒绝人工yaw标定")
    if any("tick" not in row or "yaw" not in row for row in rows):
        raise ValueError("遥测缺少tick或yaw")

    first_tick = rows[0]["tick"]
    last_tick = rows[-1]["tick"]
    if last_tick - first_tick < 2 * window_ms:
        raise ValueError("记录时间不足两个静止窗口")

    start_rows = [row for row in rows if row["tick"] - first_tick <= window_ms]
    end_rows = [row for row in rows if last_tick - row["tick"] <= window_ms]
    start_mdeg = statistics.median(row["yaw"] for row in start_rows)
    end_mdeg = statistics.median(row["yaw"] for row in end_rows)
    measured_deg = (end_mdeg - start_mdeg) / 1000.0

    if abs(measured_deg) < 20.0:
        raise ValueError("IMU测得转角不足20度")
    if measured_deg * expected_deg <= 0.0:
        raise ValueError("IMU转角方向与物理方向相反")

    scale = expected_deg / measured_deg
    return start_mdeg / 1000.0, end_mdeg / 1000.0, measured_deg, scale


def main() -> None:
    if serial is None:
        raise SystemExit("缺少pyserial；请先安装python3-serial")

    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--expected-deg", type=float, required=True)
    parser.add_argument("--window-ms", type=int, default=2500)
    parser.add_argument("--display-every", type=int, default=10)
    parser.add_argument("--output", default="manual_yaw_scale.log")
    args = parser.parse_args()

    if args.seconds <= 2.0 * args.window_ms / 1000.0:
        raise SystemExit("总记录时间必须长于两个静止窗口")
    if abs(args.expected_deg) < 20.0:
        raise SystemExit("物理参考角绝对值必须至少20度")
    if args.display_every < 1:
        raise SystemExit("--display-every必须大于等于1")

    rows: list[dict[str, int]] = []
    deadline = time.monotonic() + args.seconds
    output = pathlib.Path(args.output)
    with serial.Serial(args.port, args.baud, timeout=0.2) as uart, output.open(
        "w", encoding="utf-8"
    ) as log:
        while time.monotonic() < deadline:
            raw = uart.readline()
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace").strip()
            log.write(text + "\n")
            row = parse_line(text)
            if not row:
                continue
            rows.append(row)
            if len(rows) % args.display_every == 0:
                print(text, flush=True)

    try:
        start_deg, end_deg, measured_deg, scale = calculate_yaw_scale(
            rows, args.expected_deg, args.window_ms
        )
    except ValueError as error:
        raise SystemExit(str(error)) from error

    diagnostic_keys = ("i2c", "gap", "drop", "uerr", "inv1", "inv3")
    bad = {
        key: max(row.get(key, 0) for row in rows)
        for key in diagnostic_keys
        if max(row.get(key, 0) for row in rows) != 0
    }
    if bad:
        raise SystemExit(f"诊断字段非零，拒绝yaw比例结论: {bad}")

    print("SUMMARY")
    print(
        f"expected_deg={args.expected_deg:.3f} start_deg={start_deg:.3f} "
        f"end_deg={end_deg:.3f} measured_deg={measured_deg:.3f}"
    )
    print(f"recommended_scale={scale:.6f}")
    print("diagnostics=all_zero motors=never_running")


if __name__ == "__main__":
    main()
