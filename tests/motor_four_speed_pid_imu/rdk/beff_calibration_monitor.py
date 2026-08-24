#!/usr/bin/env python3
"""记录有界30度圆弧，并由四编码器和板载IMU计算离线B_eff与名义半径。"""

import argparse
import math
import pathlib
import statistics
import time

try:
    import serial
except ModuleNotFoundError:  # 允许无pyserial的主机只运行解析与公式单元测试。
    serial = None


COUNTS_PER_MM = 7.0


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


def calculate_beff_mm(final: dict[str, int]) -> tuple[float, float, float]:
    left_counts = (-final["d1"] - final["d3"]) / 2.0
    right_counts = (final["d2"] + final["d4"]) / 2.0
    yaw_radians = math.radians(final["arel"] / 1000.0)
    if abs(yaw_radians) < math.radians(10.0):
        raise ValueError("IMU转角不足10度，禁止计算B_eff")
    beff_mm = ((right_counts - left_counts) / COUNTS_PER_MM) / yaw_radians
    return left_counts, right_counts, beff_mm


def calculate_arc_metrics_mm(final: dict[str, int]) -> tuple[float, float]:
    """返回编码器中心弧长和按IMU转角计算的名义中心半径。"""
    left_counts, right_counts, _ = calculate_beff_mm(final)
    yaw_radians = math.radians(final["arel"] / 1000.0)
    center_arc_mm = ((left_counts + right_counts) / 2.0) / COUNTS_PER_MM
    radius_mm = abs(center_arc_mm / yaw_radians)
    return center_arc_mm, radius_mm


def main() -> None:
    if serial is None:
        raise SystemExit("缺少pyserial；请先安装python3-serial")
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--display-every", type=int, default=5)
    parser.add_argument("--output", default="beff_low_left.log")
    parser.add_argument("--expected-mode", type=int, default=46)
    parser.add_argument("--expected-phase", type=int, default=100)
    args = parser.parse_args()
    if args.display_every < 1:
        raise SystemExit("--display-every必须大于等于1")

    rows: list[dict[str, int]] = []
    output = pathlib.Path(args.output)
    deadline = time.monotonic() + args.seconds
    telemetry_count = 0
    last_state: int | None = None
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
            telemetry_count += 1
            state = row.get("state")
            if (
                state != last_state
                or telemetry_count % args.display_every == 0
            ):
                print(text, flush=True)
            last_state = state

    mode_rows = [row for row in rows if row.get("mode") == args.expected_mode]
    running = [row for row in mode_rows if row.get("state") == 2]
    completed = [row for row in mode_rows if row.get("state") == 3]
    if not running:
        raise SystemExit(f"没有Mode {args.expected_mode} state=2数据")
    if not completed:
        raise SystemExit(
            f"Mode {args.expected_mode}未以state=3完成，禁止计算B_eff"
        )
    if any(row.get("phase") != args.expected_phase for row in running):
        raise SystemExit(
            f"运行阶段不是phase={args.expected_phase}，禁止混入其他模式"
        )

    final = completed[0]
    diagnostic_keys = ("i2c", "gap", "drop", "uerr", "inv1", "inv3")
    bad_diagnostics = {
        key: max(row.get(key, 0) for row in mode_rows)
        for key in diagnostic_keys
        if max(row.get(key, 0) for row in mode_rows) != 0
    }
    if bad_diagnostics:
        raise SystemExit(f"诊断字段非零，禁止计算B_eff: {bad_diagnostics}")

    try:
        left_counts, right_counts, beff_mm = calculate_beff_mm(final)
        center_arc_mm, encoder_radius_mm = calculate_arc_metrics_mm(final)
    except (KeyError, ValueError) as error:
        raise SystemExit(str(error)) from error

    pwm_values = [row[f"p{wheel}"] for row in running for wheel in range(1, 5)]
    yaw_rates = [row["yrctl"] / 1000.0 for row in running]
    print("SUMMARY")
    print(
        f"elapsed_ms={final['elapsed']} yaw_deg={final['arel'] / 1000.0:.3f} "
        f"left_counts={left_counts:.1f} right_counts={right_counts:.1f}"
    )
    print(
        f"left_mm={left_counts / COUNTS_PER_MM:.2f} "
        f"right_mm={right_counts / COUNTS_PER_MM:.2f} "
        f"B_eff_mm={beff_mm:.2f}"
    )
    print(
        f"center_arc_mm={center_arc_mm:.2f} "
        f"encoder_radius_mm={encoder_radius_mm:.2f}"
    )
    print(
        f"yaw_rate_mean_dps={statistics.mean(yaw_rates):.3f} "
        f"pwm_min={min(pwm_values)} pwm_max={max(pwm_values)}"
    )
    print("diagnostics=all_zero")


if __name__ == "__main__":
    main()
