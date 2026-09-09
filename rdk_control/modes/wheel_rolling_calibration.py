#!/usr/bin/env python3
"""65 mm轮落地零PWM手推距离标定；不请求电机运动。"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient
from wheel_encoder_calibration import (
    FORWARD_SIGNS,
    TelemetryReader,
    wait_for_safe_telemetry,
)


def calculate_rolling_result(direction: str, distance_mm: float,
                             start: dict[str, int],
                             end: dict[str, int]) -> dict[str, Any]:
    if direction not in ("forward", "reverse"):
        raise ValueError("unknown direction")
    if distance_mm <= 0.0:
        raise ValueError("distance must be positive")

    result: dict[str, Any] = {
        "direction": direction,
        "distance_mm": distance_mm,
    }
    counts_per_mm_values: list[float] = []
    all_signs_ok = True
    for index, wheel in enumerate(("M1", "M2", "M3", "M4"), start=1):
        key = f"d{index}"
        delta = end[key] - start[key]
        expected_sign = FORWARD_SIGNS[wheel]
        if direction == "reverse":
            expected_sign = -expected_sign
        measured_sign = 1 if delta > 0 else -1 if delta < 0 else 0
        sign_ok = measured_sign == expected_sign
        counts_per_mm = abs(delta) / distance_mm
        all_signs_ok = all_signs_ok and sign_ok
        counts_per_mm_values.append(counts_per_mm)
        result[f"{wheel.lower()}_start"] = start[key]
        result[f"{wheel.lower()}_end"] = end[key]
        result[f"{wheel.lower()}_delta"] = delta
        result[f"{wheel.lower()}_sign_ok"] = sign_ok
        result[f"{wheel.lower()}_counts_per_mm"] = counts_per_mm

    mean_counts_per_mm = sum(counts_per_mm_values) / 4.0
    spread_counts_per_mm = max(counts_per_mm_values) - min(counts_per_mm_values)
    result["mean_counts_per_mm"] = mean_counts_per_mm
    result["spread_counts_per_mm"] = spread_counts_per_mm
    result["spread_percent"] = (
        spread_counts_per_mm / mean_counts_per_mm * 100.0
        if mean_counts_per_mm > 0.0 else 0.0)
    result["all_signs_ok"] = all_signs_ok
    return result


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="65 mm轮零PWM落地手推counts/mm标定")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--minimum-distance-mm", type=float, default=1500.0)
    parser.add_argument("--output-dir", type=Path,
                        default=Path("/home/sunrise/wheel65_calibration"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 1 <= args.repeats <= 10:
        raise SystemExit("--repeats must be within 1..10")
    if not 500.0 <= args.minimum_distance_mm <= 5000.0:
        raise SystemExit("--minimum-distance-mm must be within 500..5000")

    gateway = GatewayClient("wheel-rolling-cal", args.gateway)
    gateway.connect()
    reader = TelemetryReader(gateway)
    reader.start()
    rows: list[dict[str, Any]] = []
    output_path: Path | None = None
    try:
        safe = wait_for_safe_telemetry(reader)
        print(
            "安全零速遥测通过："
            f"state={safe.values['state']},link={safe.values['link']},"
            "PWM=0,lfault=0",
            flush=True)
        print(
            "车辆落地后只允许缓慢直线手推；脚本不会发送非零速度。"
            "每次使用同一车体参考点测量实际位移。",
            flush=True)

        for direction in ("forward", "reverse"):
            direction_text = "向前" if direction == "forward" else "向后"
            for repeat in range(1, args.repeats + 1):
                input(
                    f"\n第{repeat}次{direction_text}：将车体参考点对准起始线，"
                    "保持四轮静止后按Enter采样起点。")
                start_snapshot = reader.capture()
                distance_text = input(
                    f"缓慢直线{direction_text}手推至少"
                    f"{args.minimum_distance_mm:.0f} mm，停止后测量同一参考点；"
                    "输入实际距离mm并按Enter：")
                try:
                    distance_mm = float(distance_text)
                except ValueError as error:
                    raise ValueError("实际距离必须是数字mm") from error
                if distance_mm < args.minimum_distance_mm:
                    raise ValueError(
                        f"实际距离{distance_mm:.1f} mm小于要求"
                        f"{args.minimum_distance_mm:.1f} mm")
                end_snapshot = reader.capture()
                result = calculate_rolling_result(
                    direction, distance_mm,
                    start_snapshot.values, end_snapshot.values)
                row = {
                    "repeat": repeat,
                    **result,
                    "state": end_snapshot.values["state"],
                    "link": end_snapshot.values["link"],
                    "lfault": end_snapshot.values["lfault"],
                    "p1": end_snapshot.values["p1"],
                    "p2": end_snapshot.values["p2"],
                    "p3": end_snapshot.values["p3"],
                    "p4": end_snapshot.values["p4"],
                }
                rows.append(row)
                sign_text = "OK" if result["all_signs_ok"] else "SIGN_ERROR"
                print(
                    f"{direction} mean={result['mean_counts_per_mm']:.5f} "
                    f"counts/mm, spread={result['spread_percent']:.3f}%, "
                    f"{sign_text}",
                    flush=True)
                print(
                    "  M1/M2/M3/M4=" + "/".join(
                        f"{result[f'm{index}_counts_per_mm']:.5f}"
                        for index in range(1, 5)),
                    flush=True)

        args.output_dir.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_path = args.output_dir / f"wheel65_rolling_{timestamp}.csv"
        with output_path.open("w", newline="", encoding="utf-8-sig") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"\n记录已保存：{output_path}", flush=True)
        if any(not bool(row["all_signs_ok"]) for row in rows):
            print("存在SIGN_ERROR：禁止通电运动，先检查方向和编码器。")
            return 2
        print("首轮手推采集完成。取回CSV后再判断是否冻结counts/mm。")
        return 0
    finally:
        reader.stop()
        try:
            gateway.cancel()
        except OSError:
            pass
        gateway.close()
        if output_path is None and rows:
            print("测试未完整结束，未生成正式CSV；不要据此冻结参数。")


if __name__ == "__main__":
    raise SystemExit(main())
