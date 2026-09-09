#!/usr/bin/env python3
"""有人值守的整车向前直线运动3秒测试。"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient
from modes.imu_bump_test import ImuBumpTest, sequence_gap_count


DRIVE_SECONDS = 3.0
DEFAULT_SPEED_MM_S = 300
MINIMUM_SPEED_MM_S = 80
MAXIMUM_SPEED_MM_S = 600


def validate_speed(speed_mm_s: int) -> int:
    """限制在已经使用过的低、中速直行测试包络内。"""
    if not MINIMUM_SPEED_MM_S <= speed_mm_s <= MAXIMUM_SPEED_MM_S:
        raise ValueError(
            f"--speed-mm-s必须在{MINIMUM_SPEED_MM_S}.."
            f"{MAXIMUM_SPEED_MM_S}")
    return speed_mm_s


def build_summary(speed_mm_s: int, samples) -> dict[str, object]:
    left_speeds = [abs(sample.left_speed_mm_s) for sample in samples]
    right_speeds = [abs(sample.right_speed_mm_s) for sample in samples]
    return {
        "schema": 1,
        "test": "straight_forward_3s",
        "requested_speed_mm_s": speed_mm_s,
        "requested_duration_s": DRIVE_SECONDS,
        "motion_samples": len(samples),
        "motion_sequence_gaps": sequence_gap_count(samples),
        "left_speed_peak_mm_s": max(left_speeds, default=0),
        "right_speed_peak_mm_s": max(right_speeds, default=0),
        "result": "COMPLETE",
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="整车向前直线运动3秒的有人值守测试")
    parser.add_argument(
        "--gateway", type=Path,
        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument(
        "--speed-mm-s", type=int, default=DEFAULT_SPEED_MM_S,
        help="直行速度，默认300 mm/s，允许80..600 mm/s")
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    speed_mm_s = validate_speed(args.speed_mm_s)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or Path(
        f"/home/sunrise/straight_forward_3s_{stamp}.jsonl")
    summary_path = output.with_suffix(".summary.json")
    gateway = GatewayClient("straight-forward-3s", args.gateway)
    gateway.connect()
    started_at = time.monotonic()
    completed = False
    try:
        with output.open("w", encoding="utf-8", newline="\n") as log_file:
            test = ImuBumpTest(gateway, log_file, started_at)
            print("等待state=5、无故障且连续三帧零轮速……", flush=True)
            test.wait_ready(15.0)
            print(
                f"开始向前直线运动{DRIVE_SECONDS:.1f}秒，"
                f"速度{speed_mm_s} mm/s……",
                flush=True)
            samples = test.drive_timed_forward(
                speed_mm_s, DRIVE_SECONDS)
            summary = build_summary(speed_mm_s, samples)
            summary["raw_log"] = str(output)
            summary_path.write_text(
                json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
            print(f"原始日志：{output}", flush=True)
            print(f"汇总：{summary_path}", flush=True)
            completed = True
            return 0
    finally:
        try:
            gateway.cancel()
            gateway.send_actuator(1, 0, 0, 0)
            gateway.send_actuator(2, 0, 0, 0)
        except Exception:
            pass
        gateway.close()
        if not completed:
            print(
                "测试未完成：已请求零速并关闭两路舵机。",
                file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
