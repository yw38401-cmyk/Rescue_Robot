#!/usr/bin/env python3
"""Mode115角速度前馈扫描：通过统一网关持有租约、记录遥测并安全判定。"""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import statistics
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient


EXPECTED_MODE = 115
STAGE_CONFIG = {
    1150: (600, 5_000, 15_000),
    1151: (650, 20_000, 30_000),
    1152: (700, 35_000, 45_000),
}


def parse_spd4(line: str) -> dict[str, int]:
    if not line.startswith("SPD4,"):
        raise ValueError("telemetry is not SPD4")
    values: dict[str, int] = {}
    for item in line.split(",")[1:]:
        if "=" not in item:
            continue
        key, raw_value = item.split("=", 1)
        try:
            values[key] = int(raw_value)
        except ValueError:
            continue
    return values


def summarize(rows: list[dict[str, int]]) -> list[dict[str, Any]]:
    summaries: list[dict[str, Any]] = []
    for phase, (expected_yff, start_ms, end_ms) in STAGE_CONFIG.items():
        stage_rows = [
            row for row in rows
            if row.get("phase") == phase
            and start_ms <= row.get("elapsed", -1) < end_ms
            and row.get("state") == 2
        ]
        if len(stage_rows) < 20:
            raise ValueError(f"phase={phase}稳态样本不足: {len(stage_rows)}")
        if any(row.get("yff") != expected_yff for row in stage_rows):
            raise ValueError(f"phase={phase}的yff与{expected_yff}不一致")
        yaw_rates = [row["yrctl"] / 1000.0 for row in stage_rows]
        outer_targets = [row["tr"] / 100.0 for row in stage_rows]
        inner_targets = [row["tl"] / 100.0 for row in stage_rows]
        summaries.append({
            "phase": phase,
            "feedforward": expected_yff / 1000.0,
            "samples": len(stage_rows),
            "yaw_rate_mean_dps": statistics.fmean(yaw_rates),
            "yaw_rate_stdev_dps": statistics.pstdev(yaw_rates),
            "outer_target_mean_counts": statistics.fmean(outer_targets),
            "inner_target_mean_counts": statistics.fmean(inner_targets),
        })
    return summaries


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Mode115三段角速度前馈自动扫描")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--seconds", type=float, default=55.0)
    parser.add_argument("--output", type=Path, default=None)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.seconds < 50.0 or args.seconds > 90.0:
        raise SystemExit("--seconds必须在50到90秒之间")
    output = args.output
    if output is None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output = Path(f"/home/sunrise/wheel65_mode115_yaw_ff_sweep_{stamp}.log")

    gateway = GatewayClient("yaw-ff-sweep", args.gateway)
    rows: list[dict[str, int]] = []
    completed = False
    first_spd4_checked = False
    deadline = time.monotonic() + args.seconds
    gateway.connect()
    try:
        with output.open("w", encoding="utf-8", newline="\n") as log_file:
            next_arm_command = time.monotonic()
            while time.monotonic() < deadline:
                for message in gateway.receive_available():
                    if message.get("type") != "telemetry":
                        continue
                    line = str(message.get("line", ""))
                    if not line.startswith("SPD4,"):
                        continue
                    values = parse_spd4(line)
                    log_file.write(line.rstrip() + "\n")
                    log_file.flush()
                    print(line, flush=True)

                    if not first_spd4_checked:
                        first_spd4_checked = True
                        if values.get("mode") != EXPECTED_MODE:
                            gateway.estop(reason=115, detail=values.get("mode", 0))
                            raise RuntimeError(
                                f"固件mode={values.get('mode')}，期望115，已急停")
                        pwm = [values.get(f"p{i}") for i in range(1, 5)]
                        if values.get("state") not in (0, 1) or pwm != [0, 0, 0, 0]:
                            gateway.estop(reason=115, detail=1)
                            raise RuntimeError(
                                f"首次遥测不是安全待机：state={values.get('state')},"
                                f"PWM={pwm}，已急停")
                    rows.append(values)
                    state = values.get("state")
                    if state is not None and state >= 4:
                        raise RuntimeError(f"Mode115故障停车，state={state}")
                    if state == 2:
                        phase = values.get("phase")
                        if phase not in STAGE_CONFIG:
                            gateway.estop(reason=115, detail=phase or 0)
                            raise RuntimeError(
                                f"运行阶段phase={phase}非法，已急停")
                    if state == 3:
                        pwm = [values.get(f"p{i}") for i in range(1, 5)]
                        if pwm != [0, 0, 0, 0]:
                            gateway.estop(reason=115, detail=3)
                            raise RuntimeError(f"完成态PWM未归零: {pwm}")
                        completed = True
                        break
                if completed:
                    break
                now = time.monotonic()
                if first_spd4_checked and now >= next_arm_command:
                    # 80 mm/s只是Mode115专用启动授权；STM32本地扫描忽略其轮速值。
                    gateway.send_command(80, 0, True)
                    next_arm_command = now + 0.05
                time.sleep(0.01)

        if not first_spd4_checked:
            raise RuntimeError("未收到SPD4遥测")
        if not completed:
            gateway.estop(reason=115, detail=45)
            raise RuntimeError("55秒内未正常完成，已急停")

        summaries = summarize(rows)
        print("\nMode115稳态汇总（各档舍弃前5秒）：", flush=True)
        for item in summaries:
            print(
                f"FF={item['feedforward']:.2f}: "
                f"yaw={item['yaw_rate_mean_dps']:.3f}±"
                f"{item['yaw_rate_stdev_dps']:.3f}°/s, "
                f"inner={item['inner_target_mean_counts']:.2f}, "
                f"outer={item['outer_target_mean_counts']:.2f}",
                flush=True)
        best = min(summaries,
                   key=lambda item: abs(item["yaw_rate_mean_dps"] - 60.0))
        print(
            f"离60°/s最近：FF={best['feedforward']:.2f}；日志={output}",
            flush=True)
        return 0
    except BaseException:
        if not completed:
            try:
                gateway.estop(reason=115, detail=99)
            except Exception:
                pass
        raise
    finally:
        gateway.close()


if __name__ == "__main__":
    raise SystemExit(main())
