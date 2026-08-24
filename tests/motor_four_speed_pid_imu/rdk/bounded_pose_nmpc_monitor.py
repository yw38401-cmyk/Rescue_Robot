#!/usr/bin/env python3
"""实时或离线运行有界位姿NMPC影子；本脚本绝不写UART。"""

from __future__ import annotations

import argparse
import pathlib
import time
from typing import Iterable

from bounded_pose_nmpc_shadow import BoundedNmpcOutput, BoundedPoseNmpcShadow
from speed_pid_monitor import parse_line


def format_output(row: dict[str, int], output: BoundedNmpcOutput) -> str:
    reason = output.frozen_reason or "none"
    return (
        "RDKNMPC,"
        f"tick={row.get('tick', 0)},"
        f"elapsed={row.get('elapsed', 0)},"
        f"state={row.get('state', -1)},"
        f"mode={row.get('mode', -1)},"
        f"stm_atgt={row.get('atgt', 0)},"
        f"segment={output.segment_id},"
        f"x={round(output.local_x_mm)},"
        f"y={round(output.local_y_mm)},"
        f"yaw={round(output.local_yaw_deg * 1000)},"
        f"dist={round(output.total_distance_mm)},"
        f"vfwd={round(output.forward_velocity_mm_s)},"
        f"vcmd={round(output.recommended_velocity_mm_s)},"
        f"wcmd={round(output.recommended_yaw_rate_deg_s * 1000)},"
        f"conf={round(output.confidence * 1000)},"
        f"yobs={int(output.lateral_observation_fresh)},"
        f"gate={int(output.observation_gate_ready)},"
        f"allow={int(output.control_allowed)},"
        f"active={int(output.shadow_active)},"
        f"stop={int(output.safe_stop_required)},"
        f"resets={output.segment_reset_count},"
        f"mdir={output.turn_model_direction},"
        f"mcal={int(output.turn_model_calibrated)},"
        f"bmin={round(output.beff_minimum_mm)},"
        f"bmax={round(output.beff_maximum_mm)},"
        f"dsmin={round(output.distance_scale_minimum * 1000)},"
        f"dsmax={round(output.distance_scale_maximum * 1000)},"
        f"freeze={reason}"
    )


def replay_lines(path: pathlib.Path) -> Iterable[str]:
    with path.open("r", encoding="utf-8", errors="replace") as source:
        yield from source


def run_rows(
    lines: Iterable[str], output_path: pathlib.Path | None, display_every: int
) -> None:
    controller = BoundedPoseNmpcShadow()
    telemetry_count = 0
    allowed_count = 0
    stop_count = 0
    last_output: BoundedNmpcOutput | None = None
    last_state: int | None = None
    log_handle = output_path.open("w", encoding="utf-8") if output_path else None
    try:
        for text in lines:
            text = text.strip()
            row = parse_line(text)
            if not row:
                continue
            lateral_observation = row.get("yobs")
            observation_tick = row.get("yobs_tick")
            result = controller.update(
                row,
                None if lateral_observation is None else float(lateral_observation),
                observation_tick,
            )
            telemetry_count += 1
            allowed_count += int(result.control_allowed)
            stop_count += int(result.safe_stop_required)
            last_output = result
            result_text = format_output(row, result)
            if log_handle:
                log_handle.write(text + "\n")
                log_handle.write(result_text + "\n")
            state = row.get("state")
            if telemetry_count % display_every == 0 or state != last_state:
                print(result_text, flush=True)
            last_state = state
    finally:
        if log_handle:
            log_handle.close()

    if last_output is None:
        raise SystemExit("没有读取到SPD4遥测")
    print(
        "RDKNMPC_SUMMARY "
        f"rows={telemetry_count} allowed_rows={allowed_count} "
        f"stop_rows={stop_count} resets={last_output.segment_reset_count} "
        f"distance_mm={last_output.total_distance_mm:.1f} "
        f"final_x_mm={last_output.local_x_mm:.1f} "
        f"final_y_mm={last_output.local_y_mm:.1f}"
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=180.0)
    parser.add_argument("--output")
    parser.add_argument("--replay", help="离线回放SPD4日志，不打开串口")
    parser.add_argument("--display-every", type=int, default=10)
    args = parser.parse_args()
    if args.display_every < 1:
        raise SystemExit("--display-every必须大于等于1")
    if args.seconds <= 0.0:
        raise SystemExit("--seconds必须大于0")

    output_path = pathlib.Path(args.output) if args.output else None
    if args.replay:
        run_rows(replay_lines(pathlib.Path(args.replay)), output_path, args.display_every)
        return
    if output_path is None:
        raise SystemExit("实时串口模式必须提供--output")

    import serial

    deadline = time.monotonic() + args.seconds
    with serial.Serial(args.port, args.baud, timeout=0.2) as uart:
        def uart_lines() -> Iterable[str]:
            while time.monotonic() < deadline:
                raw = uart.readline()
                if raw:
                    yield raw.decode("ascii", errors="replace")

        run_rows(uart_lines(), output_path, args.display_every)


if __name__ == "__main__":
    main()
