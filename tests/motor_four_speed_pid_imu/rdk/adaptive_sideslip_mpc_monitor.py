#!/usr/bin/env python3
"""在RDK上影子运行侧滑预测控制器；本脚本绝不向STM32发送命令。"""

from __future__ import annotations

import argparse
import pathlib
import time
from typing import Iterable

from adaptive_sideslip_mpc import AdaptiveSideslipMpc, AdaptiveMpcOutput
from speed_pid_monitor import parse_line


def format_mpc(row: dict[str, int], output: AdaptiveMpcOutput) -> str:
    reason = output.frozen_reason or "none"
    return (
        "RDKMPC,"
        f"elapsed={row.get('elapsed', 0)},"
        f"state={row.get('state', -1)},"
        f"mode={row.get('mode', -1)},"
        f"phase={row.get('phase', -1)},"
        f"stm_atgt={row.get('atgt', 0)},"
        f"stm_asug={row.get('asug', 0)},"
        f"href={output.heading_reference_mdeg},"
        f"yest={round(output.lateral_position_mm)},"
        f"vlatf={round(output.filtered_lateral_velocity_mm_s)},"
        f"vfwd={round(output.forward_velocity_mm_s)},"
        f"conf={round(output.confidence * 1000)},"
        f"ygain={round(output.yaw_response_gain_per_s * 1000)},"
        f"active={int(output.active)},"
        f"sat={int(output.lateral_velocity_saturated)},"
        f"freeze={reason}"
    )


def replay_lines(path: pathlib.Path) -> Iterable[str]:
    with path.open("r", encoding="utf-8", errors="replace") as source:
        yield from source


def run_rows(lines: Iterable[str], output_path: pathlib.Path | None, display_every: int) -> None:
    controller = AdaptiveSideslipMpc()
    telemetry_count = 0
    active_count = 0
    last_mpc: AdaptiveMpcOutput | None = None
    last_state: int | None = None
    log_handle = output_path.open("w", encoding="utf-8") if output_path else None
    try:
        for text in lines:
            text = text.strip()
            parsed = parse_line(text)
            if not parsed:
                continue
            telemetry_count += 1
            mpc = controller.update(parsed)
            last_mpc = mpc
            active_count += int(mpc.active)
            mpc_text = format_mpc(parsed, mpc)
            if log_handle:
                log_handle.write(text + "\n")
                log_handle.write(mpc_text + "\n")
            state = parsed.get("state")
            if telemetry_count % display_every == 0 or state != last_state:
                print(mpc_text, flush=True)
            last_state = state
    finally:
        if log_handle:
            log_handle.close()

    if last_mpc is None:
        raise SystemExit("没有读取到SPD4遥测")
    print(
        "RDKMPC_SUMMARY "
        f"rows={telemetry_count} active_rows={active_count} "
        f"final_href_mdeg={last_mpc.heading_reference_mdeg} "
        f"final_yest_mm={last_mpc.lateral_position_mm:.1f} "
        f"yaw_gain={last_mpc.yaw_response_gain_per_s:.2f}"
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--output")
    parser.add_argument("--replay", help="离线回放已有SPD4日志，不打开串口")
    parser.add_argument("--display-every", type=int, default=10)
    args = parser.parse_args()
    if args.display_every < 1:
        raise SystemExit("--display-every必须大于等于1")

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
