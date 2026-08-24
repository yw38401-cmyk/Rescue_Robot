#!/usr/bin/env python3
"""记录SPD4遥测并给出四轮速度与PWM的首轮摘要。"""

import argparse
import pathlib
import statistics
import time

def parse_line(text: str) -> dict[str, int]:
    parts = text.strip().split(",")
    if not parts or parts[0] != "SPD4":
        return {}
    result: dict[str, int] = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            result[key] = int(value, 0)
        except ValueError:
            continue
    return result


def main() -> None:
    import serial

    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--output", default="speed_pid_imu.log")
    parser.add_argument(
        "--display-every",
        type=int,
        default=1,
        help="终端每N条遥测显示一次；日志仍完整保存，状态或阶段变化立即显示",
    )
    args = parser.parse_args()
    if args.display_every < 1:
        raise SystemExit("--display-every必须大于等于1")

    rows: list[dict[str, int]] = []
    telemetry_count = 0
    last_state: int | None = None
    last_phase: int | None = None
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
            parsed = parse_line(text)
            if parsed:
                rows.append(parsed)
                telemetry_count += 1
                state = parsed.get("state")
                phase = parsed.get("phase")
                state_changed = state != last_state
                phase_changed = phase != last_phase
                periodic_display = telemetry_count % args.display_every == 0
                if state_changed or phase_changed or periodic_display:
                    print(text, flush=True)
                last_state = state
                last_phase = phase
            else:
                print(text, flush=True)

    running = [row for row in rows if row.get("state") == 2]
    if not running:
        raise SystemExit("没有记录到state=2运行数据")
    print("SUMMARY")
    for wheel in range(1, 5):
        speeds = [row[f"s{wheel}"] / 100.0 for row in running]
        pwms = [row[f"p{wheel}"] for row in running]
        print(
            f"M{wheel}: speed_mean={statistics.mean(speeds):.2f} "
            f"speed_sd={statistics.pstdev(speeds):.2f} "
            f"pwm_mean={statistics.mean(pwms):.1f}"
        )
    print(
        f"final_state={rows[-1].get('state')} "
        f"i2c={rows[-1].get('i2c')} gap={rows[-1].get('gap')}"
    )
    final = rows[-1]
    if final.get("dtgt", 0) > 0:
        print(
            f"distance_target={final.get('dtgt')} "
            f"distance_progress={final.get('dprog')} "
            f"distance_remaining={final.get('drem')} "
            f"count_overshoot={final.get('dprog', 0) - final.get('dtgt', 0)}"
        )
        if final.get("state") != 3:
            raise SystemExit(
                "定距离测试未以state=3完成；禁止把本次数据用于距离标定"
            )
    sideslip_rows = [row for row in running if "asug" in row]
    if sideslip_rows:
        suggested = [row["asug"] for row in sideslip_rows]
        actual = [row["atgt"] for row in sideslip_rows]
        lateral_velocity = [row["vlat"] for row in sideslip_rows]
        sideslip_angle = [row["beta"] for row in sideslip_rows]
        residual = [row["rx"] for row in sideslip_rows]
        print(
            "SIDESLIP "
            f"control_enabled={sideslip_rows[-1].get('aen')} "
            f"bias_mg={sideslip_rows[-1].get('bx')} "
            f"residual_mg_range={min(residual)}..{max(residual)} "
            f"vlat_mm_s_range={min(lateral_velocity)}..{max(lateral_velocity)} "
            f"beta_mdeg_range={min(sideslip_angle)}..{max(sideslip_angle)} "
            f"suggested_mdeg_range={min(suggested)}..{max(suggested)} "
            f"actual_target_mdeg_range={min(actual)}..{max(actual)} "
            f"direction={sideslip_rows[-1].get('adir')} "
            f"confirmation_ms={sideslip_rows[-1].get('aconf')}"
        )


if __name__ == "__main__":
    main()
