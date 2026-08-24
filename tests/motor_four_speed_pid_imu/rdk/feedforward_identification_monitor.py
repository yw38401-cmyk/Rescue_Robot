#!/usr/bin/env python3
"""记录mode=40辨识遥测，并拟合四轮正反向kS/kV。

拟合 PWM = kS + kV * speed。speed单位保持为编码器count/20 ms，
便于直接用于当前STM32轮速控制。当前阶段不辨识电流或电压补偿；
kA需要后续动态测试，不能由本次稳态阶梯猜测。
"""

import argparse
import json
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


def linear_fit(points: list[tuple[float, float]]) -> tuple[float, float, float]:
    x_mean = statistics.mean(point[0] for point in points)
    y_mean = statistics.mean(point[1] for point in points)
    xx = sum((x - x_mean) ** 2 for x, _ in points)
    if xx <= 1.0e-9:
        raise ValueError("有效速度点不足，无法拟合")
    xy = sum((x - x_mean) * (y - y_mean) for x, y in points)
    kv = xy / xx
    ks = y_mean - kv * x_mean
    total = sum((y - y_mean) ** 2 for _, y in points)
    residual = sum((y - (ks + kv * x)) ** 2 for x, y in points)
    r_squared = 1.0 - residual / total if total > 1.0e-9 else 1.0
    return ks, kv, r_squared


def stable_groups(rows: list[dict[str, int]]) -> dict[tuple[int, int], list[dict[str, int]]]:
    groups: dict[tuple[int, int], list[dict[str, int]]] = {}
    for row in rows:
        phase = row.get("phase")
        pwm = row.get("p1")
        if row.get("state") != 2 or phase not in (40, 42) or pwm is None:
            continue
        groups.setdefault((phase, pwm), []).append(row)

    stable: dict[tuple[int, int], list[dict[str, int]]] = {}
    for key, samples in groups.items():
        first_tick = samples[0].get("tick", 0)
        kept = [sample for sample in samples
                if sample.get("tick", 0) - first_tick >= 500]
        if kept:
            stable[key] = kept
    return stable


def fit_wheels(rows: list[dict[str, int]], pwm_period: int) -> dict[str, object]:
    groups = stable_groups(rows)
    result: dict[str, object] = {
        "pwm_period_counts": pwm_period,
        "speed_unit": "encoder_count_per_20ms",
        "ka_status": "not_identified_by_steady_state_sweep",
        "wheels": {},
    }
    wheels: dict[str, object] = {}
    for wheel in range(1, 5):
        direction_results: dict[str, object] = {}
        for phase, direction in ((40, "forward"), (42, "reverse")):
            pwm_points: list[tuple[float, float]] = []
            raw_points: list[dict[str, float]] = []
            for (group_phase, pwm), samples in sorted(groups.items()):
                if group_phase != phase or pwm >= 240:
                    continue
                speeds = [abs(sample.get(f"s{wheel}", 0)) / 100.0
                          for sample in samples]
                speed = statistics.mean(speeds)
                if speed < 1.0:
                    continue
                pwm_points.append((speed, float(pwm)))
                point: dict[str, float] = {
                    "pwm": float(pwm),
                    "speed": speed,
                }
                raw_points.append(point)
            if len(pwm_points) < 3:
                direction_results[direction] = {
                    "valid": False,
                    "reason": "fewer_than_three_moving_pwm_steps",
                    "points": raw_points,
                }
                continue
            ks_pwm, kv_pwm, pwm_r_squared = linear_fit(pwm_points)
            direction_results[direction] = {
                "valid": True,
                "ks_pwm": ks_pwm,
                "kv_pwm_per_count_per_20ms": kv_pwm,
                "pwm_r_squared": pwm_r_squared,
                "points": raw_points,
            }
        wheels[f"M{wheel}"] = direction_results
    result["wheels"] = wheels
    return result


def main() -> None:
    import serial

    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=35.0)
    parser.add_argument("--output", default="feedforward_identification.log")
    parser.add_argument("--result", default="feedforward_coefficients.json")
    parser.add_argument("--pwm-period", type=int, default=1049)
    parser.add_argument("--display-every", type=int, default=10)
    args = parser.parse_args()
    if args.display_every < 1 or args.pwm_period < 1:
        raise SystemExit("display-every和pwm-period必须大于0")

    rows: list[dict[str, int]] = []
    telemetry_count = 0
    last_state: int | None = None
    last_phase: int | None = None
    last_pwm: int | None = None
    deadline = time.monotonic() + args.seconds
    output = pathlib.Path(args.output)
    with serial.Serial(args.port, args.baud, timeout=0.2) as uart, output.open(
            "w", encoding="utf-8") as log:
        while time.monotonic() < deadline:
            raw = uart.readline()
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace").strip()
            log.write(text + "\n")
            parsed = parse_line(text)
            if not parsed:
                print(text, flush=True)
                continue
            rows.append(parsed)
            telemetry_count += 1
            state = parsed.get("state")
            phase = parsed.get("phase")
            pwm = parsed.get("p1")
            changed = state != last_state or phase != last_phase or pwm != last_pwm
            if changed or telemetry_count % args.display_every == 0:
                print(text, flush=True)
            last_state, last_phase, last_pwm = state, phase, pwm
            if state in (3, 4, 5, 6, 7, 8, 9, 10, 11):
                break

    if not rows:
        raise SystemExit("没有收到SPD4遥测")
    final = rows[-1]
    if final.get("mode") != 40:
        raise SystemExit("固件mode不是40，禁止拟合")
    if final.get("state") != 3:
        raise SystemExit(f"测试未正常完成，state={final.get('state')}，只保留日志")
    if final.get("i2c", 0) != 0 or final.get("uerr", 0) != 0:
        raise SystemExit("IMU/I2C/UART存在错误，禁止拟合")

    result = fit_wheels(rows, args.pwm_period)
    result_path = pathlib.Path(args.result)
    result_path.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(f"正常完成，原始日志：{output}")
    print(f"拟合结果：{result_path}")
    for wheel, directions in result["wheels"].items():
        for direction, values in directions.items():
            if values.get("valid"):
                print(
                    f"{wheel} {direction}: "
                    f"kS={values['ks_pwm']:.3f} PWM, "
                    f"kV={values['kv_pwm_per_count_per_20ms']:.5f} "
                    f"PWM/(count/20ms), R2={values['pwm_r_squared']:.4f}"
                )
            else:
                print(f"{wheel} {direction}: INVALID {values['reason']}")


if __name__ == "__main__":
    main()
