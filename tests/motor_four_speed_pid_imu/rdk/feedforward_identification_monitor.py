#!/usr/bin/env python3
"""记录或读取自动辨识遥测，并拟合四轮正反向kS/kV。

拟合 PWM = kS + kV * speed。speed单位保持为编码器count/20 ms，
便于直接用于当前STM32轮速控制。当前阶段不辨识电流或电压补偿；
kA需要后续动态测试，不能由本次稳态阶梯猜测。
"""

import argparse
import json
import pathlib
import statistics
import sys
import time

def parse_line(text: str) -> dict[str, int]:
    # robot_gateway日志会在SPD4前增加时间戳/方向前缀，离线分析时只截取遥测帧。
    frame_start = text.find("SPD4,")
    if frame_start < 0:
        return {}
    text = text[frame_start:]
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


def stable_groups(
        rows: list[dict[str, int]],
        stable_after_ms: int = 500,
) -> dict[tuple[int, int], list[dict[str, int]]]:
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
                if sample.get("tick", 0) - first_tick >= stable_after_ms]
        if kept:
            stable[key] = kept
    return stable


def fit_wheels(
        rows: list[dict[str, int]],
        pwm_period: int,
        stable_after_ms: int = 500,
) -> dict[str, object]:
    groups = stable_groups(rows, stable_after_ms)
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
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-log", help="离线读取robot_gateway保存的日志")
    parser.add_argument("--gateway-socket",
                        help="通过统一网关远程启动并采集，例如/run/rescue-robot/control.sock")
    parser.add_argument("--gateway-module-dir",
                        default="/home/sunrise/rdk_control")
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=35.0)
    parser.add_argument("--output", default="feedforward_identification.log")
    parser.add_argument("--result", default="feedforward_coefficients.json")
    parser.add_argument("--pwm-period", type=int, default=1049)
    parser.add_argument("--display-every", type=int, default=10)
    parser.add_argument("--expected-mode", type=int, default=40)
    parser.add_argument("--stable-after-ms", type=int, default=500)
    parser.add_argument("--capture-only", action="store_true",
                        help="只验证完成状态并保存日志，不执行kS/kV拟合")
    args = parser.parse_args()
    if (args.display_every < 1 or args.pwm_period < 1 or
            args.stable_after_ms < 0):
        raise SystemExit("display-every、pwm-period必须大于0，stable-after-ms不得小于0")

    rows: list[dict[str, int]] = []
    telemetry_count = 0
    last_state: int | None = None
    last_phase: int | None = None
    last_pwm: int | None = None
    wrong_live_mode: int | None = None
    output = pathlib.Path(args.output)
    if args.input_log and args.gateway_socket:
        raise SystemExit("input-log和gateway-socket不能同时使用")

    if args.input_log:
        input_path = pathlib.Path(args.input_log)
        for text in input_path.read_text(encoding="utf-8", errors="replace").splitlines():
            parsed = parse_line(text)
            if parsed:
                rows.append(parsed)
    elif args.gateway_socket:
        sys.path.insert(0, args.gateway_module_dir)
        from gateway_client import GatewayClient

        gateway = GatewayClient(
            "chassis-identification", pathlib.Path(args.gateway_socket))
        deadline = time.monotonic() + args.seconds
        interrupted = False
        output.parent.mkdir(parents=True, exist_ok=True)
        gateway.connect()
        print("网关租约已建立；远程辨识将在READY稳定400 ms后自动启动。", flush=True)
        try:
            with output.open("w", encoding="utf-8") as log:
                while time.monotonic() < deadline:
                    for message in gateway.receive_available():
                        if message.get("type") != "telemetry":
                            print(json.dumps(message, ensure_ascii=False), flush=True)
                            continue
                        text = str(message.get("line", "")).strip()
                        log.write(text + "\n")
                        log.flush()
                        parsed = parse_line(text)
                        if not parsed:
                            continue
                        rows.append(parsed)
                        telemetry_count += 1
                        live_mode = parsed.get("mode")
                        if live_mode != args.expected_mode:
                            wrong_live_mode = live_mode
                            print(
                                f"实时mode={live_mode}，期望{args.expected_mode}；"
                                "立即发送急停，禁止错误固件起步。",
                                flush=True)
                            gateway.estop(reason=78, detail=2)
                            time.sleep(0.15)
                            break
                        state = parsed.get("state")
                        phase = parsed.get("phase")
                        pwm = parsed.get("p1")
                        changed = (state != last_state or phase != last_phase or
                                   pwm != last_pwm)
                        if changed or telemetry_count % args.display_every == 0:
                            print(text, flush=True)
                        last_state, last_phase, last_pwm = state, phase, pwm
                        if state in (3, 4, 5, 6, 7, 8, 9, 10, 11):
                            break
                    if rows and rows[-1].get("state") in (
                            3, 4, 5, 6, 7, 8, 9, 10, 11):
                        break
                    if wrong_live_mode is not None:
                        break
                    time.sleep(0.01)
        except KeyboardInterrupt:
            interrupted = True
            print("收到Ctrl+C，正在通过统一网关发送急停。", flush=True)
            gateway.estop(reason=78, detail=1)
            time.sleep(0.15)
        finally:
            if not interrupted:
                gateway.cancel()
            gateway.close()
        if interrupted:
            raise SystemExit("远程急停已发送；只保留日志，禁止拟合")
        if wrong_live_mode is not None:
            raise SystemExit(
                f"固件mode不是{args.expected_mode}，已急停："
                f"mode={wrong_live_mode}")
    else:
        import serial

        deadline = time.monotonic() + args.seconds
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
    if final.get("mode") != args.expected_mode:
        raise SystemExit(
            f"固件mode不是{args.expected_mode}，禁止拟合：mode={final.get('mode')}"
        )
    if final.get("state") != 3:
        raise SystemExit(f"测试未正常完成，state={final.get('state')}，只保留日志")
    if final.get("i2c", 0) != 0 or final.get("uerr", 0) != 0:
        raise SystemExit("IMU/I2C/UART存在错误，禁止拟合")

    if args.capture_only:
        print(f"正常完成，只记录日志：{output}")
        return

    result = fit_wheels(rows, args.pwm_period, args.stable_after_ms)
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
