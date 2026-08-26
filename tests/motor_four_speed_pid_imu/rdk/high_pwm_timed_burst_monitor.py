#!/usr/bin/env python3
"""通过统一网关发送一次有界高速PWM脉冲并保存SPD4遥测。"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time


def parse_line(text: str) -> dict[str, int]:
    start = text.find("SPD4,")
    if start < 0:
        return {}
    result: dict[str, int] = {}
    for part in text[start:].strip().split(",")[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        try:
            result[key] = int(value, 0)
        except ValueError:
            continue
    return result


def validate_capture(rows: list[dict[str, int]], expected_mode: int,
                     expected_pwm: int) -> dict[str, int]:
    if not rows:
        raise ValueError("没有SPD4遥测")
    matching = [row for row in rows if row.get("mode") == expected_mode]
    if not matching:
        raise ValueError(f"没有mode={expected_mode}遥测")
    peak_pwm = max(max(row.get(f"p{wheel}", 0) for wheel in range(1, 5))
                   for row in matching)
    if peak_pwm != expected_pwm:
        raise ValueError(f"峰值PWM错误：期望{expected_pwm}，实际{peak_pwm}")
    final = matching[-1]
    if any(final.get(f"p{wheel}", -1) != 0 for wheel in range(1, 5)):
        raise ValueError("采集结束时PWM未全零")
    diagnostic_keys = ("lfault", "i2c", "gap", "drop", "uerr",
                       "rxbad", "inv1", "inv3")
    if any(row.get(key, 0) != 0 for row in matching
           for key in diagnostic_keys):
        raise ValueError("采集期间存在安全、IMU、UART或编码器诊断异常")
    return {
        "peak_pwm": peak_pwm,
        "final_state": final.get("state", -1),
        "d1": final.get("d1", 0), "d2": final.get("d2", 0),
        "d3": final.get("d3", 0), "d4": final.get("d4", 0),
        "arel": final.get("arel", 0),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gateway-socket", required=True)
    parser.add_argument("--gateway-module-dir", default="/home/sunrise/rdk_control")
    parser.add_argument("--expected-mode", type=int, required=True)
    parser.add_argument("--expected-pwm", type=int, choices=(800, 1049), required=True)
    parser.add_argument("--duration-ms", type=int, required=True)
    parser.add_argument("--coast-ms", type=int, default=1200)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if not 200 <= args.duration_ms <= 1200:
        raise SystemExit("首次测试duration-ms必须在200～1200 ms")
    if not 500 <= args.coast_ms <= 3000:
        raise SystemExit("coast-ms必须在500～3000 ms")

    sys.path.insert(0, args.gateway_module_dir)
    from gateway_client import GatewayClient

    gateway = GatewayClient("chassis-identification",
                            pathlib.Path(args.gateway_socket))
    output = pathlib.Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    rows: list[dict[str, int]] = []
    ready_zero_count = 0
    interrupted = False

    def receive(log) -> None:
        nonlocal ready_zero_count
        for message in gateway.receive_available():
            if message.get("type") != "telemetry":
                print(json.dumps(message, ensure_ascii=False), flush=True)
                continue
            text = str(message.get("line", "")).strip()
            log.write(text + "\n")
            log.flush()
            row = parse_line(text)
            if not row:
                continue
            rows.append(row)
            if (row.get("mode") == args.expected_mode and
                    row.get("state") == 2 and row.get("link") == 1 and
                    all(row.get(f"p{wheel}", -1) == 0 for wheel in range(1, 5))):
                ready_zero_count += 1
            else:
                ready_zero_count = 0

    gateway.connect()
    try:
        with output.open("w", encoding="utf-8") as log:
            deadline = time.monotonic() + 8.0
            while ready_zero_count < 4 and time.monotonic() < deadline:
                receive(log)
                time.sleep(0.01)
            if ready_zero_count < 4:
                raise RuntimeError("未观察到连续4帧mode/state/link正常且PWM0的待机遥测")

            print(f"开始PWM{args.expected_pwm}脉冲 {args.duration_ms} ms", flush=True)
            burst_deadline = time.monotonic() + args.duration_ms / 1000.0
            while time.monotonic() < burst_deadline:
                gateway.send_command(700, 0, True)
                receive(log)
                time.sleep(0.04)

            zero_deadline = time.monotonic() + args.coast_ms / 1000.0
            while time.monotonic() < zero_deadline:
                gateway.send_command(0, 0, False)
                receive(log)
                time.sleep(0.04)
            gateway.send_command(0, 0, False)
            time.sleep(0.12)
            receive(log)
    except KeyboardInterrupt:
        interrupted = True
        gateway.estop(reason=88, detail=args.expected_pwm)
        time.sleep(0.15)
    finally:
        if not interrupted:
            gateway.cancel()
        gateway.close()
    if interrupted:
        raise SystemExit("已发送远程急停，只保留日志")

    summary = validate_capture(rows, args.expected_mode, args.expected_pwm)
    print("HIGH_PWM_SUMMARY " + " ".join(
        f"{key}={value}" for key, value in summary.items()), flush=True)
    print(f"日志已保存：{output}", flush=True)


if __name__ == "__main__":
    main()
