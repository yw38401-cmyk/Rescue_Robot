#!/usr/bin/env python3
"""65 mm轮逐轮手转编码器标定；只读遥测，绝不请求底盘运动。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import sys
import threading
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient


WHEEL_FIELDS = {
    "M1": "d1",
    "M2": "d2",
    "M3": "d3",
    "M4": "d4",
}

# 已确认的整车前进原始编码器符号：M1/M2/M3/M4 = -/+/-/+。
FORWARD_SIGNS = {
    "M1": -1,
    "M2": 1,
    "M3": -1,
    "M4": 1,
}


def parse_spd4(line: str) -> dict[str, int]:
    if not line.startswith("SPD4,"):
        raise ValueError("telemetry is not an SPD4 line")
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


def validate_safe_snapshot(values: dict[str, int]) -> None:
    required = (
        "state", "link", "lfault", "vreq", "wreq",
        "p1", "p2", "p3", "p4", "d1", "d2", "d3", "d4",
    )
    missing = [key for key in required if key not in values]
    if missing:
        raise ValueError("SPD4缺少字段: " + ",".join(missing))
    if values["state"] not in (0, 1, 2, 3):
        raise ValueError(f"STM32状态不允许标定: state={values['state']}")
    if values["link"] != 1 or values["lfault"] != 0:
        raise ValueError(
            f"链路或故障状态异常: link={values['link']},"
            f"lfault={values['lfault']}")
    if values["vreq"] != 0 or values["wreq"] != 0:
        raise ValueError(
            f"存在非零运动请求: vreq={values['vreq']},"
            f"wreq={values['wreq']}")
    pwm_values = [values[f"p{index}"] for index in range(1, 5)]
    if any(pwm != 0 for pwm in pwm_values):
        raise ValueError(f"四路PWM必须为0，当前为{pwm_values}")


def calculate_result(wheel: str, direction: str, turns: int,
                     start_count: int, end_count: int) -> dict[str, Any]:
    if wheel not in WHEEL_FIELDS:
        raise ValueError("unknown wheel")
    if direction not in ("forward", "reverse"):
        raise ValueError("unknown direction")
    if turns <= 0:
        raise ValueError("turns must be positive")
    delta = end_count - start_count
    expected_sign = FORWARD_SIGNS[wheel]
    if direction == "reverse":
        expected_sign = -expected_sign
    measured_sign = 0
    if delta > 0:
        measured_sign = 1
    elif delta < 0:
        measured_sign = -1
    counts_per_revolution = abs(delta) / float(turns)
    sign_ok = measured_sign == expected_sign
    reference_error_percent = (
        (counts_per_revolution - 1061.268) / 1061.268 * 100.0)
    return {
        "delta_counts": delta,
        "expected_sign": expected_sign,
        "measured_sign": measured_sign,
        "sign_ok": sign_ok,
        "counts_per_revolution": counts_per_revolution,
        "reference_error_percent": reference_error_percent,
    }


@dataclass
class TelemetrySnapshot:
    received_at: float
    line: str
    values: dict[str, int]


class TelemetryReader:
    def __init__(self, gateway: GatewayClient) -> None:
        self.gateway = gateway
        self.latest: TelemetrySnapshot | None = None
        self.error: Exception | None = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=1.0)

    def _run(self) -> None:
        try:
            while not self.stop_event.is_set():
                for message in self.gateway.receive_available():
                    message_type = message.get("type")
                    if message_type == "telemetry":
                        line = str(message.get("line", ""))
                        if line.startswith("SPD4,"):
                            snapshot = TelemetrySnapshot(
                                received_at=time.monotonic(),
                                line=line,
                                values=parse_spd4(line))
                            with self.lock:
                                self.latest = snapshot
                    elif message_type in ("fault", "error"):
                        raise RuntimeError(str(message.get(
                            "message", "gateway reported a fault")))
                time.sleep(0.01)
        except Exception as error:  # 读线程把错误交给主线程统一安全退出。
            self.error = error

    def capture(self) -> TelemetrySnapshot:
        if self.error is not None:
            raise RuntimeError(f"遥测读取失败: {self.error}")
        with self.lock:
            snapshot = self.latest
        if snapshot is None:
            raise RuntimeError("尚未收到SPD4遥测")
        age = time.monotonic() - snapshot.received_at
        if age > 0.50:
            raise RuntimeError(f"SPD4遥测过期: {age:.3f} s")
        validate_safe_snapshot(snapshot.values)
        return snapshot


def wait_for_safe_telemetry(reader: TelemetryReader,
                            timeout_s: float = 5.0) -> TelemetrySnapshot:
    deadline = time.monotonic() + timeout_s
    last_error = "尚未收到SPD4遥测"
    while time.monotonic() < deadline:
        try:
            return reader.capture()
        except (RuntimeError, ValueError) as error:
            last_error = str(error)
            time.sleep(0.05)
    raise RuntimeError(f"5秒内未获得安全零速遥测: {last_error}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="手转65 mm轮并记录逐轮每圈编码器计数")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--turns", type=int, default=10)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--output-dir", type=Path,
                        default=Path("/home/sunrise/wheel65_calibration"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 1 <= args.turns <= 100:
        raise SystemExit("--turns must be within 1..100")
    if not 1 <= args.repeats <= 10:
        raise SystemExit("--repeats must be within 1..10")

    gateway = GatewayClient("wheel-calibration", args.gateway)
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
        print("保持四轮牢固架空；本脚本不会发送非零速度。", flush=True)

        for wheel in ("M1", "M2", "M3", "M4"):
            field = WHEEL_FIELDS[wheel]
            for direction in ("forward", "reverse"):
                direction_text = "整车前进方向" if direction == "forward" else "整车倒车方向"
                for repeat in range(1, args.repeats + 1):
                    input(
                        f"\n{wheel} 第{repeat}次{direction_text}："
                        "将轮胎标记对齐并完全静止后按Enter采样起点。")
                    start = reader.capture()
                    start_count = start.values[field]
                    input(
                        f"手动沿{direction_text}准确转{args.turns}整圈，"
                        "重新对齐标记并完全静止后按Enter采样终点。")
                    end = reader.capture()
                    end_count = end.values[field]
                    result = calculate_result(
                        wheel, direction, args.turns,
                        start_count, end_count)
                    row = {
                        "wheel": wheel,
                        "direction": direction,
                        "repeat": repeat,
                        "turns": args.turns,
                        "start_count": start_count,
                        "end_count": end_count,
                        **result,
                        "state": end.values["state"],
                        "link": end.values["link"],
                        "lfault": end.values["lfault"],
                        "p1": end.values["p1"],
                        "p2": end.values["p2"],
                        "p3": end.values["p3"],
                        "p4": end.values["p4"],
                    }
                    rows.append(row)
                    sign_text = "OK" if result["sign_ok"] else "SIGN_ERROR"
                    print(
                        f"{wheel} {direction} delta={result['delta_counts']} "
                        f"counts/rev={result['counts_per_revolution']:.3f} "
                        f"reference_error={result['reference_error_percent']:+.2f}% "
                        f"{sign_text}",
                        flush=True)

        args.output_dir.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_path = args.output_dir / f"wheel65_encoder_{timestamp}.csv"
        with output_path.open("w", newline="", encoding="utf-8-sig") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"\n记录已保存：{output_path}", flush=True)
        if any(not bool(row["sign_ok"]) for row in rows):
            print("存在SIGN_ERROR：禁止进入落地测试，先检查方向和编码器。")
            return 2
        print("方向符号全部通过。请取回CSV后再决定是否进行3次重复。")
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
