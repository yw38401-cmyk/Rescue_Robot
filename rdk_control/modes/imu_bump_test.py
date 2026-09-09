#!/usr/bin/env python3
"""有人值守的减速带IMU影响测试；正式USB CDC只由统一网关打开。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import statistics
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gateway_client import GatewayClient


COMMAND_PERIOD_S = 0.05
STOP_SPEED_MM_S = 10
STOP_CONFIRM_SAMPLES = 3
MIN_ANALYSIS_SAMPLES = 20
STOP_TIMEOUT_S = 5.0
REQUIRED_MOTION_STATUS_FLAGS = (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5)
MOTION_STARTUP_GRACE_S = 1.0
MOTION_STALL_CONFIRM_SAMPLES = 3
MOTION_SINGLE_SIDE_STALL_SPEED_MM_S = 100


@dataclass(frozen=True)
class ImuSample:
    monotonic_s: float
    sequence: int
    yaw_rate_dps: float
    left_speed_mm_s: int
    right_speed_mm_s: int


def sequence_gap_count(samples: list[ImuSample]) -> int:
    gaps = 0
    for previous, current in zip(samples, samples[1:]):
        expected = (previous.sequence + 1) & 0xFFFF
        gaps += (current.sequence - expected) & 0xFFFF
    return gaps


def integrate_yaw_deg(samples: list[ImuSample]) -> float:
    """按实际接收时间做梯形积分，只用于同一测试内的相对比较。"""
    result = 0.0
    for previous, current in zip(samples, samples[1:]):
        delta_s = current.monotonic_s - previous.monotonic_s
        if 0.0 < delta_s <= 0.25:
            result += 0.5 * (
                previous.yaw_rate_dps + current.yaw_rate_dps) * delta_s
    return result


def summarize_samples(samples: list[ImuSample]) -> dict[str, float | int]:
    if len(samples) < MIN_ANALYSIS_SAMPLES:
        raise ValueError(
            f"IMU样本不足：{len(samples)}，至少需要{MIN_ANALYSIS_SAMPLES}")
    rates = [sample.yaw_rate_dps for sample in samples]
    return {
        "samples": len(samples),
        "duration_s": samples[-1].monotonic_s - samples[0].monotonic_s,
        "yaw_rate_mean_dps": statistics.fmean(rates),
        "yaw_rate_stdev_dps": statistics.pstdev(rates),
        "yaw_rate_peak_abs_dps": max(abs(value) for value in rates),
        "integrated_yaw_deg": integrate_yaw_deg(samples),
        "sequence_gaps": sequence_gap_count(samples),
    }


def compare_phases(
        baseline: list[ImuSample], post_bump: list[ImuSample],
        maximum_bias_shift_dps: float | None,
        maximum_post_drift_deg: float | None) -> dict[str, Any]:
    baseline_summary = summarize_samples(baseline)
    post_summary = summarize_samples(post_bump)
    bias_shift = abs(
        float(post_summary["yaw_rate_mean_dps"]) -
        float(baseline_summary["yaw_rate_mean_dps"]))
    post_drift = abs(float(post_summary["integrated_yaw_deg"]))
    gaps = int(baseline_summary["sequence_gaps"]) + int(
        post_summary["sequence_gaps"])

    checks: dict[str, bool] = {"no_sequence_gaps": gaps == 0}
    if maximum_bias_shift_dps is not None:
        checks["bias_shift_within_limit"] = (
            bias_shift <= maximum_bias_shift_dps)
    if maximum_post_drift_deg is not None:
        checks["post_drift_within_limit"] = (
            post_drift <= maximum_post_drift_deg)

    thresholds_complete = (
        maximum_bias_shift_dps is not None and
        maximum_post_drift_deg is not None)
    verdict = "DATA_ONLY"
    if thresholds_complete:
        verdict = "PASS" if all(checks.values()) else "FAIL"
    return {
        "baseline": baseline_summary,
        "post_bump": post_summary,
        "absolute_bias_shift_dps": bias_shift,
        "absolute_post_drift_deg": post_drift,
        "checks": checks,
        "verdict": verdict,
    }


class ImuBumpTest:
    def __init__(self, gateway: GatewayClient, log_file, started_at: float):
        self.gateway = gateway
        self.log_file = log_file
        self.started_at = started_at
        self.latest_state: int | None = None
        self.latest_fault: int | None = None
        self.latest_status_flags = 0
        self.latest_imu_valid = False

    def _log(self, stage: str, message: dict[str, Any]) -> None:
        record = {
            "elapsed_s": time.monotonic() - self.started_at,
            "stage": stage,
            "message": message,
        }
        self.log_file.write(json.dumps(
            record, ensure_ascii=False, separators=(",", ":")) + "\n")
        self.log_file.flush()

    def receive(self, stage: str) -> list[ImuSample]:
        samples: list[ImuSample] = []
        for message in self.gateway.receive_available():
            self._log(stage, message)
            message_type = message.get("type")
            if message_type in ("fault", "error"):
                raise RuntimeError(str(message.get("message", "控制链路故障")))
            if message_type == "stm32_status":
                self.latest_state = int(message["stm_state"])
                self.latest_fault = int(message["fault_code"])
                self.latest_status_flags = int(message["status_flags"])
                self.latest_imu_valid = bool(
                    int(message["status_flags"]) & (1 << 4))
                if self.latest_fault != 0:
                    raise RuntimeError(
                        f"STM32故障码0x{self.latest_fault:04X}")
            if message_type == "stm32_message" and (
                    message.get("message_id") == 0x84):
                samples.append(ImuSample(
                    monotonic_s=time.monotonic(),
                    sequence=int(message["sample_sequence"]),
                    yaw_rate_dps=int(message["yaw_rate_ddeg_s"]) / 10.0,
                    left_speed_mm_s=int(message["left_speed_mm_s"]),
                    right_speed_mm_s=int(message["right_speed_mm_s"])))
        return samples

    @staticmethod
    def is_stationary(sample: ImuSample) -> bool:
        return (
            abs(sample.left_speed_mm_s) <= STOP_SPEED_MM_S and
            abs(sample.right_speed_mm_s) <= STOP_SPEED_MM_S)

    def wait_ready(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        stationary_count = 0
        while time.monotonic() < deadline:
            for sample in self.receive("wait_ready"):
                if self.is_stationary(sample):
                    stationary_count += 1
                else:
                    stationary_count = 0
            if (self.latest_state == 5 and self.latest_fault == 0 and
                    self.latest_imu_valid and
                    stationary_count >= STOP_CONFIRM_SAMPLES):
                return
            time.sleep(0.01)
        raise TimeoutError(
            "未在限时内达到state=5、IMU有效、无故障且连续三帧静止")

    def collect_stationary(self, stage: str, duration_s: float) -> list[ImuSample]:
        samples: list[ImuSample] = []
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            for sample in self.receive(stage):
                if not self.is_stationary(sample):
                    raise RuntimeError(f"{stage}阶段检测到车轮未静止")
                samples.append(sample)
            time.sleep(0.01)
        return samples

    def drive_timed_forward(self, speed_mm_s: int,
                            drive_seconds: float) -> list[ImuSample]:
        """按固定时间直行；只用于有人值守测试，不作为比赛距离动作。"""
        drive_deadline = time.monotonic() + drive_seconds
        drive_started = time.monotonic()
        next_command = time.monotonic()
        stationary_count = 0
        single_side_stall_count = 0
        samples: list[ImuSample] = []
        while time.monotonic() < drive_deadline:
            now = time.monotonic()
            if now >= next_command:
                self.gateway.send_command(speed_mm_s, 0, True)
                next_command = now + COMMAND_PERIOD_S
            for sample in self.receive("cross_bump"):
                samples.append(sample)
                if time.monotonic() - drive_started >= MOTION_STARTUP_GRACE_S:
                    if self.is_stationary(sample):
                        stationary_count += 1
                    else:
                        stationary_count = 0
                    if stationary_count >= MOTION_STALL_CONFIRM_SAMPLES:
                        self.gateway.estop(reason=0xB003, detail=3)
                        raise RuntimeError(
                            "运动期间左右轮连续零速，已急停："
                            f"samples={stationary_count}")
                    one_side_stopped = (
                        (abs(sample.left_speed_mm_s) <= STOP_SPEED_MM_S) !=
                        (abs(sample.right_speed_mm_s) <= STOP_SPEED_MM_S))
                    moving_side_speed = max(
                        abs(sample.left_speed_mm_s),
                        abs(sample.right_speed_mm_s))
                    if (one_side_stopped and
                            moving_side_speed >=
                            MOTION_SINGLE_SIDE_STALL_SPEED_MM_S):
                        single_side_stall_count += 1
                    else:
                        single_side_stall_count = 0
                    if single_side_stall_count >= MOTION_STALL_CONFIRM_SAMPLES:
                        self.gateway.estop(reason=0xB004, detail=4)
                        raise RuntimeError(
                            "运动期间单侧轮连续停转，已急停："
                            f"left={sample.left_speed_mm_s},"
                            f"right={sample.right_speed_mm_s}")
            motion_flags_ready = (
                self.latest_status_flags & REQUIRED_MOTION_STATUS_FLAGS
            ) == REQUIRED_MOTION_STATUS_FLAGS
            if (self.latest_state != 5 or self.latest_fault != 0 or
                    not motion_flags_ready):
                self.gateway.estop(reason=0xB002, detail=2)
                raise RuntimeError(
                    "运动期间STM32运行许可丢失："
                    f"state={self.latest_state},"
                    f"fault={self.latest_fault},"
                    f"flags=0x{self.latest_status_flags:04X}")
            time.sleep(0.01)

        # 时间到立即取消，不让普通S形停车继续向前滑行；随后只读轮速确认。
        self.gateway.cancel()
        stop_deadline = time.monotonic() + STOP_TIMEOUT_S
        while time.monotonic() < stop_deadline:
            for sample in self.receive("stop_confirm"):
                samples.append(sample)
                if self.is_stationary(sample):
                    stationary_count += 1
                else:
                    stationary_count = 0
                if stationary_count >= STOP_CONFIRM_SAMPLES:
                    return samples
            time.sleep(0.01)
        self.gateway.estop(reason=0xB001, detail=1)
        raise TimeoutError("定时前进结束后5秒内未确认停车，已发送急停")

    def drive_across_bumps(self, speed_mm_s: int,
                           drive_seconds: float) -> list[ImuSample]:
        """兼容原减速带测试名称，实际执行统一的有界定时直行。"""
        return self.drive_timed_forward(speed_mm_s, drive_seconds)


def positive_float(raw: str) -> float:
    value = float(raw)
    if value <= 0.0:
        raise argparse.ArgumentTypeError("必须大于0")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="减速带对板载IMU影响的A/B前测")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--permit-motion", action="store_true",
                        help="明确允许本轮有人值守运动")
    parser.add_argument("--speed-mm-s", type=int, default=800,
                        help="过带语义速度，默认800 mm/s，对应历史80 counts/20 ms基线")
    parser.add_argument("--drive-seconds", type=positive_float, required=True,
                        help="连续直行时间，必须按现场净空填写")
    parser.add_argument("--baseline-seconds", type=positive_float,
                        default=10.0)
    parser.add_argument("--settle-seconds", type=positive_float,
                        default=5.0)
    parser.add_argument("--post-seconds", type=positive_float,
                        default=10.0)
    parser.add_argument("--maximum-bias-shift-dps", type=positive_float)
    parser.add_argument("--maximum-post-drift-deg", type=positive_float)
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if not args.permit_motion:
        raise ValueError("缺少--permit-motion；测试保持拒绝运动")
    if not 80 <= args.speed_mm_s <= 3000:
        raise ValueError("--speed-mm-s必须在80..3000")
    if not 0.5 <= args.drive_seconds <= 30.0:
        raise ValueError("--drive-seconds必须在0.5..30")


def main() -> int:
    args = parse_args()
    validate_args(args)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or Path(
        f"/home/sunrise/imu_bump_test_{stamp}.jsonl")
    summary_path = output.with_suffix(".summary.json")
    gateway = GatewayClient("imu-bump-test", args.gateway)
    gateway.connect()
    started_at = time.monotonic()
    completed = False
    try:
        with output.open("w", encoding="utf-8", newline="\n") as log_file:
            test = ImuBumpTest(gateway, log_file, started_at)
            print("等待安全就绪与连续三帧静止……", flush=True)
            test.wait_ready(15.0)
            print("采集减速带前静止基线……", flush=True)
            baseline = test.collect_stationary(
                "baseline", args.baseline_seconds)
            print("开始有界定时前进通过三个减速带……", flush=True)
            motion = test.drive_across_bumps(
                args.speed_mm_s, args.drive_seconds)
            print("已停车，等待振动衰减……", flush=True)
            test.collect_stationary("settle", args.settle_seconds)
            print("采集减速带后静止数据……", flush=True)
            post_bump = test.collect_stationary(
                "post_bump", args.post_seconds)
            result = compare_phases(
                baseline, post_bump,
                args.maximum_bias_shift_dps,
                args.maximum_post_drift_deg)
            result.update({
                "schema": 1,
                "speed_mm_s": args.speed_mm_s,
                "drive_seconds": args.drive_seconds,
                "baseline_seconds": args.baseline_seconds,
                "settle_seconds": args.settle_seconds,
                "post_seconds": args.post_seconds,
                "motion_samples": len(motion),
                "motion_sequence_gaps": sequence_gap_count(motion),
                "motion_left_speed_min_mm_s": min(
                    abs(sample.left_speed_mm_s) for sample in motion),
                "motion_right_speed_min_mm_s": min(
                    abs(sample.right_speed_mm_s) for sample in motion),
                "raw_log": str(output),
            })
            summary_path.write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8")
            print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
            print(f"原始日志：{output}", flush=True)
            print(f"汇总：{summary_path}", flush=True)
            completed = True
            return 0 if result["verdict"] != "FAIL" else 2
    finally:
        try:
            gateway.cancel()
            gateway.send_actuator(1, 0, 0, 0)
            gateway.send_actuator(2, 0, 0, 0)
        except Exception:
            pass
        gateway.close()
        if not completed:
            print("测试未完成：已请求零速并关闭两路舵机。", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
