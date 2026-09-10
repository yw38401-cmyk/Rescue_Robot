#!/usr/bin/env python3
"""有人值守验证B方案：原地右转约45度，停稳，再直线驶出安全区。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import statistics
import time
from typing import Any

from gateway_client import GatewayClient


CONTROL_PERIOD_S = 0.01
COMMAND_PERIOD_S = 0.05
ODOMETRY_PERIOD_S = 0.05
READY_TIMEOUT_S = 15.0
TURN_TIMEOUT_S = 3.0
STOP_TIMEOUT_S = 5.0
STOP_SPEED_MM_S = 10
STOP_CONFIRM_SAMPLES = 3
# 2026-09-04三轮连续失败日志确认：82 mm“下一帧预测”仍然只能在
# 50 ms ODOMETRY到达时判断，实际取消轮程跨到78.3/86.7/79.9 mm，
# 最终停稳54.88/57.42/53.78度。取消后都只再出现一帧非零轮速，
# 最终总轮程约106.7/116.1/108.5 mm，停稳角与总轮程稳定在约
# 0.50 deg/mm。因此保留已经取得过42.85度成功样本的65 mm取消目标，
# 但在两帧之间按最近实测轮速做最多一个ODOMETRY周期的有界外推，
# 不再等待下一帧把65 mm整段跨过。外推只用于提前停车，绝不生成运动。
# IMU积分达到30度仍无条件取消，作为编码器尺度异常时的独立安全上限。
# 用户按现场几何确认最终35～55度均可直出；超出仍拒绝继续。
TURN_LIVE_WHEEL_TRAVEL_MM = 65.0
TURN_MAX_EXTRAPOLATION_S = ODOMETRY_PERIOD_S
TURN_EARLY_STOP_YAW_LIMIT_DEG = 30.0
TURN_FINAL_MIN_DEG = 35.0
TURN_FINAL_MAX_DEG = 55.0
TURN_WRONG_DIRECTION_LIMIT_DEG = 3.0
TURN_DIRECTION_CHECK_DELAY_S = 0.40
BASELINE_SECONDS = 1.0
BASELINE_MAX_ABS_MEAN_DPS = 2.0
BASELINE_MAX_STDEV_DPS = 1.0
PIVOT_DIRECTION_RIGHT = -1
PIVOT_WHEEL_SPEED_MM_S = 800
SETTLE_HOLD_S = 0.8
EXIT_LINEAR_MM_S = 900
EXIT_DURATION_S = 2.8
REQUIRED_STATUS_FLAGS = (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5)


@dataclass(frozen=True)
class OdometrySample:
    sequence: int
    yaw_rate_dps: float
    left_speed_mm_s: int
    right_speed_mm_s: int


class RightYawIntegrator:
    """用50 ms ODOMETRY积分右转角；序号缺口时拒绝猜测丢失角度。"""

    def __init__(self, bias_dps: float) -> None:
        self.bias_dps = float(bias_dps)
        self.last_sequence: int | None = None
        self.right_yaw_deg = 0.0
        self.right_yaw_rate_dps = 0.0
        self.right_wheel_travel_mm = 0.0
        self.right_pivot_speed_mm_s = 0.0

    def add(self, sample: OdometrySample) -> float:
        if self.last_sequence is not None:
            sequence_delta = (sample.sequence - self.last_sequence) & 0xFFFF
            if sequence_delta == 0:
                return self.right_yaw_deg
            if sequence_delta != 1:
                raise RuntimeError(
                    "转角积分期间ODOMETRY序号不连续："
                    f"previous={self.last_sequence}, current={sample.sequence}")
        self.last_sequence = sample.sequence
        corrected_yaw_rate_dps = sample.yaw_rate_dps - self.bias_dps
        # 车体约定逆时针为正，因此顺时针右转角取负号。
        self.right_yaw_rate_dps = -corrected_yaw_rate_dps
        self.right_yaw_deg += self.right_yaw_rate_dps * ODOMETRY_PERIOD_S
        # 右转时左轮为正、右轮为负；两侧反向行程的平均值就是车体
        # 绕中心旋转时单侧轮缘走过的距离。只累计正确方向的行程，
        # 反向异常仍由下方IMU方向检查和最终角度硬门负责拒绝。
        right_pivot_speed_mm_s = (
            sample.left_speed_mm_s - sample.right_speed_mm_s) / 2.0
        self.right_pivot_speed_mm_s = max(0.0, right_pivot_speed_mm_s)
        if right_pivot_speed_mm_s > 0.0:
            self.right_wheel_travel_mm += (
                right_pivot_speed_mm_s * ODOMETRY_PERIOD_S)
        return self.right_yaw_deg


def estimate_live_wheel_travel_mm(
        integrator: RightYawIntegrator,
        odometry_age_s: float,
        ) -> float:
    """Bounded interpolation between two 50 ms odometry samples."""
    bounded_age_s = max(0.0, min(
        float(odometry_age_s), TURN_MAX_EXTRAPOLATION_S))
    return (
        integrator.right_wheel_travel_mm
        + integrator.right_pivot_speed_mm_s * bounded_age_s)


def turn_early_stop_reached(
        integrator: RightYawIntegrator,
        odometry_age_s: float = 0.0,
        ) -> bool:
    """Stop at the estimated live travel and retain an independent IMU cap."""
    estimated_wheel_travel_mm = estimate_live_wheel_travel_mm(
        integrator, odometry_age_s)
    wheel_travel_reached = (
        estimated_wheel_travel_mm >= TURN_LIVE_WHEEL_TRAVEL_MM)
    yaw_safety_limit_reached = (
        integrator.right_yaw_deg >= TURN_EARLY_STOP_YAW_LIMIT_DEG)
    return wheel_travel_reached or yaw_safety_limit_reached


def turn_final_angle_acceptable(final_right_yaw_deg: float) -> bool:
    """Return whether the settled turn is inside the user-approved window."""
    return TURN_FINAL_MIN_DEG <= final_right_yaw_deg <= TURN_FINAL_MAX_DEG


class SafeZoneExitBTest:
    def __init__(self, gateway: GatewayClient, log_path: Path) -> None:
        self.gateway = gateway
        self.log_path = log_path
        self.started_at = time.monotonic()
        self.latest_state = -1
        self.latest_fault = -1
        self.latest_status_flags = 0

    def _log(self, stage: str, message: dict[str, Any]) -> None:
        with self.log_path.open("a", encoding="utf-8", newline="\n") as log_file:
            record = {
                "elapsed_s": time.monotonic() - self.started_at,
                "stage": stage,
                "message": message,
            }
            log_file.write(json.dumps(
                record, ensure_ascii=False, separators=(",", ":")) + "\n")

    def receive(self, stage: str) -> list[OdometrySample]:
        samples: list[OdometrySample] = []
        for message in self.gateway.receive_available():
            self._log(stage, message)
            message_type = message.get("type")
            if message_type in ("fault", "error"):
                raise RuntimeError(str(message.get("message", "控制链路故障")))
            if message_type == "stm32_status":
                self.latest_state = int(message.get("stm_state", -1))
                self.latest_fault = int(message.get("fault_code", -1))
                self.latest_status_flags = int(message.get("status_flags", 0))
                if self.latest_fault != 0:
                    raise RuntimeError(f"STM32故障码0x{self.latest_fault:04X}")
            if (
                    message_type in ("odometry", "stm32_message")
                    and "sample_sequence" in message
                    and "yaw_rate_ddeg_s" in message):
                samples.append(OdometrySample(
                    sequence=int(message["sample_sequence"]),
                    yaw_rate_dps=int(message["yaw_rate_ddeg_s"]) / 10.0,
                    left_speed_mm_s=int(message["left_speed_mm_s"]),
                    right_speed_mm_s=int(message["right_speed_mm_s"]),
                ))
        return samples

    @staticmethod
    def is_stationary(sample: OdometrySample) -> bool:
        return (
            abs(sample.left_speed_mm_s) <= STOP_SPEED_MM_S
            and abs(sample.right_speed_mm_s) <= STOP_SPEED_MM_S
        )

    def wait_ready(self) -> None:
        deadline = time.monotonic() + READY_TIMEOUT_S
        stationary_samples = 0
        while time.monotonic() < deadline:
            for sample in self.receive("wait_ready"):
                if self.is_stationary(sample):
                    stationary_samples += 1
                else:
                    stationary_samples = 0
            status_ready = (
                self.latest_state == 5
                and self.latest_fault == 0
                and (self.latest_status_flags & REQUIRED_STATUS_FLAGS)
                == REQUIRED_STATUS_FLAGS
            )
            if status_ready and stationary_samples >= STOP_CONFIRM_SAMPLES:
                return
            time.sleep(CONTROL_PERIOD_S)
        raise TimeoutError("未达到state=5、无故障、IMU有效且连续三帧静止")

    def collect_baseline(self) -> float:
        deadline = time.monotonic() + BASELINE_SECONDS
        rates: list[float] = []
        while time.monotonic() < deadline:
            for sample in self.receive("baseline"):
                if not self.is_stationary(sample):
                    raise RuntimeError("基线阶段车轮未静止")
                rates.append(sample.yaw_rate_dps)
            time.sleep(CONTROL_PERIOD_S)
        if len(rates) < 10:
            raise RuntimeError(f"IMU基线样本不足：{len(rates)}")
        mean_dps = statistics.fmean(rates)
        stdev_dps = statistics.pstdev(rates)
        if (
                abs(mean_dps) > BASELINE_MAX_ABS_MEAN_DPS
                or stdev_dps > BASELINE_MAX_STDEV_DPS):
            raise RuntimeError(
                "IMU基线不稳定，请保持车辆完全静止且不要触碰："
                f"mean={mean_dps:.2f} dps, stdev={stdev_dps:.2f} dps")
        print(
            f"IMU基线：mean={mean_dps:.2f} dps, "
            f"stdev={stdev_dps:.2f} dps",
            flush=True,
        )
        return mean_dps

    def turn_right(
            self, bias_dps: float,
            ) -> tuple[float, RightYawIntegrator]:
        integrator = RightYawIntegrator(bias_dps)
        started_at = time.monotonic()
        next_command = started_at
        last_odometry_received_at: float | None = None
        while time.monotonic() - started_at < TURN_TIMEOUT_S:
            now = time.monotonic()
            if now >= next_command:
                self.gateway.send_pivot(
                    PIVOT_DIRECTION_RIGHT, PIVOT_WHEEL_SPEED_MM_S, True)
                next_command = now + COMMAND_PERIOD_S
            for sample in self.receive("turn_right"):
                right_yaw_deg = integrator.add(sample)
                last_odometry_received_at = time.monotonic()
                elapsed_s = time.monotonic() - started_at
                if (
                        elapsed_s >= TURN_DIRECTION_CHECK_DELAY_S
                        and right_yaw_deg <= -TURN_WRONG_DIRECTION_LIMIT_DEG):
                    raise RuntimeError(
                        "检测到车体向左转，已停止："
                        f"right_yaw={right_yaw_deg:.2f} deg")
                if turn_early_stop_reached(integrator, 0.0):
                    self.gateway.cancel()
                    return right_yaw_deg, integrator
            if last_odometry_received_at is not None:
                odometry_age_s = (
                    time.monotonic() - last_odometry_received_at)
                if turn_early_stop_reached(integrator, odometry_age_s):
                    self.gateway.cancel()
                    return integrator.right_yaw_deg, integrator
            time.sleep(CONTROL_PERIOD_S)
        raise TimeoutError("3秒内未达到右转42度，已停止")

    def wait_turn_settled(self, integrator: RightYawIntegrator) -> float:
        deadline = time.monotonic() + STOP_TIMEOUT_S
        cancelled_at = time.monotonic()
        stationary_samples = 0
        final_right_yaw_deg = integrator.right_yaw_deg
        while time.monotonic() < deadline:
            for sample in self.receive("turn_settling"):
                final_right_yaw_deg = integrator.add(sample)
                if self.is_stationary(sample):
                    stationary_samples += 1
                else:
                    stationary_samples = 0
            held_long_enough = time.monotonic() - cancelled_at >= SETTLE_HOLD_S
            if stationary_samples >= STOP_CONFIRM_SAMPLES and held_long_enough:
                if not turn_final_angle_acceptable(final_right_yaw_deg):
                    raise RuntimeError(
                        "右转停稳角度超出35..55度，拒绝继续直出："
                        f"angle={final_right_yaw_deg:.2f} deg")
                return final_right_yaw_deg
            time.sleep(CONTROL_PERIOD_S)
        raise TimeoutError("右转取消后5秒内未确认停车")

    def drive_out(self) -> None:
        deadline = time.monotonic() + EXIT_DURATION_S
        next_command = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_command:
                self.gateway.send_command(EXIT_LINEAR_MM_S, 0, True)
                next_command = now + COMMAND_PERIOD_S
            self.receive("drive_out")
            time.sleep(CONTROL_PERIOD_S)
        self.gateway.cancel()

    def wait_final_stop(self) -> None:
        deadline = time.monotonic() + STOP_TIMEOUT_S
        stationary_samples = 0
        while time.monotonic() < deadline:
            for sample in self.receive("final_stop"):
                if self.is_stationary(sample):
                    stationary_samples += 1
                else:
                    stationary_samples = 0
            if stationary_samples >= STOP_CONFIRM_SAMPLES:
                return
            time.sleep(CONTROL_PERIOD_S)
        raise TimeoutError("直出取消后5秒内未确认停车")

    def execute_turn_and_settle(self) -> float:
        """执行B方案共享转向前段，返回停稳后的实际右转角。"""
        print("等待安全就绪与连续三帧静止……", flush=True)
        self.wait_ready()
        print("采集1秒静止IMU基线，请勿触碰车辆……", flush=True)
        bias_dps = self.collect_baseline()
        print("原地差速向右转约45度……", flush=True)
        stop_angle_deg, integrator = self.turn_right(bias_dps)
        print(
            f"达到实测提前停车点：当前{stop_angle_deg:.2f}度，"
            f"轮缘行程{integrator.right_wheel_travel_mm:.1f} mm；"
            "等待滤波与机械尾段完全停稳……",
            flush=True,
        )
        final_angle_deg = self.wait_turn_settled(integrator)
        print(f"右转停稳角度：{final_angle_deg:.2f}度", flush=True)
        return final_angle_deg


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--gateway", type=Path,
        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument(
        "--permit-motion", action="store_true",
        help="确认车辆已按B方案摆放、场地净空且有人值守")
    parser.add_argument(
        "--turn-only", action="store_true",
        help="候选参数首轮只验证右转和停稳，不继续直出")
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not args.permit_motion:
        raise SystemExit("缺少--permit-motion；B方案测试保持拒绝运动")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = args.output or Path(
        f"/home/sunrise/safe_zone_exit_b_test_{stamp}.jsonl")
    try:
        log_path.unlink()
    except FileNotFoundError:
        pass

    gateway = GatewayClient("remote", args.gateway)
    gateway.connect()
    test = SafeZoneExitBTest(gateway, log_path)
    completed = False
    try:
        final_angle_deg = test.execute_turn_and_settle()
        if args.turn_only:
            completed = True
            print(
                f"B方案转向单测完成：停稳角{final_angle_deg:.2f}度；"
                "按--turn-only保持停车，不执行直出。",
                flush=True,
            )
            print(f"原始日志：{log_path}", flush=True)
            return 0
        print(
            f"右转停稳角度：{final_angle_deg:.2f}度；开始直出安全区……",
            flush=True,
        )
        test.drive_out()
        test.wait_final_stop()
        completed = True
        print(
            "B方案出区测试完成：右转、停稳、直出、最终停车均已确认。",
            flush=True,
        )
        print(f"原始日志：{log_path}", flush=True)
        return 0
    finally:
        try:
            gateway.cancel()
        except Exception:
            pass
        gateway.close()
        if not completed:
            print("B方案测试未完成，已请求停车。", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
