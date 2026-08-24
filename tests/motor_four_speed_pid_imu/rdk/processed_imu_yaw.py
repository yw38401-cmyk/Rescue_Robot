#!/usr/bin/env python3
"""板载IMU航向的有界处理与在线零偏影子估计。

输入仍保留STM32原始遥测。本模块只输出处理后的角速度、相对航向、
动态零偏和可信度；在完成实车对照前不直接产生电机命令。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import statistics


UINT32_MASK = 0xFFFFFFFF


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def tick_delta_ms(current: int, previous: int) -> int:
    return (current - previous) & UINT32_MASK


@dataclass(frozen=True)
class ProcessedImuYawConfig:
    # SPD4约100 ms一帧；yrmean是这一遥测窗内的陀螺均值。
    minimum_dt_s: float = 0.020
    maximum_dt_s: float = 0.250
    rate_filter_time_constant_s: float = 0.25
    bias_tracking_time_constant_s: float = 2.5
    bias_slew_limit_deg_s2: float = 0.12
    bias_limit_deg_s: float = 0.75
    stationary_speed_limit_counts: float = 2.0
    straight_speed_minimum_counts: float = 6.0
    straight_side_mismatch_ratio: float = 0.04
    turn_command_deadband_ddeg_s: int = 1
    turn_target_deadband_mdps: int = 300
    acceleration_norm_minimum_mg: int = 850
    acceleration_norm_maximum_mg: int = 1150
    pwm_adaptation_limit: int = 234
    confidence_time_constant_s: float = 3.0
    confidence_decay_time_constant_s: float = 1.0
    pid_confidence_threshold: float = 0.45


@dataclass(frozen=True)
class ProcessedImuYawOutput:
    raw_window_rate_deg_s: float
    filtered_rate_deg_s: float
    bias_deg_s: float
    corrected_rate_deg_s: float
    relative_yaw_deg: float
    wheel_mismatch_ratio: float
    adaptation_allowed: bool
    adaptation_reason: str
    confidence: float
    pid_state_usable: bool
    # 没有视觉/边界等绝对位姿观测时，IMU处理得再好也不能证明横向位置。
    nmpc_pose_ready: bool


class ProcessedImuYawEstimator:
    """中值去毛刺、低通和有界零偏误差累积。

    这里累积的是角速度零偏，不是横向加速度，也不是人为航向补偿角。
    直行学习会把慢速真实转弯与零偏混淆，所以输出显式保留可信度，且
    `nmpc_pose_ready`在没有外部位姿观测时始终为False。
    """

    def __init__(self, config: ProcessedImuYawConfig | None = None) -> None:
        self.config = config or ProcessedImuYawConfig()
        self.reset()

    def reset(self) -> None:
        self.previous_tick: int | None = None
        self.rate_history: deque[float] = deque(maxlen=3)
        self.filtered_rate_deg_s = 0.0
        self.bias_deg_s = 0.0
        self.relative_yaw_deg = 0.0
        self.confidence = 0.0
        self.initialized = False

    @staticmethod
    def _integer(row: dict[str, int | str], key: str, default: int = 0) -> int:
        try:
            return int(row.get(key, default))
        except (TypeError, ValueError):
            return default

    def _healthy(self, row: dict[str, int | str]) -> bool:
        if self._integer(row, "imu") != 2:
            return False
        return all(
            self._integer(row, key) == 0
            for key in ("i2c", "gap", "drop", "uerr", "inv1", "inv3", "lfault")
        )

    def _wheel_state(
        self, row: dict[str, int | str]
    ) -> tuple[float, float, float, bool, bool]:
        speeds = [abs(self._integer(row, f"s{wheel}")) / 100.0 for wheel in range(1, 5)]
        left = (speeds[0] + speeds[2]) / 2.0
        right = (speeds[1] + speeds[3]) / 2.0
        mean = (left + right) / 2.0
        mismatch = abs(left - right) / max(mean, 1.0)
        stationary = max(speeds) <= self.config.stationary_speed_limit_counts
        straight_running = (
            mean >= self.config.straight_speed_minimum_counts
            and mismatch <= self.config.straight_side_mismatch_ratio
        )
        return mean, mismatch, max(speeds), stationary, straight_running

    def _adaptation_gate(
        self, row: dict[str, int | str]
    ) -> tuple[bool, str, float]:
        _, mismatch, _, stationary, straight_running = self._wheel_state(row)
        if not self._healthy(row):
            return False, "diagnostic_fault", mismatch
        state = self._integer(row, "state")
        if state not in (1, 2):
            return False, "state_not_observable", mismatch
        turning = (
            abs(self._integer(row, "wreq"))
            > self.config.turn_command_deadband_ddeg_s
            or abs(self._integer(row, "yrt"))
            > self.config.turn_target_deadband_mdps
        )
        if turning:
            return False, "turning", mismatch
        acceleration_norm = self._integer(row, "amean", 1000)
        if not (
            self.config.acceleration_norm_minimum_mg
            <= acceleration_norm
            <= self.config.acceleration_norm_maximum_mg
        ):
            return False, "acceleration_out_of_range", mismatch
        maximum_pwm = max(self._integer(row, f"p{wheel}") for wheel in range(1, 5))
        if maximum_pwm > self.config.pwm_adaptation_limit:
            return False, "pwm_near_saturation", mismatch
        if stationary:
            return True, "stationary", mismatch
        if state == 2 and straight_running:
            return True, "straight_consistent", mismatch
        return False, "wheel_mismatch", mismatch

    def update(self, row: dict[str, int | str]) -> ProcessedImuYawOutput:
        tick = self._integer(row, "tick") & UINT32_MASK
        raw_rate_deg_s = self._integer(row, "yrmean") / 1000.0
        adaptation_allowed, reason, mismatch = self._adaptation_gate(row)

        if self.previous_tick is None:
            self.previous_tick = tick
            self.rate_history.append(raw_rate_deg_s)
            self.filtered_rate_deg_s = raw_rate_deg_s
            self.initialized = True
            return self._output(raw_rate_deg_s, adaptation_allowed, reason, mismatch)

        dt_s = tick_delta_ms(tick, self.previous_tick) / 1000.0
        self.previous_tick = tick
        if not self.config.minimum_dt_s <= dt_s <= self.config.maximum_dt_s:
            self.confidence = 0.0
            return self._output(raw_rate_deg_s, False, "telemetry_gap", mismatch)

        self.rate_history.append(raw_rate_deg_s)
        median_rate = statistics.median(self.rate_history)
        filter_alpha = dt_s / (self.config.rate_filter_time_constant_s + dt_s)
        self.filtered_rate_deg_s += filter_alpha * (
            median_rate - self.filtered_rate_deg_s
        )

        if adaptation_allowed:
            requested_bias_step = (
                self.filtered_rate_deg_s - self.bias_deg_s
            ) * dt_s / self.config.bias_tracking_time_constant_s
            maximum_bias_step = self.config.bias_slew_limit_deg_s2 * dt_s
            bias_step = clamp(
                requested_bias_step, -maximum_bias_step, maximum_bias_step
            )
            self.bias_deg_s = clamp(
                self.bias_deg_s + bias_step,
                -self.config.bias_limit_deg_s,
                self.config.bias_limit_deg_s,
            )
            confidence_alpha = dt_s / (
                self.config.confidence_time_constant_s + dt_s
            )
            self.confidence += confidence_alpha * (0.70 - self.confidence)
        else:
            confidence_alpha = dt_s / (
                self.config.confidence_decay_time_constant_s + dt_s
            )
            # 转弯时冻结零偏但不瞬间清空已经建立的可信度。
            confidence_floor = 0.35 if reason == "turning" else 0.0
            self.confidence += confidence_alpha * (
                confidence_floor - self.confidence
            )

        corrected_rate_deg_s = self.filtered_rate_deg_s - self.bias_deg_s
        if math.isfinite(corrected_rate_deg_s):
            self.relative_yaw_deg += corrected_rate_deg_s * dt_s
        else:
            self.confidence = 0.0
        return self._output(raw_rate_deg_s, adaptation_allowed, reason, mismatch)

    def _output(
        self,
        raw_rate_deg_s: float,
        adaptation_allowed: bool,
        reason: str,
        mismatch: float,
    ) -> ProcessedImuYawOutput:
        corrected_rate = self.filtered_rate_deg_s - self.bias_deg_s
        return ProcessedImuYawOutput(
            raw_window_rate_deg_s=raw_rate_deg_s,
            filtered_rate_deg_s=self.filtered_rate_deg_s,
            bias_deg_s=self.bias_deg_s,
            corrected_rate_deg_s=corrected_rate,
            relative_yaw_deg=self.relative_yaw_deg,
            wheel_mismatch_ratio=mismatch,
            adaptation_allowed=adaptation_allowed,
            adaptation_reason=reason,
            confidence=clamp(self.confidence, 0.0, 0.70),
            pid_state_usable=self.confidence >= self.config.pid_confidence_threshold,
            nmpc_pose_ready=False,
        )
