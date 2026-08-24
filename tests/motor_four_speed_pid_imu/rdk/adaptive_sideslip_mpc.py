#!/usr/bin/env python3
"""RDK端短时侧滑状态估计与受约束航向参考预测控制。

本模块只计算航向建议，不直接发送PWM，也不绕过STM32安全保护。
车辆坐标约定：前向为+x，左向为+y，逆时针yaw为正。
"""

from __future__ import annotations

from dataclasses import dataclass
import math


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


@dataclass(frozen=True)
class AdaptiveMpcConfig:
    counts_per_mm: float = 7.067
    encoder_window_s: float = 0.020
    base_heading_deg: float = 2.0
    min_heading_deg: float = 0.5
    max_heading_deg: float = 5.0
    max_heading_slew_deg_s: float = 0.60
    max_yaw_rate_deg_s: float = 8.0
    horizon_steps: int = 20
    prediction_dt_s: float = 0.10
    candidate_step_deg: float = 0.10
    min_forward_mm_s: float = 120.0
    enable_delay_ms: int = 3000
    slowdown_profile_x100: int = 1200
    # STM32的vlat是短时趋势量，当前会在±50 mm/s饱和，不能当绝对速度。
    # Mode 50～58实车表明约0.25倍更接近2°基础蟹行后的剩余横向速度。
    lateral_velocity_scale: float = 0.25
    lateral_velocity_filter_alpha: float = 0.20
    lateral_saturation_mm_s: float = 48.0
    lateral_saturation_confirmation_ms: int = 400
    minimum_confidence: float = 0.55
    lateral_position_scale_mm: float = 25.0
    heading_penalty: float = 0.025
    heading_change_penalty: float = 0.080
    terminal_position_weight: float = 3.0


@dataclass(frozen=True)
class AdaptiveMpcOutput:
    heading_reference_mdeg: int
    lateral_position_mm: float
    filtered_lateral_velocity_mm_s: float
    forward_velocity_mm_s: float
    confidence: float
    yaw_response_gain_per_s: float
    best_cost: float
    active: bool
    lateral_velocity_saturated: bool
    frozen_reason: str


class AdaptiveSideslipMpc:
    """用短时横移估计和有限候选预测生成平滑航向参考。"""

    def __init__(self, config: AdaptiveMpcConfig | None = None) -> None:
        self.config = config or AdaptiveMpcConfig()
        self.reset()

    def reset(self) -> None:
        self.heading_reference_deg = self.config.base_heading_deg
        self.lateral_position_mm = 0.0
        self.filtered_lateral_velocity_mm_s = 0.0
        self.yaw_response_gain_per_s = 2.0
        self.previous_elapsed_ms: int | None = None
        self.previous_yaw_deg: float | None = None
        self.previous_target_deg: float | None = None
        self.lateral_saturation_ms = 0
        self.lateral_saturation_latched = False

    def _forward_velocity_mm_s(self, row: dict[str, int]) -> float:
        wheel_counts = [abs(row.get(f"s{index}", 0)) / 100.0 for index in range(1, 5)]
        mean_counts = sum(wheel_counts) / 4.0
        return mean_counts / self.config.counts_per_mm / self.config.encoder_window_s

    def _confidence(self, row: dict[str, int], forward_mm_s: float) -> float:
        if row.get("state") != 2 or row.get("imu") != 2:
            return 0.0
        if any(row.get(key, 0) != 0 for key in ("i2c", "gap", "drop", "uerr")):
            return 0.0
        confidence = 1.0
        if forward_mm_s < self.config.min_forward_mm_s:
            confidence *= clamp(forward_mm_s / self.config.min_forward_mm_s, 0.0, 1.0)
        if row.get("elapsed", 0) < self.config.enable_delay_ms:
            return 0.0
        if row.get("prof", 0) <= self.config.slowdown_profile_x100:
            confidence *= 0.25
        if row.get("aobs", 0) == 0:
            confidence *= 0.50
        return confidence

    def _update_yaw_model(self, yaw_deg: float, target_deg: float, dt_s: float) -> None:
        if self.previous_yaw_deg is None or self.previous_target_deg is None:
            return
        previous_error = self.previous_target_deg - self.previous_yaw_deg
        if abs(previous_error) < 0.20 or dt_s <= 0.0:
            return
        measured_yaw_rate = (yaw_deg - self.previous_yaw_deg) / dt_s
        observed_gain = measured_yaw_rate / previous_error
        if observed_gain <= 0.0:
            return
        observed_gain = clamp(observed_gain, 0.5, 3.5)
        self.yaw_response_gain_per_s += 0.08 * (
            observed_gain - self.yaw_response_gain_per_s
        )

    def _predict_cost(
        self,
        candidate_heading_deg: float,
        yaw_deg: float,
        forward_mm_s: float,
        effective_lateral_mm_s: float,
    ) -> float:
        predicted_y_mm = self.lateral_position_mm
        predicted_yaw_deg = yaw_deg
        cost = 0.0
        position_scale = self.config.lateral_position_scale_mm
        for _ in range(self.config.horizon_steps):
            yaw_error_deg = candidate_heading_deg - predicted_yaw_deg
            yaw_rate_deg_s = clamp(
                self.yaw_response_gain_per_s * yaw_error_deg,
                -self.config.max_yaw_rate_deg_s,
                self.config.max_yaw_rate_deg_s,
            )
            predicted_yaw_deg += yaw_rate_deg_s * self.config.prediction_dt_s
            world_lateral_mm_s = (
                forward_mm_s
                * math.sin(
                    math.radians(predicted_yaw_deg - self.config.base_heading_deg)
                )
                + effective_lateral_mm_s
            )
            predicted_y_mm += world_lateral_mm_s * self.config.prediction_dt_s
            normalized_y = predicted_y_mm / position_scale
            cost += normalized_y * normalized_y

        normalized_terminal_y = predicted_y_mm / position_scale
        cost += self.config.terminal_position_weight * normalized_terminal_y**2
        cost += self.config.heading_penalty * (
            candidate_heading_deg - self.config.base_heading_deg
        ) ** 2
        cost += self.config.heading_change_penalty * (
            candidate_heading_deg - self.heading_reference_deg
        ) ** 2
        return cost

    def update(self, row: dict[str, int]) -> AdaptiveMpcOutput:
        elapsed_ms = row.get("elapsed", 0)
        if self.previous_elapsed_ms is None:
            dt_s = self.config.prediction_dt_s
        else:
            dt_s = clamp((elapsed_ms - self.previous_elapsed_ms) / 1000.0, 0.02, 0.25)
        self.previous_elapsed_ms = elapsed_ms

        yaw_deg = row.get("arel", 0) / 1000.0
        actual_target_deg = row.get("atgt", 2000) / 1000.0
        forward_mm_s = self._forward_velocity_mm_s(row)
        raw_lateral_mm_s = float(row.get("vlat", 0))
        if abs(raw_lateral_mm_s) >= self.config.lateral_saturation_mm_s:
            self.lateral_saturation_ms += round(dt_s * 1000.0)
            if (
                self.lateral_saturation_ms
                >= self.config.lateral_saturation_confirmation_ms
            ):
                self.lateral_saturation_latched = True
        else:
            self.lateral_saturation_ms = 0
        alpha = self.config.lateral_velocity_filter_alpha
        self.filtered_lateral_velocity_mm_s += alpha * (
            raw_lateral_mm_s - self.filtered_lateral_velocity_mm_s
        )
        effective_lateral_mm_s = (
            self.config.lateral_velocity_scale * self.filtered_lateral_velocity_mm_s
        )
        confidence = self._confidence(row, forward_mm_s)
        if self.lateral_saturation_latched:
            confidence = min(confidence, 0.50)

        self._update_yaw_model(yaw_deg, actual_target_deg, dt_s)
        active = confidence >= self.config.minimum_confidence
        frozen_reason = ""
        best_cost = 0.0

        if active:
            world_lateral_mm_s = (
                forward_mm_s
                * math.sin(math.radians(yaw_deg - self.config.base_heading_deg))
                + effective_lateral_mm_s
            )
            self.lateral_position_mm += world_lateral_mm_s * dt_s

            best_heading_deg = self.heading_reference_deg
            best_cost = math.inf
            candidate = self.config.min_heading_deg
            while candidate <= self.config.max_heading_deg + 1.0e-9:
                cost = self._predict_cost(
                    candidate,
                    yaw_deg,
                    forward_mm_s,
                    effective_lateral_mm_s,
                )
                if cost < best_cost:
                    best_cost = cost
                    best_heading_deg = candidate
                candidate += self.config.candidate_step_deg

            maximum_change = self.config.max_heading_slew_deg_s * dt_s
            requested_change = best_heading_deg - self.heading_reference_deg
            self.heading_reference_deg += clamp(
                requested_change, -maximum_change, maximum_change
            )
            self.heading_reference_deg = clamp(
                self.heading_reference_deg,
                self.config.min_heading_deg,
                self.config.max_heading_deg,
            )
        else:
            if row.get("state") != 2:
                frozen_reason = "not_running"
            elif elapsed_ms < self.config.enable_delay_ms:
                frozen_reason = "startup_delay"
            elif self.lateral_saturation_latched:
                frozen_reason = "vlat_saturated"
            elif row.get("prof", 0) <= self.config.slowdown_profile_x100:
                frozen_reason = "low_speed"
            elif row.get("aobs", 0) == 0:
                frozen_reason = "observer_invalid"
            else:
                frozen_reason = "low_confidence"

        self.previous_yaw_deg = yaw_deg
        self.previous_target_deg = actual_target_deg
        return AdaptiveMpcOutput(
            heading_reference_mdeg=round(self.heading_reference_deg * 1000.0),
            lateral_position_mm=self.lateral_position_mm,
            filtered_lateral_velocity_mm_s=self.filtered_lateral_velocity_mm_s,
            forward_velocity_mm_s=forward_mm_s,
            confidence=confidence,
            yaw_response_gain_per_s=self.yaw_response_gain_per_s,
            best_cost=best_cost,
            active=active,
            lateral_velocity_saturated=self.lateral_saturation_latched,
            frozen_reason=frozen_reason,
        )
