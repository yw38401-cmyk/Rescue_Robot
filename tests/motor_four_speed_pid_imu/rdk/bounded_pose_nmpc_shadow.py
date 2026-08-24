#!/usr/bin/env python3
"""RDK端有界相对位姿NMPC影子计算。

本模块只计算车体速度/角速度建议，绝不写串口。车辆坐标为前向+x、
左向+y、逆时针yaw为正。没有新鲜横向观测时仍可评估名义模型，
但control_allowed始终为False，不能把预测横移冒充实测横移。
"""

from __future__ import annotations

from dataclasses import dataclass
import math


UINT32_MASK = 0xFFFFFFFF


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def wrap_degrees(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg <= -180.0:
        angle_deg += 360.0
    return angle_deg


def tick_delta_ms(current: int, previous: int) -> int:
    """计算STM32 uint32_t tick差，支持约49.7天回绕。"""

    return (current - previous) & UINT32_MASK


@dataclass(frozen=True)
class BoundedNmpcConfig:
    counts_per_mm: float = 7.067
    encoder_window_s: float = 0.020
    nominal_sideslip_deg: float = -3.0
    nominal_heading_deg: float = 3.0
    prediction_dt_s: float = 0.10
    horizon_steps: int = 20
    yaw_rate_limit_deg_s: float = 8.0
    yaw_rate_candidate_step_deg_s: float = 1.0
    minimum_velocity_mm_s: float = 80.0
    maximum_velocity_mm_s: float = 500.0
    maximum_turning_velocity_mm_s: float = 250.0
    turning_yaw_rate_threshold_deg_s: float = 0.5
    velocity_candidate_ratios: tuple[float, ...] = (0.70, 0.85, 1.00)
    maximum_acceleration_mm_s2: float = 180.0
    maximum_yaw_acceleration_deg_s2: float = 20.0
    lateral_position_scale_mm: float = 50.0
    heading_scale_deg: float = 3.0
    lateral_weight: float = 1.0
    terminal_lateral_weight: float = 4.0
    heading_weight: float = 0.35
    yaw_rate_weight: float = 0.015
    velocity_change_weight: float = 0.08
    observation_filter_alpha: float = 0.35
    observation_innovation_limit_mm: float = 200.0
    observation_timeout_ms: int = 500
    observation_confirmation_samples: int = 3
    control_confidence_threshold: float = 0.70
    model_only_confidence: float = 0.35
    # Mode 66/67中速30°圆弧的实车包络。B_eff用于把名义
    # yaw-rate命令折算成方向相关的预测yaw-rate；纵向比例是
    # 物理弧长/编码器中心弧长。边界略向外扩，不把少量
    # 光滑地面数据写成过度精确的车辆常数。
    calibrated_velocity_minimum_mm_s: float = 80.0
    calibrated_velocity_maximum_mm_s: float = 300.0
    low_velocity_anchor_mm_s: float = 106.1
    medium_velocity_anchor_mm_s: float = 212.2
    high_velocity_anchor_mm_s: float = 283.0
    low_left_beff_nominal_mm: float = 396.0
    low_left_beff_minimum_mm: float = 352.7
    low_left_beff_maximum_mm: float = 416.6
    low_right_beff_nominal_mm: float = 368.6
    low_right_beff_minimum_mm: float = 361.3
    low_right_beff_maximum_mm: float = 369.4
    # 低速弧没有与中速同口径的后轴中心弦长，所以纵向比例
    # 使用保守范围，不伪造低速物理路径精度。
    low_distance_scale_nominal: float = 1.0
    low_distance_scale_minimum: float = 0.85
    low_distance_scale_maximum: float = 1.05
    medium_left_beff_nominal_mm: float = 281.3
    medium_left_beff_minimum_mm: float = 280.9
    medium_left_beff_maximum_mm: float = 281.7
    medium_left_distance_scale_nominal: float = 1.001
    medium_left_distance_scale_minimum: float = 0.98
    medium_left_distance_scale_maximum: float = 1.02
    medium_right_beff_nominal_mm: float = 291.2
    medium_right_beff_minimum_mm: float = 279.1
    medium_right_beff_maximum_mm: float = 316.9
    medium_right_distance_scale_nominal: float = 0.879
    medium_right_distance_scale_minimum: float = 0.87
    medium_right_distance_scale_maximum: float = 1.01
    # Mode 68/69只各有1轮，且外轮PWM240连续约2.5～2.8秒。
    # 因此高速锚点保留实测中心值，B_eff边界向外扩15%，
    # 不把饱和工况写成高置信度常数。
    high_left_beff_nominal_mm: float = 349.4
    high_left_beff_minimum_mm: float = 297.0
    high_left_beff_maximum_mm: float = 402.0
    high_right_beff_nominal_mm: float = 294.3
    high_right_beff_minimum_mm: float = 250.0
    high_right_beff_maximum_mm: float = 339.0
    high_distance_scale_nominal: float = 1.007
    high_distance_scale_minimum: float = 0.95
    high_distance_scale_maximum: float = 1.06
    # 低速/高速转向尚未完成同口径标定，不允许外推中速
    # 常数。影子预测在未标定区间使用宽包络并降低置信度。
    uncalibrated_yaw_response_minimum: float = 0.80
    uncalibrated_yaw_response_maximum: float = 1.20
    uncalibrated_distance_scale_minimum: float = 0.82
    uncalibrated_distance_scale_maximum: float = 1.05
    minimum_tick_delta_ms: int = 20
    maximum_tick_delta_ms: int = 250
    # 比赛场地约3 m x 3 m、对角线约4.24 m。按5 m名义单段并增加
    # 10%里程容差；这只扩大状态容量，不放大误差或控制增益。
    segment_maximum_ms: int = 30000
    segment_maximum_distance_mm: float = 5500.0
    local_position_limit_mm: float = 6000.0
    total_distance_limit_mm: float = 1000000.0


@dataclass(frozen=True)
class BoundedNmpcOutput:
    segment_id: int
    local_x_mm: float
    local_y_mm: float
    local_yaw_deg: float
    total_distance_mm: float
    forward_velocity_mm_s: float
    recommended_velocity_mm_s: float
    recommended_yaw_rate_deg_s: float
    confidence: float
    lateral_observation_fresh: bool
    observation_gate_ready: bool
    control_allowed: bool
    shadow_active: bool
    safe_stop_required: bool
    segment_reset_count: int
    frozen_reason: str
    best_cost: float
    turn_model_direction: str
    turn_model_calibrated: bool
    beff_minimum_mm: float
    beff_maximum_mm: float
    distance_scale_minimum: float
    distance_scale_maximum: float


@dataclass(frozen=True)
class TurnModelEnvelope:
    """一个方向/速度区间的转向不确定包络。"""

    direction: str
    calibrated: bool
    nominal_beff_mm: float
    beff_values_mm: tuple[float, ...]
    distance_scale_values: tuple[float, ...]


class BoundedPoseNmpcShadow:
    """分段、限幅的相对位姿估计和有限候选NMPC。"""

    def __init__(self, config: BoundedNmpcConfig | None = None) -> None:
        self.config = config or BoundedNmpcConfig()
        self.reset()

    def reset(self) -> None:
        self.segment_id = 0
        self.segment_reset_count = 0
        self.local_x_mm = 0.0
        self.local_y_mm = 0.0
        self.local_yaw_deg = 0.0
        self.total_distance_mm = 0.0
        self.segment_distance_mm = 0.0
        self.segment_age_ms = 0
        self.segment_yaw_origin_deg = 0.0
        self.previous_local_yaw_deg = 0.0
        self.previous_tick: int | None = None
        self.previous_state: int | None = None
        self.previous_velocity_command_mm_s = 0.0
        self.previous_yaw_rate_command_deg_s = 0.0
        self.last_observation_tick: int | None = None
        self.observation_confirmation_count = 0
        self.previous_encoder_counts: tuple[int, int, int, int] | None = None
        self.last_motion_direction = 1.0

    def _start_segment(self, yaw_deg: float, count_reset: bool) -> None:
        if count_reset:
            self.segment_id += 1
            self.segment_reset_count += 1
        else:
            # 新动作首次进入RUNNING时建立路径航向原点。后续自动分段只
            # 清局部位置，不能把已经建立的3°蟹行航向重新定义成0°。
            self.segment_yaw_origin_deg = yaw_deg
        self.local_x_mm = 0.0
        self.local_y_mm = 0.0
        self.local_yaw_deg = wrap_degrees(
            yaw_deg - self.segment_yaw_origin_deg
        )
        self.segment_distance_mm = 0.0
        self.segment_age_ms = 0
        self.previous_local_yaw_deg = self.local_yaw_deg
        self.observation_confirmation_count = 0
        self.last_observation_tick = None

    def _forward_velocity_mm_s(self, row: dict[str, int]) -> float:
        wheel_counts = [
            abs(row.get(f"s{index}", 0)) / 100.0 for index in range(1, 5)
        ]
        mean_counts = sum(wheel_counts) / 4.0
        velocity_magnitude_mm_s = (
            mean_counts
            / self.config.counts_per_mm
            / self.config.encoder_window_s
        )

        # SPD4的s1～s4是已归一化的速度幅值，倒车时仍为正。
        # 使用四路累计编码器的相邻帧增量判断前/后方向：
        # 前进原始符号为M1-/M2+/M3-/M4+，倒车则全部相反。
        encoder_keys = ("d1", "d2", "d3", "d4")
        if not all(key in row for key in encoder_keys):
            return velocity_magnitude_mm_s
        current_counts = tuple(row[key] for key in encoder_keys)
        if self.previous_encoder_counts is not None:
            deltas = tuple(
                current - previous
                for current, previous in zip(
                    current_counts, self.previous_encoder_counts
                )
            )
            normalized_forward_delta = (
                -deltas[0] + deltas[1] - deltas[2] + deltas[3]
            ) / 4.0
            if normalized_forward_delta > 0.5:
                self.last_motion_direction = 1.0
            elif normalized_forward_delta < -0.5:
                self.last_motion_direction = -1.0
        self.previous_encoder_counts = current_counts
        if velocity_magnitude_mm_s < 1.0:
            return 0.0
        return self.last_motion_direction * velocity_magnitude_mm_s

    @staticmethod
    def _diagnostics_healthy(row: dict[str, int]) -> bool:
        if row.get("state") != 2 or row.get("imu") != 2:
            return False
        return all(
            row.get(key, 0) == 0
            for key in ("i2c", "gap", "drop", "uerr", "inv1", "inv3")
        )

    def _observation_fresh(self, tick: int) -> bool:
        if self.last_observation_tick is None:
            return False
        age_ms = tick_delta_ms(tick, self.last_observation_tick)
        return age_ms <= self.config.observation_timeout_ms

    @staticmethod
    def _interpolate(lower: float, upper: float, ratio: float) -> float:
        return lower + (upper - lower) * ratio

    def _turn_model_envelope(
        self,
        velocity_mm_s: float,
        yaw_rate_deg_s: float,
    ) -> TurnModelEnvelope:
        """按旋转方向选择实测包络，未标定速度使用宽边界。"""

        if abs(yaw_rate_deg_s) < 1.0e-9:
            return TurnModelEnvelope(
                direction="straight",
                calibrated=False,
                nominal_beff_mm=0.0,
                beff_values_mm=(0.0,),
                distance_scale_values=(1.0,),
            )
        turning_left = yaw_rate_deg_s > 0.0
        direction = "left" if turning_left else "right"
        speed_mm_s = abs(velocity_mm_s)
        velocity_calibrated = (
            self.config.calibrated_velocity_minimum_mm_s
            <= speed_mm_s
            <= self.config.calibrated_velocity_maximum_mm_s
        )
        # 现有Mode 46/47/66～69全部是前进圆弧。倒车转向的轮胎
        # 拖滑和B_eff未标定，禁止直接套用前进锚点。
        if velocity_mm_s < 0.0:
            velocity_calibrated = False
        interpolation_ratio = clamp(
            (
                speed_mm_s - self.config.low_velocity_anchor_mm_s
            )
            / (
                self.config.medium_velocity_anchor_mm_s
                - self.config.low_velocity_anchor_mm_s
            ),
            0.0,
            1.0,
        )
        high_interpolation_ratio = clamp(
            (
                speed_mm_s - self.config.medium_velocity_anchor_mm_s
            )
            / (
                self.config.high_velocity_anchor_mm_s
                - self.config.medium_velocity_anchor_mm_s
            ),
            0.0,
            1.0,
        )
        if (
            velocity_calibrated
            and speed_mm_s > self.config.medium_velocity_anchor_mm_s
            and turning_left
        ):
            nominal_beff_mm = self._interpolate(
                self.config.medium_left_beff_nominal_mm,
                self.config.high_left_beff_nominal_mm,
                high_interpolation_ratio,
            )
            minimum_beff_mm = self._interpolate(
                self.config.medium_left_beff_minimum_mm,
                self.config.high_left_beff_minimum_mm,
                high_interpolation_ratio,
            )
            maximum_beff_mm = self._interpolate(
                self.config.medium_left_beff_maximum_mm,
                self.config.high_left_beff_maximum_mm,
                high_interpolation_ratio,
            )
            return TurnModelEnvelope(
                direction="left",
                calibrated=True,
                nominal_beff_mm=nominal_beff_mm,
                beff_values_mm=(
                    minimum_beff_mm,
                    nominal_beff_mm,
                    maximum_beff_mm,
                ),
                distance_scale_values=(
                    self._interpolate(
                        self.config.medium_left_distance_scale_minimum,
                        self.config.high_distance_scale_minimum,
                        high_interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.medium_left_distance_scale_nominal,
                        self.config.high_distance_scale_nominal,
                        high_interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.medium_left_distance_scale_maximum,
                        self.config.high_distance_scale_maximum,
                        high_interpolation_ratio,
                    ),
                ),
            )
        if (
            velocity_calibrated
            and speed_mm_s > self.config.medium_velocity_anchor_mm_s
        ):
            nominal_beff_mm = self._interpolate(
                self.config.medium_right_beff_nominal_mm,
                self.config.high_right_beff_nominal_mm,
                high_interpolation_ratio,
            )
            minimum_beff_mm = self._interpolate(
                self.config.medium_right_beff_minimum_mm,
                self.config.high_right_beff_minimum_mm,
                high_interpolation_ratio,
            )
            maximum_beff_mm = self._interpolate(
                self.config.medium_right_beff_maximum_mm,
                self.config.high_right_beff_maximum_mm,
                high_interpolation_ratio,
            )
            return TurnModelEnvelope(
                direction="right",
                calibrated=True,
                nominal_beff_mm=nominal_beff_mm,
                beff_values_mm=(
                    minimum_beff_mm,
                    nominal_beff_mm,
                    maximum_beff_mm,
                ),
                distance_scale_values=(
                    self._interpolate(
                        self.config.medium_right_distance_scale_minimum,
                        self.config.high_distance_scale_minimum,
                        high_interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.medium_right_distance_scale_nominal,
                        self.config.high_distance_scale_nominal,
                        high_interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.medium_right_distance_scale_maximum,
                        self.config.high_distance_scale_maximum,
                        high_interpolation_ratio,
                    ),
                ),
            )
        if velocity_calibrated and turning_left:
            nominal_beff_mm = self._interpolate(
                self.config.low_left_beff_nominal_mm,
                self.config.medium_left_beff_nominal_mm,
                interpolation_ratio,
            )
            minimum_beff_mm = self._interpolate(
                self.config.low_left_beff_minimum_mm,
                self.config.medium_left_beff_minimum_mm,
                interpolation_ratio,
            )
            maximum_beff_mm = self._interpolate(
                self.config.low_left_beff_maximum_mm,
                self.config.medium_left_beff_maximum_mm,
                interpolation_ratio,
            )
            return TurnModelEnvelope(
                direction="left",
                calibrated=True,
                nominal_beff_mm=nominal_beff_mm,
                beff_values_mm=(
                    minimum_beff_mm,
                    nominal_beff_mm,
                    maximum_beff_mm,
                ),
                distance_scale_values=(
                    self._interpolate(
                        self.config.low_distance_scale_minimum,
                        self.config.medium_left_distance_scale_minimum,
                        interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.low_distance_scale_nominal,
                        self.config.medium_left_distance_scale_nominal,
                        interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.low_distance_scale_maximum,
                        self.config.medium_left_distance_scale_maximum,
                        interpolation_ratio,
                    ),
                ),
            )
        if velocity_calibrated:
            nominal_beff_mm = self._interpolate(
                self.config.low_right_beff_nominal_mm,
                self.config.medium_right_beff_nominal_mm,
                interpolation_ratio,
            )
            minimum_beff_mm = self._interpolate(
                self.config.low_right_beff_minimum_mm,
                self.config.medium_right_beff_minimum_mm,
                interpolation_ratio,
            )
            maximum_beff_mm = self._interpolate(
                self.config.low_right_beff_maximum_mm,
                self.config.medium_right_beff_maximum_mm,
                interpolation_ratio,
            )
            return TurnModelEnvelope(
                direction="right",
                calibrated=True,
                nominal_beff_mm=nominal_beff_mm,
                beff_values_mm=(
                    minimum_beff_mm,
                    nominal_beff_mm,
                    maximum_beff_mm,
                ),
                distance_scale_values=(
                    self._interpolate(
                        self.config.low_distance_scale_minimum,
                        self.config.medium_right_distance_scale_minimum,
                        interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.low_distance_scale_nominal,
                        self.config.medium_right_distance_scale_nominal,
                        interpolation_ratio,
                    ),
                    self._interpolate(
                        self.config.low_distance_scale_maximum,
                        self.config.medium_right_distance_scale_maximum,
                        interpolation_ratio,
                    ),
                ),
            )

        # 未标定速度时以名义B_eff为基准，把yaw响应上下界
        # 换算成等价B_eff。这里只是安全包络，不是标定结果。
        nominal_beff_mm = (
            self.config.medium_left_beff_nominal_mm
            if turning_left
            else self.config.medium_right_beff_nominal_mm
        )
        minimum_beff_mm = (
            nominal_beff_mm / self.config.uncalibrated_yaw_response_maximum
        )
        maximum_beff_mm = (
            nominal_beff_mm / self.config.uncalibrated_yaw_response_minimum
        )
        return TurnModelEnvelope(
            direction=direction,
            calibrated=False,
            nominal_beff_mm=nominal_beff_mm,
            beff_values_mm=(
                minimum_beff_mm,
                nominal_beff_mm,
                maximum_beff_mm,
            ),
            distance_scale_values=(
                self.config.uncalibrated_distance_scale_minimum,
                1.0,
                self.config.uncalibrated_distance_scale_maximum,
            ),
        )

    def _apply_lateral_observation(
        self,
        tick: int,
        lateral_observation_mm: float | None,
        observation_tick: int | None,
    ) -> None:
        if lateral_observation_mm is None:
            return
        source_tick = tick if observation_tick is None else observation_tick
        age_ms = tick_delta_ms(tick, source_tick)
        if age_ms > self.config.observation_timeout_ms:
            return
        innovation_mm = lateral_observation_mm - self.local_y_mm
        innovation_mm = clamp(
            innovation_mm,
            -self.config.observation_innovation_limit_mm,
            self.config.observation_innovation_limit_mm,
        )
        self.local_y_mm += self.config.observation_filter_alpha * innovation_mm
        self.local_y_mm = clamp(
            self.local_y_mm,
            -self.config.local_position_limit_mm,
            self.config.local_position_limit_mm,
        )
        self.last_observation_tick = source_tick
        self.observation_confirmation_count = min(
            self.observation_confirmation_count + 1,
            self.config.observation_confirmation_samples,
        )

    def _predict_scenario_cost(
        self,
        velocity_mm_s: float,
        yaw_rate_deg_s: float,
        realized_yaw_rate_deg_s: float,
        distance_scale: float,
    ) -> float:
        predicted_y_mm = self.local_y_mm
        predicted_yaw_deg = self.local_yaw_deg
        cost = 0.0
        for _ in range(self.config.horizon_steps):
            predicted_yaw_deg = wrap_degrees(
                predicted_yaw_deg
                + realized_yaw_rate_deg_s * self.config.prediction_dt_s
            )
            travel_direction_deg = (
                predicted_yaw_deg + self.config.nominal_sideslip_deg
            )
            predicted_y_mm += (
                velocity_mm_s * distance_scale
                * math.sin(math.radians(travel_direction_deg))
                * self.config.prediction_dt_s
            )
            normalized_y = predicted_y_mm / self.config.lateral_position_scale_mm
            heading_error = wrap_degrees(
                self.config.nominal_heading_deg - predicted_yaw_deg
            )
            normalized_heading = heading_error / self.config.heading_scale_deg
            cost += self.config.lateral_weight * normalized_y**2
            cost += self.config.heading_weight * normalized_heading**2

        terminal_y = predicted_y_mm / self.config.lateral_position_scale_mm
        cost += self.config.terminal_lateral_weight * terminal_y**2
        cost += self.config.yaw_rate_weight * yaw_rate_deg_s**2
        velocity_change = (
            velocity_mm_s - self.previous_velocity_command_mm_s
        ) / self.config.maximum_velocity_mm_s
        cost += self.config.velocity_change_weight * velocity_change**2
        return cost

    def _predict_cost(
        self,
        velocity_mm_s: float,
        yaw_rate_deg_s: float,
    ) -> float:
        """使用包络中最差情形的代价，不只优化单一名义半径。"""

        if abs(yaw_rate_deg_s) < 1.0e-9:
            return self._predict_scenario_cost(
                velocity_mm_s, yaw_rate_deg_s, 0.0, 1.0
            )
        envelope = self._turn_model_envelope(
            velocity_mm_s, yaw_rate_deg_s
        )
        worst_cost = 0.0
        for beff_mm in envelope.beff_values_mm:
            realized_yaw_rate_deg_s = (
                yaw_rate_deg_s * envelope.nominal_beff_mm / beff_mm
            )
            for distance_scale in envelope.distance_scale_values:
                scenario_cost = self._predict_scenario_cost(
                    velocity_mm_s,
                    yaw_rate_deg_s,
                    realized_yaw_rate_deg_s,
                    distance_scale,
                )
                worst_cost = max(worst_cost, scenario_cost)
        return worst_cost

    def _velocity_limit_for_yaw_rate(self, yaw_rate_deg_s: float) -> float:
        """外轮持续饱和时降低转向速度，直线仍保留高速上限。"""

        if (
            abs(yaw_rate_deg_s)
            >= self.config.turning_yaw_rate_threshold_deg_s
        ):
            return self.config.maximum_turning_velocity_mm_s
        return self.config.maximum_velocity_mm_s

    def _optimize(self, forward_velocity_mm_s: float, dt_s: float) -> tuple[float, float, float]:
        motion_direction = -1.0 if forward_velocity_mm_s < -1.0 else 1.0
        nominal_speed = clamp(
            abs(forward_velocity_mm_s),
            self.config.minimum_velocity_mm_s,
            self.config.maximum_velocity_mm_s,
        )
        best_velocity = motion_direction * nominal_speed
        best_yaw_rate = 0.0
        best_cost = math.inf
        for ratio in self.config.velocity_candidate_ratios:
            candidate_yaw_rate = -self.config.yaw_rate_limit_deg_s
            while candidate_yaw_rate <= self.config.yaw_rate_limit_deg_s + 1.0e-9:
                velocity_limit = self._velocity_limit_for_yaw_rate(
                    candidate_yaw_rate
                )
                candidate_velocity = clamp(
                    nominal_speed * ratio,
                    self.config.minimum_velocity_mm_s,
                    velocity_limit,
                )
                candidate_velocity *= motion_direction
                cost = self._predict_cost(candidate_velocity, candidate_yaw_rate)
                if cost < best_cost:
                    best_cost = cost
                    best_velocity = candidate_velocity
                    best_yaw_rate = candidate_yaw_rate
                candidate_yaw_rate += self.config.yaw_rate_candidate_step_deg_s

        maximum_velocity_change = self.config.maximum_acceleration_mm_s2 * dt_s
        maximum_yaw_rate_change = (
            self.config.maximum_yaw_acceleration_deg_s2 * dt_s
        )
        velocity_command = self.previous_velocity_command_mm_s + clamp(
            best_velocity - self.previous_velocity_command_mm_s,
            -maximum_velocity_change,
            maximum_velocity_change,
        )
        yaw_rate_command = self.previous_yaw_rate_command_deg_s + clamp(
            best_yaw_rate - self.previous_yaw_rate_command_deg_s,
            -maximum_yaw_rate_change,
            maximum_yaw_rate_change,
        )
        velocity_command = clamp(
            velocity_command,
            -self.config.maximum_velocity_mm_s,
            self.config.maximum_velocity_mm_s,
        )
        yaw_rate_command = clamp(
            yaw_rate_command,
            -self.config.yaw_rate_limit_deg_s,
            self.config.yaw_rate_limit_deg_s,
        )
        self.previous_velocity_command_mm_s = velocity_command
        self.previous_yaw_rate_command_deg_s = yaw_rate_command
        return velocity_command, yaw_rate_command, best_cost

    def _output(
        self,
        forward_velocity_mm_s: float,
        velocity_command_mm_s: float,
        yaw_rate_command_deg_s: float,
        confidence: float,
        observation_fresh: bool,
        observation_gate_ready: bool,
        control_allowed: bool,
        shadow_active: bool,
        safe_stop_required: bool,
        reason: str,
        best_cost: float,
        model_envelope: TurnModelEnvelope | None = None,
    ) -> BoundedNmpcOutput:
        if model_envelope is None:
            model_envelope = self._turn_model_envelope(
                forward_velocity_mm_s, yaw_rate_command_deg_s
            )
        return BoundedNmpcOutput(
            segment_id=self.segment_id,
            local_x_mm=self.local_x_mm,
            local_y_mm=self.local_y_mm,
            local_yaw_deg=self.local_yaw_deg,
            total_distance_mm=self.total_distance_mm,
            forward_velocity_mm_s=forward_velocity_mm_s,
            recommended_velocity_mm_s=velocity_command_mm_s,
            recommended_yaw_rate_deg_s=yaw_rate_command_deg_s,
            confidence=confidence,
            lateral_observation_fresh=observation_fresh,
            observation_gate_ready=observation_gate_ready,
            control_allowed=control_allowed,
            shadow_active=shadow_active,
            safe_stop_required=safe_stop_required,
            segment_reset_count=self.segment_reset_count,
            frozen_reason=reason,
            best_cost=best_cost,
            turn_model_direction=model_envelope.direction,
            turn_model_calibrated=model_envelope.calibrated,
            beff_minimum_mm=min(model_envelope.beff_values_mm),
            beff_maximum_mm=max(model_envelope.beff_values_mm),
            distance_scale_minimum=min(model_envelope.distance_scale_values),
            distance_scale_maximum=max(model_envelope.distance_scale_values),
        )

    def update(
        self,
        row: dict[str, int],
        lateral_observation_mm: float | None = None,
        observation_tick: int | None = None,
    ) -> BoundedNmpcOutput:
        tick = row.get("tick", 0) & UINT32_MASK
        state = row.get("state", -1)
        # arel会在Mode 70等分段动作换向时重新置零，不能作为跨阶段
        # 连续航向积分。yaw是板载IMU的整次运行连续角度；历史/合成
        # 数据没有yaw字段时才回退到arel。
        yaw_deg = row.get("yaw", row.get("arel", 0)) / 1000.0
        forward_velocity_mm_s = self._forward_velocity_mm_s(row)

        if state != 2:
            self.previous_tick = tick
            self.previous_state = state
            self.previous_velocity_command_mm_s = 0.0
            self.previous_yaw_rate_command_deg_s = 0.0
            return self._output(
                forward_velocity_mm_s, 0.0, 0.0, 0.0, False, False, False,
                False, False, "not_running", 0.0
            )

        if self.previous_state != 2 or self.previous_tick is None:
            self._start_segment(yaw_deg, count_reset=self.previous_state == 2)
            self.previous_tick = tick
            self.previous_state = state
            self.previous_velocity_command_mm_s = forward_velocity_mm_s
            self.previous_yaw_rate_command_deg_s = 0.0
            return self._output(
                forward_velocity_mm_s,
                forward_velocity_mm_s,
                0.0,
                self.config.model_only_confidence,
                False,
                False,
                False,
                True,
                False,
                "segment_start",
                0.0,
            )

        delta_ms = tick_delta_ms(tick, self.previous_tick)
        self.previous_tick = tick
        self.previous_state = state
        if (
            delta_ms < self.config.minimum_tick_delta_ms
            or delta_ms > self.config.maximum_tick_delta_ms
        ):
            self._start_segment(yaw_deg, count_reset=True)
            self.previous_velocity_command_mm_s = 0.0
            self.previous_yaw_rate_command_deg_s = 0.0
            return self._output(
                forward_velocity_mm_s, 0.0, 0.0, 0.0, False, False, False,
                False, True, "telemetry_gap", 0.0
            )

        if not self._diagnostics_healthy(row):
            self.previous_velocity_command_mm_s = 0.0
            self.previous_yaw_rate_command_deg_s = 0.0
            return self._output(
                forward_velocity_mm_s, 0.0, 0.0, 0.0, False, False, False,
                False, True, "diagnostic_fault", 0.0
            )

        dt_s = delta_ms / 1000.0
        self.local_yaw_deg = wrap_degrees(yaw_deg - self.segment_yaw_origin_deg)
        yaw_mid_deg = wrap_degrees(
            (self.previous_local_yaw_deg + self.local_yaw_deg) * 0.5
        )
        travel_direction_deg = yaw_mid_deg + self.config.nominal_sideslip_deg
        distance_mm = forward_velocity_mm_s * dt_s
        self.local_x_mm += distance_mm * math.cos(math.radians(travel_direction_deg))
        self.local_y_mm += distance_mm * math.sin(math.radians(travel_direction_deg))
        self.local_x_mm = clamp(
            self.local_x_mm,
            -self.config.local_position_limit_mm,
            self.config.local_position_limit_mm,
        )
        self.local_y_mm = clamp(
            self.local_y_mm,
            -self.config.local_position_limit_mm,
            self.config.local_position_limit_mm,
        )
        self.previous_local_yaw_deg = self.local_yaw_deg
        self.segment_distance_mm += abs(distance_mm)
        self.segment_age_ms += delta_ms
        self.total_distance_mm = clamp(
            self.total_distance_mm + abs(distance_mm),
            0.0,
            self.config.total_distance_limit_mm,
        )

        self._apply_lateral_observation(
            tick, lateral_observation_mm, observation_tick
        )
        observation_fresh = self._observation_fresh(tick)
        if not observation_fresh:
            self.observation_confirmation_count = 0

        if (
            self.segment_age_ms >= self.config.segment_maximum_ms
            or self.segment_distance_mm >= self.config.segment_maximum_distance_mm
        ):
            self._start_segment(yaw_deg, count_reset=True)
            observation_fresh = False

        velocity_command, yaw_rate_command, best_cost = self._optimize(
            forward_velocity_mm_s, dt_s
        )
        confidence = (
            1.0 if observation_fresh else self.config.model_only_confidence
        )
        observation_confirmed = (
            self.observation_confirmation_count
            >= self.config.observation_confirmation_samples
        )
        model_envelope = self._turn_model_envelope(
            velocity_command, yaw_rate_command
        )
        if not model_envelope.calibrated:
            confidence = min(confidence, self.config.model_only_confidence)
        observation_gate_ready = (
            observation_fresh
            and observation_confirmed
            and confidence >= self.config.control_confidence_threshold
        )
        # 本模块是纯计算shadow，即使观测门控条件齐全也不授予
        # 控制权。正式接管需要另建已完成V1协议、看门狗和安全
        # 评审的执行模块，不能通过修改运行参数开启。
        control_allowed = False
        if observation_gate_ready:
            reason = "shadow_authority_disabled"
        else:
            reason = "no_lateral_observation"
        return self._output(
            forward_velocity_mm_s,
            velocity_command,
            yaw_rate_command,
            confidence,
            observation_fresh,
            observation_gate_ready,
            control_allowed,
            True,
            False,
            reason,
            best_cost,
            model_envelope,
        )
