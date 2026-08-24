#!/usr/bin/env python3
"""Mode72 V1主动链路分阶段验收器；默认只发送零速度。"""

import argparse
from dataclasses import dataclass
import random
import statistics
import struct
import time

from processed_imu_yaw import ProcessedImuYawEstimator
from pathlib import Path

FORWARD_MM_S = 80
LEFT_ARC_DDEG_S = 10
RIGHT_ARC_DDEG_S = -10
GROUND_LINEAR_MM_S = 100
GROUND_ARC_DDEG_S = 50
MOTION_DELAY_S = 1.0
ELEVATED_MOTION_DURATION_S = 1.0
GROUND_STRAIGHT_DURATION_S = 2.0
GROUND_ARC_DURATION_S = 3.0
NORMAL_STOP_SETTLE_S = 1.0
S_CURVE_COMBINED_DURATION_S = 4.0
S_CURVE_COMBINED_PHASE_S = 0.8
GROUND_MODEL_ID_PHASE_S = 2.0
GROUND_MODEL_ID_SPEEDS_MM_S = (100, 200, 300, 200, 100)
GROUND_MODEL_ID_DURATION_S = (
    GROUND_MODEL_ID_PHASE_S * len(GROUND_MODEL_ID_SPEEDS_MM_S)
)
GROUND_DISTANCE_4M_TIMEOUT_S = 25.0
GROUND_DISTANCE_4M_TARGET_MM = 4000
GROUND_DISTANCE_4M_MAXIMUM_SPEED_MM_S = 300
COUNTS_PER_MM = 7.067
COMPENSATION_HEADING_START_DEG = 2.0
COMPENSATION_BASE_HEADING_END_DEG = 3.5
COMPENSATION_INTEGRAL_TRIM_MAX_DEG = 0.5
COMPENSATION_RAMP_START_MM = 1000.0
COMPENSATION_RAMP_END_MM = 3000.0
COMPENSATION_HEADING_KP = 1.5
COMPENSATION_MAX_YAW_RATE_DEG_S = 2.0
COMPENSATION_TELEMETRY_TIMEOUT_S = 0.30
COMPENSATION_OBSERVER_DELAY_S = 3.0
COMPENSATION_ACCEL_FILTER_ALPHA = 0.12
COMPENSATION_ACCEL_DEADZONE_MG = 8.0
COMPENSATION_RUNNING_BIAS_ALPHA = 0.013
COMPENSATION_RUNNING_BIAS_LIMIT_MG = 120.0
COMPENSATION_VELOCITY_LEAK_TIME_S = 0.8
COMPENSATION_VELOCITY_LIMIT_MM_S = 30.0
COMPENSATION_RIGHT_SLIP_THRESHOLD_MM_S = 12.0
COMPENSATION_CONFIRMATION_S = 0.5
COMPENSATION_TRIM_GAIN_DEG_S_PER_MM_S = 0.02
COMPENSATION_TRIM_SLEW_DEG_S = 0.4
COMPENSATION_TRIM_FREEZE_PROGRESS_MM = 3500.0
GRAVITY_MM_S2 = 9806.65


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def wrap_degrees(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg <= -180.0:
        angle_deg += 360.0
    return angle_deg


@dataclass(frozen=True)
class HeadingCompensationOutput:
    progress_mm: float
    base_heading_deg: float
    integral_trim_deg: float
    target_heading_deg: float
    relative_yaw_deg: float
    yaw_error_deg: float
    lateral_residual_mg: float
    lateral_velocity_mm_s: float
    right_slip_confirmation_ms: int
    angular_ddeg_s: int
    healthy: bool


class BoundedDistanceHeadingCompensator:
    """进度基线加单向、短记忆、有上限的横向积分修正。

    旧观测器曾把错误方向用于减角。本实现即使IMU方向判断错误，也
    不能降低进度基线；积分修正只能从0增加到0.5°，总目标不超过4°。
    hbase/htrim只是执行层抵消量，禁止写入NMPC位姿、参考航向、
    B_eff或侧滑状态；NMPC只能使用真实IMU yaw、编码器和外部观测。
    """

    def __init__(self, row: dict[str, str], stationary_acx_samples: list[int]) -> None:
        if len(stationary_acx_samples) < 5:
            raise ValueError("至少需5帧静止acx样本")
        self.start_yaw_mdeg = self._integer(row, "yaw")
        self.start_counts = tuple(
            self._integer(row, f"d{wheel}") for wheel in range(1, 5)
        )
        self.last_counts = self.start_counts
        self.last_tick_ms = self._integer(row, "tick")
        self.lateral_bias_mg = float(statistics.median(stationary_acx_samples))
        self.filtered_residual_mg = 0.0
        self.lateral_velocity_mm_s = 0.0
        self.right_slip_confirmation_s = 0.0
        self.integral_trim_deg = 0.0
        self.observer_elapsed_s = 0.0

    @staticmethod
    def _integer(row: dict[str, str], key: str) -> int:
        return int(row[key], 0)

    @classmethod
    def telemetry_healthy(cls, row: dict[str, str]) -> bool:
        required = ("tick", "yaw", "yrf", "acx", "d1", "d2", "d3", "d4")
        if not all(key in row for key in required):
            return False
        try:
            if cls._integer(row, "state") != 2:
                return False
            if cls._integer(row, "mode") != 72:
                return False
            if cls._integer(row, "phase") != 340:
                return False
            if cls._integer(row, "imu") != 2:
                return False
            if cls._integer(row, "link") != 1:
                return False
            if cls._integer(row, "lfault") != 0:
                return False
            return all(
                cls._integer(row, key) == 0
                for key in ("rxbad", "i2c", "gap", "drop", "uerr", "inv1", "inv3")
            )
        except (KeyError, ValueError):
            return False

    @staticmethod
    def base_heading_deg(progress_mm: float) -> float:
        if progress_mm <= COMPENSATION_RAMP_START_MM:
            return COMPENSATION_HEADING_START_DEG
        if progress_mm >= COMPENSATION_RAMP_END_MM:
            return COMPENSATION_BASE_HEADING_END_DEG
        ratio = (
            (progress_mm - COMPENSATION_RAMP_START_MM)
            / (COMPENSATION_RAMP_END_MM - COMPENSATION_RAMP_START_MM)
        )
        return COMPENSATION_HEADING_START_DEG + ratio * (
            COMPENSATION_BASE_HEADING_END_DEG - COMPENSATION_HEADING_START_DEG
        )

    def _update_lateral_integrator(
        self, row: dict[str, str], counts: tuple[int, ...], progress_mm: float
    ) -> None:
        tick_ms = self._integer(row, "tick")
        elapsed_ms = (tick_ms - self.last_tick_ms) & 0xFFFFFFFF
        if elapsed_ms == 0:
            return
        dt_s = elapsed_ms / 1000.0
        if dt_s > COMPENSATION_TELEMETRY_TIMEOUT_S:
            raise ValueError("IMU积分时间间隔过大")

        count_steps = tuple(
            current - previous for current, previous in zip(counts, self.last_counts)
        )
        forward_counts = (
            -count_steps[0] + count_steps[1] - count_steps[2] + count_steps[3]
        ) / 4.0
        forward_speed_mm_s = forward_counts / COUNTS_PER_MM / dt_s
        yaw_rate_rad_s = (self._integer(row, "yrf") / 1000.0) * 0.0174532925
        centripetal_mg = (
            forward_speed_mm_s * yaw_rate_rad_s * 1000.0 / GRAVITY_MM_S2
        )
        acceleration_without_centripetal_mg = (
            self._integer(row, "acx") - centripetal_mg
        )

        bias_error_mg = acceleration_without_centripetal_mg - self.lateral_bias_mg
        if abs(bias_error_mg) <= COMPENSATION_RUNNING_BIAS_LIMIT_MG:
            self.lateral_bias_mg += COMPENSATION_RUNNING_BIAS_ALPHA * bias_error_mg
        residual_mg = acceleration_without_centripetal_mg - self.lateral_bias_mg
        self.filtered_residual_mg += COMPENSATION_ACCEL_FILTER_ALPHA * (
            residual_mg - self.filtered_residual_mg
        )

        corrected_mg = self.filtered_residual_mg
        if abs(corrected_mg) <= COMPENSATION_ACCEL_DEADZONE_MG:
            corrected_mg = 0.0
        elif corrected_mg > 0.0:
            corrected_mg -= COMPENSATION_ACCEL_DEADZONE_MG
        else:
            corrected_mg += COMPENSATION_ACCEL_DEADZONE_MG

        self.observer_elapsed_s += dt_s
        adaptation_allowed = (
            self.observer_elapsed_s >= COMPENSATION_OBSERVER_DELAY_S
            and progress_mm < COMPENSATION_TRIM_FREEZE_PROGRESS_MM
        )
        if adaptation_allowed:
            leak_fraction = clamp(
                dt_s / COMPENSATION_VELOCITY_LEAK_TIME_S, 0.0, 1.0
            )
            self.lateral_velocity_mm_s *= 1.0 - leak_fraction
            self.lateral_velocity_mm_s += (
                corrected_mg * (GRAVITY_MM_S2 / 1000.0) * dt_s
            )
            self.lateral_velocity_mm_s = clamp(
                self.lateral_velocity_mm_s,
                -COMPENSATION_VELOCITY_LIMIT_MM_S,
                COMPENSATION_VELOCITY_LIMIT_MM_S,
            )
            if self.lateral_velocity_mm_s < -COMPENSATION_RIGHT_SLIP_THRESHOLD_MM_S:
                self.right_slip_confirmation_s = min(
                    COMPENSATION_CONFIRMATION_S,
                    self.right_slip_confirmation_s + dt_s,
                )
            else:
                self.right_slip_confirmation_s = 0.0
            if self.right_slip_confirmation_s >= COMPENSATION_CONFIRMATION_S:
                slip_excess = (
                    -self.lateral_velocity_mm_s
                    - COMPENSATION_RIGHT_SLIP_THRESHOLD_MM_S
                )
                trim_rate = min(
                    COMPENSATION_TRIM_SLEW_DEG_S,
                    COMPENSATION_TRIM_GAIN_DEG_S_PER_MM_S * slip_excess,
                )
                self.integral_trim_deg = min(
                    COMPENSATION_INTEGRAL_TRIM_MAX_DEG,
                    self.integral_trim_deg + trim_rate * dt_s,
                )
        else:
            self.lateral_velocity_mm_s = 0.0
            self.right_slip_confirmation_s = 0.0

        self.last_tick_ms = tick_ms
        self.last_counts = counts

    def update(self, row: dict[str, str]) -> HeadingCompensationOutput:
        if not self.telemetry_healthy(row):
            return HeadingCompensationOutput(
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, False
            )
        counts = tuple(self._integer(row, f"d{wheel}") for wheel in range(1, 5))
        deltas = tuple(current - start for current, start in zip(counts, self.start_counts))
        forward_counts = (-deltas[0] + deltas[1] - deltas[2] + deltas[3]) / 4.0
        progress_mm = max(0.0, forward_counts / COUNTS_PER_MM)
        try:
            self._update_lateral_integrator(row, counts, progress_mm)
        except ValueError:
            return HeadingCompensationOutput(
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, False
            )
        base_heading_deg = self.base_heading_deg(progress_mm)
        target_heading_deg = min(4.0, base_heading_deg + self.integral_trim_deg)
        relative_yaw_deg = wrap_degrees(
            (self._integer(row, "yaw") - self.start_yaw_mdeg) / 1000.0
        )
        yaw_error_deg = wrap_degrees(target_heading_deg - relative_yaw_deg)
        yaw_rate_deg_s = clamp(
            COMPENSATION_HEADING_KP * yaw_error_deg,
            -COMPENSATION_MAX_YAW_RATE_DEG_S,
            COMPENSATION_MAX_YAW_RATE_DEG_S,
        )
        return HeadingCompensationOutput(
            progress_mm,
            base_heading_deg,
            self.integral_trim_deg,
            target_heading_deg,
            relative_yaw_deg,
            yaw_error_deg,
            self.filtered_residual_mg,
            self.lateral_velocity_mm_s,
            round(self.right_slip_confirmation_s * 1000.0),
            int(round(yaw_rate_deg_s * 10.0)),
            True,
        )


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(sequence: int, message_id: int, payload: bytes) -> bytes:
    if len(payload) > 8:
        raise ValueError("V1 payload cannot exceed 8 bytes")
    body = bytes((0xA5, 0x5A, 0x01, sequence & 0xFF, message_id, len(payload)))
    body += payload.ljust(8, b"\x00")
    return body + struct.pack("<H", crc16_ccitt_false(body))


def heartbeat_frame(sequence: int, boot_id: int, uptime_ms: int) -> bytes:
    payload = struct.pack("<I H B B", uptime_ms & 0xFFFFFFFF, boot_id, 2, 0)
    return build_frame(sequence, 0x01, payload)


def velocity_frame(sequence: int, linear_mm_s: int, angular_ddeg_s: int) -> bytes:
    payload = struct.pack("<h h B B H", linear_mm_s, angular_ddeg_s, 0, 0, 0)
    return build_frame(sequence, 0x10, payload)


def distance_move_frame(
    sequence: int,
    motion_id: int,
    distance_mm: int,
    maximum_speed_mm_s: int,
) -> bytes:
    """构造STM32本地编码器定距离动作；重复同一motion_id不会重置起点。"""
    if not 1 <= motion_id <= 0xFFFF:
        raise ValueError("motion_id必须为1..65535")
    if not 1 <= distance_mm <= 4000:
        raise ValueError("distance_mm必须为1..4000")
    if not 80 <= maximum_speed_mm_s <= 300:
        raise ValueError("maximum_speed_mm_s必须为80..300")
    payload = struct.pack(
        "<H H H B B", motion_id, distance_mm, maximum_speed_mm_s, 0, 0
    )
    return build_frame(sequence, 0x13, payload)


def parse_spd4(line: str) -> dict[str, str]:
    if not line.startswith("SPD4,"):
        return {}
    fields = {}
    for item in line.strip().split(",")[1:]:
        if "=" in item:
            key, value = item.split("=", 1)
            fields[key] = value
    return fields


def stage_motion_duration(stage: str) -> float:
    if stage == "zero":
        return 0.0
    if stage in ("straight", "left-arc", "right-arc"):
        return ELEVATED_MOTION_DURATION_S
    if stage == "scurve-combined":
        return S_CURVE_COMBINED_DURATION_S
    if stage == "ground-straight":
        return GROUND_STRAIGHT_DURATION_S
    if stage == "ground-model-id-straight":
        return GROUND_MODEL_ID_DURATION_S
    if stage == "ground-distance-4m":
        return GROUND_DISTANCE_4M_TIMEOUT_S
    if stage == "ground-single-left-30":
        return 12.0
    if stage == "ground-button-straight-turn":
        return 60.0
    if stage in ("ground-left-arc", "ground-right-arc"):
        return GROUND_ARC_DURATION_S
    raise ValueError(f"未知测试阶段：{stage}")


def stage_velocity_command(
    stage: str, now: float, motion_started_at: float | None
) -> tuple[int, int]:
    """返回当前验收阶段的线速度mm/s和角速度0.1°/s。"""
    if stage == "zero" or motion_started_at is None:
        return 0, 0
    if stage == "ground-distance-4m":
        # 该阶段由DISTANCE_MOVE_CMD驱动，禁止退回定时速度命令。
        return 0, 0
    if stage in ("ground-single-left-30", "ground-button-straight-turn"):
        # STM32本地闭合距离/角度；RDK只维持新鲜零速帧和安全看门狗。
        return 0, 0
    motion_ends_at = motion_started_at + stage_motion_duration(stage)
    if not motion_started_at <= now < motion_ends_at:
        return 0, 0
    if stage == "straight":
        return FORWARD_MM_S, 0
    if stage == "left-arc":
        return FORWARD_MM_S, LEFT_ARC_DDEG_S
    if stage == "right-arc":
        return FORWARD_MM_S, RIGHT_ARC_DDEG_S
    if stage == "scurve-combined":
        elapsed = now - motion_started_at
        # 单元测试和实际monotonic浮点时间在0.8秒边界可能略小一个ulp；
        # 加1 ns只消除表示误差，不改变50 ms发帧周期下的动作时长。
        phase = int((elapsed + 1e-9) / S_CURVE_COMBINED_PHASE_S)
        if phase == 0:
            return GROUND_LINEAR_MM_S, 0
        if phase == 1:
            return GROUND_LINEAR_MM_S, GROUND_ARC_DDEG_S
        if phase == 2:
            return GROUND_LINEAR_MM_S, 0
        if phase == 3:
            return GROUND_LINEAR_MM_S, -GROUND_ARC_DDEG_S
        return GROUND_LINEAR_MM_S, 0
    if stage == "ground-straight":
        return GROUND_LINEAR_MM_S, 0
    if stage == "ground-model-id-straight":
        elapsed = now - motion_started_at
        phase = int((elapsed + 1e-9) / GROUND_MODEL_ID_PHASE_S)
        return GROUND_MODEL_ID_SPEEDS_MM_S[phase], 0
    if stage == "ground-left-arc":
        return GROUND_LINEAR_MM_S, GROUND_ARC_DDEG_S
    if stage == "ground-right-arc":
        return GROUND_LINEAR_MM_S, -GROUND_ARC_DDEG_S
    raise ValueError(f"未知测试阶段：{stage}")


def extended_stage_deadline(
    initial_deadline: float, motion_started_at: float, motion_duration: float
) -> float:
    """PB3即使按得较晚，也保证动作后至少1秒合法零速S曲线停车。"""
    normal_stop_deadline = motion_started_at + motion_duration + NORMAL_STOP_SETTLE_S
    return max(initial_deadline, normal_stop_deadline)


def service_motion_deadline(running_seen_at: float, duration: float) -> float:
    """开机服务在STM32真正进入RUNNING后才开始计算测试超时。"""
    return running_seen_at + duration


def main() -> int:
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--stage",
        choices=(
            "zero",
            "straight",
            "left-arc",
            "right-arc",
            "scurve-combined",
            "ground-straight",
            "ground-distance-4m",
            "ground-single-left-30",
            "ground-button-straight-turn",
            "ground-model-id-straight",
            "ground-left-arc",
            "ground-right-arc",
        ),
        default="zero",
    )
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--permit-motion", action="store_true")
    parser.add_argument(
        "--service-mode",
        action="store_true",
        help="RDK开机常驻：第二次PB3使STM32进入RUNNING后才启动超时",
    )
    parser.add_argument(
        "--repeat",
        action="store_true",
        help="正常完成后保持同一RDK链路，等待下一轮双PB3；故障不重启",
    )
    parser.add_argument("--log", type=Path, default=Path("/home/sunrise/mode72_v1_active.log"))
    args = parser.parse_args()
    if args.stage != "zero" and not args.permit_motion:
        parser.error("非零运动阶段必须显式增加 --permit-motion")
    if args.service_mode and args.stage not in (
        "ground-distance-4m",
        "ground-single-left-30",
        "ground-button-straight-turn",
    ):
        parser.error("--service-mode只允许固定距离或固定单侧转向阶段")
    if args.repeat and not (
        args.service_mode
        and args.stage in ("ground-single-left-30", "ground-button-straight-turn")
    ):
        parser.error("--repeat只允许Mode74或Mode75常驻按钮服务")
    motion_duration = stage_motion_duration(args.stage)
    minimum_duration = max(3.0, MOTION_DELAY_S + motion_duration + NORMAL_STOP_SETTLE_S)
    if args.duration < minimum_duration:
        parser.error(f"该阶段--duration不得小于{minimum_duration:.1f}秒")

    boot_id = random.SystemRandom().randrange(1, 65536)
    motion_id = random.SystemRandom().randrange(1, 65536)
    sequence = 0
    started = time.monotonic()
    stage_deadline = float("inf") if args.service_mode else started + args.duration
    next_heartbeat = started
    next_velocity = started
    running_seen_at = None
    motion_started_at = None
    motion_announced = False
    motion_completed_announced = False
    stage_completed = False
    completion_latched = False
    service_running_seen = False
    fault_wait_latched = False
    selected_action: str | None = None
    last_model_id_speed: int | None = None
    latest_fields: dict[str, str] = {}
    latest_fields_received_at: float | None = None
    processed_yaw_estimator = ProcessedImuYawEstimator()
    last_processed_yaw_tick = ""
    last_state = "?"
    if args.stage == "ground-button-straight-turn":
        print(
            "Mode75常驻按钮链路已启动；PB3校准，三响后PB3直线4m、"
            "PB4执行2m-左转90度-2m并原路倒车返回。"
            "PB3/PB4运行中不停车，PB5急停。Ctrl+C随时停止发送。"
        )
    elif args.stage == "ground-single-left-30":
        print(
            "Mode74常驻左转链路已启动；第一次PB3校准，三响后第二次PB3启动。"
            "Ctrl+C随时停止发送。"
        )
    elif args.stage.startswith("ground-"):
        print("Mode72落地链路已启动；确认前方空旷并准备PB3，再按PB3。Ctrl+C随时停止发送。")
    else:
        print("Mode72链路已启动；先确认四轮牢固架空，再按PB3。Ctrl+C随时停止发送。")
    print(
        f"stage={args.stage}, boot_id={boot_id}, motion_id={motion_id}, "
        f"log={args.log}"
    )

    # 常驻服务重启时保留此前实车记录；人工单次测试仍生成一份全新日志。
    log_mode = "a" if args.service_mode else "w"
    with serial.Serial(args.port, args.baud, timeout=0.02) as uart, args.log.open(
        log_mode, encoding="utf-8", buffering=1
    ) as log_file:
        try:
            while time.monotonic() < stage_deadline:
                now = time.monotonic()
                uptime_ms = int((now - started) * 1000)
                if now >= next_heartbeat:
                    uart.write(heartbeat_frame(sequence, boot_id, uptime_ms))
                    sequence = (sequence + 1) & 0xFF
                    next_heartbeat += 0.1

                if args.stage != "zero" and running_seen_at is not None:
                    if motion_started_at is None:
                        motion_started_at = now + MOTION_DELAY_S
                        stage_deadline = extended_stage_deadline(
                            stage_deadline, motion_started_at, motion_duration
                        )
                linear, angular = stage_velocity_command(
                    args.stage, now, motion_started_at
                )
                distance_requested = (
                    (
                        args.stage == "ground-distance-4m"
                        or (
                            args.stage == "ground-button-straight-turn"
                            and selected_action == "straight"
                        )
                    )
                    and motion_started_at is not None
                    and now >= motion_started_at
                )
                if (linear != 0 or distance_requested) and not motion_announced:
                    if distance_requested:
                        print(
                            "开始STM32本地编码器定距离："
                            f"distance={GROUND_DISTANCE_4M_TARGET_MM} mm, "
                            f"maximum_speed={GROUND_DISTANCE_4M_MAXIMUM_SPEED_MM_S} mm/s, "
                            f"motion_id={motion_id}"
                        )
                    else:
                        print(
                            f"开始{motion_duration:.1f}秒动作：linear={linear} mm/s, "
                            f"angular={angular / 10.0:+.1f} deg/s"
                        )
                    motion_announced = True
                if (
                    args.stage == "ground-model-id-straight"
                    and linear != 0
                    and linear != last_model_id_speed
                ):
                    print(f"辨识速度段：{linear} mm/s")
                    last_model_id_speed = linear
                if (
                    motion_announced
                    and not motion_completed_announced
                    and linear == 0
                    and motion_started_at is not None
                    and now >= motion_started_at + motion_duration
                ):
                    print("动作窗口已结束；继续发送零速度至少1秒，完成正常S曲线停车。")
                    motion_completed_announced = True
                if now >= next_velocity:
                    if distance_requested:
                        uart.write(
                            distance_move_frame(
                                sequence,
                                motion_id,
                                GROUND_DISTANCE_4M_TARGET_MM,
                                GROUND_DISTANCE_4M_MAXIMUM_SPEED_MM_S,
                            )
                        )
                    else:
                        uart.write(velocity_frame(sequence, linear, angular))
                    sequence = (sequence + 1) & 0xFF
                    next_velocity += 0.05

                raw = uart.readline()
                if raw:
                    line = raw.decode("ascii", errors="replace").strip()
                    log_file.write(line + "\n")
                    fields = parse_spd4(line)
                    if fields:
                        latest_fields = fields
                        latest_fields_received_at = now
                        if fields.get("tick", "") != last_processed_yaw_tick:
                            last_processed_yaw_tick = fields.get("tick", "")
                            processed_yaw = processed_yaw_estimator.update(fields)
                            log_file.write(
                                "RDKYAW,"
                                f"tick={last_processed_yaw_tick},"
                                f"raw={round(processed_yaw.raw_window_rate_deg_s * 1000)},"
                                f"filt={round(processed_yaw.filtered_rate_deg_s * 1000)},"
                                f"bias={round(processed_yaw.bias_deg_s * 1000)},"
                                f"rate={round(processed_yaw.corrected_rate_deg_s * 1000)},"
                                f"yaw={round(processed_yaw.relative_yaw_deg * 1000)},"
                                f"wm={round(processed_yaw.wheel_mismatch_ratio * 10000)},"
                                f"adapt={int(processed_yaw.adaptation_allowed)},"
                                f"reason={processed_yaw.adaptation_reason},"
                                f"conf={round(processed_yaw.confidence * 1000)},"
                                f"pidok={int(processed_yaw.pid_state_usable)},"
                                "poseok=0\n"
                            )
                        state = fields.get("state", "?")
                        if (
                            args.repeat
                            and args.service_mode
                            and state not in ("0", "1", "2", "3", "?")
                            and not fault_wait_latched
                        ):
                            # STM32故障保持锁存；RDK只继续发送安全零速和心跳，
                            # 等人工处理并复位，不自动恢复电机。服务自身不得因
                            # 本轮动作超时退出，否则下一次上电PB3/PB4会无响应。
                            stage_deadline = float("inf")
                            service_running_seen = False
                            running_seen_at = None
                            motion_started_at = None
                            motion_announced = False
                            motion_completed_announced = False
                            selected_action = None
                            fault_wait_latched = True
                            print(
                                f"检测到STM32锁存状态state={state}；常驻服务继续运行，"
                                "排除故障并复位STM32后可重新校准。"
                            )
                        if state in ("0", "1") and fault_wait_latched:
                            fault_wait_latched = False
                        if state == "1" and running_seen_at is None:
                            print("检测到state=1；IMU校准和RDK链路已就绪，等待第二次PB3。")
                        if (
                            args.service_mode
                            and state == "2"
                            and not service_running_seen
                        ):
                            if args.stage == "ground-button-straight-turn":
                                action = fields.get("act", "0")
                                phase = fields.get("phase", "0")
                                if action == "1" or phase in ("340", "341"):
                                    selected_action = "straight"
                                    motion_id = random.SystemRandom().randrange(1, 65536)
                                    print(
                                        "检测到PB3直线选择；准备下发新的4m距离动作，"
                                        f"motion_id={motion_id}。"
                                    )
                                elif action == "2" or phase == "350":
                                    selected_action = "route"
                                    print(
                                        "检测到PB4路线选择；STM32本地执行2m L形路线并原路返回。"
                                    )
                                else:
                                    continue
                            service_running_seen = True
                            running_seen_at = now
                            stage_deadline = service_motion_deadline(now, args.duration)
                            print("检测到state=2；第二次PB3已启动动作。")
                        if (
                            args.stage == "ground-distance-4m"
                            or (
                                args.stage == "ground-button-straight-turn"
                                and selected_action == "straight"
                            )
                        ) and state == "3":
                            print(
                                "STM32编码器距离闭环正常完成："
                                f"dtgt={fields.get('dtgt')} "
                                f"dprog={fields.get('dprog')} "
                                f"drem={fields.get('drem')}"
                            )
                            stage_completed = True
                            if (
                                args.stage == "ground-button-straight-turn"
                                and not completion_latched
                            ):
                                completion_latched = True
                                if args.repeat:
                                    stage_deadline = float("inf")
                                    service_running_seen = False
                                    running_seen_at = None
                                    motion_started_at = None
                                    motion_announced = False
                                    motion_completed_announced = False
                                    selected_action = None
                                    print(
                                        "本轮日志已保存；按PB3重新校准，三响后再用PB3/PB4选择动作。"
                                    )
                        if (
                            (
                                args.stage == "ground-single-left-30"
                                or (
                                    args.stage == "ground-button-straight-turn"
                                    and selected_action == "route"
                                )
                            )
                            and state == "3"
                            and not completion_latched
                        ):
                            if selected_action == "route":
                                print(
                                    "STM32 PB4 L形往返路线正常完成："
                                    f"phase={fields.get('phase')} "
                                    f"distance={fields.get('dprog')}/"
                                    f"{fields.get('dtgt')} "
                                    f"angle={fields.get('arel')}"
                                )
                            else:
                                print(
                                    "STM32单侧左转角度闭环正常完成："
                                    f"angle={fields.get('arel')} "
                                    f"target={fields.get('atgt')}"
                                )
                            stage_completed = True
                            completion_latched = True
                            if args.repeat:
                                stage_deadline = float("inf")
                                service_running_seen = False
                                running_seen_at = None
                                motion_started_at = None
                                motion_announced = False
                                motion_completed_announced = False
                                selected_action = None
                                print(
                                    "本轮日志已保存；按PB3重新校准，三响后再用PB3/PB4选择动作。"
                                )
                        if state != "3" and completion_latched:
                            completion_latched = False
                        if state != last_state or fields.get("lfault", "0") != "0":
                            print(
                                f"state={state} phase={fields.get('phase')} link={fields.get('link')} "
                                f"vreq={fields.get('vreq')} wreq={fields.get('wreq')} "
                                f"lfault={fields.get('lfault')} pwm="
                                f"{fields.get('p1')}/{fields.get('p2')}/{fields.get('p3')}/{fields.get('p4')}"
                            )
                            last_state = state
                if stage_completed:
                    if args.repeat:
                        stage_completed = False
                    else:
                        break
            if stage_completed:
                print("动作已由STM32本地闭环正常停车；RDK没有用定时冒充完成条件。")
            else:
                print("停止发送速度帧，继续保留心跳并监听1秒，验证200 ms运动看门狗……")
            if stage_completed:
                watchdog_deadline = time.monotonic()
            else:
                watchdog_deadline = time.monotonic() + 1.0
            while time.monotonic() < watchdog_deadline:
                now = time.monotonic()
                if now >= next_heartbeat:
                    uptime_ms = int((now - started) * 1000)
                    uart.write(heartbeat_frame(sequence, boot_id, uptime_ms))
                    sequence = (sequence + 1) & 0xFF
                    next_heartbeat += 0.1
                raw = uart.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").strip()
                log_file.write(line + "\n")
                fields = parse_spd4(line)
                if fields.get("lfault", "0") != "0":
                    print(f"看门狗已锁止：state={fields.get('state')} lfault={fields.get('lfault')}")
                    break
        finally:
            for _ in range(4):
                uart.write(velocity_frame(sequence, 0, 0))
                sequence = (sequence + 1) & 0xFF
                time.sleep(0.02)
    print("发送已结束；复位STM32前，普通速度命令不能恢复运动。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
