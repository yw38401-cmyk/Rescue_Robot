#!/usr/bin/env python3
"""Search safely, align the nearest material, then approach it.

The vision process remains the perception owner and publishes a read-only
alignment snapshot over localhost HTTP. This mode borrows the existing remote
control semantics from the shared gateway, never opens the control link, and never sends
PWM values.
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import time
from typing import Any, Callable
from urllib.request import Request, urlopen

from gateway_client import GatewayClient

try:
    from .safe_zone_exit_b_test import SafeZoneExitBTest
except ImportError:
    from safe_zone_exit_b_test import SafeZoneExitBTest


# Reuse the already-frozen remote-control commands. Do not duplicate chassis
# calibration or PWM parameters on the RDK.
ALIGN_FORWARD_MM_S = 300
ALIGN_REVERSE_MM_S = -300
ALIGN_ANGULAR_DDEG_S = 600
DISTANCE_MAXIMUM_SPEED_MM_S = 300
CAPTURE_VISUAL_FORWARD_MM_S = 150
CAPTURE_VISUAL_APPROACH_MAX_S = 8.5
CAPTURE_VISUAL_MAX_EXPECTED_TRAVEL_MM = 1000
CAPTURE_RANGE_COORDINATE_SPACE = "normalized_single_left_search_640x544"

# 固定摄像头没有看到普通物资时，使用已实测通过的原地差速旋转。
# 方向-1表示向右（顺时针），800 mm/s轮缘速度按4.978 counts/mm换算
# 为79.65 counts/20 ms，对应现场确认的80档；900 mm/s是90档上限。
# 只有SEARCH网页连续发布两个不同序号的新鲜waiting帧才允许启动，最长
# 12 s仍未找到就故障停车，避免视觉正常但场地中无目标时无限运动。
SEARCH_PIVOT_DIRECTION = -1
SEARCH_PIVOT_WHEEL_SPEED_MM_S = 800
SEARCH_CONFIRM_SAMPLES = 2
SEARCH_HARD_TIMEOUT_S = 12.0
SEARCH_TARGET_NAME_PREFIX = "ordinary_"

# C方案已经以900 mm/s、2.8 s、车体在安全区内直接朝45度摆放完成实车
# 越障验证。这里只把同一组语义参数作为显式可选入口，默认材料模式仍不
# 自动出区。出区结束后不发送cancel，直接衔接搜索速度，由STM32的S形
# 速度层完成有界减速。
SAFE_ZONE_EXIT_C_LINEAR_MM_S = 900
SAFE_ZONE_EXIT_C_DURATION_S = 2.8

# 首次满足90%覆盖和两帧确认后，车辆已经立即收到cancel。停车惯性可能让
# 检测框短暂离开90%区域，因此在这段有界时间内锁存同一目标；目标身份
# 变化仍立即撤销，超过宽限仍未完成零轮速/测深握手则重新搜索。DEPTH阶段
# 会再次独立验证目标身份、危险颜色和距离。
SETTLING_ALIGNMENT_GRACE_S = 1.5

# 65 mm冻结参数中的实测滚动转向锚点。300 mm/s、60 deg/s按R=v/w
# 计算只有286.5 mm，但STM32会把小半径请求钳到这些实测锚点，不能把
# 运动学理论值冒充实车能力。近场判定保守使用前进左右两侧较大的半径。
FORWARD_LEFT_MIN_TURN_RADIUS_MM = 422.55
FORWARD_RIGHT_MIN_TURN_RADIUS_MM = 420.85
FORWARD_MIN_TURN_RADIUS_MM = max(
    FORWARD_LEFT_MIN_TURN_RADIUS_MM,
    FORWARD_RIGHT_MIN_TURN_RADIUS_MM,
)
REVERSE_MIN_TURN_RADIUS_MM = 401.25

# RDK只整形送往STM32的语义角速度，不改变下位机中已经调好的
# PWM、轮速PI、航向环或限幅。目标远离中线时仍使用原60 deg/s上限；
# 在距中线3个视觉带宽时就开始按三次smoothstep降速，避免等到进入
# 最后一个带宽才急减速；近中线保持8 deg/s，仍连续滚动而不停车。
ALIGN_MIN_ANGULAR_DDEG_S = 80
ALIGN_FULL_SPEED_ERROR_MULTIPLIER = 3.0
ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP = 60

CONTROL_PERIOD_S = 0.05
OBSERVATION_MAX_AGE_S = 0.45
# STATUS is diagnostic gating, while the STM32's independent 400/500 ms
# heartbeat/motion watchdogs remain the real stop boundary. Allow BPU load to
# delay forwarded telemetry without cancelling a healthy distance action.
STATUS_MAX_AGE_S = 2.0
SETTLED_SPEED_MM_S = 10
MOVING_SPEED_MM_S = 20
SETTLED_SAMPLES = 3
SETTLE_HOLD_S = 0.8
PLANNING_CONFIRM_SAMPLES = 3
# 倒车阶段还有视觉距离上限；此处再加1.5 s硬上限，使300 mm/s语义命令
# 在深度失真但尚未过期时最多请求约450 mm倒车。实车测试仍必须清空车后。
REVERSE_ALIGNMENT_MAX_S = 1.5
DEPTH_CONFIRM_SAMPLES = 3
DEPTH_SPREAD_LIMIT_M = 0.08
DEPTH_RESULT_TIMEOUT_S = 15.0
APPROACH_DEADBAND_MM = 20
APPROACH_TIMEOUT_MARGIN_S = 5.0
# 方框舵机2026-09-09实物复标：PC0/JP307，135度为正常下放位置，
# 160度为抬升作业位。围捕分两段：先停在300 mm并抬框，再前进越过
# 物块，最后回135度下放套住。每次动作前必须确认连续三帧零轮速。
# 当前协议没有舵机位置回读，因此等待窗口只能表示命令执行时间结束，不能
# 冒充机构已经由传感器确认到位。
BOX_ACTUATOR_ID = 1
BOX_RAISE_STANDOFF_MM = 300
# 视觉给出的standoff以相机光心为参考，不是方框的套取参考点。90 mm版
# 实车完整动作后，用户确认方框仍至少需要再前进30 mm；因此围捕专用补偿
# 当前取120 mm。该值只作用于已抬框后的第二段，不改变搜索、对中、测深或
# 普通（不下框）接近。按10 cm视觉停距计算，目标位置会越过相机深度参考
# 20 mm；这是用户确认的当前机械候选上限，不得继续自动增加。
# TODO：用尺测量相机光心、方框套取基准和物块前沿的纵向偏置后替换画面值。
BOX_CAPTURE_FORWARD_OFFSET_MM = 120
BOX_CAPTURE_MAX_DEPTH_OVERRUN_MM = 20
BOX_NORMAL_TARGET_DDEG = 1350
BOX_RAISE_TARGET_DDEG = 1600
BOX_CAPTURE_TARGET_DDEG = BOX_NORMAL_TARGET_DDEG
BOX_CAPTURE_RATE_DDEG_S = 100
BOX_CAPTURE_COMMAND_PERIOD_S = 0.5
BOX_RAISE_WAIT_S = 3.0
BOX_CAPTURE_WAIT_S = 3.0
BOX_CAPTURE_STOP_TIMEOUT_S = 5.0
BOX_CAPTURE_ODOMETRY_MAX_AGE_S = 0.5
ALIGNMENT_NO_PROGRESS_TIMEOUT_S = 5.0
ALIGNMENT_HARD_TIMEOUT_S = 15.0
ALIGNMENT_ERROR_PROGRESS_RATIO = 0.10
ALIGNMENT_COVERAGE_PROGRESS = 0.02
MIN_BOX_INSIDE_RATIO = 0.90
MIN_ALIGN_CONFIRM_FRAMES = 2

# SEARCH视觉允许目标跟踪中偶发一帧检测缺失。控制端在这段短窗口内立即
# 停车，但保留同一目标已经收集的规划样本或对准进度，避免一帧waiting
# 把三帧规划反复清零。窗口只接受新鲜、明确无目标的SEARCH waiting帧；
# 危险/非普通类别、目标身份变化和过期观测仍立即撤销本轮目标。
TARGET_REACQUIRE_GRACE_S = 0.30

# The current formal STM32 implementation publishes these bits in remote mode:
# heartbeat online, remote start/motion latch, IMU ready, battery sample valid.
# Motion safety itself is additionally enforced before STM32 reports state=5.
REQUIRED_STATUS_FLAGS = (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5)


class PlanningDiagnosisGateway:
    """In-memory sink used by --diagnose; it never opens the control socket."""

    def __init__(self) -> None:
        self.commands: list[tuple[int, int, bool]] = []
        self.pivots: list[tuple[int, int, bool]] = []
        self.distances: list[tuple[int, int, int]] = []
        self.actuators: list[tuple[int, int, int, int]] = []
        self.cancel_count = 0

    def send_command(self, linear: int, angular: int, deadman: bool) -> None:
        self.commands.append((linear, angular, deadman))

    def send_pivot(
            self, direction: int, wheel_speed_mm_s: int,
            deadman: bool) -> None:
        self.pivots.append((direction, wheel_speed_mm_s, deadman))

    def send_distance(
            self, motion_id: int, distance_mm: int,
            maximum_speed_mm_s: int) -> None:
        self.distances.append(
            (motion_id, distance_mm, maximum_speed_mm_s))

    def send_actuator(
            self, actuator_id: int, control_mode: int,
            target_ddeg: int, maximum_rate_ddeg_s: int) -> None:
        self.actuators.append((
            actuator_id, control_mode, target_ddeg,
            maximum_rate_ddeg_s))

    def cancel(self) -> None:
        self.cancel_count += 1


def fetch_alignment(url: str, timeout_s: float = 0.04) -> dict[str, Any]:
    request = Request(url, headers={"Cache-Control": "no-store"})
    with urlopen(request, timeout=timeout_s) as response:
        value = json.loads(response.read().decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("alignment endpoint must return a JSON object")
    return value


def fetch_alignment_or_last(
        url: str, last_observation: dict[str, Any], now: float,
        fetcher: Callable[[str], dict[str, Any]] = fetch_alignment,
        ) -> dict[str, Any]:
    """Tolerate one busy HTTP read without extending visual freshness."""
    try:
        observation = fetcher(url)
    except Exception:
        if observation_is_fresh(last_observation, now):
            return last_observation
        return {}
    return observation


def observation_is_fresh(observation: dict[str, Any], now: float) -> bool:
    try:
        observed = float(observation["observed_monotonic_s"])
    except (KeyError, TypeError, ValueError):
        return False
    return (
        math.isfinite(observed)
        and 0.0 <= now - observed <= OBSERVATION_MAX_AGE_S
    )


def observation_alignment_confirmed(observation: dict[str, Any]) -> bool:
    """Require the visual 90% overlap contract and two-frame confirmation."""
    try:
        box_inside_ratio = float(observation["box_inside_ratio"])
        reported_requirement = float(
            observation["required_box_inside_ratio"])
        confirm_count = int(observation["confirm_count"])
    except (KeyError, TypeError, ValueError):
        return False
    required_ratio = max(MIN_BOX_INSIDE_RATIO, reported_requirement)
    return (
        observation.get("state") == "aligned"
        and observation.get("aligned") is True
        and math.isfinite(box_inside_ratio)
        and math.isfinite(reported_requirement)
        and box_inside_ratio >= required_ratio
        and confirm_count >= MIN_ALIGN_CONFIRM_FRAMES
    )


def compute_alignment_angular_target(observation: dict[str, Any]) -> int:
    """Map visual centre error to an S-shaped signed angular target."""
    direction = observation.get("state")
    if direction not in ("left", "right"):
        return 0

    # 视觉角定义：偏左为负、偏右为正；V1车体角速度定义：逆时针
    # 左转为正。因此语义角速度符号必须是-angle_deg。倒车时也不在RDK
    # 反号，STM32会在轮速映射层处理倒车运动学并保持相同车体角速度语义。
    try:
        angle_deg = float(observation["angle_deg"])
    except (KeyError, TypeError, ValueError):
        sign = 1 if direction == "left" else -1
    else:
        if not math.isfinite(angle_deg) or angle_deg == 0.0:
            sign = 1 if direction == "left" else -1
        else:
            sign = -1 if angle_deg > 0.0 else 1
    try:
        error_px = abs(float(observation["error_px"]))
        tolerance_px = abs(float(observation["tolerance_px"]))
    except (KeyError, TypeError, ValueError):
        # Older visual snapshots did not publish the two geometry fields.
        # Preserve the original bounded command instead of guessing geometry.
        return sign * ALIGN_ANGULAR_DDEG_S

    if (
            not math.isfinite(error_px)
            or not math.isfinite(tolerance_px)
            or tolerance_px < 1.0):
        return sign * ALIGN_ANGULAR_DDEG_S

    full_speed_error_px = (
        tolerance_px * ALIGN_FULL_SPEED_ERROR_MULTIPLIER)
    normalized_error = min(1.0, error_px / full_speed_error_px)
    smooth_ratio = (
        normalized_error * normalized_error
        * (3.0 - 2.0 * normalized_error)
    )
    angular_range = (
        ALIGN_ANGULAR_DDEG_S - ALIGN_MIN_ANGULAR_DDEG_S)
    magnitude = int(round(
        ALIGN_MIN_ANGULAR_DDEG_S + angular_range * smooth_ratio))
    return sign * magnitude


def slew_alignment_angular(current: int, target: int) -> int:
    """Limit one 50 ms angular-target change without hiding direction."""
    if target > current:
        return min(target, current + ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP)
    if target < current:
        return max(target, current - ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP)
    return target


def compute_approach_distance_mm(
        depth_samples_m: list[float], standoff_mm: int) -> int:
    """Use stable forward-depth samples and the vision-owned standoff."""
    if not depth_samples_m:
        raise ValueError("at least one depth sample is required")
    ordered = sorted(float(value) for value in depth_samples_m)
    if any(not math.isfinite(value) or value <= 0.0 for value in ordered):
        raise ValueError("depth samples must be finite and positive")
    if ordered[-1] - ordered[0] > DEPTH_SPREAD_LIMIT_M:
        raise ValueError("depth samples are not stable")
    if not 1 <= standoff_mm <= 4000:
        raise ValueError("vision standoff must be within 1..4000 mm")
    median_m = ordered[len(ordered) // 2]
    return int(round(median_m * 1000.0)) - standoff_mm


def choose_alignment_linear_mm_s(
        angle_samples_deg: list[float], depth_samples_m: list[float],
        standoff_mm: int) -> int:
    """Choose one initial arc direction from stationary visual samples."""
    if len(angle_samples_deg) < PLANNING_CONFIRM_SAMPLES:
        raise ValueError("not enough angle samples for motion planning")
    if len(depth_samples_m) < PLANNING_CONFIRM_SAMPLES:
        raise ValueError("not enough depth samples for motion planning")
    angles = sorted(float(value) for value in angle_samples_deg)
    depths = sorted(float(value) for value in depth_samples_m)
    if any(not math.isfinite(value) for value in angles):
        raise ValueError("angle samples must be finite")
    if any(not math.isfinite(value) or value <= 0.0 for value in depths):
        raise ValueError("depth samples must be finite and positive")
    if not 1 <= standoff_mm <= 4000:
        raise ValueError("vision standoff must be within 1..4000 mm")

    median_depth_mm = depths[len(depths) // 2] * 1000.0
    reverse_threshold_mm = standoff_mm + FORWARD_MIN_TURN_RADIUS_MM
    if median_depth_mm <= reverse_threshold_mm:
        return ALIGN_REVERSE_MM_S
    return ALIGN_FORWARD_MM_S


class MaterialsApproachController:
    """One-shot SEARCH -> align -> measure -> approach state machine.

    SEARCH uses one bounded, low-speed rolling differential arc only while the
    visual SEARCH stream and the formal gateway are both fresh.  It stops as
    soon as an ordinary target appears, or on stale/invalid perception.
    """

    def __init__(
            self, gateway: GatewayClient,
            motion_id_factory: Callable[[], int] | None = None,
            stop_request_file: Path | None = None,
            stop_ready_file: Path | None = None,
            depth_result_file: Path | None = None,
            safe_zone_exit_c: bool = False,
            capture_box: bool = False,
            visual_capture_stop: bool = False,
            initialize_box_normal: bool = False,
            target_name: str = "",
            capture_forward_offset_mm: int =
            BOX_CAPTURE_FORWARD_OFFSET_MM) -> None:
        self.gateway = gateway
        self.motion_id_factory = motion_id_factory or self._default_motion_id
        self.safe_zone_exit_c = bool(safe_zone_exit_c)
        self.capture_box = bool(capture_box)
        self.visual_capture_stop = bool(visual_capture_stop)
        if self.visual_capture_stop and not self.capture_box:
            raise ValueError("visual capture stop requires capture_box")
        self.initialize_box_normal = bool(initialize_box_normal)
        self.target_name = str(target_name)
        self.capture_forward_offset_mm = int(capture_forward_offset_mm)
        if not 0 <= self.capture_forward_offset_mm <= 200:
            raise ValueError(
                "capture forward offset must be within 0..200 mm")
        if self.initialize_box_normal:
            self.state = "box_normal_waiting_stop"
        elif self.safe_zone_exit_c:
            self.state = "exiting_safe_zone"
        else:
            self.state = "searching"
        self.safe_zone_exit_started_at = 0.0
        self.status_ready = False
        self.last_status_at = float("-inf")
        self.last_left_speed = 0
        self.last_right_speed = 0
        self.last_odometry_at = float("-inf")
        self.settled_samples = 0
        self.settling_started_at = 0.0
        self.settling_alignment_deadline = 0.0
        self.search_confirm_samples = 0
        self.search_last_sequence = -1
        self.search_started_at = 0.0
        self.planning_angles_deg: deque[float] = deque(
            maxlen=PLANNING_CONFIRM_SAMPLES)
        self.planning_depths_m: deque[float] = deque(
            maxlen=PLANNING_CONFIRM_SAMPLES)
        self.planning_target_name = ""
        self.planning_last_sequence = -1
        self.target_last_seen_at = float("-inf")
        self.depth_samples: deque[float] = deque(
            maxlen=DEPTH_CONFIRM_SAMPLES)
        self.last_observation_sequence = -1
        self.locked_target_name = ""
        self.alignment_started_at = 0.0
        self.alignment_progress_at = 0.0
        self.alignment_best_error_ratio = float("inf")
        self.alignment_best_coverage = 0.0
        self.alignment_target_name = ""
        self.alignment_angular_ddeg_s = 0
        self.alignment_linear_mm_s = ALIGN_FORWARD_MM_S
        self.reverse_started_at = 0.0
        self.reverse_clearance_mm = 0.0
        self.reverse_recovery_attempted = False
        self.motion_id = 0
        self.distance_mm = 0
        self.total_commanded_distance_mm = 0
        self.measured_depth_mm: int | None = None
        self.approach_deadline = 0.0
        self.motion_seen = False
        self.capture_box_prepared = False
        self.capture_final_distance_mm = 0
        self.capture_stop_started_at = 0.0
        self.capture_started_at = 0.0
        self.capture_next_command_at = 0.0
        self.capture_commanded = False
        self.capture_visual_started_at = 0.0
        self.capture_visual_deadline = 0.0
        self.box_normal_prepared = not self.initialize_box_normal
        self.failure = ""
        self.stop_request_file = stop_request_file
        self.stop_ready_file = stop_ready_file
        self.depth_result_file = depth_result_file
        self.depth_started_at = 0.0
        self.depth_result_not_before_wall_s = 0.0
        self.locked_standoff_mm = 0
        self._remove_file(self.stop_ready_file)
        # A confirmed result belongs to exactly one stop/depth handshake.
        # Never let a previous materials-approach process consume it.
        self._remove_file(self.depth_result_file)

    @staticmethod
    def _remove_file(path: Path | None) -> None:
        if path is None:
            return
        try:
            path.unlink()
        except FileNotFoundError:
            pass

    @staticmethod
    def _write_ready_file(path: Path | None) -> None:
        if path is None:
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text("stopped\n", encoding="utf-8")
        os.replace(temporary, path)

    def _stop_was_requested(self) -> bool:
        return (
            self.stop_request_file is None
            or self.stop_request_file.exists()
        )

    def _prepare_depth_handshake(self) -> None:
        """Invalidate every result produced before the current target lock."""
        self.depth_result_not_before_wall_s = time.time()
        self.measured_depth_mm = None
        self._remove_file(self.stop_ready_file)
        self._remove_file(self.depth_result_file)

    def _read_depth_result(self) -> dict[str, Any] | None:
        if self.depth_result_file is None:
            return None
        try:
            value = json.loads(
                self.depth_result_file.read_text(encoding="utf-8"))
        except (FileNotFoundError, OSError, ValueError):
            return None
        return value if isinstance(value, dict) else None

    @staticmethod
    def _default_motion_id() -> int:
        value = int(time.time_ns() // 1_000_000) % 0xFFFF
        return value or 1

    def _cancel(self) -> None:
        self.gateway.cancel()

    def _reset_alignment_motion(self) -> None:
        self.alignment_angular_ddeg_s = 0
        self.alignment_linear_mm_s = ALIGN_FORWARD_MM_S
        self.reverse_started_at = 0.0
        self.reverse_clearance_mm = 0.0

    def _reset_search_motion(self) -> None:
        self.search_confirm_samples = 0
        self.search_last_sequence = -1
        self.search_started_at = 0.0

    def _reset_planning(self) -> None:
        self.planning_angles_deg.clear()
        self.planning_depths_m.clear()
        self.planning_target_name = ""
        self.planning_last_sequence = -1

    def _reset_alignment_attempt(self) -> None:
        self._reset_alignment_motion()
        self._reset_planning()
        self.alignment_started_at = 0.0
        self.alignment_progress_at = 0.0
        self.alignment_best_error_ratio = float("inf")
        self.alignment_best_coverage = 0.0
        self.alignment_target_name = ""
        self.target_last_seen_at = float("-inf")
        self.reverse_recovery_attempted = False
        self.depth_started_at = 0.0
        self.locked_standoff_mm = 0
        self._remove_file(self.stop_ready_file)
        self._remove_file(self.depth_result_file)

    def _start_distance_action(self, distance_mm: int, now: float) -> str:
        """Start one bounded STM32 distance action with a fresh action id."""
        if distance_mm <= APPROACH_DEADBAND_MM:
            return self._finish_approach(now)
        if distance_mm > 4000:
            self._fail("measured approach distance exceeds 4000 mm")
            return self.state
        previous_motion_id = self.motion_id
        motion_id = self.motion_id_factory()
        if not 1 <= motion_id <= 0xFFFF:
            self._fail("motion id factory returned an invalid id")
            return self.state
        if motion_id == previous_motion_id:
            motion_id = 1 if motion_id == 0xFFFF else motion_id + 1
        self.motion_id = motion_id
        self.distance_mm = int(distance_mm)
        self.total_commanded_distance_mm += self.distance_mm
        self.motion_seen = False
        self.settled_samples = 0
        self.approach_deadline = (
            now + distance_mm / 80.0 + APPROACH_TIMEOUT_MARGIN_S)
        self._remove_file(self.stop_ready_file)
        self.gateway.send_distance(
            self.motion_id, self.distance_mm,
            DISTANCE_MAXIMUM_SPEED_MM_S)
        self.state = "approaching"
        return self.state

    def _start_approach_plan(
            self, final_distance_mm: int, now: float) -> str:
        """Split capture motion at 300 mm; normal approach remains one leg."""
        final_distance_mm = max(0, int(final_distance_mm))
        self.total_commanded_distance_mm = 0
        if not self.capture_box:
            return self._start_distance_action(final_distance_mm, now)

        if self.measured_depth_mm is None:
            self._fail("capture approach has no measured depth")
            return self.state
        maximum_capture_distance_mm = (
            self.measured_depth_mm + BOX_CAPTURE_MAX_DEPTH_OVERRUN_MM)
        final_distance_mm = min(
            final_distance_mm + self.capture_forward_offset_mm,
            maximum_capture_distance_mm,
        )
        first_leg_mm = max(
            0, self.measured_depth_mm - BOX_RAISE_STANDOFF_MM)
        if first_leg_mm <= APPROACH_DEADBAND_MM:
            first_leg_mm = 0
        self.capture_final_distance_mm = max(
            0, final_distance_mm - first_leg_mm)
        if self.visual_capture_stop:
            # Triggered DEPTH already requires the chassis to be parked. Raise
            # the box at that stop, then make one uninterrupted visual
            # approach; do not insert a distance leg and a second stop.
            self.capture_final_distance_mm = final_distance_mm
            if (
                    self.capture_final_distance_mm
                    > CAPTURE_VISUAL_MAX_EXPECTED_TRAVEL_MM):
                self._fail(
                    "single-eye capture approach exceeds 1000 mm safety bound"
                )
                return self.state
            return self._begin_box_raise(now)
        if first_leg_mm == 0:
            return self._begin_box_raise(now)
        return self._start_distance_action(first_leg_mm, now)

    def _begin_box_raise(self, now: float) -> str:
        """Park at 300 mm and wait for real zero speed before raising."""
        self._cancel()
        self.state = "capture_raise_waiting_stop"
        self.settled_samples = 0
        self.capture_stop_started_at = now
        return self.state

    def _finish_approach(self, now: float) -> str:
        """Advance the normal or explicitly enabled two-stage capture flow."""
        self._cancel()
        if not self.capture_box:
            self.state = "complete"
            return self.state
        if not self.capture_box_prepared:
            return self._begin_box_raise(now)
        self.state = "capture_waiting_stop"
        self.settled_samples = 0
        self.capture_stop_started_at = now
        self.capture_started_at = 0.0
        self.capture_next_command_at = 0.0
        self.capture_commanded = False
        return self.state

    def _start_visual_capture_approach(self, now: float) -> str:
        """Drive straight under fresh v3 single-eye capture supervision."""
        self._cancel()
        self.capture_visual_started_at = now
        expected_seconds = (
            self.capture_final_distance_mm
            / float(CAPTURE_VISUAL_FORWARD_MM_S)
        )
        self.capture_visual_deadline = now + min(
            CAPTURE_VISUAL_APPROACH_MAX_S,
            max(1.0, expected_seconds + 1.5),
        )
        self.state = "capture_visual_approaching"
        return self.state

    def _capture_range_ready(
            self, observation: dict[str, Any], now: float) -> bool:
        """Validate the exact v3 capture contract before acting on it."""
        if not self._fresh_target(observation, now):
            raise ValueError("single-eye capture target is missing or stale")
        if observation.get("operation_mode") != "search":
            raise ValueError("capture observation is not from single-eye SEARCH")
        if observation.get("name") != self.locked_target_name:
            raise ValueError("single-eye capture target identity changed")
        if observation.get("capture_range_configured") is not True:
            raise ValueError("single-eye capture range is not configured")
        if (
                observation.get("capture_range_coordinate_space")
                != CAPTURE_RANGE_COORDINATE_SPACE):
            raise ValueError("single-eye capture coordinate space changed")
        try:
            ratio = float(observation["capture_range_box_inside_ratio"])
            required_ratio = float(
                observation["capture_range_required_ratio"])
            confirm_count = int(
                observation["capture_range_confirm_count"])
            required_frames = int(
                observation["capture_range_required_confirm_frames"])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError("single-eye capture fields are invalid") from error
        if (
                not math.isfinite(ratio)
                or not math.isfinite(required_ratio)
                or not 0.0 <= ratio <= 1.0
                or not 0.0 < required_ratio <= 1.0
                or required_frames < 1
                or confirm_count < 0):
            raise ValueError("single-eye capture values are outside limits")
        return (
            observation.get("capture_range_inside") is True
            and ratio >= required_ratio
            and confirm_count >= required_frames
        )

    def _collect_planning_sample(
            self, observation: dict[str, Any]) -> bool:
        """Collect distinct angle frames while the chassis is parked.

        SEARCH deliberately runs without StereoNet.  A depth value is retained
        when an older/live-depth visual supplies one, but it is not required to
        begin the bounded visual alignment arc.
        """
        target_name = str(observation.get("name", ""))
        try:
            sequence = int(observation["observation_sequence"])
            angle_deg = float(observation["angle_deg"])
        except (KeyError, TypeError, ValueError):
            return False
        if not math.isfinite(angle_deg):
            return False
        if target_name != self.planning_target_name:
            self._reset_planning()
            self.planning_target_name = target_name
        if sequence == self.planning_last_sequence:
            return False
        self.planning_last_sequence = sequence
        self.planning_angles_deg.append(angle_deg)
        try:
            depth_m = float(observation["z"])
        except (KeyError, TypeError, ValueError):
            depth_m = float("nan")
        if math.isfinite(depth_m) and depth_m > 0.0:
            self.planning_depths_m.append(depth_m)
        return True

    def _begin_alignment_from_plan(
            self, observation: dict[str, Any], now: float) -> bool:
        try:
            standoff_mm = int(observation["standoff_mm"])
            direction = str(observation["state"])
        except (KeyError, TypeError, ValueError):
            return False
        if len(self.planning_depths_m) >= PLANNING_CONFIRM_SAMPLES:
            try:
                linear_mm_s = choose_alignment_linear_mm_s(
                    list(self.planning_angles_deg),
                    list(self.planning_depths_m),
                    standoff_mm,
                )
            except ValueError:
                return False
        else:
            # Triggered-depth SEARCH has no range by design.  Use the already
            # verified forward rolling-turn command; hard/progress timeouts,
            # target freshness and the STM32 safety layer remain active.
            linear_mm_s = ALIGN_FORWARD_MM_S
        ordered_angles = sorted(self.planning_angles_deg)
        median_angle_deg = ordered_angles[len(ordered_angles) // 2]
        angle_matches_side = (
            (direction == "left" and median_angle_deg < 0.0)
            or (direction == "right" and median_angle_deg > 0.0)
        )
        if not angle_matches_side:
            return False
        self.alignment_linear_mm_s = linear_mm_s
        self.reverse_clearance_mm = (
            standoff_mm + FORWARD_MIN_TURN_RADIUS_MM)
        if linear_mm_s < 0:
            self.reverse_started_at = now
            self.reverse_recovery_attempted = True
        self._reset_planning()
        self._track_alignment_progress(observation, now)
        return True

    def _track_alignment_progress(
            self, observation: dict[str, Any], now: float) -> None:
        """Refresh the stall timer only after a new best visual result."""
        target_name = str(observation.get("name", ""))
        try:
            error_px = abs(float(observation["error_px"]))
            tolerance_px = abs(float(observation["tolerance_px"]))
            coverage = float(observation["box_inside_ratio"])
        except (KeyError, TypeError, ValueError):
            error_ratio = float("inf")
            coverage = 0.0
        else:
            if (
                    not math.isfinite(error_px)
                    or not math.isfinite(tolerance_px)
                    or tolerance_px < 1.0):
                error_ratio = float("inf")
            else:
                error_ratio = error_px / tolerance_px
            if not math.isfinite(coverage):
                coverage = 0.0
            coverage = min(1.0, max(0.0, coverage))

        new_attempt = (
            self.alignment_started_at == 0.0
            or target_name != self.alignment_target_name
        )
        if new_attempt:
            self.alignment_started_at = now
            self.alignment_progress_at = now
            self.alignment_best_error_ratio = error_ratio
            self.alignment_best_coverage = coverage
            self.alignment_target_name = target_name
            return

        error_improved = (
            error_ratio
            <= self.alignment_best_error_ratio
            - ALIGNMENT_ERROR_PROGRESS_RATIO
        )
        coverage_improved = (
            coverage
            >= self.alignment_best_coverage + ALIGNMENT_COVERAGE_PROGRESS
        )
        if error_improved or coverage_improved:
            self.alignment_progress_at = now
            if error_improved:
                self.alignment_best_error_ratio = error_ratio
            if coverage_improved:
                self.alignment_best_coverage = coverage

    def _fail(self, message: str) -> None:
        self._cancel()
        self.failure = message
        self.state = "fault"

    def handle_gateway_messages(
            self, messages: list[dict[str, Any]], now: float) -> None:
        for message in messages:
            message_type = message.get("type")
            if message_type in ("fault", "error"):
                self._fail(str(message.get("message", "gateway fault")))
                return
            if message_type == "stm32_status":
                self.last_status_at = now
                state = int(message.get("stm_state", -1))
                flags = int(message.get("status_flags", 0))
                fault = int(message.get("fault_code", -1))
                self.status_ready = (
                    state == 5
                    and fault == 0
                    and (flags & REQUIRED_STATUS_FLAGS)
                    == REQUIRED_STATUS_FLAGS
                )
                if fault != 0:
                    self._fail(f"STM32 fault 0x{fault:04X}")
                    return
            if (
                    message_type in ("odometry", "stm32_message")
                    and "left_speed_mm_s" in message
                    and "right_speed_mm_s" in message):
                self.last_left_speed = int(message["left_speed_mm_s"])
                self.last_right_speed = int(message["right_speed_mm_s"])
                self.last_odometry_at = now
                maximum_speed = max(
                    abs(self.last_left_speed), abs(self.last_right_speed))
                moving = maximum_speed > MOVING_SPEED_MM_S
                settled = maximum_speed <= SETTLED_SPEED_MM_S
                if self.state == "approaching" and moving:
                    self.motion_seen = True
                    self.settled_samples = 0
                elif settled:
                    self.settled_samples += 1
                else:
                    self.settled_samples = 0

    def _fresh_target(
            self, observation: dict[str, Any], now: float) -> bool:
        return (
            observation_is_fresh(observation, now)
            and observation.get("state") in ("left", "right", "aligned")
            and isinstance(observation.get("name"), str)
            and self._target_name_is_eligible(observation["name"])
        )

    def _target_name_is_eligible(self, target_name: str) -> bool:
        """Apply an exact target lock when a one-shot mode requests one."""

        if self.target_name:
            return target_name == self.target_name
        return target_name.startswith(SEARCH_TARGET_NAME_PREFIX)

    def _fresh_search_waiting(
            self, observation: dict[str, Any], now: float) -> bool:
        """Accept live SEARCH frames that contain no eligible ordinary target."""
        try:
            sequence = int(observation["observation_sequence"])
        except (KeyError, TypeError, ValueError):
            return False
        common_valid = (
            sequence >= 0
            and observation_is_fresh(observation, now)
            and observation.get("operation_mode") == "search"
        )
        if not common_valid:
            return False
        if observation.get("state") == "waiting":
            return (
                observation.get("aligned") is False
                and not observation.get("name")
            )
        target_name = observation.get("name")
        return (
            observation.get("state") in ("left", "right", "aligned")
            and isinstance(target_name, str)
            and bool(target_name)
            and not self._target_name_is_eligible(target_name)
        )

    def _fresh_empty_search_frame(
            self, observation: dict[str, Any], now: float) -> bool:
        """Return true only for a fresh SEARCH frame with no detected target."""
        return (
            observation_is_fresh(observation, now)
            and observation.get("operation_mode") == "search"
            and observation.get("state") == "waiting"
            and observation.get("aligned") is False
            and not observation.get("name")
        )

    def _hold_for_target_reacquire(
            self, observation: dict[str, Any], now: float) -> bool:
        """Stop on a brief empty frame without discarding a known target."""
        target_context_exists = (
            (self.state == "planning" and bool(self.planning_target_name))
            or (self.state == "aligning" and bool(self.alignment_target_name))
        )
        within_grace = (
            now - self.target_last_seen_at <= TARGET_REACQUIRE_GRACE_S)
        if not target_context_exists or not within_grace:
            return False
        if not self._fresh_empty_search_frame(observation, now):
            return False
        self._cancel()
        return True

    def observation_diagnostic(
            self, observation: dict[str, Any], now: float) -> str:
        """Build a compact transition-only diagnosis for field logs."""
        state = str(observation.get("state", "missing"))
        name = str(observation.get("name") or "-")
        sequence = observation.get("observation_sequence", "-")
        try:
            observed_at = float(observation["observed_monotonic_s"])
            age_ms = int(round(max(0.0, now - observed_at) * 1000.0))
        except (KeyError, TypeError, ValueError):
            age_ms = -1
        try:
            coverage = float(observation["box_inside_ratio"])
            coverage_text = f"{coverage:.3f}"
        except (KeyError, TypeError, ValueError):
            coverage_text = "-"
        confirm_count = observation.get("confirm_count", "-")
        if self.stop_request_file is None:
            stop_request_text = "internal"
        else:
            stop_request_text = (
                "1" if self.stop_request_file.exists() else "0")
        return (
            f"obs={state},name={name},seq={sequence},age_ms={age_ms},"
            f"plan={len(self.planning_angles_deg)}/{PLANNING_CONFIRM_SAMPLES},"
            f"coverage={coverage_text},confirm={confirm_count},"
            f"wheel_stop={self.settled_samples}/{SETTLED_SAMPLES},"
            f"stop_request={stop_request_text}"
        )

    def _step_search(
            self, observation: dict[str, Any], now: float) -> str:
        """Confirm live no-target frames, then refresh bounded pivot search."""
        sequence = int(observation["observation_sequence"])
        if sequence != self.search_last_sequence:
            self.search_last_sequence = sequence
            self.search_confirm_samples = min(
                SEARCH_CONFIRM_SAMPLES,
                self.search_confirm_samples + 1,
            )

        if self.search_confirm_samples < SEARCH_CONFIRM_SAMPLES:
            self._cancel()
            return self.state

        if self.search_started_at == 0.0:
            self.search_started_at = now
        if now - self.search_started_at >= SEARCH_HARD_TIMEOUT_S:
            self._fail(
                "ordinary target not found within 12 seconds of search")
            return self.state

        self.gateway.send_pivot(
            SEARCH_PIVOT_DIRECTION,
            SEARCH_PIVOT_WHEEL_SPEED_MM_S,
            True,
        )
        return self.state

    def _observe_search_waiting_during_exit(
            self, observation: dict[str, Any], now: float) -> None:
        """Pre-arm search freshness without changing the exit command."""
        if not self._fresh_search_waiting(observation, now):
            self._reset_search_motion()
            return
        sequence = int(observation["observation_sequence"])
        if sequence == self.search_last_sequence:
            return
        self.search_last_sequence = sequence
        self.search_confirm_samples = min(
            SEARCH_CONFIRM_SAMPLES,
            self.search_confirm_samples + 1,
        )

    def _send_continuous_planning_arc(
            self, observation: dict[str, Any]) -> bool:
        """Keep C-mode moving while three target frames are confirmed."""
        direction = observation.get("state")
        try:
            angle_deg = float(observation["angle_deg"])
        except (KeyError, TypeError, ValueError):
            return False
        if not math.isfinite(angle_deg):
            return False
        angle_matches_side = (
            (direction == "left" and angle_deg < 0.0)
            or (direction == "right" and angle_deg > 0.0)
        )
        if not angle_matches_side:
            return False
        self.alignment_linear_mm_s = ALIGN_FORWARD_MM_S
        angular_target = compute_alignment_angular_target(observation)
        self.alignment_angular_ddeg_s = slew_alignment_angular(
            self.alignment_angular_ddeg_s, angular_target)
        self.gateway.send_command(
            self.alignment_linear_mm_s,
            self.alignment_angular_ddeg_s,
            True,
        )
        return True

    def step(
            self, observation: dict[str, Any],
            messages: list[dict[str, Any]], now: float) -> str:
        self.handle_gateway_messages(messages, now)
        if self.state in ("fault", "complete"):
            return self.state

        if now - self.last_status_at > STATUS_MAX_AGE_S:
            self.status_ready = False
        if not self.status_ready:
            self._cancel()
            self._reset_search_motion()
            self._reset_alignment_attempt()
            if self.state in (
                    "capture_raise_waiting_stop", "capture_raising",
                    "capture_visual_approaching",
                    "capture_waiting_stop", "capturing"):
                self._fail("gateway status lost during box capture")
            elif (
                    self.state == "box_normalizing"
                    or (self.state == "box_normal_waiting_stop"
                        and self.capture_stop_started_at > 0.0)):
                self._fail("gateway status lost while preparing box normal pose")
            elif self.initialize_box_normal and not self.box_normal_prepared:
                self.state = "box_normal_waiting_stop"
            elif (
                    self.state == "exiting_safe_zone"
                    and self.safe_zone_exit_started_at > 0.0):
                self._fail("gateway status lost during safe-zone exit")
            elif self.safe_zone_exit_c:
                self.state = "exiting_safe_zone"
            else:
                self.state = "searching"
            return self.state

        if self.state == "box_normal_waiting_stop":
            self._cancel()
            if self.capture_stop_started_at == 0.0:
                self.capture_stop_started_at = now
            if now - self.capture_stop_started_at >= BOX_CAPTURE_STOP_TIMEOUT_S:
                self._fail("chassis did not stop before preparing box normal pose")
                return self.state
            if self.settled_samples < SETTLED_SAMPLES:
                return self.state
            self.gateway.send_actuator(
                BOX_ACTUATOR_ID,
                1,
                BOX_NORMAL_TARGET_DDEG,
                BOX_CAPTURE_RATE_DDEG_S,
            )
            self.capture_started_at = now
            self.capture_next_command_at = now + BOX_CAPTURE_COMMAND_PERIOD_S
            self.state = "box_normalizing"
            return self.state

        if self.state == "box_normalizing":
            self._cancel()
            if now - self.last_odometry_at > BOX_CAPTURE_ODOMETRY_MAX_AGE_S:
                self._fail("odometry became stale while preparing box normal pose")
                return self.state
            chassis_moving = (
                abs(self.last_left_speed) > SETTLED_SPEED_MM_S
                or abs(self.last_right_speed) > SETTLED_SPEED_MM_S
            )
            if chassis_moving:
                self._fail("chassis moved while preparing box normal pose")
                return self.state
            if now >= self.capture_next_command_at:
                self.gateway.send_actuator(
                    BOX_ACTUATOR_ID,
                    1,
                    BOX_NORMAL_TARGET_DDEG,
                    BOX_CAPTURE_RATE_DDEG_S,
                )
                self.capture_next_command_at = now + BOX_CAPTURE_COMMAND_PERIOD_S
            if now - self.capture_started_at < BOX_CAPTURE_WAIT_S:
                return self.state
            self.gateway.send_actuator(BOX_ACTUATOR_ID, 0, 0, 0)
            self.box_normal_prepared = True
            self.capture_stop_started_at = 0.0
            self.settled_samples = 0
            self.state = "searching"
            return self.state

        if self.state == "exiting_safe_zone":
            if self.safe_zone_exit_started_at == 0.0:
                self.safe_zone_exit_started_at = now
            self._observe_search_waiting_during_exit(observation, now)
            elapsed_s = now - self.safe_zone_exit_started_at
            if elapsed_s < SAFE_ZONE_EXIT_C_DURATION_S:
                self.gateway.send_command(
                    SAFE_ZONE_EXIT_C_LINEAR_MM_S, 0, True)
                return self.state
            # 不先cancel：若视觉仍确认无目标，下面会在同一控制周期直接
            # 发送低速搜索弧线；若已有目标，则按既有规划逻辑立即停车锁定。
            self.state = "searching"

        if self.state in ("searching", "planning", "aligning"):
            if not self._fresh_target(observation, now):
                if self._hold_for_target_reacquire(observation, now):
                    return self.state
                self._reset_alignment_attempt()
                self.state = "searching"
                if self._fresh_search_waiting(observation, now):
                    return self._step_search(observation, now)
                self._cancel()
                self._reset_search_motion()
                return self.state
            self.target_last_seen_at = now
            self._reset_search_motion()
            direction = observation["state"]
            if observation_alignment_confirmed(observation):
                self._cancel()
                self._reset_alignment_motion()
                self.state = "settling"
                self.settled_samples = 0
                self.settling_started_at = now
                self.depth_samples.clear()
                self.locked_target_name = str(observation["name"])
                self.locked_standoff_mm = int(observation["standoff_mm"])
                self._prepare_depth_handshake()
                self.settling_alignment_deadline = (
                    now + SETTLING_ALIGNMENT_GRACE_S)
                self.alignment_progress_at = now
                return self.state
            if direction == "aligned":
                self._cancel()
                self._reset_alignment_motion()
                self.state = "searching"
                return self.state

            if self.state in ("searching", "planning"):
                if not self._collect_planning_sample(observation):
                    if (
                            not self.safe_zone_exit_c
                            or not self._send_continuous_planning_arc(
                                observation)):
                        self._cancel()
                    self.state = "planning"
                    return self.state
                if len(self.planning_angles_deg) < PLANNING_CONFIRM_SAMPLES:
                    if (
                            not self.safe_zone_exit_c
                            or not self._send_continuous_planning_arc(
                                observation)):
                        self._cancel()
                    self.state = "planning"
                    return self.state
                if not self._begin_alignment_from_plan(observation, now):
                    self._reset_alignment_attempt()
                    self.state = "searching"
                    return self.state
                self.state = "aligning"

            if (
                    self.alignment_target_name
                    and observation.get("name")
                    != self.alignment_target_name):
                self._cancel()
                self._reset_alignment_attempt()
                self.state = "searching"
                return self.state

            self._track_alignment_progress(observation, now)
            if (
                    now - self.alignment_started_at
                    >= ALIGNMENT_HARD_TIMEOUT_S):
                self._fail("nearest target did not align within 15 seconds")
                self._reset_alignment_attempt()
                return self.state

            if self.alignment_linear_mm_s < 0:
                try:
                    depth_mm = float(observation["z"]) * 1000.0
                except (KeyError, TypeError, ValueError):
                    # Triggered SEARCH intentionally has no depth.  A recovery
                    # reverse is therefore bounded only by the 1.5 s timer.
                    clearance_reached = False
                else:
                    clearance_reached = (
                        math.isfinite(depth_mm)
                        and depth_mm >= self.reverse_clearance_mm)
                reverse_time_reached = (
                    now - self.reverse_started_at
                    >= REVERSE_ALIGNMENT_MAX_S)
                if clearance_reached or reverse_time_reached:
                    self._cancel()
                    self._reset_alignment_motion()
                    self.state = "direction_settling"
                    self.settling_started_at = now
                    return self.state
            if (
                    now - self.alignment_progress_at
                    >= ALIGNMENT_NO_PROGRESS_TIMEOUT_S):
                if (
                        self.alignment_linear_mm_s > 0
                        and not self.reverse_recovery_attempted):
                    # A forward rolling turn can run out of lateral room near
                    # its minimum radius.  Stop first, then make one bounded
                    # reverse turn in the same body-yaw direction.  The normal
                    # reverse timer enters direction_settling before forward
                    # alignment resumes.
                    self._cancel()
                    self.alignment_linear_mm_s = ALIGN_REVERSE_MM_S
                    self.alignment_angular_ddeg_s = 0
                    self.reverse_started_at = now
                    self.alignment_progress_at = now
                    self.reverse_recovery_attempted = True
                else:
                    self._fail(
                        "nearest target made no progress after reverse recovery"
                    )
                    self._reset_alignment_motion()
                    return self.state

            # 过中线时不停车：保持原前进速度，角速度受变化率限制，
            # 自然经过0再反向，避免+60与-60 deg/s之间瞬间跳变。
            angular_target = compute_alignment_angular_target(observation)
            self.alignment_angular_ddeg_s = slew_alignment_angular(
                self.alignment_angular_ddeg_s, angular_target)
            self.gateway.send_command(
                self.alignment_linear_mm_s,
                self.alignment_angular_ddeg_s,
                True)
            self.state = "aligning"
            return self.state

        if self.state == "direction_settling":
            self._cancel()
            if (
                    not self._fresh_target(observation, now)
                    or observation.get("name")
                    != self.alignment_target_name):
                self._reset_alignment_attempt()
                self.state = "searching"
                return self.state
            if observation_alignment_confirmed(observation):
                self.state = "settling"
                self.settled_samples = 0
                self.locked_target_name = str(observation["name"])
                self.locked_standoff_mm = int(observation["standoff_mm"])
                self._prepare_depth_handshake()
                self.settling_alignment_deadline = (
                    now + SETTLING_ALIGNMENT_GRACE_S)
                self.depth_samples.clear()
                return self.state
            if now - self.settling_started_at < SETTLE_HOLD_S:
                return self.state
            # 下位机冻结的正反换向全停时间是800 ms；等待完整时间后才允许
            # 由倒车语义命令切回前进，不能仅凭某一帧轮速0提前换向。
            self.alignment_linear_mm_s = ALIGN_FORWARD_MM_S
            self.alignment_angular_ddeg_s = 0
            self.reverse_started_at = 0.0
            self.state = "aligning"
            return self.state

        if self.state == "settling":
            self._cancel()
            fresh_target = self._fresh_target(observation, now)
            target_changed = (
                fresh_target
                and observation.get("name") != self.locked_target_name
            )
            if target_changed:
                self.state = "searching"
                self._reset_alignment_attempt()
                self.settled_samples = 0
                return self.state
            if (
                    fresh_target
                    and observation.get("name") == self.locked_target_name
                    and observation_alignment_confirmed(observation)):
                self.settling_alignment_deadline = (
                    now + SETTLING_ALIGNMENT_GRACE_S)
            if now > self.settling_alignment_deadline:
                self.state = "searching"
                if (
                        fresh_target
                        and observation.get("name")
                        == self.locked_target_name):
                    # 同一目标只是没有重新进入90%区域：允许重新修正，
                    # 但保留本轮alignment_started_at，不能借停车宽限
                    # 重置15 s总硬上限并无限循环。
                    self._reset_alignment_motion()
                    self._reset_planning()
                else:
                    self._reset_alignment_attempt()
                self.settled_samples = 0
                return self.state
            odometry_confirmed = self.settled_samples >= SETTLED_SAMPLES
            if odometry_confirmed and self._stop_was_requested():
                # This file is the hard interlock consumed by the triggered
                # depth launcher.  It is never written from a timer fallback:
                # three consecutive STM32 zero-speed reports are mandatory.
                self._write_ready_file(self.stop_ready_file)
                self.state = "measuring"
                self.depth_samples.clear()
                self.last_observation_sequence = -1
                self.depth_started_at = now
            return self.state

        if self.state == "measuring":
            self._cancel()
            if self.depth_result_file is not None:
                result = self._read_depth_result()
                if result is None:
                    if now - self.depth_started_at >= DEPTH_RESULT_TIMEOUT_S:
                        self._fail("triggered depth result timed out")
                    return self.state
                try:
                    result_timestamp = float(result["timestamp"])
                except (KeyError, TypeError, ValueError):
                    self._fail("triggered depth result has no valid timestamp")
                    return self.state
                if (
                        not math.isfinite(result_timestamp)
                        or result_timestamp
                        < self.depth_result_not_before_wall_s):
                    # A late writer from the previous handshake may recreate
                    # the old file after cleanup.  Ignore it until the current
                    # depth burst atomically replaces the file or times out.
                    if now - self.depth_started_at >= DEPTH_RESULT_TIMEOUT_S:
                        self._fail("triggered depth result remained stale")
                    return self.state
                status = str(result.get("status", ""))
                if status != "confirmed":
                    if status in (
                            "hazard_rejected", "pipeline_error", "timeout"):
                        self._fail(f"triggered depth failed: {status}")
                    return self.state
                if result.get("target_name") != self.locked_target_name:
                    self._fail("triggered depth target identity changed")
                    return self.state
                try:
                    depth_m = float(result["z_m"])
                    distance_mm = compute_approach_distance_mm(
                        [depth_m] * DEPTH_CONFIRM_SAMPLES,
                        self.locked_standoff_mm)
                except (KeyError, TypeError, ValueError):
                    self._fail("triggered depth result is invalid")
                    return self.state
                self.measured_depth_mm = int(round(depth_m * 1000.0))
                return self._start_approach_plan(distance_mm, now)
            if (
                    not self._fresh_target(observation, now)
                    or not observation_alignment_confirmed(observation)
                    or observation.get("name") != self.locked_target_name):
                self.state = "searching"
                self.depth_samples.clear()
                return self.state
            try:
                sequence = int(observation["observation_sequence"])
                depth_m = float(observation["z"])
                standoff_mm = int(observation["standoff_mm"])
            except (KeyError, TypeError, ValueError):
                self.state = "searching"
                self.depth_samples.clear()
                return self.state
            if sequence != self.last_observation_sequence:
                self.last_observation_sequence = sequence
                self.depth_samples.append(depth_m)
            if len(self.depth_samples) < DEPTH_CONFIRM_SAMPLES:
                return self.state
            try:
                distance_mm = compute_approach_distance_mm(
                    list(self.depth_samples), standoff_mm)
            except ValueError:
                self.depth_samples.clear()
                return self.state
            self.measured_depth_mm = int(round(
                sorted(self.depth_samples)[len(self.depth_samples) // 2]
                * 1000.0))
            return self._start_approach_plan(distance_mm, now)

        if self.state == "approaching":
            if now >= self.approach_deadline:
                # The current formal firmware executes and stops its encoder
                # distance action locally but does not yet publish ODOMETRY or
                # an action-complete event. Release the identical action after
                # a worst-case 80 mm/s observation window; any STM32 fault is
                # still forwarded and handled above before this point.
                return self._finish_approach(now)
            self.gateway.send_distance(
                self.motion_id,
                self.distance_mm,
                DISTANCE_MAXIMUM_SPEED_MM_S)
            if self.motion_seen and self.settled_samples >= SETTLED_SAMPLES:
                return self._finish_approach(now)
            return self.state

        if self.state == "capture_visual_approaching":
            if now >= self.capture_visual_deadline:
                self._fail("single-eye capture approach timed out")
                return self.state
            try:
                capture_ready = self._capture_range_ready(observation, now)
            except ValueError as error:
                self._fail(str(error))
                return self.state
            if capture_ready:
                self._cancel()
                self.state = "capture_waiting_stop"
                self.settled_samples = 0
                self.capture_stop_started_at = now
                self.capture_started_at = 0.0
                self.capture_next_command_at = 0.0
                self.capture_commanded = False
                return self.state
            self.gateway.send_command(
                CAPTURE_VISUAL_FORWARD_MM_S, 0, True
            )
            return self.state

        if self.state == "capture_raise_waiting_stop":
            self._cancel()
            if now - self.capture_stop_started_at >= BOX_CAPTURE_STOP_TIMEOUT_S:
                self._fail(
                    "chassis did not confirm stopped before raising box")
                return self.state
            if self.settled_samples < SETTLED_SAMPLES:
                return self.state
            self.gateway.send_actuator(
                BOX_ACTUATOR_ID,
                1,
                BOX_RAISE_TARGET_DDEG,
                BOX_CAPTURE_RATE_DDEG_S,
            )
            self.capture_started_at = now
            self.capture_next_command_at = (
                now + BOX_CAPTURE_COMMAND_PERIOD_S)
            self.state = "capture_raising"
            return self.state

        if self.state == "capture_raising":
            self._cancel()
            if now - self.last_odometry_at > BOX_CAPTURE_ODOMETRY_MAX_AGE_S:
                self._fail("odometry became stale while raising capture box")
                return self.state
            chassis_moving = (
                abs(self.last_left_speed) > SETTLED_SPEED_MM_S
                or abs(self.last_right_speed) > SETTLED_SPEED_MM_S
            )
            if chassis_moving:
                self._fail("chassis moved while raising capture box")
                return self.state
            if now >= self.capture_next_command_at:
                self.gateway.send_actuator(
                    BOX_ACTUATOR_ID,
                    1,
                    BOX_RAISE_TARGET_DDEG,
                    BOX_CAPTURE_RATE_DDEG_S,
                )
                self.capture_next_command_at = (
                    now + BOX_CAPTURE_COMMAND_PERIOD_S)
            if now - self.capture_started_at < BOX_RAISE_WAIT_S:
                return self.state

            # The servo has no position feedback.  End its pulse window before
            # allowing the second chassis distance action to start.
            self.gateway.send_actuator(BOX_ACTUATOR_ID, 0, 0, 0)
            self.capture_box_prepared = True
            final_leg_mm = self.capture_final_distance_mm
            if self.visual_capture_stop:
                return self._start_visual_capture_approach(now)
            if final_leg_mm <= APPROACH_DEADBAND_MM:
                return self._finish_approach(now)
            return self._start_distance_action(final_leg_mm, now)

        if self.state == "capture_waiting_stop":
            self._cancel()
            if now - self.capture_stop_started_at >= BOX_CAPTURE_STOP_TIMEOUT_S:
                self._fail(
                    "chassis did not confirm stopped before box capture")
                return self.state
            if self.settled_samples < SETTLED_SAMPLES:
                return self.state
            self.gateway.send_actuator(
                BOX_ACTUATOR_ID,
                1,
                BOX_CAPTURE_TARGET_DDEG,
                BOX_CAPTURE_RATE_DDEG_S,
            )
            self.capture_commanded = True
            self.capture_started_at = now
            self.capture_next_command_at = (
                now + BOX_CAPTURE_COMMAND_PERIOD_S)
            self.state = "capturing"
            return self.state

        if self.state == "capturing":
            self._cancel()
            if now - self.last_odometry_at > BOX_CAPTURE_ODOMETRY_MAX_AGE_S:
                self._fail("odometry became stale while lowering capture box")
                return self.state
            chassis_moving = (
                abs(self.last_left_speed) > SETTLED_SPEED_MM_S
                or abs(self.last_right_speed) > SETTLED_SPEED_MM_S
            )
            if chassis_moving:
                self._fail("chassis moved while lowering capture box")
                return self.state
            if now >= self.capture_next_command_at:
                self.gateway.send_actuator(
                    BOX_ACTUATOR_ID,
                    1,
                    BOX_CAPTURE_TARGET_DDEG,
                    BOX_CAPTURE_RATE_DDEG_S,
                )
                self.capture_next_command_at = (
                    now + BOX_CAPTURE_COMMAND_PERIOD_S)
            if now - self.capture_started_at >= BOX_CAPTURE_WAIT_S:
                self.state = "complete"
            return self.state

        self._fail(f"unsupported controller state: {self.state}")
        return self.state


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--gateway", type=Path,
        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument(
        "--alignment-url",
        default="http://127.0.0.1:8086/alignment.json")
    parser.add_argument(
        "--permit-motion", action="store_true",
        help="required acknowledgement for real chassis motion")
    parser.add_argument(
        "--capture-box", action="store_true",
        help=(
            "at 300 mm raise PC0 from 135 to 160 degrees, approach, then "
            "return to 135 degrees to enclose one green payload"))
    parser.add_argument(
        "--capture-forward-offset-mm", type=int,
        default=BOX_CAPTURE_FORWARD_OFFSET_MM,
        help=(
            "capture-only extra forward travel after the vision standoff; "
            "must be within 0..200 mm"))
    parser.add_argument(
        "--visual-capture-stop", action="store_true",
        help=(
            "after raising the box, use fresh v3 single-eye capture-range "
            "frames to drive straight and stop instead of the second "
            "DISTANCE_CMD"))
    parser.add_argument(
        "--target-name", default="",
        help=(
            "optional exact visual class allowed to enter alignment; the "
            "ordinary_ prefix remains the default for existing modes"))
    parser.add_argument(
        "--initialize-box-normal", action="store_true",
        help=(
            "after three zero-speed samples, command the calibrated 135-degree "
            "normal box pose before SEARCH begins"))
    exit_group = parser.add_mutually_exclusive_group()
    exit_group.add_argument(
        "--safe-zone-exit-b", action="store_true",
        help=(
            "default perpendicular start: verified right pivot near 45 degrees, "
            "then use the continuous 900 mm/s exit"))
    exit_group.add_argument(
        "--safe-zone-exit-c", action="store_true",
        help=(
            "start with the verified 45-degree C exit: "
            "900 mm/s for 2.8 seconds"))
    parser.add_argument(
        "--diagnose", action="store_true",
        help="run vision/planning with an in-memory gateway and never control")
    parser.add_argument(
        "--diagnose-seconds", type=float, default=10.0,
        help="maximum read-only planning diagnosis duration")
    parser.add_argument(
        "--depth-stop-request-file", type=Path,
        default=Path("/tmp/ordinary_core_triggered_depth.stop_request"))
    parser.add_argument(
        "--depth-stop-ready-file", type=Path,
        default=Path("/tmp/ordinary_core_triggered_depth.vehicle_stopped"))
    parser.add_argument(
        "--depth-result-file", type=Path,
        default=Path("/tmp/ordinary_core_triggered_depth.result.json"))
    return parser.parse_args()


def run_planning_diagnosis(alignment_url: str, duration_s: float) -> int:
    """Exercise live perception and planning without connecting to the gateway."""
    if not 1.0 <= duration_s <= 60.0:
        raise ValueError("--diagnose-seconds must be within 1..60")

    gateway = PlanningDiagnosisGateway()
    controller = MaterialsApproachController(
        gateway, motion_id_factory=lambda: 1)
    last_observation: dict[str, Any] = {}
    last_state = ""
    deadline = time.monotonic() + duration_s
    simulated_ready = {
        "type": "stm32_status",
        "stm_state": 5,
        "status_flags": REQUIRED_STATUS_FLAGS,
        "fault_code": 0,
    }

    while time.monotonic() < deadline:
        now = time.monotonic()
        observation = fetch_alignment_or_last(
            alignment_url, last_observation, now)
        if observation:
            last_observation = observation
        state = controller.step(observation, [simulated_ready], now)
        if state != last_state:
            print(
                f"materials diagnosis: {last_state or 'start'} -> {state}; "
                f"{controller.observation_diagnostic(observation, now)}",
                flush=True)
            last_state = state
        if gateway.commands:
            linear, angular, deadman = gateway.commands[-1]
            print(
                "materials diagnosis would send: "
                f"linear={linear} mm/s, angular={angular / 10.0:+.1f} deg/s, "
                f"deadman={deadman}",
                flush=True)
            return 0
        if gateway.pivots:
            direction, wheel_speed, deadman = gateway.pivots[-1]
            print(
                "materials diagnosis would send pivot: "
                f"direction={direction:+d}, wheel_speed={wheel_speed} mm/s, "
                f"deadman={deadman}",
                flush=True)
            return 0
        if gateway.distances:
            motion_id, distance_mm, maximum_speed = gateway.distances[-1]
            print(
                "materials diagnosis would send distance: "
                f"motion_id={motion_id}, distance={distance_mm} mm, "
                f"maximum_speed={maximum_speed} mm/s",
                flush=True)
            return 0
        if state == "fault":
            print(
                f"materials diagnosis fault: {controller.failure}",
                flush=True)
            return 2
        time.sleep(CONTROL_PERIOD_S)

    print(
        "materials diagnosis: no eligible motion was planned; "
        f"final_state={controller.state}",
        flush=True)
    return 3


def main() -> int:
    args = parse_args()
    if args.diagnose:
        if args.permit_motion:
            raise SystemExit(
                "refusing ambiguous request: --diagnose cannot use --permit-motion")
        return run_planning_diagnosis(
            args.alignment_url, args.diagnose_seconds)
    if not args.permit_motion:
        raise SystemExit(
            "refusing motion: start with --permit-motion after wheels-up checks")

    # The service remains separately named materials-approach, while the local
    # lease intentionally uses remote semantics so PB3/PB4/PB5 are not involved.
    gateway = GatewayClient("remote", args.gateway)
    gateway.connect()
    try:
        if args.safe_zone_exit_b:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            b_log_path = Path(
                f"/home/sunrise/materials_safe_zone_exit_b_{stamp}.jsonl")
            print(
                "materials approach: start -> turning_safe_zone_b",
                flush=True,
            )
            b_exit = SafeZoneExitBTest(gateway, b_log_path)
            final_angle_deg = b_exit.execute_turn_and_settle()
            print(f"B方案转向日志：{b_log_path}", flush=True)
            print(
                "materials approach: turning_safe_zone_b -> "
                f"exiting_safe_zone (angle={final_angle_deg:.2f} deg)",
                flush=True,
            )

        # B方案转向后已经处于已验证的45度朝向，直出阶段与C方案共用同一
        # 连续视觉预读状态机。目标在出区中出现时可直接衔接规划转向；
        # 未出现时则在出区结束的同一控制周期进入差速搜索。
        continuous_exit = args.safe_zone_exit_b or args.safe_zone_exit_c
        controller = MaterialsApproachController(
            gateway,
            stop_request_file=args.depth_stop_request_file,
            stop_ready_file=args.depth_stop_ready_file,
            depth_result_file=args.depth_result_file,
            safe_zone_exit_c=continuous_exit,
            capture_box=args.capture_box,
            visual_capture_stop=args.visual_capture_stop,
            initialize_box_normal=args.initialize_box_normal,
            target_name=args.target_name,
            capture_forward_offset_mm=args.capture_forward_offset_mm)
        last_state = "exiting_safe_zone" if args.safe_zone_exit_b else ""
        last_observation: dict[str, Any] = {}
        while controller.state not in ("complete", "fault"):
            now = time.monotonic()
            if controller.state == "approaching":
                # The STM32 distance action is immutable after launch. Keep its
                # refresh independent of the camera's near-field visibility.
                observation = {}
            else:
                observation = fetch_alignment_or_last(
                    args.alignment_url, last_observation, now)
                if observation:
                    last_observation = observation
            state = controller.step(
                observation, gateway.receive_available(), now)
            if state != last_state:
                print(
                    f"materials approach: {last_state or 'start'} -> {state}; "
                    f"{controller.observation_diagnostic(observation, now)}",
                    flush=True)
                last_state = state
            time.sleep(CONTROL_PERIOD_S)
        if controller.state == "fault":
            raise RuntimeError(
                controller.failure or "materials approach fault")
        measured_depth = (
            "unknown" if controller.measured_depth_mm is None
            else f"{controller.measured_depth_mm} mm")
        print(
            "materials approach complete: "
            f"measured_depth={measured_depth}, "
            f"commanded_distance={controller.total_commanded_distance_mm} mm, "
            f"box_capture_commanded={controller.capture_commanded}",
            flush=True)
    finally:
        try:
            gateway.cancel()
        finally:
            try:
                gateway.send_actuator(1, 0, 0, 0)
            except (OSError, RuntimeError):
                pass
            finally:
                MaterialsApproachController._remove_file(
                    args.depth_stop_ready_file)
                gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
