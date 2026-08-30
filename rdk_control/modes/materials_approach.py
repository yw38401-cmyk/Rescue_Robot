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
import json
import math
import os
from pathlib import Path
import time
from typing import Any, Callable
from urllib.request import Request, urlopen

from gateway_client import GatewayClient


# Reuse the already-frozen remote-control commands. Do not duplicate chassis
# calibration or PWM parameters on the RDK.
ALIGN_FORWARD_MM_S = 300
ALIGN_REVERSE_MM_S = -300
ALIGN_ANGULAR_DDEG_S = 600
DISTANCE_MAXIMUM_SPEED_MM_S = 300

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
ALIGNMENT_NO_PROGRESS_TIMEOUT_S = 5.0
ALIGNMENT_HARD_TIMEOUT_S = 15.0
ALIGNMENT_ERROR_PROGRESS_RATIO = 0.10
ALIGNMENT_COVERAGE_PROGRESS = 0.02
MIN_BOX_INSIDE_RATIO = 0.90
MIN_ALIGN_CONFIRM_FRAMES = 2

# The current formal STM32 implementation publishes these bits in remote mode:
# heartbeat online, remote start/motion latch, IMU ready, battery sample valid.
# Motion safety itself is additionally enforced before STM32 reports state=5.
REQUIRED_STATUS_FLAGS = (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5)


class PlanningDiagnosisGateway:
    """In-memory sink used by --diagnose; it never opens the control socket."""

    def __init__(self) -> None:
        self.commands: list[tuple[int, int, bool]] = []
        self.distances: list[tuple[int, int, int]] = []
        self.cancel_count = 0

    def send_command(self, linear: int, angular: int, deadman: bool) -> None:
        self.commands.append((linear, angular, deadman))

    def send_distance(
            self, motion_id: int, distance_mm: int,
            maximum_speed_mm_s: int) -> None:
        self.distances.append(
            (motion_id, distance_mm, maximum_speed_mm_s))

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

    SEARCH is intentionally stationary until field-boundary perception or a
    mechanically verified gimbal scan is available.  It must never invent a
    blind chassis patrol merely because the target is outside the camera view.
    """

    def __init__(
            self, gateway: GatewayClient,
            motion_id_factory: Callable[[], int] | None = None,
            stop_request_file: Path | None = None,
            stop_ready_file: Path | None = None,
            depth_result_file: Path | None = None) -> None:
        self.gateway = gateway
        self.motion_id_factory = motion_id_factory or self._default_motion_id
        self.state = "searching"
        self.status_ready = False
        self.last_status_at = float("-inf")
        self.last_left_speed = 0
        self.last_right_speed = 0
        self.settled_samples = 0
        self.settling_started_at = 0.0
        self.planning_angles_deg: deque[float] = deque(
            maxlen=PLANNING_CONFIRM_SAMPLES)
        self.planning_depths_m: deque[float] = deque(
            maxlen=PLANNING_CONFIRM_SAMPLES)
        self.planning_target_name = ""
        self.planning_last_sequence = -1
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
        self.approach_deadline = 0.0
        self.motion_seen = False
        self.failure = ""
        self.stop_request_file = stop_request_file
        self.stop_ready_file = stop_ready_file
        self.depth_result_file = depth_result_file
        self.depth_started_at = 0.0
        self.locked_standoff_mm = 0
        self._remove_file(self.stop_ready_file)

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
        self.reverse_recovery_attempted = False
        self.depth_started_at = 0.0
        self.locked_standoff_mm = 0
        self._remove_file(self.stop_ready_file)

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
            and bool(observation.get("name"))
        )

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
            self._reset_alignment_attempt()
            self.state = "searching"
            return self.state

        if self.state in ("searching", "planning", "aligning"):
            if not self._fresh_target(observation, now):
                self._cancel()
                self._reset_alignment_attempt()
                self.state = "searching"
                return self.state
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
                self.alignment_progress_at = now
                return self.state
            if direction == "aligned":
                self._cancel()
                self._reset_alignment_motion()
                self.state = "searching"
                return self.state

            if self.state in ("searching", "planning"):
                self._cancel()
                if not self._collect_planning_sample(observation):
                    self.state = "planning"
                    return self.state
                if len(self.planning_angles_deg) < PLANNING_CONFIRM_SAMPLES:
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
            if (
                    not self._fresh_target(observation, now)
                    or not observation_alignment_confirmed(observation)
                    or observation.get("name") != self.locked_target_name):
                self.state = "searching"
                self._reset_alignment_motion()
                self.settled_samples = 0
                if (
                        not self._fresh_target(observation, now)
                        or observation.get("name")
                        != self.locked_target_name):
                    self._reset_alignment_attempt()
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
                status = str(result.get("status", ""))
                if status != "confirmed":
                    if status in (
                            "hazard_rejected", "pipeline_error", "timeout"):
                        self._fail(f"triggered depth failed: {status}")
                    return self.state
                try:
                    depth_m = float(result["z_m"])
                    distance_mm = compute_approach_distance_mm(
                        [depth_m] * DEPTH_CONFIRM_SAMPLES,
                        self.locked_standoff_mm)
                except (KeyError, TypeError, ValueError):
                    self._fail("triggered depth result is invalid")
                    return self.state
                if distance_mm <= APPROACH_DEADBAND_MM:
                    self.state = "complete"
                    return self.state
                if distance_mm > 4000:
                    self._fail("measured approach distance exceeds 4000 mm")
                    return self.state
                self.motion_id = self.motion_id_factory()
                if not 1 <= self.motion_id <= 0xFFFF:
                    self._fail("motion id factory returned an invalid id")
                    return self.state
                self.distance_mm = distance_mm
                self.motion_seen = False
                self.settled_samples = 0
                self.approach_deadline = (
                    now + distance_mm / 80.0 + APPROACH_TIMEOUT_MARGIN_S)
                self._remove_file(self.stop_ready_file)
                self.gateway.send_distance(
                    self.motion_id, distance_mm,
                    DISTANCE_MAXIMUM_SPEED_MM_S)
                self.state = "approaching"
                return self.state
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
            if distance_mm <= APPROACH_DEADBAND_MM:
                self._cancel()
                self.state = "complete"
                return self.state
            if distance_mm > 4000:
                self._fail("measured approach distance exceeds 4000 mm")
                return self.state
            self.motion_id = self.motion_id_factory()
            if not 1 <= self.motion_id <= 0xFFFF:
                self._fail("motion id factory returned an invalid id")
                return self.state
            self.distance_mm = distance_mm
            self.motion_seen = False
            self.settled_samples = 0
            self.approach_deadline = (
                now + distance_mm / 80.0 + APPROACH_TIMEOUT_MARGIN_S)
            self.gateway.send_distance(
                self.motion_id, distance_mm, DISTANCE_MAXIMUM_SPEED_MM_S)
            self.state = "approaching"
            return self.state

        if self.state == "approaching":
            if now >= self.approach_deadline:
                # The current formal firmware executes and stops its encoder
                # distance action locally but does not yet publish ODOMETRY or
                # an action-complete event. Release the identical action after
                # a worst-case 80 mm/s observation window; any STM32 fault is
                # still forwarded and handled above before this point.
                self._cancel()
                self.state = "complete"
                return self.state
            self.gateway.send_distance(
                self.motion_id,
                self.distance_mm,
                DISTANCE_MAXIMUM_SPEED_MM_S)
            if self.motion_seen and self.settled_samples >= SETTLED_SAMPLES:
                self._cancel()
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
                f"materials diagnosis: {last_state or 'start'} -> {state}",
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
    controller = MaterialsApproachController(
        gateway,
        stop_request_file=args.depth_stop_request_file,
        stop_ready_file=args.depth_stop_ready_file,
        depth_result_file=args.depth_result_file)
    last_state = ""
    last_observation: dict[str, Any] = {}
    try:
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
                    f"materials approach: {last_state or 'start'} -> {state}",
                    flush=True)
                last_state = state
            time.sleep(CONTROL_PERIOD_S)
        if controller.state == "fault":
            raise RuntimeError(
                controller.failure or "materials approach fault")
        print(
            f"materials approach complete: distance={controller.distance_mm} mm",
            flush=True)
    finally:
        try:
            gateway.cancel()
        finally:
            MaterialsApproachController._remove_file(
                args.depth_stop_ready_file)
            gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
