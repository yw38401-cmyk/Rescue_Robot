from __future__ import annotations

from pathlib import Path
import json
import sys
import tempfile
import time
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

from materials_approach import (  # noqa: E402
    ALIGN_ANGULAR_DDEG_S,
    ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP,
    ALIGN_FORWARD_MM_S,
    ALIGN_REVERSE_MM_S,
    ALIGN_FULL_SPEED_ERROR_MULTIPLIER,
    ALIGNMENT_HARD_TIMEOUT_S,
    ALIGNMENT_NO_PROGRESS_TIMEOUT_S,
    ALIGN_MIN_ANGULAR_DDEG_S,
    BOX_ACTUATOR_ID,
    BOX_CAPTURE_RATE_DDEG_S,
    BOX_CAPTURE_ODOMETRY_MAX_AGE_S,
    BOX_CAPTURE_STOP_TIMEOUT_S,
    BOX_CAPTURE_TARGET_DDEG,
    BOX_CAPTURE_WAIT_S,
    BOX_RAISE_STANDOFF_MM,
    BOX_CAPTURE_FORWARD_OFFSET_MM,
    BOX_CAPTURE_MAX_DEPTH_OVERRUN_MM,
    BOX_RAISE_TARGET_DDEG,
    BOX_RAISE_WAIT_S,
    DISTANCE_MAXIMUM_SPEED_MM_S,
    FORWARD_MIN_TURN_RADIUS_MM,
    MaterialsApproachController,
    PlanningDiagnosisGateway,
    PLANNING_CONFIRM_SAMPLES,
    REVERSE_ALIGNMENT_MAX_S,
    REQUIRED_STATUS_FLAGS,
    SEARCH_CONFIRM_SAMPLES,
    SEARCH_HARD_TIMEOUT_S,
    SEARCH_PIVOT_DIRECTION,
    SEARCH_PIVOT_WHEEL_SPEED_MM_S,
    SAFE_ZONE_EXIT_C_DURATION_S,
    SAFE_ZONE_EXIT_C_LINEAR_MM_S,
    SETTLE_HOLD_S,
    SETTLING_ALIGNMENT_GRACE_S,
    STATUS_MAX_AGE_S,
    TARGET_REACQUIRE_GRACE_S,
    compute_alignment_angular_target,
    compute_approach_distance_mm,
    choose_alignment_linear_mm_s,
    fetch_alignment_or_last,
    slew_alignment_angular,
)


READY = {
    "type": "stm32_status",
    "stm_state": 5,
    "status_flags": REQUIRED_STATUS_FLAGS,
    "fault_code": 0,
}


class FakeGateway:
    def __init__(self) -> None:
        self.commands = []
        self.pivots = []
        self.distances = []
        self.actuators = []
        self.cancel_count = 0

    def send_command(self, linear, angular, deadman):
        self.commands.append((linear, angular, deadman))

    def send_pivot(self, direction, wheel_speed_mm_s, deadman):
        self.pivots.append((direction, wheel_speed_mm_s, deadman))

    def send_distance(self, motion_id, distance_mm, maximum_speed_mm_s):
        self.distances.append(
            (motion_id, distance_mm, maximum_speed_mm_s))

    def send_actuator(
            self, actuator_id, control_mode,
            target_ddeg, maximum_rate_ddeg_s):
        self.actuators.append((
            actuator_id, control_mode,
            target_ddeg, maximum_rate_ddeg_s))

    def cancel(self):
        self.cancel_count += 1


def observation(
        sequence: int, state: str, now: float, z: float = 0.8,
        box_inside_ratio: float | None = None,
        confirm_count: int | None = None,
        error_px: float | None = None,
        tolerance_px: float = 10.0,
        name: str = "ordinary_green_cube",
        standoff_mm: int = 300):
    if box_inside_ratio is None:
        box_inside_ratio = 0.92 if state == "aligned" else 0.40
    if confirm_count is None:
        confirm_count = 2 if state == "aligned" else 0
    if error_px is None:
        if state == "left":
            error_px = -20.0
        elif state == "right":
            error_px = 20.0
        else:
            error_px = 0.0
    return {
        "state": state,
        "aligned": state == "aligned",
        "name": name,
        "z": z,
        "standoff_mm": standoff_mm,
        "observation_sequence": sequence,
        "observed_monotonic_s": now,
        "box_inside_ratio": box_inside_ratio,
        "required_box_inside_ratio": 0.90,
        "confirm_count": confirm_count,
        "error_px": error_px,
        "tolerance_px": tolerance_px,
        "angle_deg": error_px * 0.1,
    }


def odometry(left: int, right: int):
    return {
        "type": "stm32_message",
        "left_speed_mm_s": left,
        "right_speed_mm_s": right,
    }


def waiting_observation(sequence: int, now: float):
    return {
        "state": "waiting",
        "aligned": False,
        "operation_mode": "search",
        "observation_sequence": sequence,
        "observed_monotonic_s": now,
    }


class DistanceCalculationTests(unittest.TestCase):
    def test_uses_stable_median_forward_depth_and_vision_standoff(self):
        self.assertEqual(
            compute_approach_distance_mm([0.79, 0.80, 0.81], 300), 500)

    def test_rejects_unstable_depth(self):
        with self.assertRaises(ValueError):
            compute_approach_distance_mm([0.70, 0.80, 0.90], 300)

    def test_rejects_non_finite_or_non_positive_depth(self):
        for samples in ([0.0, 0.8, 0.8], [-0.1, 0.8, 0.8],
                        [float("nan"), 0.8, 0.8]):
            with self.subTest(samples=samples):
                with self.assertRaises(ValueError):
                    compute_approach_distance_mm(samples, 300)

    def test_rejects_standoff_outside_protocol_range(self):
        for standoff_mm in (0, 4001):
            with self.subTest(standoff_mm=standoff_mm):
                with self.assertRaises(ValueError):
                    compute_approach_distance_mm(
                        [0.79, 0.80, 0.81], standoff_mm)


class AlignmentAngularProfileTests(unittest.TestCase):
    def test_smoothstep_spans_three_visual_bandwidths(self):
        near = observation(
            1, "left", 1.0, error_px=0.0, tolerance_px=10.0)
        half = observation(
            2, "left", 1.0, error_px=-15.0, tolerance_px=10.0)
        far = observation(
            3, "left", 1.0, error_px=-30.0, tolerance_px=10.0)
        self.assertEqual(
            compute_alignment_angular_target(near),
            ALIGN_MIN_ANGULAR_DDEG_S)
        self.assertEqual(compute_alignment_angular_target(half), 340)
        self.assertEqual(
            compute_alignment_angular_target(far), ALIGN_ANGULAR_DDEG_S)
        self.assertEqual(ALIGN_FULL_SPEED_ERROR_MULTIPLIER, 3.0)

    def test_direction_controls_only_the_target_sign(self):
        left = observation(
            1, "left", 1.0, error_px=-5.0, tolerance_px=10.0)
        right = observation(
            2, "right", 1.0, error_px=5.0, tolerance_px=10.0)
        self.assertEqual(
            compute_alignment_angular_target(left),
            -compute_alignment_angular_target(right))

    def test_visual_angle_sign_is_converted_to_vehicle_yaw_sign(self):
        left = observation(1, "left", 1.0, error_px=-5.0)
        right = observation(2, "right", 1.0, error_px=5.0)
        self.assertGreater(compute_alignment_angular_target(left), 0)
        self.assertLess(compute_alignment_angular_target(right), 0)

    def test_slew_limit_crosses_zero_without_a_command_jump(self):
        self.assertEqual(
            slew_alignment_angular(0, ALIGN_ANGULAR_DDEG_S),
            ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP)
        self.assertEqual(slew_alignment_angular(60, -360), 0)
        self.assertEqual(
            slew_alignment_angular(0, -360),
            -ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP)


class ObservationReadTests(unittest.TestCase):
    def test_transient_http_failure_reuses_fresh_observation(self):
        previous = observation(8, "left", 1.0)

        def fail(_url):
            raise TimeoutError("busy")

        self.assertIs(
            fetch_alignment_or_last("unused", previous, 1.2, fail),
            previous)

    def test_http_failure_never_reuses_stale_observation(self):
        previous = observation(8, "left", 1.0)

        def fail(_url):
            raise TimeoutError("busy")

        self.assertEqual(
            fetch_alignment_or_last("unused", previous, 1.5, fail), {})


class AlignmentDirectionPlanningTests(unittest.TestCase):
    def test_far_target_uses_forward_arc(self):
        self.assertEqual(
            choose_alignment_linear_mm_s(
                [8.0, 8.2, 7.9], [0.80, 0.81, 0.79], 300),
            ALIGN_FORWARD_MM_S)

    def test_near_target_uses_reverse_arc_from_frozen_radius(self):
        near_depth_m = (300.0 + FORWARD_MIN_TURN_RADIUS_MM - 1.0) / 1000.0
        self.assertEqual(
            choose_alignment_linear_mm_s(
                [-8.0, -8.2, -7.9],
                [near_depth_m] * PLANNING_CONFIRM_SAMPLES,
                300),
            ALIGN_REVERSE_MM_S)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.gateway = FakeGateway()
        self.controller = MaterialsApproachController(
            self.gateway, motion_id_factory=lambda: 42)

    def test_starts_in_stationary_search_state(self):
        self.assertEqual(self.controller.state, "searching")
        state = self.controller.step({}, [READY], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])
        self.assertEqual(self.gateway.distances, [])
        self.assertGreater(self.gateway.cancel_count, 0)

    def test_optional_c_exit_runs_verified_command_before_search(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway,
            motion_id_factory=lambda: 42,
            safe_zone_exit_c=True)

        state = controller.step(
            waiting_observation(1, 1.0), [READY], 1.0)
        self.assertEqual(state, "exiting_safe_zone")
        self.assertEqual(
            gateway.commands[-1],
            (SAFE_ZONE_EXIT_C_LINEAR_MM_S, 0, True))

        controller.step(
            waiting_observation(2, 1.05), [READY], 1.05)
        cancel_count = gateway.cancel_count
        finish_time = 1.0 + SAFE_ZONE_EXIT_C_DURATION_S + 0.01
        state = controller.step(
            waiting_observation(3, finish_time), [READY], finish_time)
        self.assertEqual(state, "searching")
        self.assertEqual(
            gateway.pivots[-1],
            (SEARCH_PIVOT_DIRECTION, SEARCH_PIVOT_WHEEL_SPEED_MM_S, True))
        self.assertEqual(gateway.cancel_count, cancel_count)

    def test_c_mode_target_confirmation_keeps_moving_into_alignment(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway,
            motion_id_factory=lambda: 42,
            safe_zone_exit_c=True)
        controller.state = "searching"

        cancel_count = gateway.cancel_count
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            state = controller.step(
                observation(sequence, "right", now), [READY], now)

        self.assertEqual(state, "aligning")
        self.assertEqual(gateway.cancel_count, cancel_count)
        self.assertEqual(len(gateway.commands), PLANNING_CONFIRM_SAMPLES)
        self.assertTrue(all(
            command[0] == ALIGN_FORWARD_MM_S
            and command[2] is True
            for command in gateway.commands
        ))
        self.assertTrue(all(
            command[1] < 0 for command in gateway.commands))

    def test_status_loss_during_c_exit_faults_without_restarting_exit(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway,
            motion_id_factory=lambda: 42,
            safe_zone_exit_c=True)
        controller.step(waiting_observation(1, 1.0), [READY], 1.0)

        stale_time = 1.0 + STATUS_MAX_AGE_S + 0.1
        state = controller.step(
            waiting_observation(2, stale_time), [], stale_time)
        self.assertEqual(state, "fault")
        self.assertIn("safe-zone exit", controller.failure)

    def test_two_fresh_waiting_frames_start_bounded_pivot_search(self):
        state = self.controller.step(
            waiting_observation(1, 1.0), [READY], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])

        state = self.controller.step(
            waiting_observation(2, 1.05), [READY], 1.05)
        self.assertEqual(state, "searching")
        self.assertEqual(
            self.gateway.pivots[-1],
            (SEARCH_PIVOT_DIRECTION, SEARCH_PIVOT_WHEEL_SPEED_MM_S, True))
        self.assertEqual(SEARCH_CONFIRM_SAMPLES, 2)

        cancel_count = self.gateway.cancel_count
        self.controller.step(
            waiting_observation(3, 1.10), [READY], 1.10)
        self.assertEqual(self.gateway.cancel_count, cancel_count)

    def test_duplicate_waiting_frame_cannot_arm_search_motion(self):
        for now in (1.0, 1.05, 1.10):
            self.controller.step(
                waiting_observation(1, now), [READY], now)
        self.assertEqual(self.gateway.commands, [])

    def test_search_stops_as_soon_as_ordinary_target_appears(self):
        self.controller.step(
            waiting_observation(1, 1.0), [READY], 1.0)
        self.controller.step(
            waiting_observation(2, 1.05), [READY], 1.05)
        pivot_count = len(self.gateway.pivots)
        cancel_count = self.gateway.cancel_count

        state = self.controller.step(
            observation(3, "left", 1.10), [READY], 1.10)
        self.assertEqual(state, "planning")
        self.assertEqual(len(self.gateway.pivots), pivot_count)
        self.assertGreater(self.gateway.cancel_count, cancel_count)

    def test_search_timeout_faults_and_cancels(self):
        self.controller.step(
            waiting_observation(1, 1.0), [READY], 1.0)
        self.controller.step(
            waiting_observation(2, 1.05), [READY], 1.05)
        cancel_count = self.gateway.cancel_count
        timeout_at = 1.05 + SEARCH_HARD_TIMEOUT_S
        state = self.controller.step(
            waiting_observation(3, timeout_at), [READY], timeout_at)
        self.assertEqual(state, "fault")
        self.assertIn("not found", self.controller.failure)
        self.assertGreater(self.gateway.cancel_count, cancel_count)

    def test_stale_waiting_frame_never_starts_search_motion(self):
        state = self.controller.step(
            waiting_observation(1, 0.0), [READY], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])

    def test_planning_diagnosis_gateway_only_records_would_send(self):
        gateway = PlanningDiagnosisGateway()
        gateway.cancel()
        gateway.send_command(300, -60, True)
        gateway.send_distance(1, 500, 300)
        self.assertEqual(gateway.cancel_count, 1)
        self.assertEqual(gateway.commands, [(300, -60, True)])
        self.assertEqual(gateway.distances, [(1, 500, 300)])

    def start_far_alignment(
            self, error_px: float = -20.0,
            start_time: float = 1.0) -> tuple[int, float]:
        """Feed the three stationary planning frames and start motion."""
        state = ""
        now = start_time
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = start_time + (sequence - 1) * 0.05
            state = self.controller.step(
                observation(
                    sequence, "left", now, z=0.8,
                    error_px=error_px),
                [READY], now)
        self.assertEqual(state, "aligning")
        return PLANNING_CONFIRM_SAMPLES, now

    def enter_measuring(self, start_time: float = 1.0) -> float:
        """Confirm alignment and prove zero wheel speed before depth use."""
        state = self.controller.step(
            observation(1, "aligned", start_time), [READY], start_time)
        self.assertEqual(state, "settling")
        now = start_time
        for index in range(3):
            now = start_time + 0.05 * (index + 1)
            state = self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
        self.assertEqual(state, "measuring")
        return now

    def test_target_side_maps_to_continuous_ramped_turn_without_stop(self):
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            state = self.controller.step(
                observation(sequence, "left", 1.0 + sequence * 0.05),
                [READY], 1.0 + sequence * 0.05)
        self.assertEqual(state, "aligning")
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_FORWARD_MM_S,
             ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP, True))

        cancel_count = self.gateway.cancel_count
        self.controller.step(
            observation(4, "right", 1.20), [], 1.20)
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_FORWARD_MM_S, 0, True))
        self.assertEqual(self.gateway.cancel_count, cancel_count)

        self.controller.step(
            observation(5, "right", 1.25), [], 1.25)
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_FORWARD_MM_S,
             -ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP, True))

    def test_near_target_reverses_then_waits_full_settle_before_forward(self):
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            state = self.controller.step(
                observation(sequence, "right", now, z=0.60),
                [READY], now)
        self.assertEqual(state, "aligning")
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_REVERSE_MM_S,
             -ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP, True))

        reverse_started = self.controller.reverse_started_at
        switch_time = reverse_started + REVERSE_ALIGNMENT_MAX_S
        state = self.controller.step(
            observation(4, "right", switch_time, z=0.65),
            [READY], switch_time)
        self.assertEqual(state, "direction_settling")
        command_count = len(self.gateway.commands)

        state = self.controller.step(
            observation(5, "right", switch_time + 0.79, z=0.65),
            [READY], switch_time + 0.79)
        self.assertEqual(state, "direction_settling")
        self.assertEqual(len(self.gateway.commands), command_count)

        state = self.controller.step(
            observation(6, "right", switch_time + 0.80, z=0.65),
            [READY], switch_time + 0.80)
        self.assertEqual(state, "aligning")
        state = self.controller.step(
            observation(7, "right", switch_time + 0.85, z=0.65),
            [READY], switch_time + 0.85)
        self.assertEqual(state, "aligning")
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_FORWARD_MM_S,
             -ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP, True))

    def test_reverse_reaches_visual_clearance_before_time_limit(self):
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            state = self.controller.step(
                observation(sequence, "left", now, z=0.60),
                [READY], now)
        self.assertEqual(state, "aligning")
        self.assertEqual(self.gateway.commands[-1][0], ALIGN_REVERSE_MM_S)

        now += 0.10
        clearance_m = (300.0 + FORWARD_MIN_TURN_RADIUS_MM) / 1000.0
        state = self.controller.step(
            observation(4, "left", now, z=clearance_m),
            [READY], now)
        self.assertEqual(state, "direction_settling")

    def test_angle_side_disagreement_never_starts_motion(self):
        state = ""
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            sample = observation(sequence, "left", now, z=0.8)
            sample["angle_deg"] = 5.0
            state = self.controller.step(sample, [READY], now)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])

    def test_visual_progress_allows_alignment_beyond_five_seconds(self):
        _, alignment_start = self.start_far_alignment(error_px=-50.0)

        for sequence, now, error_px in (
                (4, alignment_start + 4.0, -40.0),
                (5, alignment_start + 8.0, -30.0)):
            state = self.controller.step(
                observation(
                    sequence, "left", now, error_px=error_px,
                    tolerance_px=10.0),
                [READY], now)
        self.assertEqual(state, "aligning")
        self.assertEqual(self.controller.failure, "")

    def test_no_visual_progress_uses_one_bounded_reverse_recovery(self):
        _, alignment_start = self.start_far_alignment(error_px=-50.0)
        now = alignment_start + ALIGNMENT_NO_PROGRESS_TIMEOUT_S
        state = self.controller.step(
            observation(
                4, "left", now, error_px=-50.0,
                tolerance_px=10.0),
            [READY], now)
        self.assertEqual(state, "aligning")
        self.assertEqual(self.controller.failure, "")
        self.assertTrue(self.controller.reverse_recovery_attempted)
        self.assertEqual(
            self.gateway.commands[-1],
            (ALIGN_REVERSE_MM_S,
             ALIGN_ANGULAR_SLEW_DDEG_S_PER_STEP, True))

        reverse_end = now + REVERSE_ALIGNMENT_MAX_S
        state = self.controller.step(
            observation(
                5, "left", reverse_end, error_px=-50.0,
                tolerance_px=10.0),
            [READY], reverse_end)
        self.assertEqual(state, "direction_settling")

        forward_resume = reverse_end + SETTLE_HOLD_S
        state = self.controller.step(
            observation(
                6, "left", forward_resume, error_px=-50.0,
                tolerance_px=10.0),
            [READY], forward_resume)
        self.assertEqual(state, "aligning")

        now = forward_resume + ALIGNMENT_NO_PROGRESS_TIMEOUT_S
        state = self.controller.step(
            observation(
                7, "left", now, error_px=-50.0,
                tolerance_px=10.0),
            [READY], now)
        self.assertEqual(state, "fault")
        self.assertIn("after reverse recovery", self.controller.failure)

    def test_hard_timeout_still_stops_continuously_improving_search(self):
        _, alignment_start = self.start_far_alignment(error_px=-150.0)
        for sequence, elapsed, error_px in (
                (4, 4.0, -140.0),
                (5, 8.0, -130.0),
                (6, 12.0, -120.0),
                (7, ALIGNMENT_HARD_TIMEOUT_S, -110.0)):
            now = alignment_start + elapsed
            state = self.controller.step(
                observation(
                    sequence, "left", now, error_px=error_px,
                    tolerance_px=10.0),
                [READY], now)
        self.assertEqual(state, "fault")
        self.assertIn("15 seconds", self.controller.failure)

    def test_losing_90_percent_during_settle_keeps_hard_deadline(self):
        _, alignment_start = self.start_far_alignment(error_px=-20.0)
        self.assertEqual(
            self.controller.step(
                observation(4, "aligned", 2.0), [READY], 2.0),
            "settling")
        self.assertEqual(
            self.controller.step(
                observation(
                    5, "left", 2.0 + SETTLING_ALIGNMENT_GRACE_S + 0.01,
                    box_inside_ratio=0.89,
                    confirm_count=0, error_px=-10.0),
                [READY], 2.0 + SETTLING_ALIGNMENT_GRACE_S + 0.01),
            "searching")
        for sequence, now in ((6, 3.6), (7, 3.65)):
            self.controller.step(
                observation(
                    sequence, "left", now, error_px=-8.0,
                    tolerance_px=10.0),
                [READY], now)
        now = alignment_start + ALIGNMENT_HARD_TIMEOUT_S
        state = self.controller.step(
            observation(
                8, "left", now, error_px=-5.0,
                tolerance_px=10.0),
            [READY], now)
        self.assertEqual(state, "fault")
        self.assertIn("15 seconds", self.controller.failure)

    def test_stale_or_missing_target_never_commands_motion(self):
        state = self.controller.step(
            observation(1, "left", 0.0), [READY], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])
        self.assertGreater(self.gateway.cancel_count, 0)

    def test_hazard_or_timeout_visual_state_never_commands_motion(self):
        for index, visual_state in enumerate(
                ("hazard_rejected", "timeout", "searching"), start=1):
            with self.subTest(visual_state=visual_state):
                now = float(index)
                sample = observation(index, visual_state, now)
                sample["aligned"] = False
                state = self.controller.step(sample, [READY], now)
                self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])
        self.assertEqual(self.gateway.distances, [])

    def test_duplicate_planning_frame_cannot_start_motion(self):
        for now in (1.0, 1.05, 1.10, 1.15):
            state = self.controller.step(
                observation(1, "left", now), [READY], now)
        self.assertEqual(state, "planning")
        self.assertEqual(self.gateway.commands, [])

    def test_one_empty_search_frame_does_not_clear_stationary_plan(self):
        state = self.controller.step(
            observation(1, "left", 1.0), [READY], 1.0)
        self.assertEqual(state, "planning")
        self.assertEqual(len(self.controller.planning_angles_deg), 1)

        state = self.controller.step(
            waiting_observation(2, 1.05), [READY], 1.05)
        self.assertEqual(state, "planning")
        self.assertEqual(len(self.controller.planning_angles_deg), 1)
        self.assertEqual(self.gateway.pivots, [])

        for sequence, now in ((3, 1.10), (4, 1.15)):
            state = self.controller.step(
                observation(sequence, "left", now), [READY], now)
        self.assertEqual(state, "aligning")
        self.assertEqual(self.gateway.commands[-1][0], ALIGN_FORWARD_MM_S)

    def test_planning_gap_longer_than_grace_returns_to_search(self):
        self.controller.step(
            observation(1, "left", 1.0), [READY], 1.0)
        expired_at = 1.0 + TARGET_REACQUIRE_GRACE_S + 0.01
        state = self.controller.step(
            waiting_observation(2, expired_at), [READY], expired_at)
        self.assertEqual(state, "searching")
        self.assertEqual(len(self.controller.planning_angles_deg), 0)
        self.assertEqual(self.gateway.pivots, [])

    def test_target_change_during_planning_does_not_mix_samples(self):
        self.controller.step(
            observation(1, "left", 1.0, name="ordinary_green_cube"),
            [READY], 1.0)
        self.controller.step(
            observation(2, "left", 1.05, name="ordinary_green_cube"),
            [READY], 1.05)
        state = self.controller.step(
            observation(3, "left", 1.10, name="ordinary_orange_cube"),
            [READY], 1.10)
        self.assertEqual(state, "planning")
        self.assertEqual(len(self.controller.planning_angles_deg), 1)
        self.assertEqual(self.gateway.commands, [])

    def test_nonordinary_target_is_swept_past_while_searching_ordinary(self):
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            sample = observation(
                sequence, "left", now,
                name="casualty_orange_cube")
            sample["operation_mode"] = "search"
            state = self.controller.step(sample, [READY], now)
        self.assertEqual(state, "searching")
        self.assertEqual(
            self.gateway.pivots[-1],
            (SEARCH_PIVOT_DIRECTION, SEARCH_PIVOT_WHEEL_SPEED_MM_S, True))


    def test_target_loss_during_alignment_cancels_immediately(self):
        sequence, now = self.start_far_alignment()
        cancel_count = self.gateway.cancel_count
        lost = observation(sequence + 1, "searching", now + 0.05)
        lost["name"] = ""
        state = self.controller.step(lost, [READY], now + 0.05)
        self.assertEqual(state, "searching")
        self.assertGreater(self.gateway.cancel_count, cancel_count)

    def test_brief_empty_frame_stops_but_preserves_alignment_attempt(self):
        sequence, now = self.start_far_alignment()
        alignment_started_at = self.controller.alignment_started_at
        cancel_count = self.gateway.cancel_count

        state = self.controller.step(
            waiting_observation(sequence + 1, now + 0.05),
            [READY], now + 0.05)
        self.assertEqual(state, "aligning")
        self.assertGreater(self.gateway.cancel_count, cancel_count)
        self.assertEqual(
            self.controller.alignment_started_at, alignment_started_at)

        state = self.controller.step(
            observation(sequence + 2, "left", now + 0.10),
            [READY], now + 0.10)
        self.assertEqual(state, "aligning")
        self.assertEqual(self.gateway.commands[-1][0], ALIGN_FORWARD_MM_S)

    def test_incomplete_remote_status_never_commands_motion(self):
        incomplete = dict(READY, status_flags=REQUIRED_STATUS_FLAGS & ~(1 << 4))
        state = self.controller.step(
            observation(1, "left", 1.0), [incomplete], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])

    def test_aligned_label_without_90_percent_overlap_never_advances(self):
        state = self.controller.step(
            observation(
                1, "aligned", 1.0,
                box_inside_ratio=0.899, confirm_count=2),
            [READY], 1.0)
        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])

    def test_overlap_drop_is_tolerated_during_bounded_settling_grace(self):
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        state = self.controller.step(
            observation(
                2, "left", 1.05,
                box_inside_ratio=0.89, confirm_count=0),
            [READY], 1.05)
        self.assertEqual(state, "settling")
        self.assertGreater(self.gateway.cancel_count, 0)

        expired_at = 1.0 + SETTLING_ALIGNMENT_GRACE_S + 0.01
        state = self.controller.step(
            observation(
                3, "left", expired_at,
                box_inside_ratio=0.89, confirm_count=0),
            [READY], expired_at)
        self.assertEqual(state, "searching")

    def test_three_zero_speed_samples_can_finish_settle_during_grace(self):
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        for index in range(3):
            now = 1.05 + index * 0.05
            state = self.controller.step(
                observation(
                    2 + index, "left", now,
                    box_inside_ratio=0.89, confirm_count=0),
                [READY, odometry(0, 0)], now)
        self.assertEqual(state, "measuring")

    def test_target_identity_change_still_cancels_settling_immediately(self):
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        state = self.controller.step(
            observation(
                2, "left", 1.05,
                name="ordinary_orange_cube"),
            [READY], 1.05)
        self.assertEqual(state, "searching")

    def test_stale_remote_status_cancels_active_alignment(self):
        sequence, alignment_start = self.start_far_alignment()
        stale_time = alignment_start + STATUS_MAX_AGE_S + 0.1
        state = self.controller.step(
            observation(sequence + 1, "left", stale_time),
            [], stale_time)
        self.assertEqual(state, "searching")
        self.assertEqual(len(self.gateway.commands), 1)
        self.assertGreater(self.gateway.cancel_count, 0)

    def test_align_stop_remeasure_distance_and_encoder_stop(self):
        self.controller.step(
            observation(1, "left", 1.0), [READY], 1.0)
        self.assertEqual(
            self.controller.step(
                observation(2, "aligned", 1.05), [], 1.05),
            "settling")

        for index in range(3):
            state = self.controller.step(
                observation(3 + index, "aligned", 1.10 + index * 0.05),
                [READY, odometry(0, 0)], 1.10 + index * 0.05)
        self.assertEqual(state, "measuring")

        for index, depth in enumerate((0.79, 0.80, 0.81), start=6):
            now = 1.25 + (index - 6) * 0.05
            state = self.controller.step(
                observation(index, "aligned", now, depth), [READY], now)
        self.assertEqual(state, "approaching")
        self.assertEqual(
            self.gateway.distances[-1],
            (42, 500, DISTANCE_MAXIMUM_SPEED_MM_S))

        self.controller.step(
            observation(9, "aligned", 1.40),
            [READY, odometry(100, 98)], 1.40)
        self.assertTrue(self.controller.motion_seen)
        for index in range(3):
            state = self.controller.step(
                observation(10 + index, "searching", 1.45 + index * 0.05),
                [READY, odometry(0, 0)], 1.45 + index * 0.05)
        self.assertEqual(state, "complete")

    def test_depth_requires_three_distinct_observation_sequences(self):
        now = self.enter_measuring()
        for offset in range(4):
            sample_time = now + 0.05 * (offset + 1)
            state = self.controller.step(
                observation(20, "aligned", sample_time, 0.80),
                [READY], sample_time)
        self.assertEqual(state, "measuring")
        self.assertEqual(len(self.controller.depth_samples), 1)
        self.assertEqual(self.gateway.distances, [])

    def test_unstable_depth_keeps_vehicle_parked(self):
        now = self.enter_measuring()
        initial_command_count = len(self.gateway.commands)
        for index, depth in enumerate((0.70, 0.80, 0.90), start=10):
            now += 0.05
            state = self.controller.step(
                observation(index, "aligned", now, depth), [READY], now)
        self.assertEqual(state, "measuring")
        self.assertEqual(self.gateway.distances, [])
        self.assertEqual(len(self.gateway.commands), initial_command_count)

    def test_distance_action_repeats_same_id_without_velocity_mixing(self):
        now = self.enter_measuring()
        for index, depth in enumerate((0.79, 0.80, 0.81), start=10):
            now += 0.05
            state = self.controller.step(
                observation(index, "aligned", now, depth), [READY], now)
        self.assertEqual(state, "approaching")
        command_count = len(self.gateway.commands)
        first_distance = self.gateway.distances[-1]

        now += 0.05
        state = self.controller.step({}, [READY], now)
        self.assertEqual(state, "approaching")
        self.assertEqual(self.gateway.distances[-1], first_distance)
        self.assertEqual(len(self.gateway.commands), command_count)

    def test_distance_over_protocol_limit_faults_without_sending(self):
        now = self.enter_measuring()
        for index, depth in enumerate((4.49, 4.50, 4.51), start=10):
            now += 0.05
            state = self.controller.step(
                observation(index, "aligned", now, depth), [READY], now)
        self.assertEqual(state, "fault")
        self.assertIn("exceeds 4000 mm", self.controller.failure)
        self.assertEqual(self.gateway.distances, [])

    def test_elapsed_time_cannot_replace_zero_speed_confirmation(self):
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        self.assertEqual(self.controller.state, "settling")
        state = self.controller.step(
            observation(2, "aligned", 1.8), [READY], 1.8)
        self.assertEqual(state, "settling")

    def test_distance_observation_deadline_releases_action_without_odometry(self):
        self.controller.status_ready = True
        self.controller.last_status_at = 9.0
        self.controller.state = "approaching"
        self.controller.motion_id = 42
        self.controller.distance_mm = 500
        self.controller.approach_deadline = 10.0
        state = self.controller.step({}, [READY], 10.0)
        self.assertEqual(state, "complete")
        self.assertGreater(self.gateway.cancel_count, 0)

    def test_already_inside_standoff_does_not_start_distance(self):
        self.controller.status_ready = True
        self.controller.last_status_at = 1.0
        self.controller.state = "measuring"
        self.controller.locked_target_name = "ordinary_green_cube"
        for index, depth in enumerate((0.30, 0.30, 0.30), start=1):
            state = self.controller.step(
                observation(index, "aligned", float(index), depth),
                [READY], float(index))
        self.assertEqual(state, "complete")
        self.assertEqual(self.gateway.distances, [])

    def test_capture_raises_at_300_then_drives_to_final_standoff_and_lowers(self):
        gateway = FakeGateway()
        motion_ids = iter((42, 43))
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: next(motion_ids),
            capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.state = "measuring"
        controller.locked_target_name = "ordinary_green_cube"

        for index, depth in enumerate((0.534, 0.534, 0.534), start=1):
            now = float(index)
            state = controller.step(
                observation(
                    index, "aligned", now, depth,
                    standoff_mm=100),
                [READY], now)
        self.assertEqual(state, "approaching")
        self.assertEqual(
            gateway.distances[-1],
            (42, 534 - BOX_RAISE_STANDOFF_MM,
             DISTANCE_MAXIMUM_SPEED_MM_S))

        now += 0.05
        controller.step({}, [READY, odometry(200, 200)], now)
        for _ in range(3):
            now += 0.05
            state = controller.step({}, [READY, odometry(0, 0)], now)
        self.assertEqual(state, "capture_raise_waiting_stop")
        self.assertEqual(gateway.actuators, [])

        for _ in range(2):
            now += 0.05
            state = controller.step({}, [READY, odometry(0, 0)], now)
            self.assertEqual(state, "capture_raise_waiting_stop")
            self.assertEqual(gateway.actuators, [])

        now += 0.05
        state = controller.step({}, [READY, odometry(0, 0)], now)
        self.assertEqual(state, "capture_raising")
        self.assertEqual(
            gateway.actuators[-1],
            (BOX_ACTUATOR_ID, 1,
             BOX_RAISE_TARGET_DDEG, BOX_CAPTURE_RATE_DDEG_S))

        now += BOX_RAISE_WAIT_S + 0.01
        state = controller.step({}, [READY, odometry(0, 0)], now)
        self.assertEqual(state, "approaching")
        self.assertEqual(gateway.actuators[-1], (BOX_ACTUATOR_ID, 0, 0, 0))
        self.assertEqual(
            gateway.distances[-1],
            (43, BOX_RAISE_STANDOFF_MM - 100
             + BOX_CAPTURE_FORWARD_OFFSET_MM,
             DISTANCE_MAXIMUM_SPEED_MM_S))

        now += 0.05
        controller.step({}, [READY, odometry(200, 200)], now)
        for _ in range(3):
            now += 0.05
            state = controller.step({}, [READY, odometry(0, 0)], now)
        self.assertEqual(state, "capture_waiting_stop")

        for _ in range(3):
            now += 0.05
            state = controller.step({}, [READY, odometry(0, 0)], now)
        self.assertEqual(state, "capturing")
        self.assertEqual(
            gateway.actuators[-1],
            (BOX_ACTUATOR_ID, 1,
             BOX_CAPTURE_TARGET_DDEG, BOX_CAPTURE_RATE_DDEG_S))
        self.assertEqual(
            controller.total_commanded_distance_mm,
            434 + BOX_CAPTURE_FORWARD_OFFSET_MM)

    def test_capture_forward_offset_has_bounded_depth_overrun(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.measured_depth_mm = 80

        state = controller._start_approach_plan(0, 1.0)

        self.assertEqual(state, "capture_raise_waiting_stop")
        self.assertEqual(
            controller.capture_final_distance_mm,
            80 + BOX_CAPTURE_MAX_DEPTH_OVERRUN_MM)

    def test_capture_candidate_adds_exactly_thirty_mm_to_last_field_run(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.measured_depth_mm = 201

        state = controller._start_approach_plan(101, 1.0)

        self.assertEqual(state, "capture_raise_waiting_stop")
        self.assertEqual(controller.capture_final_distance_mm, 221)
        self.assertEqual(
            controller.capture_final_distance_mm - 191, 30)

    def test_capture_faults_if_chassis_moves_while_raising(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.last_odometry_at = 1.0
        controller.state = "capture_raising"
        controller.capture_started_at = 1.0
        controller.capture_next_command_at = 2.0

        state = controller.step(
            {}, [READY, odometry(30, 0)], 1.1)
        self.assertEqual(state, "fault")
        self.assertIn("chassis moved", controller.failure)
        self.assertEqual(gateway.distances, [])

    def test_capture_faults_if_chassis_moves_while_lowering(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.state = "capturing"
        controller.capture_started_at = 1.0
        controller.capture_next_command_at = 2.0

        state = controller.step(
            {}, [READY, odometry(30, 0)], 1.1)
        self.assertEqual(state, "fault")
        self.assertIn("chassis moved", controller.failure)
        self.assertGreater(gateway.cancel_count, 0)

    def test_capture_faults_if_odometry_becomes_stale(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.last_odometry_at = 1.0
        controller.state = "capturing"
        controller.capture_started_at = 1.0
        controller.capture_next_command_at = 100.0

        state = controller.step(
            {}, [READY], 1.0 + BOX_CAPTURE_ODOMETRY_MAX_AGE_S + 0.01)
        self.assertEqual(state, "fault")
        self.assertIn("odometry became stale", controller.failure)
        self.assertGreater(gateway.cancel_count, 0)

    def test_capture_faults_if_gateway_status_is_lost(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.state = "capture_waiting_stop"
        controller.capture_stop_started_at = 1.0

        stale_time = 1.0 + STATUS_MAX_AGE_S + 0.01
        state = controller.step({}, [], stale_time)
        self.assertEqual(state, "fault")
        self.assertIn("status lost", controller.failure)

    def test_capture_completes_only_after_conservative_time_window(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.state = "capturing"
        controller.capture_started_at = 1.0
        controller.capture_next_command_at = 100.0

        state = controller.step(
            {}, [READY, odometry(0, 0)],
            1.0 + BOX_CAPTURE_WAIT_S - 0.01)
        self.assertEqual(state, "capturing")
        state = controller.step(
            {}, [READY, odometry(0, 0)],
            1.0 + BOX_CAPTURE_WAIT_S)
        self.assertEqual(state, "complete")

    def test_capture_stop_timeout_faults_without_zero_odometry(self):
        gateway = FakeGateway()
        controller = MaterialsApproachController(
            gateway, motion_id_factory=lambda: 42, capture_box=True)
        controller.status_ready = True
        controller.last_status_at = 1.0
        controller.state = "capture_waiting_stop"
        controller.capture_stop_started_at = 1.0

        state = controller.step(
            {}, [READY], 1.0 + BOX_CAPTURE_STOP_TIMEOUT_S)
        self.assertEqual(state, "fault")
        self.assertIn("confirm stopped", controller.failure)
        self.assertEqual(gateway.actuators, [])

    def test_gateway_fault_cancels_and_latches_controller_fault(self):
        self.controller.status_ready = True
        state = self.controller.step(
            observation(1, "left", 1.0),
            [{"type": "fault", "message": "link lost"}], 1.0)
        self.assertEqual(state, "fault")
        self.assertEqual(self.controller.failure, "link lost")


class TriggeredDepthStopHandshakeTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        self.request = root / "stop_request"
        self.ready = root / "vehicle_stopped"
        self.result = root / "depth_result.json"
        self.gateway = FakeGateway()
        self.controller = MaterialsApproachController(
            self.gateway,
            motion_id_factory=lambda: 42,
            stop_request_file=self.request,
            stop_ready_file=self.ready,
            depth_result_file=self.result)

    def tearDown(self):
        self.temporary.cleanup()

    def test_alignment_cancels_immediately_and_depth_waits_for_stop(self):
        cancel_before = self.gateway.cancel_count
        state = self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        self.assertEqual(state, "settling")
        self.assertGreater(self.gateway.cancel_count, cancel_before)
        self.assertFalse(self.ready.exists())

        self.request.touch()
        for index in range(2):
            now = 1.05 + index * 0.05
            state = self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
            self.assertEqual(state, "settling")
            self.assertFalse(self.ready.exists())

        state = self.controller.step(
            observation(4, "aligned", 1.15),
            [READY, odometry(0, 0)], 1.15)
        self.assertEqual(state, "measuring")
        self.assertEqual(self.ready.read_text(encoding="utf-8"), "stopped\n")

    def test_confirmed_triggered_depth_starts_one_distance_action(self):
        self.request.touch()
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        for index in range(3):
            now = 1.05 + index * 0.05
            self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
        self.result.write_text(
            json.dumps({
                "status": "confirmed",
                "timestamp": time.time(),
                "target_name": "ordinary_green_cube",
                "z_m": 0.80,
            }),
            encoding="utf-8")

        state = self.controller.step({}, [READY], 1.25)
        self.assertEqual(state, "approaching")
        self.assertEqual(
            self.gateway.distances,
            [(42, 500, DISTANCE_MAXIMUM_SPEED_MM_S)])
        self.assertFalse(self.ready.exists())

    def test_entering_settle_removes_previous_depth_result(self):
        self.result.write_text(
            json.dumps({
                "status": "confirmed",
                "timestamp": time.time() - 60.0,
                "target_name": "ordinary_green_cube",
                "z_m": 0.195,
            }),
            encoding="utf-8")

        state = self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        self.assertEqual(state, "settling")
        self.assertFalse(self.result.exists())

    def test_late_stale_result_is_ignored_until_current_result_arrives(self):
        self.request.touch()
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        for index in range(3):
            now = 1.05 + index * 0.05
            self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
        self.assertEqual(self.controller.state, "measuring")

        self.result.write_text(
            json.dumps({
                "status": "confirmed",
                "timestamp": (
                    self.controller.depth_result_not_before_wall_s - 1.0),
                "target_name": "ordinary_green_cube",
                "z_m": 0.195,
            }),
            encoding="utf-8")
        state = self.controller.step({}, [READY], 1.25)
        self.assertEqual(state, "measuring")
        self.assertEqual(self.gateway.distances, [])

        self.result.write_text(
            json.dumps({
                "status": "confirmed",
                "timestamp": time.time(),
                "target_name": "ordinary_green_cube",
                "z_m": 0.50,
            }),
            encoding="utf-8")
        state = self.controller.step({}, [READY], 1.30)
        self.assertEqual(state, "approaching")
        self.assertEqual(
            self.gateway.distances,
            [(42, 200, DISTANCE_MAXIMUM_SPEED_MM_S)])

    def test_confirmed_depth_rejects_changed_target_identity(self):
        self.request.touch()
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        for index in range(3):
            now = 1.05 + index * 0.05
            self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
        self.result.write_text(
            json.dumps({
                "status": "confirmed",
                "timestamp": time.time(),
                "target_name": "core_black_triangular_pyramid",
                "z_m": 0.80,
            }),
            encoding="utf-8")

        state = self.controller.step({}, [READY], 1.25)
        self.assertEqual(state, "fault")
        self.assertIn("identity changed", self.controller.failure)
        self.assertEqual(self.gateway.distances, [])

    def test_stop_ready_is_not_written_before_launcher_request(self):
        self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        for index in range(3):
            now = 1.05 + index * 0.05
            state = self.controller.step(
                observation(2 + index, "aligned", now),
                [READY, odometry(0, 0)], now)
        self.assertEqual(state, "settling")
        self.assertFalse(self.ready.exists())


class PendingFormalInterfaceContractTests(unittest.TestCase):
    """Executable TODOs for interfaces required before formal autonomy.

    These tests deliberately remain expected failures until telemetry publishes
    an unambiguous parked/action-complete result and vision publishes per-target
    lock/depth request identifiers. They must not be converted into passing
    tests by weakening the assertions or using elapsed time as physical proof.
    """

    def setUp(self):
        self.gateway = FakeGateway()
        self.controller = MaterialsApproachController(
            self.gateway, motion_id_factory=lambda: 42)

    def test_stop_confirmation_requires_odometry_not_elapsed_time(self):
        state = self.controller.step(
            observation(1, "aligned", 1.0), [READY], 1.0)
        self.assertEqual(state, "settling")

        state = self.controller.step(
            observation(2, "aligned", 1.8), [READY], 1.8)
        self.assertEqual(state, "settling")
        self.assertEqual(len(self.controller.depth_samples), 0)

    @unittest.expectedFailure
    def test_distance_timeout_never_claims_completion_without_telemetry(self):
        self.controller.status_ready = True
        self.controller.last_status_at = 9.0
        self.controller.state = "approaching"
        self.controller.motion_id = 42
        self.controller.distance_mm = 500
        self.controller.approach_deadline = 10.0

        state = self.controller.step({}, [READY], 10.0)
        self.assertNotEqual(state, "complete")

    @unittest.expectedFailure
    def test_motion_requires_lock_and_depth_request_identifiers(self):
        state = ""
        for sequence in range(1, PLANNING_CONFIRM_SAMPLES + 1):
            now = 1.0 + sequence * 0.05
            sample = observation(sequence, "left", now)
            self.assertNotIn("lock_id", sample)
            self.assertNotIn("depth_request_id", sample)
            state = self.controller.step(sample, [READY], now)

        self.assertEqual(state, "searching")
        self.assertEqual(self.gateway.commands, [])


if __name__ == "__main__":
    unittest.main()
