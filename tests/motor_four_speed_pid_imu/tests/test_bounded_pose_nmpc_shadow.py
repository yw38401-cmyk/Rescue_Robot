#!/usr/bin/env python3
"""有界位姿NMPC影子的确定性测试。"""

from __future__ import annotations

import pathlib
import sys
import tempfile


RDK_DIR = pathlib.Path(__file__).resolve().parents[1] / "rdk"
sys.path.insert(0, str(RDK_DIR))

from bounded_pose_nmpc_shadow import (  # noqa: E402
    BoundedNmpcConfig,
    BoundedPoseNmpcShadow,
    tick_delta_ms,
)
from bounded_pose_nmpc_monitor import run_rows  # noqa: E402


def make_row(tick: int, state: int = 2, yaw_mdeg: int = 0) -> dict[str, int]:
    return {
        "tick": tick & 0xFFFFFFFF,
        "elapsed": tick & 0xFFFFFFFF,
        "state": state,
        "mode": 64,
        "imu": 2,
        "i2c": 0,
        "gap": 0,
        "drop": 0,
        "uerr": 0,
        "inv1": 0,
        "inv3": 0,
        "arel": yaw_mdeg,
        "s1": 5000,
        "s2": 5000,
        "s3": 5000,
        "s4": 5000,
    }


def to_line(row: dict[str, int]) -> str:
    return "SPD4," + ",".join(f"{key}={value}" for key, value in row.items())


def test_tick_wrap() -> None:
    assert tick_delta_ms(50, 0xFFFFFFF0) == 66


def test_model_only_never_allows_control() -> None:
    controller = BoundedPoseNmpcShadow()
    output = controller.update(make_row(1000))
    for tick in range(1100, 6000, 100):
        output = controller.update(make_row(tick, yaw_mdeg=3000))
        assert output.shadow_active
        assert not output.control_allowed
        assert output.frozen_reason == "no_lateral_observation"
    assert abs(output.local_y_mm) < 5.0


def test_fresh_observation_never_grants_shadow_authority() -> None:
    controller = BoundedPoseNmpcShadow(
        BoundedNmpcConfig(
            nominal_sideslip_deg=0.0,
            nominal_heading_deg=0.0,
        )
    )
    start_row = make_row(1000)
    for wheel in range(1, 5):
        start_row[f"s{wheel}"] = 3000
    controller.update(start_row)
    outputs = []
    for tick in (1100, 1200, 1300):
        row = make_row(tick, yaw_mdeg=3000)
        for wheel in range(1, 5):
            row[f"s{wheel}"] = 3000
        outputs.append(
            controller.update(
                row, lateral_observation_mm=20.0,
                observation_tick=tick
            )
        )
    assert not outputs[0].control_allowed
    assert not outputs[1].control_allowed
    assert not outputs[2].control_allowed
    assert outputs[2].lateral_observation_fresh
    assert outputs[2].observation_gate_ready
    assert outputs[2].frozen_reason == "shadow_authority_disabled"


def test_directional_turn_model_envelopes() -> None:
    controller = BoundedPoseNmpcShadow()
    low_left = controller._turn_model_envelope(106.1, 5.0)
    low_right = controller._turn_model_envelope(106.1, -5.0)
    left = controller._turn_model_envelope(212.2, 5.0)
    right = controller._turn_model_envelope(212.2, -5.0)
    high_left = controller._turn_model_envelope(283.0, 5.0)
    high_right = controller._turn_model_envelope(283.0, -5.0)
    high_speed = controller._turn_model_envelope(370.0, -5.0)
    assert low_left.calibrated and low_left.direction == "left"
    assert min(low_left.beff_values_mm) == 352.7
    assert max(low_left.beff_values_mm) == 416.6
    assert low_right.calibrated and low_right.direction == "right"
    assert min(low_right.beff_values_mm) == 361.3
    assert max(low_right.beff_values_mm) == 369.4
    assert left.calibrated and left.direction == "left"
    assert min(left.beff_values_mm) == 280.9
    assert max(left.beff_values_mm) == 281.7
    assert right.calibrated and right.direction == "right"
    assert min(right.beff_values_mm) == 279.1
    assert max(right.beff_values_mm) == 316.9
    assert min(right.distance_scale_values) == 0.87
    assert max(right.distance_scale_values) == 1.01
    assert high_left.calibrated and high_left.direction == "left"
    assert min(high_left.beff_values_mm) == 297.0
    assert max(high_left.beff_values_mm) == 402.0
    assert high_right.calibrated and high_right.direction == "right"
    assert min(high_right.beff_values_mm) == 250.0
    assert max(high_right.beff_values_mm) == 339.0
    assert min(high_right.distance_scale_values) == 0.95
    assert max(high_right.distance_scale_values) == 1.06
    assert not high_speed.calibrated
    assert min(high_speed.distance_scale_values) == 0.82


def test_robust_cost_covers_nominal_cost() -> None:
    controller = BoundedPoseNmpcShadow()
    envelope = controller._turn_model_envelope(212.2, -5.0)
    nominal_cost = controller._predict_scenario_cost(
        212.2, -5.0, -5.0, 1.0
    )
    robust_cost = controller._predict_cost(212.2, -5.0)
    assert envelope.calibrated
    assert robust_cost >= nominal_cost


def test_turning_velocity_limit_preserves_straight_speed() -> None:
    controller = BoundedPoseNmpcShadow()
    assert controller._velocity_limit_for_yaw_rate(0.0) == 500.0
    assert controller._velocity_limit_for_yaw_rate(0.49) == 500.0
    assert controller._velocity_limit_for_yaw_rate(0.5) == 250.0
    assert controller._velocity_limit_for_yaw_rate(-8.0) == 250.0


def test_encoder_deltas_make_reverse_pose_return() -> None:
    controller = BoundedPoseNmpcShadow(
        BoundedNmpcConfig(
            nominal_sideslip_deg=0.0,
            nominal_heading_deg=0.0,
        )
    )
    start = make_row(1000)
    start.update({"d1": 0, "d2": 0, "d3": 0, "d4": 0})
    controller.update(start)

    forward = make_row(1100)
    forward.update({"d1": -70, "d2": 70, "d3": -70, "d4": 70})
    forward_output = controller.update(forward)
    assert forward_output.forward_velocity_mm_s > 0.0
    assert forward_output.local_x_mm > 0.0

    reverse = make_row(1200)
    reverse.update({"d1": 0, "d2": 0, "d3": 0, "d4": 0})
    reverse_output = controller.update(reverse)
    assert reverse_output.forward_velocity_mm_s < 0.0
    assert abs(reverse_output.local_x_mm) < 1.0e-6
    assert not reverse_output.turn_model_calibrated


def test_quarter_arc_reverse_retrace_returns_pose_origin() -> None:
    """+90度前进圆弧后以负速度、负角速度沿相同采样点倒回。"""

    controller = BoundedPoseNmpcShadow(
        BoundedNmpcConfig(
            nominal_sideslip_deg=0.0,
            nominal_heading_deg=0.0,
        )
    )
    counts = [0, 0, 0, 0]
    start = make_row(1000, yaw_mdeg=0)
    start.update({f"d{index + 1}": value for index, value in enumerate(counts)})
    for wheel in range(1, 5):
        start[f"s{wheel}"] = 3000
    controller.update(start)

    for sample in range(1, 11):
        counts = [
            counts[0] - 30,
            counts[1] + 30,
            counts[2] - 30,
            counts[3] + 30,
        ]
        row = make_row(1000 + sample * 100, yaw_mdeg=sample * 9000)
        row.update(
            {f"d{index + 1}": value for index, value in enumerate(counts)}
        )
        for wheel in range(1, 5):
            row[f"s{wheel}"] = 3000
        output = controller.update(row)
    assert output.forward_velocity_mm_s > 0.0

    pause = make_row(2100, yaw_mdeg=90000)
    pause.update(
        {f"d{index + 1}": value for index, value in enumerate(counts)}
    )
    for wheel in range(1, 5):
        pause[f"s{wheel}"] = 0
    controller.update(pause)

    for sample in range(1, 11):
        counts = [
            counts[0] + 30,
            counts[1] - 30,
            counts[2] + 30,
            counts[3] - 30,
        ]
        row = make_row(2100 + sample * 100, yaw_mdeg=(10 - sample) * 9000)
        row.update(
            {f"d{index + 1}": value for index, value in enumerate(counts)}
        )
        for wheel in range(1, 5):
            row[f"s{wheel}"] = 3000
        output = controller.update(row)

    assert output.forward_velocity_mm_s < 0.0
    assert abs(output.local_x_mm) < 1.0e-6
    assert abs(output.local_y_mm) < 1.0e-6
    assert abs(output.local_yaw_deg) < 1.0e-6


def test_continuous_yaw_survives_stm32_relative_angle_reset() -> None:
    """换向后arel归零时，位姿仍应使用连续的全局yaw。"""

    controller = BoundedPoseNmpcShadow(
        BoundedNmpcConfig(
            nominal_sideslip_deg=0.0,
            nominal_heading_deg=0.0,
        )
    )
    start = make_row(1000, yaw_mdeg=0)
    start.update({"yaw": 0, "d1": 0, "d2": 0, "d3": 0, "d4": 0})
    controller.update(start)

    apex = make_row(1100, yaw_mdeg=89000)
    apex.update(
        {"yaw": 89000, "d1": -30, "d2": 30, "d3": -30, "d4": 30}
    )
    controller.update(apex)

    reverse_start = make_row(1200, yaw_mdeg=0)
    reverse_start.update(
        {"yaw": 88000, "d1": 0, "d2": 0, "d3": 0, "d4": 0}
    )
    output = controller.update(reverse_start)
    assert output.forward_velocity_mm_s < 0.0
    assert output.local_yaw_deg == 88.0


def test_fault_and_gap_request_safe_stop() -> None:
    controller = BoundedPoseNmpcShadow()
    controller.update(make_row(1000))
    fault = make_row(1100, yaw_mdeg=3000)
    fault["i2c"] = 1
    output = controller.update(fault)
    assert output.safe_stop_required
    assert output.recommended_velocity_mm_s == 0.0
    assert output.frozen_reason == "diagnostic_fault"
    output = controller.update(make_row(2000, yaw_mdeg=3000))
    assert output.safe_stop_required
    assert output.frozen_reason == "telemetry_gap"


def test_three_minute_state_is_bounded_and_segmented() -> None:
    config = BoundedNmpcConfig()
    controller = BoundedPoseNmpcShadow(config)
    tick = 0xFFFFF000
    controller.update(make_row(tick))
    tick = (tick + 100) & 0xFFFFFFFF
    output = controller.update(make_row(tick, yaw_mdeg=3000))
    for _ in range(1798):
        tick = (tick + 100) & 0xFFFFFFFF
        output = controller.update(make_row(tick, yaw_mdeg=3000))
        assert abs(output.local_x_mm) <= config.local_position_limit_mm
        assert abs(output.local_y_mm) <= config.local_position_limit_mm
        assert -180.0 < output.local_yaw_deg <= 180.0
        assert not output.control_allowed
    assert output.segment_reset_count >= 5
    assert output.total_distance_mm < config.total_distance_limit_mm


def test_current_logs_replay_without_authority(tmp_path: pathlib.Path) -> None:
    docs = pathlib.Path(__file__).resolve().parents[1] / "docs"
    for number in (4, 5, 6):
        source = docs / (
            "long_straight_5m_mode64_imu_roll_initialized_shadow_"
            f"ground_{number}.log"
        )
        result = tmp_path / f"replay_{number}.log"
        run_rows(source.read_text(errors="replace").splitlines(), result, 100000)
        text = result.read_text()
        assert "RDKNMPC" in text
        assert "allow=1" not in text


if __name__ == "__main__":
    test_tick_wrap()
    test_model_only_never_allows_control()
    test_fresh_observation_never_grants_shadow_authority()
    test_directional_turn_model_envelopes()
    test_robust_cost_covers_nominal_cost()
    test_turning_velocity_limit_preserves_straight_speed()
    test_encoder_deltas_make_reverse_pose_return()
    test_quarter_arc_reverse_retrace_returns_pose_origin()
    test_continuous_yaw_survives_stm32_relative_angle_reset()
    test_fault_and_gap_request_safe_stop()
    test_three_minute_state_is_bounded_and_segmented()
    with tempfile.TemporaryDirectory() as temporary_directory:
        test_current_logs_replay_without_authority(
            pathlib.Path(temporary_directory)
        )
    print("bounded pose NMPC shadow tests passed")
