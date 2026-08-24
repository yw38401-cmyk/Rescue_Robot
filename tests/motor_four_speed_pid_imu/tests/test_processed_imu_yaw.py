#!/usr/bin/env python3
"""处理后IMU航向估计器的确定性与实车日志回放测试。"""

from __future__ import annotations

import pathlib
import sys


ROOT = pathlib.Path(__file__).resolve().parents[1]
RDK_DIR = ROOT / "rdk"
DOCS_DIR = ROOT / "docs"
sys.path.insert(0, str(RDK_DIR))

from processed_imu_yaw import ProcessedImuYawEstimator  # noqa: E402


def make_row(tick: int, rate_mdps: int, *, turning: bool = False) -> dict[str, int]:
    return {
        "tick": tick,
        "state": 2,
        "imu": 2,
        "i2c": 0,
        "gap": 0,
        "drop": 0,
        "uerr": 0,
        "inv1": 0,
        "inv3": 0,
        "lfault": 0,
        "amean": 1000,
        "yrmean": rate_mdps,
        "wreq": 10 if turning else 0,
        "yrt": 1000 if turning else 0,
        "s1": 2000,
        "s2": 2000,
        "s3": 2000,
        "s4": 2000,
        "p1": 150,
        "p2": 150,
        "p3": 150,
        "p4": 150,
    }


def parse_log(name: str) -> list[dict[str, int]]:
    rows = []
    for line in (DOCS_DIR / name).read_text(encoding="utf-8").splitlines():
        if not line.startswith("SPD4,"):
            continue
        row = {}
        for item in line.split(",")[1:]:
            if "=" not in item:
                continue
            key, value = item.split("=", 1)
            try:
                row[key] = int(value, 0)
            except ValueError:
                pass
        rows.append(row)
    return rows


def replay(name: str):
    estimator = ProcessedImuYawEstimator()
    outputs = [estimator.update(row) for row in parse_log(name)]
    return outputs[-1], outputs


def test_bounded_bias_rejects_constant_false_rate() -> None:
    estimator = ProcessedImuYawEstimator()
    output = None
    for tick in range(0, 20100, 100):
        output = estimator.update(make_row(tick, 400))
    assert output is not None
    assert 0.35 <= output.bias_deg_s <= 0.45
    assert abs(output.corrected_rate_deg_s) < 0.06
    assert abs(output.relative_yaw_deg) < 1.5
    assert output.pid_state_usable
    assert not output.nmpc_pose_ready


def test_turn_freezes_bias_and_preserves_rotation() -> None:
    estimator = ProcessedImuYawEstimator()
    for tick in range(0, 5100, 100):
        output = estimator.update(make_row(tick, 350))
    learned_bias = output.bias_deg_s
    yaw_before_turn = output.relative_yaw_deg
    for tick in range(5100, 10100, 100):
        output = estimator.update(make_row(tick, 10350, turning=True))
    assert abs(output.bias_deg_s - learned_bias) < 1.0e-9
    assert output.adaptation_reason == "turning"
    assert output.relative_yaw_deg - yaw_before_turn > 45.0


def test_fault_and_wheel_mismatch_block_learning() -> None:
    estimator = ProcessedImuYawEstimator()
    fault = make_row(0, 500)
    fault["i2c"] = 1
    output = estimator.update(fault)
    assert not output.adaptation_allowed
    assert output.adaptation_reason == "diagnostic_fault"
    mismatch = make_row(100, 500)
    mismatch["s2"] = 3000
    output = estimator.update(mismatch)
    assert not output.adaptation_allowed
    assert output.adaptation_reason == "wheel_mismatch"
    assert output.bias_deg_s == 0.0


def test_real_fixed_vibration_log_is_strongly_reduced() -> None:
    output, _ = replay("mode72_model_id_fixed_vibration_1.log")
    # 实物刚性固定、真实yaw为0；原STM32积分约+3.29°。
    assert abs(output.relative_yaw_deg) < 1.5
    assert abs(output.bias_deg_s) <= 0.75


def test_real_ground_straight_log_stays_bounded() -> None:
    output, _ = replay("mode72_model_id_straight_1.log")
    # 实测车身最终仅约0.46°右转，原IMU却漂到约+4.81°。
    assert abs(output.relative_yaw_deg) < 1.8
    assert output.pid_state_usable


def test_real_turn_logs_do_not_learn_rotation_as_bias() -> None:
    for name, expected_sign in (
        ("beff_medium_left_ground_1.log", 1),
        ("beff_medium_right_ground_1.log", -1),
    ):
        rows = parse_log(name)
        estimator = ProcessedImuYawEstimator()
        outputs = [estimator.update(row) for row in rows]
        turning_outputs = [
            output
            for row, output in zip(rows, outputs)
            if abs(row.get("yrt", 0)) > 300
        ]
        assert turning_outputs
        assert all(not output.adaptation_allowed for output in turning_outputs)
        turn_yaw = turning_outputs[-1].relative_yaw_deg - turning_outputs[0].relative_yaw_deg
        assert turn_yaw * expected_sign > 20.0


if __name__ == "__main__":
    tests = [value for name, value in sorted(globals().items()) if name.startswith("test_")]
    for test in tests:
        test()
    print(f"processed IMU yaw tests passed: {len(tests)}")
