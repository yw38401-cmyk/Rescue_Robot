#!/usr/bin/env python3
"""RDK侧滑预测控制器的确定性主机测试。"""

import pathlib
import sys

RDK_DIR = pathlib.Path(__file__).resolve().parents[1] / "rdk"
sys.path.insert(0, str(RDK_DIR))

from adaptive_sideslip_mpc import AdaptiveSideslipMpc  # noqa: E402


def make_row(elapsed: int, vlat: int, yaw_mdeg: int = 2000) -> dict[str, int]:
    return {
        "state": 2,
        "imu": 2,
        "i2c": 0,
        "gap": 0,
        "drop": 0,
        "uerr": 0,
        "elapsed": elapsed,
        "prof": 5000,
        "aobs": 1,
        "arel": yaw_mdeg,
        "atgt": yaw_mdeg,
        "vlat": vlat,
        "s1": 5000,
        "s2": 5000,
        "s3": 5000,
        "s4": 5000,
    }


def test_startup_freeze_and_right_slip_response() -> None:
    controller = AdaptiveSideslipMpc()
    for elapsed in range(0, 3000, 100):
        output = controller.update(make_row(elapsed, -40))
        assert not output.active
        assert output.heading_reference_mdeg == 2000

    references = []
    for elapsed in range(3000, 6000, 100):
        output = controller.update(make_row(elapsed, -40))
        references.append(output.heading_reference_mdeg)
    assert references[-1] > references[0]
    assert references[-1] <= 3800
    assert all((later - earlier) <= 61 for earlier, later in zip(references, references[1:]))


def test_left_slip_can_reduce_heading() -> None:
    controller = AdaptiveSideslipMpc()
    for elapsed in range(0, 3000, 100):
        controller.update(make_row(elapsed, 0))
    first = controller.update(make_row(3000, 40)).heading_reference_mdeg
    last = first
    for elapsed in range(3100, 5000, 100):
        last = controller.update(make_row(elapsed, 40)).heading_reference_mdeg
    assert last < first


def test_fault_freezes_reference() -> None:
    controller = AdaptiveSideslipMpc()
    for elapsed in range(0, 4000, 100):
        output = controller.update(make_row(elapsed, -40))
    reference = output.heading_reference_mdeg
    fault = make_row(4100, -50)
    fault["i2c"] = 1
    output = controller.update(fault)
    assert not output.active
    assert output.heading_reference_mdeg == reference


def test_saturated_lateral_trend_latches_and_freezes() -> None:
    controller = AdaptiveSideslipMpc()
    for elapsed in range(0, 3000, 100):
        controller.update(make_row(elapsed, 0))
    for elapsed in range(3000, 3500, 100):
        output = controller.update(make_row(elapsed, -50))
    assert output.lateral_velocity_saturated
    assert not output.active
    assert output.frozen_reason == "vlat_saturated"
    reference = output.heading_reference_mdeg
    for elapsed in range(3500, 4500, 100):
        output = controller.update(make_row(elapsed, -40))
    assert output.lateral_velocity_saturated
    assert output.heading_reference_mdeg == reference


if __name__ == "__main__":
    test_startup_freeze_and_right_slip_response()
    test_left_slip_can_reduce_heading()
    test_fault_freezes_reference()
    test_saturated_lateral_trend_latches_and_freezes()
    print("adaptive sideslip MPC tests passed")
