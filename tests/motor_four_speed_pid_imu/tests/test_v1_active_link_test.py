import importlib.util
from pathlib import Path
import sys


SCRIPT = Path(__file__).parents[1] / "rdk" / "v1_active_link_test.py"
sys.path.insert(0, str(SCRIPT.parent))
SPEC = importlib.util.spec_from_file_location("v1_active_link_test", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def test_frame_layout_and_crc():
    frame = MODULE.velocity_frame(0xFE, 80, -20)
    assert len(frame) == 16
    assert frame[:6] == bytes((0xA5, 0x5A, 0x01, 0xFE, 0x10, 8))
    assert frame[6:10] == bytes((80, 0, 0xEC, 0xFF))
    assert int.from_bytes(frame[14:16], "little") == MODULE.crc16_ccitt_false(frame[:14])

    distance = MODULE.distance_move_frame(0x12, 0x3456, 4000, 300)
    assert distance[:6] == bytes((0xA5, 0x5A, 0x01, 0x12, 0x13, 8))
    assert distance[6:14] == bytes((0x56, 0x34, 0xA0, 0x0F, 0x2C, 0x01, 0, 0))
    assert int.from_bytes(distance[14:16], "little") == MODULE.crc16_ccitt_false(
        distance[:14]
    )


def test_parse_spd4():
    fields = MODULE.parse_spd4("SPD4,state=2,phase=340,lfault=0\r\n")
    assert fields == {"state": "2", "phase": "340", "lfault": "0"}


def test_stage_velocity_commands_are_bounded():
    start = 10.0
    assert MODULE.stage_velocity_command("zero", 10.5, start) == (0, 0)
    assert MODULE.stage_velocity_command("straight", 9.9, start) == (0, 0)
    assert MODULE.stage_velocity_command("straight", 10.0, start) == (80, 0)
    assert MODULE.stage_velocity_command("straight", 10.999, start) == (80, 0)
    assert MODULE.stage_velocity_command("straight", 11.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("left-arc", 10.5, start) == (80, 10)
    assert MODULE.stage_velocity_command("left-arc", 11.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("left-arc", 10.5, None) == (0, 0)
    assert MODULE.stage_velocity_command("right-arc", 10.5, start) == (80, -10)
    assert MODULE.stage_velocity_command("right-arc", 11.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("scurve-combined", 10.0, start) == (100, 0)
    assert MODULE.stage_velocity_command("scurve-combined", 10.799, start) == (100, 0)
    assert MODULE.stage_velocity_command("scurve-combined", 10.8, start) == (100, 50)
    assert MODULE.stage_velocity_command("scurve-combined", 11.6, start) == (100, 0)
    assert MODULE.stage_velocity_command("scurve-combined", 12.4, start) == (100, -50)
    assert MODULE.stage_velocity_command("scurve-combined", 13.2, start) == (100, 0)
    assert MODULE.stage_velocity_command("scurve-combined", 14.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-straight", 10.0, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-straight", 11.999, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-straight", 12.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 10.0, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 11.999, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 12.0, start) == (200, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 14.0, start) == (300, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 16.0, start) == (200, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 18.0, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 19.999, start) == (100, 0)
    assert MODULE.stage_velocity_command("ground-model-id-straight", 20.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-distance-4m", 10.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-single-left-30", 10.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-button-straight-turn", 10.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-left-arc", 12.9, start) == (100, 50)
    assert MODULE.stage_velocity_command("ground-left-arc", 13.0, start) == (0, 0)
    assert MODULE.stage_velocity_command("ground-right-arc", 12.9, start) == (100, -50)
    assert MODULE.stage_velocity_command("ground-right-arc", 13.0, start) == (0, 0)


def test_stage_motion_durations_are_fixed():
    assert MODULE.stage_motion_duration("zero") == 0.0
    assert MODULE.stage_motion_duration("straight") == 1.0
    assert MODULE.stage_motion_duration("left-arc") == 1.0
    assert MODULE.stage_motion_duration("right-arc") == 1.0
    assert MODULE.stage_motion_duration("scurve-combined") == 4.0
    assert MODULE.stage_motion_duration("ground-straight") == 2.0
    assert MODULE.stage_motion_duration("ground-model-id-straight") == 10.0
    assert MODULE.stage_motion_duration("ground-distance-4m") == 25.0
    assert MODULE.stage_motion_duration("ground-single-left-30") == 12.0
    assert MODULE.stage_motion_duration("ground-button-straight-turn") == 60.0
    assert MODULE.stage_motion_duration("ground-left-arc") == 3.0
    assert MODULE.stage_motion_duration("ground-right-arc") == 3.0


def test_late_pb3_still_keeps_full_s_curve_stop_window():
    assert MODULE.extended_stage_deadline(22.0, 21.0, 2.0) == 24.0
    assert MODULE.extended_stage_deadline(30.0, 21.0, 2.0) == 30.0
    assert MODULE.service_motion_deadline(123.0, 35.0) == 158.0


def compensation_row(
    progress_counts: int,
    yaw_mdeg: int = 10000,
    tick_ms: int = 1000,
    acx_mg: int = 0,
    yaw_rate_mdps: int = 0,
):
    return {
        "state": "2", "mode": "72", "phase": "340", "imu": "2",
        "link": "1", "lfault": "0", "rxbad": "0", "i2c": "0",
        "gap": "0", "drop": "0", "uerr": "0", "inv1": "0", "inv3": "0",
        "tick": str(tick_ms), "yaw": str(yaw_mdeg),
        "yrf": str(yaw_rate_mdps), "acx": str(acx_mg),
        "d1": str(-progress_counts),
        "d2": str(progress_counts), "d3": str(-progress_counts),
        "d4": str(progress_counts),
    }


def test_bounded_distance_heading_compensation():
    origin = compensation_row(0)
    controller = MODULE.BoundedDistanceHeadingCompensator(origin, [0] * 10)
    start = controller.update(origin)
    assert start.healthy
    assert start.progress_mm == 0.0
    assert start.target_heading_deg == 2.0
    assert start.angular_ddeg_s == 20

    one_metre = controller.update(compensation_row(7067, 12000, 1100))
    assert 999.9 <= one_metre.progress_mm <= 1000.1
    assert one_metre.target_heading_deg == 2.0
    assert one_metre.relative_yaw_deg == 2.0
    assert one_metre.angular_ddeg_s == 0

    two_metres = controller.update(compensation_row(14134, 12500, 1200))
    assert 1999.9 <= two_metres.progress_mm <= 2000.1
    assert 2.749 <= two_metres.target_heading_deg <= 2.751
    assert two_metres.angular_ddeg_s == 4

    four_metres = controller.update(compensation_row(28268, 15000, 1300))
    assert four_metres.base_heading_deg == 3.5
    assert four_metres.target_heading_deg == 3.5
    assert four_metres.relative_yaw_deg == 5.0
    assert four_metres.angular_ddeg_s == -20

    fault = compensation_row(1000)
    fault["gap"] = "1"
    assert not controller.update(fault).healthy


def test_lateral_integral_is_one_sided_and_capped():
    origin = compensation_row(0)
    controller = MODULE.BoundedDistanceHeadingCompensator(origin, [0] * 10)
    output = controller.update(origin)
    for step in range(1, 121):
        progress_counts = round(step * 100.0 * 0.1 * MODULE.COUNTS_PER_MM)
        acx_mg = 0 if step <= 30 else -80
        output = controller.update(
            compensation_row(
                progress_counts,
                yaw_mdeg=10000,
                tick_ms=1000 + step * 100,
                acx_mg=acx_mg,
            )
        )
    assert output.integral_trim_deg == MODULE.COMPENSATION_INTEGRAL_TRIM_MAX_DEG
    assert output.target_heading_deg <= 4.0
    trim_after_right_slip = output.integral_trim_deg

    for step in range(121, 151):
        progress_counts = round(step * 100.0 * 0.1 * MODULE.COUNTS_PER_MM)
        output = controller.update(
            compensation_row(
                progress_counts,
                yaw_mdeg=10000,
                tick_ms=1000 + step * 100,
                acx_mg=80,
            )
        )
    assert output.integral_trim_deg == trim_after_right_slip
    assert output.integral_trim_deg >= 0.0


if __name__ == "__main__":
    test_frame_layout_and_crc()
    test_parse_spd4()
    test_stage_velocity_commands_are_bounded()
    test_stage_motion_durations_are_fixed()
    test_late_pb3_still_keeps_full_s_curve_stop_window()
    test_bounded_distance_heading_compensation()
    test_lateral_integral_is_one_sided_and_capped()
    print("V1 active-link Python tests passed")
