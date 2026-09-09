from __future__ import annotations

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

from wheel_encoder_calibration import (  # noqa: E402
    calculate_result,
    parse_spd4,
    validate_safe_snapshot,
)


SAFE_LINE = (
    "SPD4,tick=100,state=2,link=1,lfault=0,vreq=0,wreq=0,"
    "p1=0,p2=0,p3=0,p4=0,d1=-10,d2=20,d3=-30,d4=40"
)


class WheelEncoderCalibrationTests(unittest.TestCase):
    def test_parse_and_accept_safe_zero_snapshot(self):
        values = parse_spd4(SAFE_LINE)
        validate_safe_snapshot(values)
        self.assertEqual(values["d3"], -30)

    def test_rejects_nonzero_pwm_or_motion_request(self):
        values = parse_spd4(SAFE_LINE)
        values["p3"] = 1
        with self.assertRaisesRegex(ValueError, "PWM"):
            validate_safe_snapshot(values)
        values = parse_spd4(SAFE_LINE)
        values["vreq"] = 80
        with self.assertRaisesRegex(ValueError, "运动请求"):
            validate_safe_snapshot(values)

    def test_rejects_fault_and_missing_encoder_field(self):
        values = parse_spd4(SAFE_LINE)
        values["lfault"] = 2
        with self.assertRaisesRegex(ValueError, "故障"):
            validate_safe_snapshot(values)
        values = parse_spd4(SAFE_LINE)
        del values["d4"]
        with self.assertRaisesRegex(ValueError, "d4"):
            validate_safe_snapshot(values)

    def test_forward_signs_match_frozen_mapping(self):
        expected_deltas = {"M1": -10610, "M2": 10610,
                           "M3": -10610, "M4": 10610}
        for wheel, delta in expected_deltas.items():
            result = calculate_result(wheel, "forward", 10, 0, delta)
            self.assertTrue(result["sign_ok"])
            self.assertAlmostEqual(result["counts_per_revolution"], 1061.0)

    def test_reverse_signs_are_opposite(self):
        expected_deltas = {"M1": 10610, "M2": -10610,
                           "M3": 10610, "M4": -10610}
        for wheel, delta in expected_deltas.items():
            result = calculate_result(wheel, "reverse", 10, 0, delta)
            self.assertTrue(result["sign_ok"])

    def test_wrong_sign_and_zero_delta_fail_direction(self):
        self.assertFalse(calculate_result(
            "M1", "forward", 10, 0, 10610)["sign_ok"])
        self.assertFalse(calculate_result(
            "M2", "forward", 10, 0, 0)["sign_ok"])


if __name__ == "__main__":
    unittest.main()
