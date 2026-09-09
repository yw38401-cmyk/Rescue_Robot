from __future__ import annotations

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

from wheel_rolling_calibration import calculate_rolling_result  # noqa: E402


class WheelRollingCalibrationTests(unittest.TestCase):
    def test_forward_counts_per_mm_and_signs(self):
        start = {"d1": 0, "d2": 0, "d3": 0, "d4": 0}
        end = {"d1": -10400, "d2": 10420,
               "d3": -10380, "d4": 10410}
        result = calculate_rolling_result("forward", 2000.0, start, end)
        self.assertTrue(result["all_signs_ok"])
        self.assertAlmostEqual(result["m1_counts_per_mm"], 5.2)
        self.assertAlmostEqual(result["mean_counts_per_mm"], 5.20125)

    def test_reverse_signs_are_opposite(self):
        start = {"d1": 100, "d2": 200, "d3": 300, "d4": 400}
        end = {"d1": 10500, "d2": -10200,
               "d3": 10700, "d4": -10000}
        result = calculate_rolling_result("reverse", 2000.0, start, end)
        self.assertTrue(result["all_signs_ok"])
        self.assertAlmostEqual(result["m2_counts_per_mm"], 5.2)

    def test_wrong_sign_is_reported(self):
        start = {"d1": 0, "d2": 0, "d3": 0, "d4": 0}
        end = {"d1": 100, "d2": 100, "d3": -100, "d4": 100}
        result = calculate_rolling_result("forward", 1000.0, start, end)
        self.assertFalse(result["all_signs_ok"])
        self.assertFalse(result["m1_sign_ok"])

    def test_rejects_invalid_distance_or_direction(self):
        values = {"d1": 0, "d2": 0, "d3": 0, "d4": 0}
        with self.assertRaises(ValueError):
            calculate_rolling_result("forward", 0.0, values, values)
        with self.assertRaises(ValueError):
            calculate_rolling_result("sideways", 1000.0, values, values)


if __name__ == "__main__":
    unittest.main()
