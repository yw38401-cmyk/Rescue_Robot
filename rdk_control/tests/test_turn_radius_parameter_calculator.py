import math
import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from turn_radius_parameter_calculator import (  # noqa: E402
    CALIBRATIONS,
    REVERSE_CALIBRATIONS,
    REVERSE_RADIUS_COMMAND_POINTS,
    actual_ratio_for_radius,
    recommend,
    reverse_command_ratio_for_radius,
)


class TurnRadiusParameterCalculatorTests(unittest.TestCase):
    def test_anchor_radius_returns_existing_command_ratio(self):
        for direction, calibration in CALIBRATIONS.items():
            result = recommend(calibration.anchor_radius_cm, direction)
            self.assertTrue(result.validated)
            self.assertAlmostEqual(
                result.recommended_command_ratio,
                calibration.anchor_command_ratio,
                places=4,
            )

    def test_larger_radius_increases_inner_wheel_command(self):
        result_60 = recommend(60.0, "left")
        result_80 = recommend(80.0, "left")
        self.assertTrue(result_60.validated)
        self.assertTrue(result_80.validated)
        self.assertGreater(
            result_80.recommended_command_ratio,
            result_60.recommended_command_ratio,
        )
        self.assertGreater(result_60.reference_inner_counts, 6.0)

    def test_reverse_anchor_returns_existing_command_ratio(self):
        for direction, calibration in REVERSE_CALIBRATIONS.items():
            result = recommend(
                calibration.anchor_radius_cm, direction, motion="reverse"
            )
            self.assertTrue(result.validated)
            self.assertEqual(result.motion, "reverse")
            self.assertAlmostEqual(
                result.recommended_command_ratio,
                calibration.anchor_command_ratio,
                places=4,
            )
            self.assertIn("Mode120", result.warning)

    def test_reverse_measured_points_are_reproduced_exactly(self):
        for radius_cm, command_ratio in REVERSE_RADIUS_COMMAND_POINTS:
            self.assertAlmostEqual(
                reverse_command_ratio_for_radius(radius_cm),
                command_ratio,
                places=6,
            )

    def test_reverse_interpolation_is_monotonic_and_shared(self):
        radii = (40.125, 50.0, 60.0, 70.0, 80.0, 85.8, 100.0)
        ratios = [reverse_command_ratio_for_radius(radius) for radius in radii]
        self.assertEqual(ratios, sorted(ratios))
        for radius in radii:
            self.assertAlmostEqual(
                recommend(radius, "left", "reverse").recommended_command_ratio,
                recommend(radius, "right", "reverse").recommended_command_ratio,
            )

    def test_radius_formula_approaches_straight_ratio(self):
        ratio = actual_ratio_for_radius(1_000_000.0, 33.790)
        self.assertTrue(math.isclose(ratio, 1.0, rel_tol=0.0, abs_tol=0.0001))

    def test_smaller_than_anchor_is_flagged_and_not_overdriven(self):
        calibration = CALIBRATIONS["right"]
        result = recommend(35.0, "right")
        self.assertFalse(result.validated)
        self.assertAlmostEqual(
            result.recommended_command_ratio,
            calibration.anchor_command_ratio,
        )
        self.assertEqual(result.reference_inner_counts, 6.0)

    def test_invalid_inputs_are_rejected(self):
        with self.assertRaises(ValueError):
            recommend(0.0, "left")
        with self.assertRaises(ValueError):
            recommend(60.0, "clockwise")
        with self.assertRaises(ValueError):
            recommend(60.0, "left", motion="sideways")


if __name__ == "__main__":
    unittest.main()
