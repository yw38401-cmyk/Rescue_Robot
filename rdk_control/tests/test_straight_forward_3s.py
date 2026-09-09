from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modes.imu_bump_test import ImuSample
from modes.straight_forward_3s import (
    DRIVE_SECONDS,
    build_summary,
    validate_speed,
)


class StraightForwardThreeSecondTests(unittest.TestCase):
    def test_duration_is_fixed_to_three_seconds(self):
        self.assertEqual(DRIVE_SECONDS, 3.0)

    def test_speed_accepts_safe_test_envelope(self):
        self.assertEqual(validate_speed(80), 80)
        self.assertEqual(validate_speed(300), 300)
        self.assertEqual(validate_speed(600), 600)

    def test_speed_rejects_outside_test_envelope(self):
        for value in (0, 79, 601, 3000):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    validate_speed(value)

    def test_summary_reports_sequence_gap_and_peak_speeds(self):
        samples = [
            ImuSample(0.00, 10, 0.0, 0, 0),
            ImuSample(0.05, 11, 0.0, 120, 110),
            ImuSample(0.10, 13, 0.0, 250, 240),
        ]
        summary = build_summary(300, samples)
        self.assertEqual(summary["requested_duration_s"], 3.0)
        self.assertEqual(summary["motion_sequence_gaps"], 1)
        self.assertEqual(summary["left_speed_peak_mm_s"], 250)
        self.assertEqual(summary["right_speed_peak_mm_s"], 240)

    def test_mode_uses_gateway_remote_heartbeat(self):
        gateway_source = (ROOT / "robot_gateway.py").read_text(
            encoding="utf-8")
        dispatcher_source = (ROOT / "run_mode.py").read_text(
            encoding="utf-8")
        self.assertIn('"straight-forward-3s")', gateway_source)
        self.assertIn('straight-forward-3s', dispatcher_source)


if __name__ == "__main__":
    unittest.main()
