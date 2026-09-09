from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modes.safe_zone_exit_b_test import (
    estimate_live_wheel_travel_mm,
    OdometrySample,
    RightYawIntegrator,
    TURN_LIVE_WHEEL_TRAVEL_MM,
    turn_early_stop_reached,
    turn_final_angle_acceptable,
)


def sample(sequence: int, yaw_rate_dps: float) -> OdometrySample:
    return OdometrySample(
        sequence=sequence,
        yaw_rate_dps=yaw_rate_dps,
        left_speed_mm_s=800,
        right_speed_mm_s=-800,
    )


class RightYawIntegratorTests(unittest.TestCase):
    def test_negative_yaw_rate_accumulates_positive_right_turn(self):
        integrator = RightYawIntegrator(bias_dps=-0.5)
        for sequence in range(1, 21):
            integrator.add(sample(sequence, -45.5))
        self.assertAlmostEqual(integrator.right_yaw_deg, 45.0, places=6)

    def test_sequence_wrap_is_continuous(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.add(sample(65535, -10.0))
        integrator.add(sample(0, -10.0))
        self.assertAlmostEqual(integrator.right_yaw_deg, 1.0, places=6)

    def test_duplicate_sequence_is_not_integrated_twice(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.add(sample(10, -20.0))
        integrator.add(sample(10, -20.0))
        self.assertAlmostEqual(integrator.right_yaw_deg, 1.0, places=6)
        self.assertAlmostEqual(
            integrator.right_wheel_travel_mm, 40.0, places=6)

    def test_missing_sequence_fails_closed(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.add(sample(10, -20.0))
        with self.assertRaisesRegex(RuntimeError, "序号不连续"):
            integrator.add(sample(12, -20.0))

    def test_wheel_travel_uses_average_opposite_side_distance(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.add(OdometrySample(
            sequence=1,
            yaw_rate_dps=-10.0,
            left_speed_mm_s=300,
            right_speed_mm_s=-500,
        ))
        self.assertAlmostEqual(
            integrator.right_wheel_travel_mm, 20.0, places=6)

    def test_early_stop_interpolates_between_odometry_frames(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        # The successful 42.85 degree run cancelled at 62.6 mm.  At the latest
        # measured 417 mm/s, 5 ms later remains below the 65 mm live target.
        integrator.right_yaw_deg = 17.0
        integrator.right_wheel_travel_mm = 62.6
        integrator.right_pivot_speed_mm_s = 417.0
        self.assertFalse(turn_early_stop_reached(integrator, 0.005))

        # Ten milliseconds after that same frame, bounded interpolation has
        # crossed 65 mm, so the 10 ms control loop can cancel before waiting
        # for another 50 ms telemetry frame.
        self.assertTrue(turn_early_stop_reached(integrator, 0.010))
        self.assertGreaterEqual(
            estimate_live_wheel_travel_mm(integrator, 0.010),
            TURN_LIVE_WHEEL_TRAVEL_MM)

    def test_live_travel_extrapolation_is_bounded_to_one_sample_period(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.right_wheel_travel_mm = 10.0
        integrator.right_pivot_speed_mm_s = 100.0
        self.assertAlmostEqual(
            estimate_live_wheel_travel_mm(integrator, 5.0), 15.0)
        self.assertAlmostEqual(
            estimate_live_wheel_travel_mm(integrator, -1.0), 10.0)

    def test_imu_limit_still_stops_if_wheel_scale_is_wrong(self):
        integrator = RightYawIntegrator(bias_dps=0.0)
        integrator.right_yaw_deg = 30.0
        integrator.right_wheel_travel_mm = 0.0
        self.assertTrue(turn_early_stop_reached(integrator))

    def test_final_angle_uses_user_approved_35_to_55_degree_window(self):
        self.assertFalse(turn_final_angle_acceptable(34.99))
        self.assertTrue(turn_final_angle_acceptable(35.0))
        self.assertTrue(turn_final_angle_acceptable(45.0))
        self.assertTrue(turn_final_angle_acceptable(55.0))
        self.assertFalse(turn_final_angle_acceptable(55.01))

if __name__ == "__main__":
    unittest.main()
