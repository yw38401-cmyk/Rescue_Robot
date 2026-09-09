from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modes.imu_bump_test import ImuSample, compare_phases, summarize_samples


def samples(mean_dps: float, count: int = 40,
            first_sequence: int = 1) -> list[ImuSample]:
    return [ImuSample(
        monotonic_s=index * 0.05,
        sequence=(first_sequence + index) & 0xFFFF,
        yaw_rate_dps=mean_dps + (0.1 if index % 2 else -0.1),
        left_speed_mm_s=0,
        right_speed_mm_s=0) for index in range(count)]


class ImuBumpTestAnalysisTests(unittest.TestCase):
    def test_summary_reports_mean_drift_and_no_gaps(self):
        result = summarize_samples(samples(0.2))
        self.assertAlmostEqual(result["yaw_rate_mean_dps"], 0.2)
        self.assertAlmostEqual(result["integrated_yaw_deg"], 0.39, places=2)
        self.assertEqual(result["sequence_gaps"], 0)

    def test_sequence_wrap_is_not_a_gap(self):
        result = summarize_samples(samples(0.0, first_sequence=65520))
        self.assertEqual(result["sequence_gaps"], 0)

    def test_missing_sequence_is_reported(self):
        rows = samples(0.0)
        rows.pop(10)
        result = summarize_samples(rows)
        self.assertEqual(result["sequence_gaps"], 1)

    def test_without_frozen_limits_result_is_data_only(self):
        result = compare_phases(samples(0.0), samples(0.3), None, None)
        self.assertEqual(result["verdict"], "DATA_ONLY")

    def test_frozen_limits_produce_pass_or_fail(self):
        passed = compare_phases(samples(0.0), samples(0.1), 0.2, 0.3)
        failed = compare_phases(samples(0.0), samples(0.4), 0.2, 0.3)
        self.assertEqual(passed["verdict"], "PASS")
        self.assertEqual(failed["verdict"], "FAIL")


if __name__ == "__main__":
    unittest.main()
