from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modes.yaw_feedforward_sweep import parse_spd4, summarize


class YawFeedforwardSweepTests(unittest.TestCase):
    def test_parse_spd4_keeps_new_feedforward_field(self):
        row = parse_spd4(
            "SPD4,state=2,mode=115,phase=1151,elapsed=22000,"
            "yff=650,yrctl=60123,tl=600,tr=3900")
        self.assertEqual(row["yff"], 650)
        self.assertEqual(row["yrctl"], 60123)

    def test_summary_uses_last_ten_seconds_of_each_stage(self):
        rows = []
        for phase, yff, start in ((1150, 600, 5000),
                                  (1151, 650, 20000),
                                  (1152, 700, 35000)):
            for index in range(20):
                rows.append({
                    "state": 2, "phase": phase, "yff": yff,
                    "elapsed": start + index * 100,
                    "yrctl": 60000 + (yff - 650) * 10,
                    "tl": 600, "tr": 3900,
                })
        result = summarize(rows)
        self.assertEqual([item["feedforward"] for item in result],
                         [0.60, 0.65, 0.70])
        self.assertAlmostEqual(result[1]["yaw_rate_mean_dps"], 60.0)

    def test_summary_rejects_phase_yff_mismatch(self):
        rows = [{
            "state": 2, "phase": 1150, "yff": 650,
            "elapsed": 5000 + index * 100, "yrctl": 60000,
            "tl": 600, "tr": 3900,
        } for index in range(20)]
        with self.assertRaisesRegex(ValueError, "yff"):
            summarize(rows)


if __name__ == "__main__":
    unittest.main()
