import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from depth_snapshot_client import stable_measurement, write_result


class DepthSnapshotClientTests(unittest.TestCase):
    def test_accepts_stable_recent_values(self):
        result = stable_measurement([1.00, 1.03, 0.98], 3, 0.10, 0.08)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result["range_m"], 1.00)

    def test_rejects_unstable_values(self):
        result = stable_measurement([1.00, 1.25, 0.90], 3, 0.10, 0.08)
        self.assertIsNone(result)

    def test_atomic_result_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "result.json"
            write_result(path, {"status": "confirmed", "range_m": 1.2})
            self.assertIn('"status":"confirmed"', path.read_text())
            self.assertFalse(path.with_suffix(".json.tmp").exists())


if __name__ == "__main__":
    unittest.main()
