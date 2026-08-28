import unittest

from continuous_target_selector import select_nearest_valid_targets


class ContinuousTargetSelectorTests(unittest.TestCase):
    def test_orders_targets_by_real_range(self):
        targets = [
            {"name": "far", "range": 2.1},
            {"name": "near", "range": 0.8},
            {"name": "middle", "range": 1.4},
        ]
        selected = select_nearest_valid_targets(targets, 3)
        self.assertEqual([item["name"] for item in selected], ["near", "middle", "far"])

    def test_rejects_missing_nonfinite_and_nonpositive_range(self):
        targets = [
            {"name": "missing", "range": None},
            {"name": "nan", "range": float("nan")},
            {"name": "zero", "range": 0.0},
            {"name": "valid", "range": 1.2},
        ]
        selected = select_nearest_valid_targets(targets, 3)
        self.assertEqual([item["name"] for item in selected], ["valid"])

    def test_applies_limit_and_validates_it(self):
        targets = [{"name": str(index), "range": index} for index in (3, 1, 2)]
        selected = select_nearest_valid_targets(targets, 2)
        self.assertEqual([item["name"] for item in selected], ["1", "2"])
        with self.assertRaises(ValueError):
            select_nearest_valid_targets(targets, 0)


if __name__ == "__main__":
    unittest.main()
