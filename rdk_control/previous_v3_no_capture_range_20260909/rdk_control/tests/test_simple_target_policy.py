from pathlib import Path
import sys
import unittest

TEST_ROOT = Path(__file__).resolve().parents[1]
if str(TEST_ROOT) not in sys.path:
    sys.path.insert(0, str(TEST_ROOT))

from simple_target_policy import (
    CASUALTY_ORANGE,
    CORE_BLACK,
    HAZARD_LIGHTBLUE,
    ORDINARY_GREEN,
    SimpleTargetPolicy,
)


def detection(name, score=0.90, axis_error=0.0, inside=False):
    return {
        "name": name,
        "score": score,
        "axis_error": axis_error,
        "center_inside_corridor": inside,
    }


class SimpleTargetPolicyTests(unittest.TestCase):
    def test_first_target_only_allows_green(self):
        policy = SimpleTargetPolicy()
        decision = policy.choose_target([
            detection(CASUALTY_ORANGE, axis_error=1),
            detection(CORE_BLACK, axis_error=0),
            detection(ORDINARY_GREEN, axis_error=20),
        ])
        self.assertEqual(decision.state, "target_selected")
        self.assertEqual(decision.target["name"], ORDINARY_GREEN)

    def test_green_capture_advances_policy(self):
        policy = SimpleTargetPolicy()
        policy.record_capture(ORDINARY_GREEN)
        self.assertTrue(policy.first_green_captured)
        self.assertEqual(policy.completed_captures, 1)
        self.assertEqual(
            policy.allowed_names(), (ORDINARY_GREEN, CASUALTY_ORANGE))

    def test_central_lightblue_target_blocks_selection(self):
        policy = SimpleTargetPolicy()
        decision = policy.choose_target([
            detection(ORDINARY_GREEN, axis_error=5),
            detection(HAZARD_LIGHTBLUE, axis_error=0, inside=True),
        ])
        self.assertEqual(decision.state, "hazard_rejected")
        self.assertIsNone(decision.target)

    def test_black_and_orange_cannot_be_first_capture(self):
        for name in (CORE_BLACK, CASUALTY_ORANGE):
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    SimpleTargetPolicy().record_capture(name)

    def test_low_score_green_is_not_selected(self):
        decision = SimpleTargetPolicy().choose_target([
            detection(ORDINARY_GREEN, score=0.59),
        ])
        self.assertEqual(decision.state, "waiting")

    def test_legacy_axis_field_is_supported(self):
        decision = SimpleTargetPolicy().choose_target([{
            "name": ORDINARY_GREEN,
            "score": 0.9,
            "error_px": 12,
        }])
        self.assertEqual(decision.state, "target_selected")


if __name__ == "__main__":
    unittest.main()
