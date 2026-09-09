import unittest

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

    def test_orange_is_allowed_after_first_green_capture(self):
        policy = SimpleTargetPolicy()
        policy.record_capture(ORDINARY_GREEN)
        decision = policy.choose_target([
            detection(ORDINARY_GREEN, score=0.80, axis_error=30),
            detection(CASUALTY_ORANGE, score=0.70, axis_error=5),
        ])
        self.assertEqual(decision.target["name"], CASUALTY_ORANGE)

    def test_order_after_first_green_is_not_fixed(self):
        policy = SimpleTargetPolicy(first_green_captured=True)
        decision = policy.choose_target([
            detection(CASUALTY_ORANGE, axis_error=30),
            detection(ORDINARY_GREEN, axis_error=5),
        ])
        self.assertEqual(decision.target["name"], ORDINARY_GREEN)

    def test_black_is_always_ignored(self):
        policy = SimpleTargetPolicy(first_green_captured=True)
        decision = policy.choose_target([detection(CORE_BLACK)])
        self.assertEqual(decision.state, "waiting")
        self.assertIsNone(decision.target)

    def test_central_lightblue_hazard_blocks_every_target(self):
        policy = SimpleTargetPolicy(first_green_captured=True)
        decision = policy.choose_target([
            detection(ORDINARY_GREEN, axis_error=1),
            detection(HAZARD_LIGHTBLUE, axis_error=10, inside=True),
        ])
        self.assertEqual(decision.state, "hazard_rejected")
        self.assertIsNone(decision.target)

    def test_side_lightblue_does_not_become_a_target(self):
        policy = SimpleTargetPolicy(first_green_captured=True)
        decision = policy.choose_target([
            detection(HAZARD_LIGHTBLUE, axis_error=2, inside=False),
            detection(CASUALTY_ORANGE, axis_error=8),
        ])
        self.assertEqual(decision.target["name"], CASUALTY_ORANGE)

    def test_below_point_six_never_enters_control(self):
        policy = SimpleTargetPolicy()
        decision = policy.choose_target([
            detection(ORDINARY_GREEN, score=0.599, axis_error=0),
        ])
        self.assertEqual(decision.state, "waiting")

    def test_first_capture_cannot_be_orange(self):
        policy = SimpleTargetPolicy()
        with self.assertRaises(ValueError):
            policy.record_capture(CASUALTY_ORANGE)

    def test_black_and_lightblue_can_never_be_recorded(self):
        policy = SimpleTargetPolicy(first_green_captured=True)
        with self.assertRaises(ValueError):
            policy.record_capture(CORE_BLACK)
        with self.assertRaises(ValueError):
            policy.record_capture(HAZARD_LIGHTBLUE)

    def test_saved_diagnostic_field_names_remain_compatible(self):
        policy = SimpleTargetPolicy()
        decision = policy.choose_target([{
            "name": ORDINARY_GREEN,
            "score": 0.90,
            "error_px": -12,
            "inside_center_corridor": False,
        }])
        self.assertEqual(decision.target["name"], ORDINARY_GREEN)


if __name__ == "__main__":
    unittest.main()
