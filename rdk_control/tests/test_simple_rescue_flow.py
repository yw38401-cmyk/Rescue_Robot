import unittest

from simple_rescue_flow import SimpleMissionConfig, SimpleRescueFlow
from simple_target_policy import (
    CASUALTY_ORANGE,
    CORE_BLACK,
    ORDINARY_GREEN,
)


class RecordingActions:
    def __init__(self, capture_results):
        self.capture_results = iter(capture_results)
        self.events = []
        self.allowed_during_capture = []

    def stop_chassis(self):
        self.events.append("stop")

    def set_box_normal(self):
        self.events.append("box_135")

    def leave_safe_zone(self):
        self.events.append("leave_zone")

    def capture_next_target(self, policy):
        self.events.append("capture")
        self.allowed_during_capture.append(policy.allowed_names())
        result = next(self.capture_results)
        if isinstance(result, Exception):
            raise result
        return result

    def enter_safe_zone(self):
        self.events.append("enter_zone")

    def release_payload(self):
        self.events.append("release_160")

    def disable_box_output(self):
        self.events.append("box_off")


class SimpleRescueFlowTests(unittest.TestCase):
    def test_one_delivery_has_complete_fixed_order(self):
        actions = RecordingActions([ORDINARY_GREEN])
        result = SimpleRescueFlow(
            actions, SimpleMissionConfig(delivery_count=1)).run()

        self.assertEqual(actions.events, [
            "stop", "box_135", "leave_zone", "capture",
            "enter_zone", "stop", "release_160", "stop", "box_off",
        ])
        self.assertEqual(result.delivered_targets, (ORDINARY_GREEN,))
        self.assertTrue(result.first_green_captured)

    def test_first_is_green_then_green_or_orange_is_allowed(self):
        actions = RecordingActions([ORDINARY_GREEN, CASUALTY_ORANGE])
        result = SimpleRescueFlow(
            actions, SimpleMissionConfig(delivery_count=2)).run()

        self.assertEqual(actions.allowed_during_capture, [
            (ORDINARY_GREEN,),
            (ORDINARY_GREEN, CASUALTY_ORANGE),
        ])
        self.assertEqual(
            result.delivered_targets,
            (ORDINARY_GREEN, CASUALTY_ORANGE),
        )

    def test_next_round_leaves_raised_then_returns_box_to_normal(self):
        actions = RecordingActions([ORDINARY_GREEN, ORDINARY_GREEN])
        SimpleRescueFlow(
            actions, SimpleMissionConfig(delivery_count=2)).run()

        first_release = actions.events.index("release_160")
        self.assertEqual(
            actions.events[first_release:first_release + 4],
            ["release_160", "leave_zone", "box_135", "capture"],
        )

    def test_orange_cannot_be_the_first_capture(self):
        actions = RecordingActions([CASUALTY_ORANGE])
        with self.assertRaises(ValueError):
            SimpleRescueFlow(
                actions, SimpleMissionConfig(delivery_count=1)).run()
        self.assertEqual(actions.events[-2:], ["stop", "box_off"])
        self.assertNotIn("enter_zone", actions.events)

    def test_black_can_never_be_recorded_as_captured(self):
        actions = RecordingActions([CORE_BLACK])
        with self.assertRaises(ValueError):
            SimpleRescueFlow(
                actions, SimpleMissionConfig(delivery_count=1)).run()
        self.assertEqual(actions.events[-2:], ["stop", "box_off"])

    def test_capture_failure_stops_and_never_enters_safe_zone(self):
        actions = RecordingActions([RuntimeError("target lost")])
        flow = SimpleRescueFlow(
            actions, SimpleMissionConfig(delivery_count=1))

        with self.assertRaisesRegex(RuntimeError, "target lost"):
            flow.run()

        self.assertEqual(actions.events[-2:], ["stop", "box_off"])
        self.assertNotIn("enter_zone", actions.events)
        self.assertFalse(flow.policy.first_green_captured)

    def test_safe_zone_failure_does_not_release_payload(self):
        class FailingReturnActions(RecordingActions):
            def enter_safe_zone(self):
                self.events.append("enter_zone")
                raise RuntimeError("safe zone unavailable")

        actions = FailingReturnActions([ORDINARY_GREEN])
        with self.assertRaisesRegex(RuntimeError, "safe zone unavailable"):
            SimpleRescueFlow(
                actions, SimpleMissionConfig(delivery_count=1)).run()
        self.assertNotIn("release_160", actions.events)
        self.assertEqual(actions.events[-2:], ["stop", "box_off"])

    def test_delivery_count_is_explicit_and_bounded(self):
        for invalid in (0, 21):
            with self.assertRaises(ValueError):
                SimpleMissionConfig(delivery_count=invalid)


if __name__ == "__main__":
    unittest.main()
