from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

from gamepad_control import (
    BOX_SERVO_MAX_DDEG,
    BOX_SERVO_MIN_DDEG,
    BoxServoDpadControl,
    DeadmanArmer,
    SpeedHalfToggle,
    apply_deadzone,
    compute_gamepad_command,
    normalize_trigger,
    map_throttle_half,
    remote_status_ready,
)


class GamepadLinearMappingTests(unittest.TestCase):
    def test_xbox_trigger_mapping_is_linear(self):
        self.assertEqual(normalize_trigger(-1.0), 0.0)
        self.assertAlmostEqual(normalize_trigger(0.0), 0.5)
        self.assertEqual(normalize_trigger(1.0), 1.0)

    def test_full_trigger_travel_maps_linearly_to_selected_speed_half(self):
        self.assertAlmostEqual(map_throttle_half(0.50, False), 0.25)
        self.assertAlmostEqual(map_throttle_half(1.00, False), 0.50)
        self.assertAlmostEqual(map_throttle_half(0.50, True), 0.75)
        self.assertAlmostEqual(map_throttle_half(1.00, True), 1.00)
        self.assertEqual(map_throttle_half(0.0, True), 0.0)

    def test_forward_and_reverse_triggers_scale_speed_linearly(self):
        self.assertEqual(
            compute_gamepad_command(0.0, 0.25, 0.0, True, 300, 300, 600),
            (75, 0, True))
        self.assertEqual(
            compute_gamepad_command(0.0, 0.0, 0.50, True, 300, 300, 600),
            (-150, 0, True))

    def test_steering_is_linear_and_forward_turn_remains_capped(self):
        self.assertEqual(
            compute_gamepad_command(
                -0.575, 0.50, 0.0, True, 3000, 300, 600, 0.15),
            (825, 300, True))
        self.assertEqual(
            compute_gamepad_command(
                -1.0, 0.50, 0.0, True, 3000, 300, 600, 0.15),
            (150, 600, True))

    def test_both_triggers_or_no_trigger_stops(self):
        self.assertEqual(
            compute_gamepad_command(0.0, 0.4, 0.4, True, 300, 300, 600),
            (0, 0, False))
        self.assertEqual(
            compute_gamepad_command(-1.0, 0.0, 0.0, True, 300, 300, 600),
            (0, 0, False))

    def test_released_deadman_always_stops(self):
        self.assertEqual(
            compute_gamepad_command(0.0, 1.0, 0.0, False, 300, 300, 600),
            (0, 0, False))

    def test_axis_deadzone_is_rescaled_without_a_jump(self):
        self.assertEqual(apply_deadzone(0.15, 0.15), 0.0)
        self.assertAlmostEqual(apply_deadzone(0.575, 0.15), 0.5)


class GamepadSafetyTests(unittest.TestCase):
    def test_deadman_must_be_seen_released_after_startup(self):
        armer = DeadmanArmer()
        self.assertFalse(armer.update(True))
        self.assertFalse(armer.update(False))
        self.assertTrue(armer.update(True))

    def test_only_clean_remote_status_is_ready(self):
        self.assertTrue(remote_status_ready({
            "state": "5", "link": "1", "lfault": "0"}))
        self.assertFalse(remote_status_ready({
            "state": "5", "link": "0", "lfault": "0"}))
        self.assertFalse(remote_status_ready({
            "state": "7", "link": "1", "lfault": "2"}))

    def test_lb_toggles_speed_half_only_while_both_triggers_released(self):
        toggle = SpeedHalfToggle()
        self.assertFalse(toggle.update(False, True))
        self.assertTrue(toggle.update(True, True))
        self.assertTrue(toggle.high_half)
        self.assertFalse(toggle.update(False, True))
        self.assertFalse(toggle.update(True, False))
        self.assertTrue(toggle.high_half)
        self.assertFalse(toggle.update(False, True))
        self.assertTrue(toggle.update(True, True))
        self.assertFalse(toggle.high_half)


class BoxServoDpadTests(unittest.TestCase):
    def test_startup_held_dpad_cannot_move_until_neutral_seen(self):
        control = BoxServoDpadControl()
        self.assertIsNone(control.update(-1.0, True))
        self.assertIsNone(control.update(0.0, True))
        self.assertEqual(control.update(-1.0, True), 1300)

    def test_up_is_left_view_clockwise_and_down_is_reverse(self):
        control = BoxServoDpadControl()
        self.assertIsNone(control.update(0.0, True))
        self.assertEqual(control.update(-1.0, True), 1300)
        self.assertIsNone(control.update(-1.0, True))
        self.assertIsNone(control.update(0.0, True))
        self.assertEqual(control.update(1.0, True), 1350)

    def test_a_resets_to_center_once_per_press(self):
        control = BoxServoDpadControl()
        self.assertIsNone(control.update(0.0, True, True))
        self.assertIsNone(control.update(0.0, True, False))
        self.assertEqual(control.update(-1.0, True, False), 1300)
        self.assertEqual(control.update(-1.0, True, True), 1350)
        self.assertIsNone(control.update(-1.0, True, True))
        self.assertIsNone(control.update(0.0, True, False))
        self.assertEqual(control.update(0.0, True, True), 1350)
        self.assertIsNone(control.update(0.0, True, True))

    def test_servo_steps_are_limited_to_commissioning_window(self):
        control = BoxServoDpadControl()
        control.update(0.0, True)
        target = None
        for _ in range(20):
            target = control.update(-1.0, True)
            control.update(0.0, True)
        self.assertEqual(target, BOX_SERVO_MIN_DDEG)
        for _ in range(30):
            target = control.update(1.0, True)
            control.update(0.0, True)
        self.assertEqual(target, BOX_SERVO_MAX_DDEG)

    def test_motion_ignores_dpad_and_requests_one_disable(self):
        control = BoxServoDpadControl()
        control.update(0.0, True)
        self.assertEqual(control.update(-1.0, True), 1300)
        self.assertTrue(control.request_disable())
        self.assertFalse(control.request_disable())
        control.update(0.0, False)
        self.assertIsNone(control.update(1.0, False))


if __name__ == "__main__":
    unittest.main()
