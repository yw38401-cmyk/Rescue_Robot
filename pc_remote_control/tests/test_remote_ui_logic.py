from pathlib import Path
import sys
import unittest


WINDOWS_UI = Path(__file__).resolve().parents[1] / "windows"
sys.path.insert(0, str(WINDOWS_UI))

from robot_remote_ui import (
    KEY_RELEASE_DEBOUNCE_MS,
    SERVO_CENTER_DEG,
    SERVO_MAX_DEG,
    SERVO_MIN_DEG,
    SOCKET_IO_TIMEOUT_S,
    SOCKET_LOOP_SLEEP_S,
    compute_drive_command,
)


class RemoteUiCommandTests(unittest.TestCase):
    def test_single_a_or_d_starts_forward_rolling_turn(self):
        self.assertEqual(
            compute_drive_command({"a"}, 300, 600),
            (300, 600, True),
        )
        self.assertEqual(
            compute_drive_command({"d"}, 300, 600),
            (300, -600, True),
        )

    def test_straight_uses_selected_speed_but_forward_turn_caps_at_300(self):
        self.assertEqual(
            compute_drive_command({"w"}, 1000, 300),
            (1000, 0, True),
        )
        self.assertEqual(
            compute_drive_command({"w", "a"}, 1000, 300),
            (300, 300, True),
        )
        self.assertEqual(
            compute_drive_command({"s", "d"}, 1000, 300),
            (-300, -300, True),
        )

    def test_reverse_slider_is_independent_and_limited_to_800(self):
        self.assertEqual(
            compute_drive_command({"s"}, 100, 600, 800),
            (-800, 0, True),
        )
        self.assertEqual(
            compute_drive_command({"s", "a"}, 3000, 600, 900),
            (-800, 600, True),
        )

    def test_ambiguous_opposite_keys_stop(self):
        self.assertEqual(
            compute_drive_command({"w", "s"}, 300, 600),
            (0, 0, False),
        )
        self.assertEqual(
            compute_drive_command({"a", "d"}, 300, 600),
            (0, 0, False),
        )

    def test_release_debounce_covers_windows_auto_repeat_pair(self):
        self.assertGreaterEqual(KEY_RELEASE_DEBOUNCE_MS, 40)

    def test_wifi_io_timeout_keeps_fast_command_loop(self):
        self.assertGreaterEqual(SOCKET_IO_TIMEOUT_S, 1.0)
        self.assertLessEqual(SOCKET_LOOP_SLEEP_S, 0.01)

    def test_servo_commissioning_range_contains_only_recorded_positions(self):
        self.assertEqual(SERVO_MIN_DEG, 105)
        self.assertEqual(SERVO_CENTER_DEG, 135)
        self.assertEqual(SERVO_MAX_DEG, 162)


if __name__ == "__main__":
    unittest.main()
