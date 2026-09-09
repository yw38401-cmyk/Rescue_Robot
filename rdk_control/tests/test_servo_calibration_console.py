from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

from servo_calibration_console import parse_console_command


class ServoCalibrationConsoleTests(unittest.TestCase):
    def test_safe_commands(self):
        self.assertEqual(parse_console_command("box 130"),
                         ("actuator", (1, 130, 1)))
        self.assertEqual(parse_console_command("camera 140 5"),
                         ("actuator", (2, 140, 5)))
        self.assertEqual(parse_console_command("off"), ("disable", ()))
        self.assertEqual(parse_console_command("quit"), ("quit", ()))

    def test_rejects_out_of_range_values(self):
        for command in ("box 104", "box 163", "camera 135 0",
                        "camera 135 61", "motor 130"):
            with self.subTest(command=command):
                with self.assertRaises(ValueError):
                    parse_console_command(command)

    def test_empty_line_is_ignored(self):
        self.assertEqual(parse_console_command("   "), ("empty", ()))

    def test_rejects_interleaved_or_concatenated_text(self):
        with self.assertRaises(ValueError):
            parse_console_command("box 140 2STM32 state=5")


if __name__ == "__main__":
    unittest.main()
