#!/usr/bin/env python3
"""RDK遥测文本解析与显示格式的电脑端测试。"""

import importlib.util
from pathlib import Path
import unittest


SCRIPT_PATH = (
    Path(__file__).resolve().parents[1]
    / "rdk"
    / "read_motor_telemetry.py"
)

SPEC = importlib.util.spec_from_file_location("motor_telemetry", SCRIPT_PATH)
assert SPEC is not None
assert SPEC.loader is not None
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class MotorTelemetryTests(unittest.TestCase):
    def test_parse_complete_line(self) -> None:
        line = (
            "TEL state=5 elapsed_ms=0 battery_mv=7750 min_mv=7741 "
            "m3_total=12 m4_total=-11 m3_run=0 m4_run=0 "
            "abort=2 buzzer=1 key_start=0 key_red=1 key_blue=0"
        )

        values = MODULE.parse_line(line)

        self.assertEqual(values["state"], 5)
        self.assertEqual(values["battery_mv"], 7750)
        self.assertEqual(values["m4_total"], -11)
        self.assertEqual(values["abort"], 2)

    def test_format_uses_readable_names(self) -> None:
        values = MODULE.parse_line(
            "TEL state=5 elapsed_ms=0 battery_mv=7750 min_mv=7741 "
            "m3_total=0 m4_total=0 m3_run=0 m4_run=0 "
            "abort=2 buzzer=1 key_start=0 key_red=1 key_blue=0"
        )

        output = MODULE.format_telemetry(values)

        self.assertIn("ABORTED", output)
        self.assertIn("PB4_RED_LOW", output)
        self.assertIn("V=7.750", output)
        self.assertIn("buzzer=1", output)
        self.assertIn("keys=S0 R1 B0", output)

    def test_non_telemetry_line_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            MODULE.parse_line("hello")


if __name__ == "__main__":
    unittest.main(verbosity=2)
