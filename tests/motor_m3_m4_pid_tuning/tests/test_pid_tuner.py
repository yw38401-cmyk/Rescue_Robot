import importlib.util
import struct
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "rdk" / "pid_tuner.py"
SPEC = importlib.util.spec_from_file_location("pid_tuner", SCRIPT)
assert SPEC is not None and SPEC.loader is not None
pid_tuner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pid_tuner)


class PidTunerTests(unittest.TestCase):
    def test_crc_standard_check_value(self):
        self.assertEqual(pid_tuner.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_frame_has_valid_crc_and_fixed_length(self):
        payload = struct.pack("<hhhxx", 600, 0, 0)
        frame = pid_tuner.build_frame(7, pid_tuner.CMD_SET_GAINS, payload)
        self.assertEqual(len(frame), pid_tuner.FRAME_SIZE)
        self.assertEqual(frame[:6], bytes((0xA5, 0x5A, 0xD1, 7, 0x72, 8)))
        received_crc = struct.unpack("<H", frame[-2:])[0]
        self.assertEqual(received_crc, pid_tuner.crc16_ccitt_false(frame[:-2]))

    def test_parse_telemetry(self):
        values = pid_tuner.parse_telemetry(
            "PID state=1 elapsed_ms=100 m3_pwm=160 key_start=0\r\n"
        )
        self.assertIsNotNone(values)
        self.assertEqual(values["state"], "1")
        self.assertEqual(values["m3_pwm"], "160")
        self.assertIsNone(pid_tuner.parse_telemetry("noise"))

    def test_range_validation(self):
        self.assertEqual(pid_tuner.checked_x100(6.0, 0.0, 50.0, "Kp"), 600)
        with self.assertRaises(ValueError):
            pid_tuner.checked_x100(51.0, 0.0, 50.0, "Kp")

    def test_independent_wheel_targets(self):
        class FakePort:
            def __init__(self):
                self.data = b""

            def write(self, data):
                self.data = data

            def flush(self):
                pass

        port = FakePort()
        sender = pid_tuner.CommandSender(port)
        sender.set_target(4.0, 90, 4.4, 3.6)
        target, feedforward, left, right = struct.unpack("<hHhh", port.data[6:14])
        self.assertEqual((target, feedforward, left, right), (400, 90, 440, 360))


if __name__ == "__main__":
    unittest.main()
