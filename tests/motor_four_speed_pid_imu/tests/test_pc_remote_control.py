import importlib.util
from pathlib import Path
import socket
import struct
import unittest


ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = ROOT.parents[1]


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


bridge = load_module(
    "pc_remote_bridge", PROJECT_ROOT / "pc_remote_control" / "rdk" /
    "pc_remote_bridge.py")
ui = load_module(
    "robot_remote_ui", PROJECT_ROOT / "pc_remote_control" / "windows" /
    "robot_remote_ui.py")


class PcRemoteControlTests(unittest.TestCase):
    def test_v1_velocity_frame_layout_and_crc(self):
        frame = bridge.velocity_frame(7, 100, -50)
        self.assertEqual(len(frame), 16)
        self.assertEqual(frame[:6], bytes((0xA5, 0x5A, 0x01, 7, 0x10, 8)))
        self.assertEqual(struct.unpack("<hh", frame[6:10]), (100, -50))
        self.assertEqual(struct.unpack("<H", frame[14:])[0],
                         bridge.crc16_ccitt_false(frame[:14]))

    def test_bridge_accepts_bounded_reverse_and_rejects_in_place_rotation(self):
        self.assertEqual(
            bridge.validate_command(
                {"linear_mm_s": -150, "angular_ddeg_s": 0,
                 "deadman": True}, 300, 400),
            (-150, 0, True))
        with self.assertRaises(ValueError):
            bridge.validate_command(
                {"linear_mm_s": -151, "angular_ddeg_s": 0,
                 "deadman": True}, 300, 400)
        with self.assertRaises(ValueError):
            bridge.validate_command(
                {"linear_mm_s": 0, "angular_ddeg_s": 50, "deadman": True},
                150, 50)

    def test_bridge_requires_deadman_for_nonzero_motion(self):
        with self.assertRaises(ValueError):
            bridge.validate_command(
                {"linear_mm_s": 100, "angular_ddeg_s": 0, "deadman": False},
                150, 50)
        self.assertEqual(
            bridge.validate_command(
                {"linear_mm_s": 0, "angular_ddeg_s": 0, "deadman": False},
                150, 50),
            (0, 0, False))

    def test_bridge_accepts_firmware_linear_limit(self):
        self.assertEqual(
            bridge.validate_command(
                {"linear_mm_s": 300, "angular_ddeg_s": 0, "deadman": True},
                300, 50),
            (300, 0, True))
        with self.assertRaises(ValueError):
            bridge.validate_command(
                {"linear_mm_s": 301, "angular_ddeg_s": 0, "deadman": True},
                300, 50)

    def test_bridge_accepts_mode75_rate_turn_limit(self):
        self.assertEqual(
            bridge.validate_command(
                {"linear_mm_s": 200, "angular_ddeg_s": 400,
                 "deadman": True}, 300, 400),
            (200, 400, True))
        with self.assertRaises(ValueError):
            bridge.validate_command(
                {"linear_mm_s": 200, "angular_ddeg_s": 401,
                 "deadman": True}, 300, 400)

    def test_sequence_must_increase(self):
        state = bridge.ClientCommandState()
        message = {"type": "command", "seq": 1, "linear_mm_s": 0,
                   "angular_ddeg_s": 0, "deadman": False}
        self.assertEqual(state.apply(message, 1.0, 150, 50), "command")
        with self.assertRaises(ValueError):
            state.apply(message, 1.1, 150, 50)

    def test_keyboard_uses_standard_wasd_with_bounded_reverse(self):
        self.assertEqual(ui.compute_drive_command({"w"}, 100, 50),
                         (100, 0, True))
        self.assertEqual(ui.compute_drive_command({"a"}, 300, 400),
                         (200, 400, True))
        self.assertEqual(ui.compute_drive_command({"d"}, 300, 400),
                         (200, -400, True))
        self.assertEqual(ui.compute_drive_command({"w", "a"}, 300, 400),
                         (200, 400, True))
        self.assertEqual(ui.compute_drive_command({"s"}, 100, 50),
                         (-100, 0, True))
        self.assertEqual(ui.compute_drive_command({"s"}, 300, 400),
                         (-150, 0, True))
        self.assertEqual(ui.compute_drive_command({"s", "a"}, 300, 400),
                         (-150, 400, True))
        self.assertEqual(ui.compute_drive_command({"w", "s"}, 300, 400),
                         (0, 0, False))
        self.assertEqual(ui.compute_drive_command(set(), 100, 50),
                         (0, 0, False))

    def test_windows_key_repeat_does_not_create_false_release(self):
        class FakeRoot:
            def __init__(self):
                self.jobs = {}
                self.next_id = 0

            def after(self, _delay, callback):
                self.next_id += 1
                job_id = str(self.next_id)
                self.jobs[job_id] = callback
                return job_id

            def after_cancel(self, job_id):
                self.jobs.pop(job_id, None)

        class Event:
            keysym = "w"

        robot = ui.RobotRemoteUi.__new__(ui.RobotRemoteUi)
        robot.root = FakeRoot()
        robot.keys = set()
        robot.key_release_jobs = {}
        robot.on_key_press(Event())
        robot.on_key_release(Event())
        self.assertEqual(len(robot.root.jobs), 1)
        robot.on_key_press(Event())
        self.assertIn("w", robot.keys)
        self.assertEqual(robot.root.jobs, {})
        robot.on_key_release(Event())
        callback = next(iter(robot.root.jobs.values()))
        callback()
        self.assertNotIn("w", robot.keys)

    def test_spd4_parser(self):
        fields = ui.parse_spd4("SPD4,tick=20,state=2,mode=72,p1=40,lfault=0")
        self.assertEqual(fields["state"], "2")
        self.assertEqual(fields["mode"], "72")
        self.assertEqual(fields["p1"], "40")

    def test_bridge_compacts_spd4_for_ui(self):
        compact = bridge.compact_spd4_for_ui(
            "SPD4,tick=20,state=2,mode=72,phase=340,link=1,"
            "p1=0,p2=0,p3=0,p4=0,lfault=0,unused=999")
        self.assertIn("state=2", compact)
        self.assertIn("link=1", compact)
        self.assertIn("lfault=0", compact)
        self.assertNotIn("unused", compact)

    def test_safe_zero_speed_disconnect_keeps_bridge_ready(self):
        class FakeUart:
            def __init__(self):
                self.frames = []

            def read(self, _size):
                return b""

            def write(self, frame):
                self.frames.append(frame)

        class Args:
            max_linear = 150
            max_angular = 50

        server, client = socket.socketpair()
        client.sendall(b'{"type":"hello","token":"12345678"}\n')
        client.close()
        with server:
            keep_ready = bridge.serve_client(
                server, ("local", 1), FakeUart(), "12345678", Args(),
                1, bridge.time.monotonic(), Path("NUL"))
        self.assertTrue(keep_ready)


if __name__ == "__main__":
    unittest.main()
