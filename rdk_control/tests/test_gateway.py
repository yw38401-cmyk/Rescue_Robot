from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

import protocol
import gateway_client
from robot_gateway import GatewayState, parse_args
from autonomous import load_mission
from autonomous import AutonomousRunner
from remote_control import (
    CLIENT_SOCKET_IO_TIMEOUT_S,
    CLIENT_SESSION_TIMEOUT_S,
    CLIENT_TIMEOUT_S,
    RemoteUiSession,
    drain_idle_gateway,
    should_forward_gateway_message_to_ui,
)
from gateway_client import GatewayClient


class FakeGateway:
    def __init__(self, mode: str) -> None:
        self.mode = mode
        self.actuator_calls = []
        self.cancel_calls = 0

    def send_actuator(self, *values):
        self.actuator_calls.append(values)

    def cancel(self):
        self.cancel_calls += 1

    def receive_available(self):
        return []


class ProtocolTests(unittest.TestCase):
    @patch("sys.argv", ["robot_gateway.py"])
    def test_gateway_defaults_to_usb_cdc(self):
        args = parse_args()
        self.assertEqual(args.serial_port, "/dev/ttyACM0")
        self.assertEqual(args.lock, Path("/run/rescue-robot/control-link.lock"))

    def test_remote_mode_is_declared_directly_in_heartbeat(self):
        normal = protocol.heartbeat_frame(1, 2, 3, True, False)
        remote = protocol.heartbeat_frame(1, 2, 3, True, True)
        self.assertEqual(normal[12], 2)
        self.assertEqual(remote[12], 3)

    def test_all_frames_are_fixed_length_with_valid_crc(self):
        frames = (
            protocol.heartbeat_frame(1, 2, 3, True),
            protocol.velocity_frame(2, -100, 40),
            protocol.actuator_frame(3, 1, 1, 1350, 100),
            protocol.distance_frame(4, 9, 1000, 200),
            protocol.pivot_frame(8, -1, 800),
            protocol.estop_frame(5, 1, 2),
            protocol.team_confirm_frame(6, 9, 1, 2, True),
            protocol.start_ack_frame(7, 9, 3, 1, True),
        )
        for frame in frames:
            self.assertEqual(len(frame), protocol.FRAME_LENGTH)
            self.assertEqual(
                int.from_bytes(frame[14:16], "little"),
                protocol.crc16_ccitt_false(frame[:14]))

    def test_stream_parser_recovers_after_noise_and_bad_crc(self):
        payload = bytes((1, 1, 0x34, 0x12, 0, 0, 0, 0))
        good = protocol.build_frame(9, protocol.MESSAGE_TEAM_SELECTED, payload)
        bad = bytearray(good)
        bad[14] ^= 1
        parser = protocol.FrameStreamParser()
        self.assertEqual(parser.feed(b"noise" + bytes(bad) + good[:7]), [])
        messages = parser.feed(good[7:])
        self.assertEqual(messages[0]["type"], "team_selected")
        self.assertEqual(messages[0]["selection_epoch"], 1)
        self.assertEqual(messages[0]["stm_boot_id"], 0x1234)
        self.assertGreaterEqual(parser.invalid_frames, 1)


class FakeHandshakeSocket:
    def __init__(self) -> None:
        self.replies = bytearray(
            b'{"type":"telemetry","line":"SPD4,state=0"}\n'
            b'{"type":"hello_ack","mode":"remote"}\n')
        self.sent = bytearray()

    def settimeout(self, timeout):
        pass

    def connect(self, path):
        pass

    def sendall(self, data):
        self.sent.extend(data)

    def recv(self, size):
        data = bytes(self.replies[:size])
        del self.replies[:size]
        return data

    def close(self):
        pass


class GatewayClientHandshakeTests(unittest.TestCase):
    def test_telemetry_before_ack_does_not_reject_lease(self):
        fake_socket = FakeHandshakeSocket()
        with patch.object(gateway_client.socket, "AF_UNIX", 1, create=True):
            with patch("gateway_client.socket.socket", return_value=fake_socket):
                client = GatewayClient("remote", Path("/tmp/control.sock"))
                client.connect()
                self.assertIs(client.socket, fake_socket)
                self.assertIn(b'"type":"hello"', fake_socket.sent)


class GatewayStateTests(unittest.TestCase):
    def setUp(self):
        self.state = GatewayState()
        self.state.attach("remote", 1.0)

    def test_only_one_mode_owns_the_lease(self):
        with self.assertRaises(ValueError):
            self.state.attach("autonomous", 1.1)
        self.state.detach()
        self.state.attach("autonomous", 1.2)
        self.assertEqual(self.state.active_mode, "autonomous")

    def test_detach_commands_zero(self):
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": 100,
            "angular_ddeg_s": 0, "deadman": True}, 1.01)
        self.state.detach()
        self.assertEqual(self.state.motion_kind, "none")
        self.assertEqual(self.state.linear_mm_s, 0)
        self.assertEqual(list(self.state.pending_actuators),
                         [(1, 0, 0, 0), (2, 0, 0, 0)])

    def test_stale_motion_becomes_zero_but_gateway_remains_ready(self):
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": 100,
            "angular_ddeg_s": 0, "deadman": True}, 1.01)
        self.assertFalse(self.state.expire_stale_controller(1.15))
        self.assertTrue(self.state.expire_stale_controller(1.17))
        self.assertEqual(self.state.motion_kind, "none")
        self.assertTrue(self.state.ever_had_controller)

    def test_parked_actuator_is_accepted_inside_commissioning_range(self):
        self.assertEqual(self.state.apply({
            "type": "actuator", "seq": 1, "actuator_id": 1,
            "control_mode": 1, "target_ddeg": 1350,
            "maximum_rate_ddeg_s": 100}, 1.01), "actuator")
        self.assertEqual(list(self.state.pending_actuators),
                         [(1, 1, 1350, 100)])

    def test_actuator_rejects_motion_and_outside_commissioning_range(self):
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": 100,
            "angular_ddeg_s": 0, "deadman": True}, 1.01)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "actuator", "seq": 2, "actuator_id": 1,
                "control_mode": 1, "target_ddeg": 1350,
                "maximum_rate_ddeg_s": 100}, 1.02)
        self.state.apply({"type": "release", "seq": 3}, 1.03)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "actuator", "seq": 4, "actuator_id": 1,
                "control_mode": 1, "target_ddeg": 2000,
                "maximum_rate_ddeg_s": 100}, 1.04)

    def test_gamepad_can_move_box_servo_while_chassis_moves(self):
        self.state.detach()
        self.state.attach("gamepad", 2.0)
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": 100,
            "angular_ddeg_s": 0, "deadman": True}, 2.01)
        self.assertEqual(self.state.apply({
            "type": "actuator", "seq": 2, "actuator_id": 1,
            "control_mode": 1, "target_ddeg": 1300,
            "maximum_rate_ddeg_s": 100}, 2.02), "actuator")

    def test_distance_action_is_idempotent_and_immutable(self):
        command = {
            "type": "distance", "seq": 1, "motion_id": 7,
            "distance_mm": 1000, "maximum_speed_mm_s": 200}
        self.state.apply(command, 1.01)
        command["seq"] = 2
        self.state.apply(command, 1.02)
        command.update({"seq": 3, "distance_mm": 999})
        with self.assertRaises(ValueError):
            self.state.apply(command, 1.03)

    def test_distance_action_accepts_900_and_rejects_901_mm_s(self):
        self.state.apply({
            "type": "distance", "seq": 1, "motion_id": 7,
            "distance_mm": 1000, "maximum_speed_mm_s": 900}, 1.01)
        self.assertEqual(self.state.distance, (7, 1000, 900))
        self.state.detach()
        self.state.attach("remote", 2.0)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "distance", "seq": 1, "motion_id": 8,
                "distance_mm": 1000, "maximum_speed_mm_s": 901}, 2.01)

    def test_sequence_must_increase(self):
        message = {
            "type": "command", "seq": 1, "linear_mm_s": 0,
            "angular_ddeg_s": 0, "deadman": False}
        self.state.apply(message, 1.01)
        with self.assertRaises(ValueError):
            self.state.apply(message, 1.02)

    def test_formal_remote_accepts_impact_range_and_rejects_above_3000(self):
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": 3000,
            "angular_ddeg_s": 0, "deadman": True}, 1.01)
        self.assertEqual(self.state.linear_mm_s, 3000)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "command", "seq": 2, "linear_mm_s": 3001,
                "angular_ddeg_s": 0, "deadman": True}, 1.02)

    def test_formal_remote_accepts_reverse_800_and_rejects_801(self):
        self.state.apply({
            "type": "command", "seq": 1, "linear_mm_s": -800,
            "angular_ddeg_s": 0, "deadman": True}, 1.01)
        self.assertEqual(self.state.linear_mm_s, -800)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "command", "seq": 2, "linear_mm_s": -801,
                "angular_ddeg_s": 0, "deadman": True}, 1.02)

    def test_pivot_accepts_only_tested_direction_and_speed_envelope(self):
        self.assertEqual(self.state.apply({
            "type": "pivot", "seq": 1, "direction": -1,
            "wheel_speed_mm_s": 800, "deadman": True}, 1.01), "pivot")
        self.assertEqual(self.state.motion_kind, "pivot")
        self.assertEqual(self.state.pivot, (-1, 800))
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "pivot", "seq": 2, "direction": 0,
                "wheel_speed_mm_s": 800, "deadman": True}, 1.02)
        with self.assertRaises(ValueError):
            self.state.apply({
                "type": "pivot", "seq": 3, "direction": 1,
                "wheel_speed_mm_s": 901, "deadman": True}, 1.03)

    def test_pivot_deadman_timeout_clears_motion(self):
        self.state.apply({
            "type": "pivot", "seq": 1, "direction": 1,
            "wheel_speed_mm_s": 900, "deadman": True}, 1.01)
        self.assertTrue(self.state.expire_stale_controller(1.17))
        self.assertEqual(self.state.motion_kind, "none")
        self.assertIsNone(self.state.pivot)


class MissionTests(unittest.TestCase):
    def test_disabled_mission_refuses_to_run(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.json"
            path.write_text(json.dumps({
                "schema": 1, "enabled": False, "actions": []}),
                encoding="utf-8")
            with self.assertRaises(ValueError):
                load_mission(path)

    def test_bounded_enabled_mission_loads(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.json"
            path.write_text(json.dumps({
                "schema": 1, "enabled": True,
                "actions": [{"type": "stop", "duration_ms": 100}]}),
                encoding="utf-8")
            self.assertEqual(load_mission(path)[0]["type"], "stop")

    def test_distance_completion_requires_exact_finished_telemetry(self):
        gateway = FakeGateway("autonomous")
        runner = AutonomousRunner(gateway)
        messages = iter((
            [{"type": "telemetry",
              "line": "SPD4,state=30,dtgt=100,dprog=100"}],
            [{"type": "telemetry",
              "line": "SPD4,state=3,dtgt=100,dprog=100"}],
        ))
        gateway.send_distance = lambda *values: None
        gateway.receive_available = lambda: next(messages)
        runner.wait_for_distance({
            "motion_id": 1, "distance_mm": 100,
            "maximum_speed_mm_s": 100, "timeout_ms": 1000})


class DiagnosticProfileTests(unittest.TestCase):
    def test_wifi_io_timeout_does_not_weaken_motion_deadman(self):
        self.assertGreaterEqual(CLIENT_SOCKET_IO_TIMEOUT_S, 1.0)
        self.assertEqual(CLIENT_TIMEOUT_S, 0.15)
        self.assertEqual(CLIENT_SESSION_TIMEOUT_S, 1.0)

    def test_remote_ui_drops_high_rate_raw_stm32_messages(self):
        self.assertFalse(should_forward_gateway_message_to_ui({
            "type": "stm32_message"}))
        self.assertFalse(should_forward_gateway_message_to_ui({
            "type": "stm32_status"}))
        self.assertFalse(should_forward_gateway_message_to_ui({
            "type": "stm32_diagnostics"}))
        self.assertTrue(should_forward_gateway_message_to_ui({
            "type": "fault"}))
        self.assertTrue(should_forward_gateway_message_to_ui({
            "type": "error"}))

    def test_idle_remote_mode_drains_gateway_telemetry(self):
        gateway = FakeGateway("remote")
        gateway.receive_available = lambda: [
            {"type": "telemetry", "line": "SPD4,state=2"}]
        self.assertEqual(drain_idle_gateway(gateway), 1)

    def test_chassis_profile_rejects_actuator(self):
        session = RemoteUiSession(FakeGateway("chassis-test"), "12345678",
                                  "chassis")
        with self.assertRaises(ValueError):
            session.apply_ui_message({
                "type": "actuator", "seq": 1, "actuator_id": 1,
                "control_mode": 1, "target_ddeg": 900,
                "maximum_rate_ddeg_s": 100}, 1.0)

    def test_remote_profile_forwards_parked_actuator(self):
        gateway = FakeGateway("remote")
        session = RemoteUiSession(gateway, "12345678", "all")
        self.assertEqual(session.apply_ui_message({
            "type": "actuator", "seq": 1, "actuator_id": 2,
            "control_mode": 1, "target_ddeg": 1350,
            "maximum_rate_ddeg_s": 100}, 1.0), "actuator")
        self.assertEqual(gateway.actuator_calls, [(2, 1, 1350, 100)])

    def test_servo_profile_rejects_nonzero_motion(self):
        session = RemoteUiSession(FakeGateway("servo-test"), "12345678",
                                  "servo")
        with self.assertRaises(ValueError):
            session.apply_ui_message({
                "type": "command", "seq": 1, "linear_mm_s": 1,
                "angular_ddeg_s": 0, "deadman": True}, 1.0)

    def test_servo_profile_bad_wasd_is_rejected_without_session_failure(self):
        gateway = FakeGateway("servo-test")
        session = RemoteUiSession(gateway, "12345678", "servo")
        action, rejection = session.apply_ui_message_safely({
            "type": "command", "seq": 1, "linear_mm_s": 300,
            "angular_ddeg_s": 0, "deadman": True}, 1.0)
        self.assertIsNone(action)
        self.assertIn("rejects chassis motion", rejection)
        self.assertEqual(gateway.cancel_calls, 1)
        self.assertEqual(session.linear, 0)
        self.assertFalse(session.deadman)

    def test_remote_release_immediately_cancels_gateway_motion(self):
        gateway = FakeGateway("remote")
        session = RemoteUiSession(gateway, "12345678", "all")
        session.linear = 300
        session.deadman = True
        self.assertEqual(session.apply_ui_message({
            "type": "release", "seq": 1}, 1.0), "release")
        self.assertEqual(gateway.cancel_calls, 1)
        self.assertEqual(session.linear, 0)
        self.assertFalse(session.deadman)


if __name__ == "__main__":
    unittest.main()
