#!/usr/bin/env python3
"""Single UART4 owner and safe control-lease gateway for all RDK modes."""

from __future__ import annotations

import argparse
from collections import deque
import json
import os
from pathlib import Path
import random
import selectors
import socket
import time
from typing import Any

from protocol import (
    FrameStreamParser,
    actuator_frame,
    distance_frame,
    estop_frame,
    heartbeat_frame,
    start_ack_frame,
    team_confirm_frame,
    velocity_frame,
)

HEARTBEAT_PERIOD_S = 0.10
MOTION_PERIOD_S = 0.02
CONTROLLER_TIMEOUT_S = 0.15
MAX_JSON_LINE_BYTES = 4096
FORWARD_LIMIT_MM_S = 3000
REVERSE_LIMIT_MM_S = 300
ANGULAR_LIMIT_DDEG_S = 600
ACTUATOR_MAX_DDEG = 2700
ACTUATOR_MAX_RATE_DDEG_S = 600


def encode_json(message: dict[str, Any]) -> bytes:
    return (json.dumps(message, ensure_ascii=False,
                       separators=(",", ":")) + "\n").encode("utf-8")


class GatewayState:
    """Validated mode lease and command state; contains no device I/O."""

    def __init__(self) -> None:
        self.active_mode: str | None = None
        self.last_sequence = -1
        self.last_command_at = 0.0
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.motion_kind = "none"
        self.distance: tuple[int, int, int] | None = None
        self.pending_actuators: deque[tuple[int, int, int, int]] = deque()
        self.pending_estop: tuple[int, int] | None = None
        self.estopped = False
        self.ever_had_controller = False

    def attach(self, mode: str, now: float) -> None:
        if self.active_mode is not None:
            raise ValueError(f"controller busy: {self.active_mode}")
        if not mode or len(mode) > 32 or not mode.replace("-", "").isalnum():
            raise ValueError("invalid mode name")
        self.active_mode = mode
        self.last_sequence = -1
        self.last_command_at = now
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.motion_kind = "none"
        self.distance = None
        self.ever_had_controller = True

    def detach(self) -> None:
        self.active_mode = None
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.motion_kind = "none"
        self.distance = None

    def _check_sequence(self, message: dict[str, Any]) -> None:
        sequence = message.get("seq")
        if type(sequence) is not int or sequence <= self.last_sequence:
            raise ValueError("sequence must increase")
        self.last_sequence = sequence

    @staticmethod
    def _read_int(message: dict[str, Any], key: str) -> int:
        value = message.get(key)
        if type(value) is not int:
            raise ValueError(f"{key} must be an integer")
        return value

    def apply(self, message: dict[str, Any], now: float) -> str:
        if self.active_mode is None:
            raise ValueError("no active controller lease")
        self._check_sequence(message)
        message_type = message.get("type")

        if message_type == "command":
            linear = self._read_int(message, "linear_mm_s")
            angular = self._read_int(message, "angular_ddeg_s")
            deadman = message.get("deadman")
            if type(deadman) is not bool:
                raise ValueError("deadman must be boolean")
            if not deadman and (linear != 0 or angular != 0):
                raise ValueError("nonzero motion requires deadman")
            if not -REVERSE_LIMIT_MM_S <= linear <= FORWARD_LIMIT_MM_S:
                raise ValueError("linear speed outside gateway envelope")
            if not -ANGULAR_LIMIT_DDEG_S <= angular <= ANGULAR_LIMIT_DDEG_S:
                raise ValueError("angular speed outside gateway envelope")
            if linear == 0 and angular != 0:
                raise ValueError("in-place rotation is not enabled")
            if self.motion_kind == "distance" and (linear != 0 or angular != 0):
                raise ValueError("cancel distance action before velocity control")
            self.linear_mm_s = linear
            self.angular_ddeg_s = angular
            self.motion_kind = "velocity" if deadman and (
                linear != 0 or angular != 0) else "none"
            self.distance = None
            self.last_command_at = now
            return "command"

        if message_type == "distance":
            motion_id = self._read_int(message, "motion_id")
            distance_mm = self._read_int(message, "distance_mm")
            maximum_speed = self._read_int(message, "maximum_speed_mm_s")
            if not 1 <= motion_id <= 0xFFFF:
                raise ValueError("motion_id outside 1..65535")
            if not 1 <= distance_mm <= 4000:
                raise ValueError("distance outside 1..4000 mm")
            if not 80 <= maximum_speed <= 300:
                raise ValueError("distance speed outside 80..300 mm/s")
            candidate = (motion_id, distance_mm, maximum_speed)
            if self.motion_kind == "velocity":
                raise ValueError("cancel velocity control before distance action")
            if self.distance is not None and self.distance != candidate:
                raise ValueError("active distance action is immutable")
            self.distance = candidate
            self.motion_kind = "distance"
            self.last_command_at = now
            return "distance"

        if message_type == "actuator":
            raise ValueError("formal V1 actuator execution is not implemented")

        if message_type in ("cancel", "release"):
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.motion_kind = "none"
            self.distance = None
            self.last_command_at = now
            return message_type

        if message_type == "estop":
            reason = self._read_int(message, "reason") if "reason" in message else 1
            detail = self._read_int(message, "detail") if "detail" in message else 0
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.motion_kind = "none"
            self.distance = None
            self.pending_estop = (reason, detail)
            self.estopped = True
            self.last_command_at = now
            return "estop"

        if message_type == "ping":
            self.last_command_at = now
            return "ping"
        raise ValueError("unsupported gateway message")

    def expire_stale_controller(self, now: float) -> bool:
        if self.active_mode is None or self.motion_kind == "none":
            return False
        if now - self.last_command_at <= CONTROLLER_TIMEOUT_S:
            return False
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.motion_kind = "none"
        self.distance = None
        return True


class RobotGateway:
    def __init__(self, uart: Any, socket_path: Path, log_path: Path) -> None:
        self.uart = uart
        self.socket_path = socket_path
        self.log_path = log_path
        self.state = GatewayState()
        self.selector = selectors.DefaultSelector()
        self.server: socket.socket | None = None
        self.client: socket.socket | None = None
        self.client_buffer = bytearray()
        self.frame_parser = FrameStreamParser()
        self.sequence = 0
        self.boot_id = random.SystemRandom().randint(1, 0xFFFF)
        self.started_at = time.monotonic()
        self.next_heartbeat = self.started_at
        self.next_motion = self.started_at
        self.next_uart_diagnostic = self.started_at + 2.0
        self.latest_battery_raw = 0
        self.serial_rx_bytes = 0
        self.serial_valid_frames = 0

    def log(self, text: str) -> None:
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
        with self.log_path.open("a", encoding="utf-8") as handle:
            handle.write(f"{timestamp} {text}\n")

    def write_frame(self, frame: bytes) -> None:
        self.uart.write(frame)
        self.sequence = (self.sequence + 1) & 0xFF

    def send_client(self, message: dict[str, Any]) -> bool:
        if self.client is None:
            return False
        try:
            self.client.sendall(encode_json(message))
            return True
        except OSError:
            self.close_client("send_failed")
            return False

    def close_client(self, reason: str) -> None:
        if self.client is not None:
            try:
                self.selector.unregister(self.client)
            except Exception:
                pass
            self.client.close()
            self.client = None
        if self.state.active_mode is not None:
            self.log(f"mode_detached mode={self.state.active_mode} reason={reason}")
            self.state.detach()
        self.client_buffer.clear()

    def setup(self) -> None:
        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        if self.socket_path.exists():
            self.socket_path.unlink()
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(str(self.socket_path))
        os.chmod(self.socket_path, 0o660)
        self.server.listen(2)
        self.server.setblocking(False)
        self.selector.register(self.server, selectors.EVENT_READ, "server")
        self.log(f"gateway_started boot_id={self.boot_id} socket={self.socket_path}")

    def accept_client(self) -> None:
        assert self.server is not None
        connection, _ = self.server.accept()
        connection.settimeout(0.02)
        if self.client is not None:
            connection.sendall(encode_json({
                "type": "error", "message": "another mode owns the lease"}))
            connection.close()
            return
        self.client = connection
        self.client.setblocking(False)
        self.client_buffer.clear()
        self.selector.register(self.client, selectors.EVENT_READ, "client")

    def handle_client_data(self) -> None:
        assert self.client is not None
        try:
            chunk = self.client.recv(4096)
        except BlockingIOError:
            return
        except OSError:
            self.close_client("recv_failed")
            return
        if not chunk:
            self.close_client("peer_closed")
            return
        self.client_buffer.extend(chunk)
        if len(self.client_buffer) > MAX_JSON_LINE_BYTES:
            self.close_client("line_too_long")
            return
        while b"\n" in self.client_buffer and self.client is not None:
            raw, _, remainder = self.client_buffer.partition(b"\n")
            self.client_buffer = bytearray(remainder)
            try:
                message = json.loads(raw.decode("utf-8"))
                if not isinstance(message, dict):
                    raise ValueError("message must be a JSON object")
                if self.state.active_mode is None:
                    if message.get("type") != "hello" or message.get("protocol") != 1:
                        raise ValueError("first message must be protocol-1 hello")
                    mode = message.get("mode")
                    if not isinstance(mode, str):
                        raise ValueError("mode must be a string")
                    self.state.attach(mode, time.monotonic())
                    self.send_client({
                        "type": "hello_ack", "mode": mode,
                        "lease": "exclusive", "gateway": "ready"})
                    self.log(f"mode_attached mode={mode}")
                    continue
                action = self.state.apply(message, time.monotonic())
                if action != "command" and action != "distance":
                    self.send_client({
                        "type": "ack", "seq": message["seq"],
                        "action": action})
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
                self.send_client({"type": "error", "message": str(error)})
                self.log(f"mode_message_rejected detail={error}")
                if self.state.active_mode is None:
                    self.close_client("invalid_hello")

    def handle_stm32_message(self, message: dict[str, int | str]) -> None:
        message_type = message.get("type")
        ready = self.state.active_mode is not None and not self.state.estopped
        if message_type == "team_selected":
            alliance = int(message["alliance"])
            epoch = int(message["selection_epoch"])
            accepted = ready and alliance in (1, 2) and epoch != 0
            self.write_frame(team_confirm_frame(
                self.sequence, self.boot_id, alliance, epoch, accepted))
            self.log(f"team_confirm alliance={alliance} epoch={epoch} accepted={int(accepted)}")
            return
        if message_type == "start_request":
            alliance = int(message["alliance"])
            epoch = int(message["start_epoch"])
            accepted = ready and alliance in (1, 2) and epoch != 0
            self.write_frame(start_ack_frame(
                self.sequence, self.boot_id, epoch, alliance, accepted))
            self.log(f"start_ack alliance={alliance} epoch={epoch} accepted={int(accepted)}")
            return
        if message_type == "status":
            flags = int(message["status_flags"])
            line = (
                f"SPD4,tick={int((time.monotonic() - self.started_at) * 1000)},"
                f"state={message['stm_state']},mode=v1,link={flags & 1},"
                f"imu={(flags >> 4) & 1},bat={message['battery_mv']},"
                f"braw={self.latest_battery_raw},"
                f"lfault={message['fault_code']}")
            if self.state.active_mode is not None:
                self.send_client({"type": "telemetry", "line": line})
                self.send_client({**message, "type": "stm32_status"})
            return
        if message_type == "diagnostics":
            self.latest_battery_raw = int(message["battery_adc_raw"])
            if self.state.active_mode is not None:
                self.send_client({**message, "type": "stm32_diagnostics"})
            return
        if message_type == "fault_event":
            self.log(f"stm32_fault code={message['fault_code']} detail={message['detail']}")
            self.send_client({**message, "type": "fault", "message":
                              f"STM32 fault 0x{int(message['fault_code']):04X}"})
            return
        if self.state.active_mode is not None:
            self.send_client({**message, "type": "stm32_message"})

    def forward_serial_telemetry(self) -> None:
        chunk = self.uart.read(4096)
        if not chunk:
            return
        self.serial_rx_bytes += len(chunk)
        messages = self.frame_parser.feed(bytes(chunk))
        self.serial_valid_frames += len(messages)
        for message in messages:
            self.handle_stm32_message(message)

    def periodic_uart(self, now: float) -> None:
        if self.state.expire_stale_controller(now):
            self.log("controller_timeout commanded_zero")
            self.send_client({
                "type": "fault", "message": "mode command timeout; zero commanded"})

        if now >= self.next_heartbeat:
            uptime_ms = int((now - self.started_at) * 1000)
            ready = self.state.active_mode is not None and not self.state.estopped
            remote_control = ready and self.state.active_mode == "remote"
            self.write_frame(heartbeat_frame(
                self.sequence, self.boot_id, uptime_ms, ready, remote_control))
            self.next_heartbeat = now + HEARTBEAT_PERIOD_S

        if now >= self.next_uart_diagnostic:
            self.log(
                "uart_diag "
                f"rx_bytes={self.serial_rx_bytes} "
                f"valid_frames={self.serial_valid_frames} "
                f"invalid_frames={self.frame_parser.invalid_frames} "
                f"buffered={len(self.frame_parser.buffer)}")
            self.next_uart_diagnostic = now + 2.0

        if self.state.pending_estop is not None:
            reason, detail = self.state.pending_estop
            self.state.pending_estop = None
            self.write_frame(estop_frame(self.sequence, reason, detail))

        while self.state.pending_actuators:
            actuator_id, mode, target, rate = self.state.pending_actuators.popleft()
            self.write_frame(actuator_frame(
                self.sequence, actuator_id, mode, target, rate))

        if now >= self.next_motion and not self.state.estopped:
            if self.state.motion_kind == "distance" and self.state.distance:
                motion_id, distance_mm, maximum_speed = self.state.distance
                self.write_frame(distance_frame(
                    self.sequence, motion_id, distance_mm, maximum_speed))
            else:
                self.write_frame(velocity_frame(
                    self.sequence, self.state.linear_mm_s,
                    self.state.angular_ddeg_s))
            self.next_motion = now + MOTION_PERIOD_S

    def run(self) -> None:
        self.setup()
        try:
            while True:
                for key, _ in self.selector.select(timeout=0.005):
                    if key.data == "server":
                        self.accept_client()
                    else:
                        self.handle_client_data()
                self.forward_serial_telemetry()
                self.periodic_uart(time.monotonic())
        finally:
            self.close_client("gateway_shutdown")
            if self.server is not None:
                self.server.close()
            if self.socket_path.exists():
                self.socket_path.unlink()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rescue Robot RDK UART gateway")
    parser.add_argument("--serial-port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--socket", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--lock", type=Path,
                        default=Path("/run/rescue-robot/uart4.lock"))
    parser.add_argument("--log", type=Path,
                        default=Path("/home/sunrise/robot_gateway.log"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        import fcntl
    except ImportError as error:
        raise SystemExit("robot_gateway.py must run on Linux/RDK") from error
    try:
        import serial
    except ImportError as error:
        raise SystemExit("RDK requires python3-serial") from error
    args.lock.parent.mkdir(parents=True, exist_ok=True)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.lock.open("w", encoding="ascii") as lock_handle:
        try:
            fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise SystemExit("UART4 gateway lock is already held") from error
        with serial.Serial(args.serial_port, args.baud, timeout=0.02,
                           write_timeout=0.2) as uart:
            RobotGateway(uart, args.socket, args.log).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
