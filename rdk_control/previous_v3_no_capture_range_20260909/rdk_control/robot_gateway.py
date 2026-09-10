#!/usr/bin/env python3
"""Single USB CDC owner and safe control-lease gateway for all RDK modes."""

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
    pivot_frame,
    start_ack_frame,
    team_confirm_frame,
    velocity_frame,
)

# STM32 的400 ms心跳安全窗口不变；提高发送频率，降低单次UART干扰造成
# 连续丢失心跳的概率。运动帧仍按20 ms发送。
HEARTBEAT_PERIOD_S = 0.05
MOTION_PERIOD_S = 0.02
CONTROLLER_TIMEOUT_S = 0.15
MAX_JSON_LINE_BYTES = 4096
FORWARD_LIMIT_MM_S = 3000
REVERSE_LIMIT_MM_S = 800
ANGULAR_LIMIT_DDEG_S = 600
ACTUATOR_MAX_DDEG = 2700
ACTUATOR_MAX_RATE_DDEG_S = 600
ACTUATOR_COMMISSION_MIN_DDEG = 1050
ACTUATOR_COMMISSION_MAX_DDEG = 1620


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
        self.pivot: tuple[int, int] | None = None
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
        self.pivot = None
        self.ever_had_controller = True

    def detach(self) -> None:
        self.active_mode = None
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.motion_kind = "none"
        self.distance = None
        self.pivot = None
        self.pending_actuators.clear()
        self.pending_actuators.append((1, 0, 0, 0))
        self.pending_actuators.append((2, 0, 0, 0))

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
            self.pivot = None
            self.last_command_at = now
            return "command"

        if message_type == "pivot":
            direction = self._read_int(message, "direction")
            wheel_speed = self._read_int(message, "wheel_speed_mm_s")
            deadman = message.get("deadman")
            if type(deadman) is not bool:
                raise ValueError("deadman must be boolean")
            if direction not in (-1, 1):
                raise ValueError("pivot direction must be -1 or +1")
            if not 800 <= wheel_speed <= 900:
                raise ValueError("pivot wheel speed outside tested 800..900 mm/s")
            if not deadman:
                raise ValueError("pivot motion requires deadman")
            if self.motion_kind == "distance":
                raise ValueError("cancel distance action before pivot control")
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.pivot = (direction, wheel_speed)
            self.motion_kind = "pivot"
            self.distance = None
            self.last_command_at = now
            return "pivot"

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
            if self.motion_kind in ("velocity", "pivot"):
                raise ValueError("cancel active motion before distance action")
            if self.distance is not None and self.distance != candidate:
                raise ValueError("active distance action is immutable")
            self.distance = candidate
            self.pivot = None
            self.motion_kind = "distance"
            self.last_command_at = now
            return "distance"

        if message_type == "actuator":
            actuator_id = self._read_int(message, "actuator_id")
            control_mode = self._read_int(message, "control_mode")
            target = self._read_int(message, "target_ddeg")
            maximum_rate = self._read_int(message, "maximum_rate_ddeg_s")
            if actuator_id not in (1, 2):
                raise ValueError("actuator_id must be 1 or 2")
            if control_mode == 0:
                if target != 0 or maximum_rate != 0:
                    raise ValueError("disabled actuator requires zero target/rate")
            elif control_mode == 1:
                chassis_moving = (
                    self.motion_kind != "none" or
                    self.linear_mm_s != 0 or self.angular_ddeg_s != 0)
                if chassis_moving and self.active_mode != "gamepad":
                    raise ValueError("park chassis before actuator motion")
                if not ACTUATOR_COMMISSION_MIN_DDEG <= target <= ACTUATOR_COMMISSION_MAX_DDEG:
                    raise ValueError("actuator target outside 105..162 degree commissioning range")
                if not 10 <= maximum_rate <= ACTUATOR_MAX_RATE_DDEG_S:
                    raise ValueError("actuator rate outside 1..60 degree/s")
            else:
                raise ValueError("unsupported actuator control mode")
            self.pending_actuators.append((
                actuator_id, control_mode, target, maximum_rate))
            return "actuator"

        if message_type in ("cancel", "release"):
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.motion_kind = "none"
            self.distance = None
            self.pivot = None
            self.last_command_at = now
            return message_type

        if message_type == "estop":
            reason = self._read_int(message, "reason") if "reason" in message else 1
            detail = self._read_int(message, "detail") if "detail" in message else 0
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.motion_kind = "none"
            self.distance = None
            self.pivot = None
            self.pending_estop = (reason, detail)
            self.estopped = True
            self.pending_actuators.clear()
            self.pending_actuators.append((1, 0, 0, 0))
            self.pending_actuators.append((2, 0, 0, 0))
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
        self.pivot = None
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
        # 记录网关实际写入UART的数量，用于区分“网关未发”与“STM32未收”。
        self.serial_tx_bytes = 0
        self.heartbeat_tx_frames = 0
        self.motion_tx_frames = 0
        self.last_heartbeat_write_at: float | None = None
        self.max_heartbeat_gap_ms = 0.0
        self.max_serial_write_ms = 0.0
        self.last_loop_at = self.started_at
        self.max_loop_gap_ms = 0.0
        self.motion_command_changes = 0
        self.last_logged_motion_command: (
            tuple[int, int, str, tuple[int, int] | None] | None) = None
        self.last_logged_heartbeat_state: tuple[bool, bool, str | None, bool] | None = None

    def log(self, text: str) -> None:
        now = time.time()
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now))
        timestamp += f".{int((now % 1.0) * 1000):03d}"
        with self.log_path.open("a", encoding="utf-8") as handle:
            handle.write(f"{timestamp} {text}\n")

    def write_frame(self, frame: bytes, *, drain: bool = False) -> None:
        write_started_at = time.monotonic()
        written = self.uart.write(frame)
        if written is not None and written != len(frame):
            raise OSError(
                f"short serial write: expected={len(frame)} actual={written}")
        if drain and hasattr(self.uart, "flush"):
            # CDC ACM 的 write() 可能只把数据交给内核TTY队列。安全心跳需要
            # tcdrain() 语义，确保本次调用返回前USB主机已完成实际下发。
            self.uart.flush()
        write_duration_ms = (time.monotonic() - write_started_at) * 1000.0
        self.max_serial_write_ms = max(
            self.max_serial_write_ms, write_duration_ms)
        self.serial_tx_bytes += len(frame)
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
            # 有人值守调试模式绕过比赛PB3/PB4/PB5启动门；具体客户端仍
            # 负责舵机/底盘隔离、显式运动许可和测试阶段安全检查。
            remote_control = ready and self.state.active_mode in (
                "remote", "gamepad", "servo-test", "chassis-test",
                "imu-bump-test", "straight-forward-3s")
            heartbeat_state = (
                ready, remote_control, self.state.active_mode,
                self.state.estopped)
            if heartbeat_state != self.last_logged_heartbeat_state:
                self.log(
                    "heartbeat_state "
                    f"ready={int(ready)} remote={int(remote_control)} "
                    f"mode={self.state.active_mode or 'none'} "
                    f"estopped={int(self.state.estopped)}")
                self.last_logged_heartbeat_state = heartbeat_state
            self.write_frame(heartbeat_frame(
                self.sequence, self.boot_id, uptime_ms, ready, remote_control),
                drain=True)
            heartbeat_written_at = time.monotonic()
            if self.last_heartbeat_write_at is not None:
                heartbeat_gap_ms = (
                    heartbeat_written_at - self.last_heartbeat_write_at) * 1000.0
                self.max_heartbeat_gap_ms = max(
                    self.max_heartbeat_gap_ms, heartbeat_gap_ms)
            self.last_heartbeat_write_at = heartbeat_written_at
            self.heartbeat_tx_frames += 1
            self.next_heartbeat = now + HEARTBEAT_PERIOD_S

        if now >= self.next_uart_diagnostic:
            self.log(
                "uart_diag "
                f"rx_bytes={self.serial_rx_bytes} "
                f"tx_bytes={self.serial_tx_bytes} "
                f"valid_frames={self.serial_valid_frames} "
                f"heartbeat_tx={self.heartbeat_tx_frames} "
                f"motion_tx={self.motion_tx_frames} "
                f"invalid_frames={self.frame_parser.invalid_frames} "
                f"buffered={len(self.frame_parser.buffer)} "
                f"max_loop_gap_ms={self.max_loop_gap_ms:.1f} "
                f"max_write_ms={self.max_serial_write_ms:.1f} "
                f"max_heartbeat_gap_ms={self.max_heartbeat_gap_ms:.1f}")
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
            motion_command = (
                self.state.linear_mm_s,
                self.state.angular_ddeg_s,
                self.state.motion_kind,
                self.state.pivot)
            if motion_command != self.last_logged_motion_command:
                self.log(
                    "motion_command "
                    f"linear={motion_command[0]} "
                    f"angular={motion_command[1]} "
                    f"kind={motion_command[2]} "
                    f"pivot={motion_command[3]}")
                self.last_logged_motion_command = motion_command
                self.motion_command_changes += 1
            if self.state.motion_kind == "distance" and self.state.distance:
                motion_id, distance_mm, maximum_speed = self.state.distance
                self.write_frame(distance_frame(
                    self.sequence, motion_id, distance_mm, maximum_speed))
            elif self.state.motion_kind == "pivot" and self.state.pivot:
                direction, wheel_speed = self.state.pivot
                self.write_frame(pivot_frame(
                    self.sequence, direction, wheel_speed))
            else:
                self.write_frame(velocity_frame(
                    self.sequence, self.state.linear_mm_s,
                    self.state.angular_ddeg_s))
            self.motion_tx_frames += 1
            self.next_motion = now + MOTION_PERIOD_S

    def run(self) -> None:
        self.setup()
        try:
            while True:
                loop_now = time.monotonic()
                loop_gap_ms = (loop_now - self.last_loop_at) * 1000.0
                self.max_loop_gap_ms = max(self.max_loop_gap_ms, loop_gap_ms)
                self.last_loop_at = loop_now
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
    parser = argparse.ArgumentParser(description="Rescue Robot RDK control-link gateway")
    parser.add_argument("--serial-port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--socket", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--lock", type=Path,
                        default=Path("/run/rescue-robot/control-link.lock"))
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
            raise SystemExit("control-link gateway lock is already held") from error
        with serial.Serial(args.serial_port, args.baud, timeout=0.02,
                           write_timeout=0.2) as uart:
            RobotGateway(uart, args.socket, args.log).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
