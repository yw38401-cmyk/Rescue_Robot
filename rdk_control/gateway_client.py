"""Small semantic client used by every RDK control mode."""

from __future__ import annotations

import json
from pathlib import Path
import socket
from typing import Any


class GatewayClient:
    def __init__(self, mode: str, socket_path: Path) -> None:
        self.mode = mode
        self.socket_path = socket_path
        self.socket: socket.socket | None = None
        self.sequence = 0
        self.receive_buffer = bytearray()

    def connect(self) -> None:
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        connection.settimeout(2.0)
        connection.connect(str(self.socket_path))
        self.socket = connection
        self._send({"type": "hello", "protocol": 1, "mode": self.mode})
        # UART遥测可能恰好与本地Socket accept发生在同一轮事件循环。
        # 握手只接受hello_ack或error，不能把握手前的只读遥测误判为拒绝。
        for _ in range(32):
            reply = self.receive_one()
            reply_type = reply.get("type")
            if reply_type == "hello_ack":
                break
            if reply_type == "error":
                self.close()
                raise RuntimeError(
                    reply.get("message", "gateway rejected mode lease"))
        else:
            self.close()
            raise RuntimeError("gateway handshake did not complete")
        connection.settimeout(0.0)

    def next_sequence(self) -> int:
        self.sequence += 1
        return self.sequence

    def _send(self, message: dict[str, Any]) -> None:
        if self.socket is None:
            raise RuntimeError("gateway is not connected")
        encoded = (json.dumps(message, ensure_ascii=False,
                              separators=(",", ":")) + "\n").encode("utf-8")
        self.socket.sendall(encoded)

    def send_command(self, linear_mm_s: int, angular_ddeg_s: int,
                     deadman: bool) -> None:
        self._send({
            "type": "command", "seq": self.next_sequence(),
            "linear_mm_s": linear_mm_s,
            "angular_ddeg_s": angular_ddeg_s,
            "deadman": deadman,
        })

    def send_distance(self, motion_id: int, distance_mm: int,
                      maximum_speed_mm_s: int) -> None:
        self._send({
            "type": "distance", "seq": self.next_sequence(),
            "motion_id": motion_id, "distance_mm": distance_mm,
            "maximum_speed_mm_s": maximum_speed_mm_s,
        })

    def send_pivot(self, direction: int, wheel_speed_mm_s: int,
                   deadman: bool) -> None:
        self._send({
            "type": "pivot", "seq": self.next_sequence(),
            "direction": direction,
            "wheel_speed_mm_s": wheel_speed_mm_s,
            "deadman": deadman,
        })

    def send_actuator(self, actuator_id: int, control_mode: int,
                      target_ddeg: int, maximum_rate_ddeg_s: int) -> None:
        self._send({
            "type": "actuator", "seq": self.next_sequence(),
            "actuator_id": actuator_id, "control_mode": control_mode,
            "target_ddeg": target_ddeg,
            "maximum_rate_ddeg_s": maximum_rate_ddeg_s,
        })

    def cancel(self) -> None:
        self._send({"type": "cancel", "seq": self.next_sequence()})

    def estop(self, reason: int = 1, detail: int = 0) -> None:
        self._send({
            "type": "estop", "seq": self.next_sequence(),
            "reason": reason, "detail": detail})

    def receive_one(self) -> dict[str, Any]:
        if self.socket is None:
            raise RuntimeError("gateway is not connected")
        while b"\n" not in self.receive_buffer:
            chunk = self.socket.recv(4096)
            if not chunk:
                raise ConnectionError("gateway closed the control lease")
            self.receive_buffer.extend(chunk)
        raw, _, remainder = self.receive_buffer.partition(b"\n")
        self.receive_buffer = bytearray(remainder)
        message = json.loads(raw.decode("utf-8"))
        if not isinstance(message, dict):
            raise ValueError("gateway response must be a JSON object")
        return message

    def receive_available(self) -> list[dict[str, Any]]:
        if self.socket is None:
            return []
        messages: list[dict[str, Any]] = []
        while True:
            try:
                chunk = self.socket.recv(4096)
            except BlockingIOError:
                break
            if not chunk:
                raise ConnectionError("gateway closed the control lease")
            self.receive_buffer.extend(chunk)
        while b"\n" in self.receive_buffer:
            raw, _, remainder = self.receive_buffer.partition(b"\n")
            self.receive_buffer = bytearray(remainder)
            message = json.loads(raw.decode("utf-8"))
            if isinstance(message, dict):
                messages.append(message)
        return messages

    def close(self) -> None:
        if self.socket is not None:
            try:
                self.socket.close()
            finally:
                self.socket = None
