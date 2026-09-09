#!/usr/bin/env python3
"""Windows UI remote-control mode; never opens the control link directly."""

from __future__ import annotations

import argparse
import hmac
import json
import os
from pathlib import Path
import select
import socket
import time
from typing import Any

from gateway_client import GatewayClient

SEND_PERIOD_S = 0.02
CLIENT_TIMEOUT_S = 0.15
CLIENT_SESSION_TIMEOUT_S = 1.0
CLIENT_SOCKET_IO_TIMEOUT_S = 1.0
TELEMETRY_PERIOD_S = 0.20
MAX_LINE_BYTES = 4096


def send_json(connection: socket.socket, message: dict[str, Any]) -> None:
    encoded = (json.dumps(message, ensure_ascii=False,
                          separators=(",", ":")) + "\n").encode("utf-8")
    connection.sendall(encoded)


def compact_spd4(line: str) -> str:
    wanted = ("tick", "state", "mode", "phase", "link", "hbage", "cmage",
              "vreq", "wreq", "p1", "p2", "p3", "p4", "lfault", "imu",
              "sbox", "scam", "sen")
    values: dict[str, str] = {}
    for item in line.split(",")[1:]:
        if "=" in item:
            key, value = item.split("=", 1)
            values[key] = value
    return "SPD4," + ",".join(
        f"{key}={values.get(key, '-')}" for key in wanted)


def should_forward_gateway_message_to_ui(message: dict[str, Any]) -> bool:
    """只把需要立即显示的低频网关事件转发给Windows UI。

    原始STM32状态、诊断和里程帧由自主/标定客户端使用；Windows遥控UI只消费
    限频后的SPD4。继续透传20 Hz里程等原始帧会在高延迟Wi-Fi上堆积发送队列，
    最终误判TCP超时并触发安全关舵机。
    """
    return message.get("type") in ("fault", "error")


def drain_idle_gateway(gateway: GatewayClient) -> int:
    """等待电脑UI时也必须排空网关遥测，防止Unix Socket缓存占满。"""
    messages = gateway.receive_available()
    for message in messages:
        if message.get("type") in ("fault", "error"):
            raise RuntimeError(str(message.get("message", "gateway fault")))
    return len(messages)


class RemoteUiSession:
    def __init__(self, gateway: GatewayClient, token: str,
                 profile: str = "all") -> None:
        self.gateway = gateway
        self.token = token
        self.profile = profile
        self.linear = 0
        self.angular = 0
        self.deadman = False
        self.last_pc_command = 0.0
        self.last_ui_sequence = -1

    def apply_ui_message(self, message: dict[str, Any], now: float) -> str:
        message_type = message.get("type")
        sequence = message.get("seq")
        if type(sequence) is not int or sequence <= self.last_ui_sequence:
            raise ValueError("UI sequence must increase")
        self.last_ui_sequence = sequence
        if message_type == "command":
            linear = message.get("linear_mm_s")
            angular = message.get("angular_ddeg_s")
            deadman = message.get("deadman")
            if type(linear) is not int or type(angular) is not int or type(deadman) is not bool:
                raise ValueError("invalid motion command types")
            if self.profile == "servo" and (linear != 0 or angular != 0):
                raise ValueError("servo-test mode rejects chassis motion")
            self.linear = linear
            self.angular = angular
            self.deadman = deadman
            self.last_pc_command = now
            return "command"
        if message_type == "release":
            self.linear = 0
            self.angular = 0
            self.deadman = False
            self.last_pc_command = now
            self.gateway.cancel()
            return "release"
        if message_type == "actuator":
            if self.profile == "chassis":
                raise ValueError("chassis-test mode rejects actuator commands")
            if self.linear != 0 or self.angular != 0 or self.deadman:
                raise ValueError("release chassis controls before actuator command")
            actuator_id = message.get("actuator_id")
            control_mode = message.get("control_mode")
            target = message.get("target_ddeg")
            maximum_rate = message.get("maximum_rate_ddeg_s")
            if any(type(value) is not int for value in
                   (actuator_id, control_mode, target, maximum_rate)):
                raise ValueError("invalid actuator command types")
            self.gateway.send_actuator(
                actuator_id, control_mode, target, maximum_rate)
            return "actuator"
        if message_type == "estop":
            self.linear = 0
            self.angular = 0
            self.deadman = False
            self.gateway.estop(1, 0)
            self.last_pc_command = now
            return "estop"
        raise ValueError("unsupported UI message")

    def apply_ui_message_safely(
            self, message: dict[str, Any], now: float
            ) -> tuple[str | None, str | None]:
        """拒绝单条非法命令并停车，但保持TCP会话继续存在。"""
        try:
            return self.apply_ui_message(message, now), None
        except ValueError as error:
            self.linear = 0
            self.angular = 0
            self.deadman = False
            self.gateway.cancel()
            return None, str(error)

    def serve(self, connection: socket.socket) -> None:
        # 接收前已经用select确认可读，因此这里的Socket超时主要约束sendall。
        # 现场Wi-Fi偶尔有数百毫秒抖动；50 ms会误断开已认证UI，并触发安全关舵机。
        # 运动死手仍由CLIENT_TIMEOUT_S和STM32双看门狗独立执行，不能由此放宽。
        connection.settimeout(CLIENT_SOCKET_IO_TIMEOUT_S)
        receive_buffer = bytearray()
        authenticated = False
        next_command = time.monotonic()
        next_telemetry = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                readable, _, exceptional = select.select(
                    [connection], [], [connection], 0)
                if exceptional:
                    break
                if readable:
                    chunk = connection.recv(4096)
                    if not chunk:
                        break
                    receive_buffer.extend(chunk)
                    while b"\n" in receive_buffer:
                        raw, _, remainder = receive_buffer.partition(b"\n")
                        receive_buffer = bytearray(remainder)
                        if len(raw) > MAX_LINE_BYTES:
                            raise ValueError("UI line too long")
                        message = json.loads(raw.decode("utf-8"))
                        if not isinstance(message, dict):
                            raise ValueError("UI message must be an object")
                        if not authenticated:
                            supplied = message.get("token")
                            if message.get("type") != "hello" or not isinstance(supplied, str):
                                raise ValueError("first UI message must authenticate")
                            if not hmac.compare_digest(supplied, self.token):
                                raise ValueError("authentication failed")
                            authenticated = True
                            self.last_pc_command = now
                            send_json(connection, {
                                "type": "hello_ack", "bridge": "gateway-mode",
                                "mode": self.gateway.mode,
                                "linear_limit_mm_s":
                                    0 if self.profile == "servo" else 3000,
                                "angular_limit_ddeg_s":
                                    0 if self.profile == "servo" else 600,
                                "reverse_enabled": True,
                                "reverse_limit_mm_s": 800,
                                "actuator_supported": self.profile != "chassis",
                                "actuator_rate_limit_ddeg_s": 600})
                            continue
                        action, rejection = self.apply_ui_message_safely(
                            message, now)
                        if rejection is not None:
                            # 单条越界/模式不允许命令只拒绝该消息。不能因为
                            # 用户误按一个键就关闭TCP，触发UI循环重连。
                            send_json(connection, {
                                "type": "command_rejected",
                                "message": rejection,
                                "seq": message.get("seq", -1)})
                            continue
                        if action != "command":
                            send_json(connection, {
                                "type": "ack", "seq": message["seq"],
                                "action": action})
                    if len(receive_buffer) > MAX_LINE_BYTES:
                        raise ValueError("UI line too long")

                if authenticated and now >= next_command:
                    command_age_s = now - self.last_pc_command
                    if command_age_s > CLIENT_SESSION_TIMEOUT_S:
                        raise ConnectionError("UI command session timed out")
                    if command_age_s > CLIENT_TIMEOUT_S:
                        self.linear = 0
                        self.angular = 0
                        self.deadman = False
                    self.gateway.send_command(
                        self.linear, self.angular, self.deadman)
                    next_command = now + SEND_PERIOD_S

                for message in self.gateway.receive_available():
                    if message.get("type") == "telemetry":
                        line = str(message.get("line", ""))
                        if authenticated and line.startswith("SPD4,") and now >= next_telemetry:
                            send_json(connection, {
                                "type": "telemetry", "line": compact_spd4(line)})
                            next_telemetry = now + TELEMETRY_PERIOD_S
                    elif (authenticated and
                          should_forward_gateway_message_to_ui(message)):
                        send_json(connection, message)
                time.sleep(0.005)
        finally:
            self.linear = 0
            self.angular = 0
            self.deadman = False
            self.gateway.cancel()
            self.gateway.send_actuator(1, 0, 0, 0)
            self.gateway.send_actuator(2, 0, 0, 0)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rescue Robot remote mode")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token", default=os.environ.get("RESCUE_REMOTE_TOKEN", ""))
    parser.add_argument("--mode-name", default="remote",
                        choices=("remote", "chassis-test", "servo-test"))
    parser.add_argument("--profile", default="all",
                        choices=("all", "chassis", "servo"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if len(args.token) < 8:
        raise SystemExit("RESCUE_REMOTE_TOKEN must contain at least 8 characters")
    gateway = GatewayClient(args.mode_name, args.gateway)
    gateway.connect()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((args.bind, args.port))
            server.listen(1)
            server.settimeout(0.10)
            print(f"remote mode listening on {args.bind}:{args.port}", flush=True)
            while True:
                try:
                    connection, address = server.accept()
                except socket.timeout:
                    # 没有Windows UI时仍持续读取并丢弃只读遥测。否则完整
                    # SPD4会填满模式与网关之间的Socket，随后UI虽然认证
                    # 成功，却会在首条运动命令遇到Broken pipe。
                    drain_idle_gateway(gateway)
                    continue
                print(f"UI connected from {address[0]}:{address[1]}", flush=True)
                with connection:
                    try:
                        RemoteUiSession(
                            gateway, args.token, args.profile).serve(connection)
                    except Exception as error:
                        try:
                            send_json(connection, {
                                "type": "error", "message": str(error)})
                        except OSError:
                            pass
                        print(f"UI session ended: {error}", flush=True)
    finally:
        try:
            gateway.cancel()
            gateway.send_actuator(1, 0, 0, 0)
            gateway.send_actuator(2, 0, 0, 0)
        except OSError:
            pass
        gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
