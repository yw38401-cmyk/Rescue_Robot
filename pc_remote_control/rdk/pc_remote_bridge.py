#!/usr/bin/env python3
"""Windows遥控UI到STM32 UART4 V1链路的安全TCP桥。

电脑只发送车体线速度/角速度目标；RDK负责固定周期发送V1心跳和
速度帧，STM32继续负责四轮闭环、PWM限幅、堵转与最终停车。
"""

from __future__ import annotations

import argparse
import hmac
import json
import os
from pathlib import Path
import random
import select
import socket
import struct
import time
from typing import Any


FRAME_LENGTH = 16
MESSAGE_HEARTBEAT = 0x01
MESSAGE_VELOCITY = 0x10
MESSAGE_ESTOP = 0x1F
HEARTBEAT_PERIOD_S = 0.10
MOTION_PERIOD_S = 0.05
CLIENT_COMMAND_TIMEOUT_S = 0.15
ZERO_CLIENT_RELEASE_TIMEOUT_S = 2.0
REVERSE_LIMIT_MM_S = 150
TELEMETRY_TO_UI_PERIOD_S = 1.00
TCP_SEND_TIMEOUT_S = 0.05
MAX_LINE_BYTES = 4096


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(sequence: int, message_id: int, payload: bytes) -> bytes:
    if len(payload) != 8:
        raise ValueError("V1负载必须正好为8字节")
    body = bytes((0xA5, 0x5A, 0x01, sequence & 0xFF,
                  message_id, len(payload))) + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def heartbeat_frame(sequence: int, boot_id: int, uptime_ms: int,
                    running: bool) -> bytes:
    rdk_state = 2 if running else 1
    payload = struct.pack("<IHBB", uptime_ms & 0xFFFFFFFF,
                          boot_id & 0xFFFF, rdk_state, 0)
    return build_frame(sequence, MESSAGE_HEARTBEAT, payload)


def velocity_frame(sequence: int, linear_mm_s: int,
                   angular_ddeg_s: int) -> bytes:
    payload = struct.pack("<hhBBBB", linear_mm_s, angular_ddeg_s,
                          0, 0, 0, 0)
    return build_frame(sequence, MESSAGE_VELOCITY, payload)


def estop_frame(sequence: int, reason: int = 1) -> bytes:
    return build_frame(sequence, MESSAGE_ESTOP,
                       struct.pack("<HHI", reason & 0xFFFF, 0, 0))


def validate_command(message: dict[str, Any], maximum_linear_mm_s: int,
                     maximum_angular_ddeg_s: int) -> tuple[int, int, bool]:
    if type(message.get("deadman")) is not bool:
        raise ValueError("deadman必须为布尔值")
    deadman = message["deadman"]
    linear = message.get("linear_mm_s")
    angular = message.get("angular_ddeg_s")
    if type(linear) is not int or type(angular) is not int:
        raise ValueError("速度必须为整数")
    if not deadman and (linear != 0 or angular != 0):
        raise ValueError("未按住使能键时速度必须为0")
    if linear < -REVERSE_LIMIT_MM_S or linear > maximum_linear_mm_s:
        raise ValueError("线速度越界（倒车最高150 mm/s）")
    if angular < -maximum_angular_ddeg_s or angular > maximum_angular_ddeg_s:
        raise ValueError("角速度越界")
    if linear == 0 and angular != 0:
        raise ValueError("当前验收固件不允许原地旋转")
    return linear, angular, deadman


class ClientCommandState:
    def __init__(self) -> None:
        self.last_sequence = -1
        self.last_command_at = 0.0
        self.linear_mm_s = 0
        self.angular_ddeg_s = 0
        self.deadman = False
        self.estopped = False

    def apply(self, message: dict[str, Any], now: float,
              maximum_linear_mm_s: int,
              maximum_angular_ddeg_s: int) -> str:
        message_type = message.get("type")
        sequence = message.get("seq")
        if type(sequence) is not int or sequence <= self.last_sequence:
            raise ValueError("消息序号必须严格递增")
        self.last_sequence = sequence
        if message_type == "command":
            linear, angular, deadman = validate_command(
                message, maximum_linear_mm_s, maximum_angular_ddeg_s)
            self.linear_mm_s = linear
            self.angular_ddeg_s = angular
            self.deadman = deadman
            self.last_command_at = now
            return "command"
        if message_type == "release":
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.deadman = False
            self.last_command_at = now
            return "release"
        if message_type == "estop":
            self.linear_mm_s = 0
            self.angular_ddeg_s = 0
            self.deadman = False
            self.estopped = True
            self.last_command_at = now
            return "estop"
        raise ValueError("未知消息类型")

    def is_fresh(self, now: float) -> bool:
        return (now - self.last_command_at) <= CLIENT_COMMAND_TIMEOUT_S

    def is_moving(self) -> bool:
        return self.deadman and (
            self.linear_mm_s != 0 or self.angular_ddeg_s != 0)


def send_json(connection: socket.socket, message: dict[str, Any]) -> bool:
    try:
        encoded = (json.dumps(message, ensure_ascii=False,
                              separators=(",", ":")) + "\n").encode("utf-8")
        connection.sendall(encoded)
        return True
    except (BrokenPipeError, ConnectionError, OSError) as error:
        # systemd日志保留底层errno，便于区分客户端主动关闭、发送超时和
        # RDK网络栈复位；不得只把所有OSError都记成模糊的“断线”。
        print(f"tcp_send_failed type={type(error).__name__} detail={error!r}",
              flush=True)
        return False


def append_log(path: Path, text: str) -> None:
    timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
    with path.open("a", encoding="utf-8") as log_file:
        log_file.write(f"{timestamp} {text}\n")


def compact_spd4_for_ui(line: str) -> str:
    """只向UI回传安全判断需要的字段，完整遥测仍保存在RDK日志。"""
    wanted = ("tick", "state", "mode", "phase", "link", "hbage", "cmage",
              "vreq", "wreq", "p1", "p2", "p3", "p4", "lfault", "imu")
    fields: dict[str, str] = {}
    for item in line.split(",")[1:]:
        if "=" in item:
            key, value = item.split("=", 1)
            fields[key] = value
    return "SPD4," + ",".join(
        f"{key}={fields.get(key, '-')}" for key in wanted)


def serve_client(connection: socket.socket, address: tuple[str, int], uart: Any,
                 token: str, args: argparse.Namespace, boot_id: int,
                 started_at: float, log_path: Path,
                 keep_ready_before_auth: bool = False) -> bool:
    # 接收仍由select保证不会无条件阻塞；发送端必须允许短时间等待。
    # 若把套接字设为完全非阻塞，UART积压的几条遥测连续sendall时可能
    # 短暂得到EWOULDBLOCK，并被误判成电脑断线，导致STM32的link反复归零。
    # UART运动看门狗为200 ms，任何一次TCP发送都不能占住桥接循环超过该
    # 时限。遥测已经限到5 Hz，50 ms足以吸收正常Wi-Fi抖动；半断开的
    # Windows连接会尽快退出到零速保活路径。
    connection.settimeout(TCP_SEND_TIMEOUT_S)
    receive_buffer = bytearray()
    serial_buffer = bytearray()
    authenticated = False
    state = ClientCommandState()
    next_heartbeat = time.monotonic()
    next_motion = time.monotonic()
    next_telemetry_to_ui = time.monotonic()
    sequence = 0
    hazardous_disconnect = False
    append_log(log_path, f"client_connected address={address[0]}:{address[1]}")

    while True:
        now = time.monotonic()
        readable, _, exceptional = select.select([connection], [], [connection], 0)
        if exceptional:
            append_log(log_path, "client_disconnect socket_exception")
            hazardous_disconnect = state.is_moving()
            break
        if readable:
            try:
                chunk = connection.recv(4096)
            except BlockingIOError:
                chunk = b""
            except OSError:
                append_log(log_path, "client_disconnect recv_oserror")
                hazardous_disconnect = state.is_moving()
                break
            if not chunk:
                append_log(log_path, "client_disconnect peer_closed")
                hazardous_disconnect = state.is_moving()
                break
            receive_buffer.extend(chunk)
            if len(receive_buffer) > MAX_LINE_BYTES:
                append_log(log_path, "client_error line_too_long")
                hazardous_disconnect = state.is_moving()
                break
            while b"\n" in receive_buffer:
                raw_line, _, remainder = receive_buffer.partition(b"\n")
                receive_buffer = bytearray(remainder)
                try:
                    message = json.loads(raw_line.decode("utf-8"))
                    if not isinstance(message, dict):
                        raise ValueError("消息必须为JSON对象")
                    if not authenticated:
                        if message.get("type") != "hello":
                            raise ValueError("首条消息必须认证")
                        supplied = message.get("token")
                        if not isinstance(supplied, str) or not hmac.compare_digest(
                                supplied, token):
                            raise ValueError("认证失败")
                        authenticated = True
                        state.last_command_at = now
                        send_json(connection, {
                            "type": "hello_ack", "bridge": "ready",
                            "linear_limit_mm_s": args.max_linear,
                            "angular_limit_ddeg_s": args.max_angular,
                            "reverse_enabled": True,
                            "reverse_limit_mm_s": REVERSE_LIMIT_MM_S,
                        })
                        append_log(log_path, f"client_authenticated address={address[0]}")
                        continue
                    action = state.apply(message, now, args.max_linear,
                                         args.max_angular)
                    if action == "estop":
                        uart.write(estop_frame(sequence, 1))
                        sequence = (sequence + 1) & 0xFF
                        append_log(log_path, "manual_estop")
                    # 20 Hz速度命令不逐帧回ACK，避免反向TCP队列影响实时UART。
                    # release/estop仍回执，便于人工动作确认。
                    if action != "command":
                        send_json(connection, {
                            "type": "ack", "seq": message["seq"],
                            "action": action})
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
                    send_json(connection, {"type": "error", "message": str(error)})
                    state.linear_mm_s = 0
                    state.angular_ddeg_s = 0
                    state.deadman = False
                    append_log(log_path, f"client_error detail={error}")

        serial_chunk = uart.read(4096)
        if serial_chunk:
            serial_buffer.extend(serial_chunk)
            while b"\n" in serial_buffer:
                raw_line, _, remainder = serial_buffer.partition(b"\n")
                serial_buffer = bytearray(remainder)
                telemetry = raw_line.decode("ascii", errors="replace").strip()
                if telemetry:
                    append_log(log_path, f"telemetry {telemetry}")
                    telemetry_due = time.monotonic() >= next_telemetry_to_ui
                    telemetry_is_status = telemetry.startswith("SPD4,")
                    if authenticated and telemetry_due and telemetry_is_status:
                        # 反向遥测仅用于显示，发送失败不得饿死UART心跳或把
                        # 正常接收WASD的控制链路误判为断线。
                        if not send_json(connection, {
                                "type": "telemetry",
                                "line": compact_spd4_for_ui(telemetry)}):
                            append_log(log_path, "telemetry_to_ui_dropped")
                    if authenticated and telemetry_due and telemetry_is_status:
                        next_telemetry_to_ui = (
                            time.monotonic() + TELEMETRY_TO_UI_PERIOD_S)

        if now >= next_heartbeat:
            uptime_ms = int((now - started_at) * 1000)
            uart.write(heartbeat_frame(sequence, boot_id, uptime_ms,
                                       (authenticated or keep_ready_before_auth) and
                                       not state.estopped))
            sequence = (sequence + 1) & 0xFF
            next_heartbeat = now + HEARTBEAT_PERIOD_S

        if now >= next_motion and not state.estopped:
            if authenticated and state.is_fresh(now):
                uart.write(velocity_frame(sequence, state.linear_mm_s,
                                          state.angular_ddeg_s))
                sequence = (sequence + 1) & 0xFF
            elif authenticated and state.is_moving():
                # PC/Tk/sing-box中断不等于RDK执行器失联。RDK仍健康时立即
                # 下发零速度并释放客户端槽位，让UI自动重连；若RDK桥本身
                # 死亡，STM32的200 ms运动看门狗仍会硬锁止。
                state.linear_mm_s = 0
                state.angular_ddeg_s = 0
                state.deadman = False
                uart.write(velocity_frame(sequence, 0, 0))
                sequence = (sequence + 1) & 0xFF
                append_log(log_path,
                           "client_timeout_while_moving commanded_zero")
                break
            elif authenticated:
                # UI进程退出后，sing-box等透明代理可能继续维持TCP外观，
                # 但不会再有20 Hz命令。零速超时应安全释放唯一客户端槽位，
                # 由主循环继续READY+零速保活并接受自动重连。
                zero_command_age = now - state.last_command_at
                if zero_command_age >= ZERO_CLIENT_RELEASE_TIMEOUT_S:
                    append_log(log_path, "client_timeout_at_zero release_slot")
                    break
                uart.write(velocity_frame(sequence, 0, 0))
                sequence = (sequence + 1) & 0xFF
            elif keep_ready_before_auth:
                # 旧客户端释放后、新客户端完成认证前继续零速保活。
                uart.write(velocity_frame(sequence, 0, 0))
                sequence = (sequence + 1) & 0xFF
            next_motion = now + MOTION_PERIOD_S

        time.sleep(0.005)

    if hazardous_disconnect:
        append_log(log_path, "hazardous_disconnect motion_frames_stopped")
        # 故意不发送零速度：最后运动帧超过200 ms后由STM32硬锁止。
    else:
        for _ in range(4):
            uart.write(velocity_frame(sequence, 0, 0))
            sequence = (sequence + 1) & 0xFF
            time.sleep(0.02)
        append_log(log_path, "client_released_at_zero")
    # 零速正常断开后由桥继续维持RDK心跳和零速度帧。这样UI或Wi-Fi短暂
    # 重连不会把STM32误判成失控；运动中断线和手动急停仍返回False，随后
    # 停止刷新链路，让STM32看门狗按原设计硬锁止。
    return ((keep_ready_before_auth or authenticated) and
            not hazardous_disconnect and not state.estopped)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="救援机器人电脑遥控TCP-UART桥")
    parser.add_argument("--serial-port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token", default=os.environ.get("RESCUE_REMOTE_TOKEN", ""))
    parser.add_argument("--max-linear", type=int, default=300)
    parser.add_argument("--max-angular", type=int, default=400)
    parser.add_argument("--log", type=Path,
                        default=Path("/home/sunrise/pc_remote_bridge.log"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if len(args.token) < 8:
        raise SystemExit("必须用--token或RESCUE_REMOTE_TOKEN设置至少8字符的口令")
    if not (1 <= args.max_linear <= 300):
        raise SystemExit("--max-linear必须在1..300 mm/s")
    if not (1 <= args.max_angular <= 400):
        raise SystemExit("--max-angular必须在1..400，即0.1°/s")
    try:
        import serial
    except ImportError as error:
        raise SystemExit("RDK缺少pyserial，请先安装python3-serial") from error

    args.log.parent.mkdir(parents=True, exist_ok=True)
    boot_id = random.SystemRandom().randint(1, 0xFFFF)
    started_at = time.monotonic()
    # 与已通过实车V1链路脚本保持一致：RDK的ttyS1在完全非阻塞模式下
    # 偶发只收到STM32遥测却没有把TX帧送出；20 ms有界读取仍满足50 ms
    # 运动周期，同时避免该驱动差异。
    with serial.Serial(args.serial_port, args.baud, timeout=0.02,
                       write_timeout=0.2) as uart:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((args.bind, args.port))
            server.listen(1)
            server.settimeout(0.02)
            append_log(args.log, f"bridge_started bind={args.bind}:{args.port} boot_id={boot_id}")
            print(f"遥控桥已监听 {args.bind}:{args.port}；UART={args.serial_port}")
            keep_ready_at_zero = False
            idle_sequence = 0
            next_idle_heartbeat = time.monotonic()
            next_idle_motion = time.monotonic()
            while True:
                try:
                    connection, address = server.accept()
                except socket.timeout:
                    connection = None
                if connection is not None:
                    with connection:
                        keep_ready_at_zero = serve_client(
                            connection, address, uart, args.token, args,
                            boot_id, started_at, args.log,
                            keep_ready_at_zero)
                    next_idle_heartbeat = time.monotonic()
                    next_idle_motion = time.monotonic()
                    continue
                if not keep_ready_at_zero:
                    continue
                # 无UI期间丢弃STM32文本遥测，避免串口接收缓存堆积；下一位
                # 客户端只应看到连接后的新鲜状态。
                uart.read(4096)
                now = time.monotonic()
                if now >= next_idle_heartbeat:
                    uptime_ms = int((now - started_at) * 1000)
                    uart.write(heartbeat_frame(idle_sequence, boot_id,
                                               uptime_ms, True))
                    idle_sequence = (idle_sequence + 1) & 0xFF
                    next_idle_heartbeat = now + HEARTBEAT_PERIOD_S
                if now >= next_idle_motion:
                    uart.write(velocity_frame(idle_sequence, 0, 0))
                    idle_sequence = (idle_sequence + 1) & 0xFF
                    next_idle_motion = now + MOTION_PERIOD_S


if __name__ == "__main__":
    raise SystemExit(main())
