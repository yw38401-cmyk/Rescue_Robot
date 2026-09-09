"""Rescue Robot V1 frame helpers shared by the RDK control-link gateway."""

from __future__ import annotations

import struct

FRAME_LENGTH = 16
MESSAGE_HEARTBEAT = 0x01
MESSAGE_TEAM_CONFIRM = 0x02
MESSAGE_START_ACK = 0x03
MESSAGE_VELOCITY = 0x10
MESSAGE_ACTUATOR = 0x11
MESSAGE_DISTANCE_MOVE = 0x13
MESSAGE_PIVOT = 0x14
MESSAGE_ESTOP = 0x1F
MESSAGE_STATUS = 0x81
MESSAGE_TEAM_SELECTED = 0x82
MESSAGE_START_REQUEST = 0x83
MESSAGE_ODOMETRY = 0x84
MESSAGE_FAULT_EVENT = 0x85
MESSAGE_DIAGNOSTICS = 0x86
MESSAGE_CONTROL_DEBUG = 0x87
MESSAGE_ACK_NACK = 0x8F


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
        raise ValueError("V1 payload must contain exactly 8 bytes")
    body = bytes((0xA5, 0x5A, 0x01, sequence & 0xFF,
                  message_id, 8)) + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def heartbeat_frame(sequence: int, boot_id: int, uptime_ms: int,
                    ready: bool, remote_control: bool = False) -> bytes:
    # 2=普通任务就绪（仍走比赛按钮门），3=网关处于remote模式。
    rdk_state = 3 if ready and remote_control else (2 if ready else 0)
    return build_frame(
        sequence, MESSAGE_HEARTBEAT,
        struct.pack("<IHBB", uptime_ms & 0xFFFFFFFF,
                    boot_id & 0xFFFF, rdk_state, 0))


def velocity_frame(sequence: int, linear_mm_s: int,
                   angular_ddeg_s: int) -> bytes:
    return build_frame(
        sequence, MESSAGE_VELOCITY,
        struct.pack("<hhBBBB", linear_mm_s, angular_ddeg_s, 0, 0, 0, 0))


def actuator_frame(sequence: int, actuator_id: int, control_mode: int,
                   target_ddeg: int, maximum_rate_ddeg_s: int) -> bytes:
    return build_frame(
        sequence, MESSAGE_ACTUATOR,
        struct.pack("<BBhHBB", actuator_id, control_mode, target_ddeg,
                    maximum_rate_ddeg_s, 0, 0))


def distance_frame(sequence: int, motion_id: int, distance_mm: int,
                   maximum_speed_mm_s: int) -> bytes:
    return build_frame(
        sequence, MESSAGE_DISTANCE_MOVE,
        struct.pack("<HHHBB", motion_id, distance_mm,
                    maximum_speed_mm_s, 0, 0))


def pivot_frame(sequence: int, direction: int,
                wheel_speed_mm_s: int) -> bytes:
    """原地差速：direction=+1左转，-1右转；速度是单侧轮缘mm/s。"""
    return build_frame(
        sequence, MESSAGE_PIVOT,
        struct.pack("<bBHBBBB", direction, 0, wheel_speed_mm_s, 0, 0, 0, 0))


def estop_frame(sequence: int, reason: int = 1, detail: int = 0) -> bytes:
    return build_frame(
        sequence, MESSAGE_ESTOP,
        struct.pack("<HHI", reason & 0xFFFF, detail & 0xFFFF, 0))


def team_confirm_frame(sequence: int, boot_id: int, alliance: int,
                       selection_epoch: int, accepted: bool) -> bytes:
    return build_frame(
        sequence, MESSAGE_TEAM_CONFIRM,
        struct.pack("<HBBBBBB", boot_id & 0xFFFF, alliance & 0xFF,
                    selection_epoch & 0xFF, 1 if accepted else 0, 0, 0, 0))


def start_ack_frame(sequence: int, boot_id: int, start_epoch: int,
                    alliance: int, accepted: bool) -> bytes:
    return build_frame(
        sequence, MESSAGE_START_ACK,
        struct.pack("<HBBBBBB", boot_id & 0xFFFF, start_epoch & 0xFF,
                    alliance & 0xFF, 1 if accepted else 0, 0, 0, 0))


def parse_frame(frame: bytes) -> dict[str, int | str]:
    if len(frame) != FRAME_LENGTH:
        raise ValueError("V1 frame length must be 16")
    if frame[:3] != b"\xA5\x5A\x01" or frame[5] != 8:
        raise ValueError("invalid V1 header/version/length")
    if int.from_bytes(frame[14:16], "little") != crc16_ccitt_false(frame[:14]):
        raise ValueError("invalid V1 CRC")
    message_id = frame[4]
    payload = frame[6:14]
    result: dict[str, int | str] = {
        "message_id": message_id, "sequence": frame[3]}
    if message_id == MESSAGE_STATUS:
        state, alliance, flags, fault, battery = struct.unpack("<BBHHH", payload)
        result.update(type="status", stm_state=state, alliance=alliance,
                      status_flags=flags, fault_code=fault, battery_mv=battery)
    elif message_id == MESSAGE_TEAM_SELECTED:
        alliance, epoch, stm_boot_id = struct.unpack("<BBH", payload[:4])
        if payload[4:] != b"\0\0\0\0":
            raise ValueError("TEAM_SELECTED reserved bytes are nonzero")
        result.update(type="team_selected", alliance=alliance,
                      selection_epoch=epoch, stm_boot_id=stm_boot_id)
    elif message_id == MESSAGE_START_REQUEST:
        alliance, selection_epoch, start_epoch, ready_flags, stm_boot_id = \
            struct.unpack("<BBBBH", payload[:6])
        if ready_flags != 0 or payload[6:] != b"\0\0":
            raise ValueError("START_REQUEST reserved fields are nonzero")
        result.update(type="start_request", alliance=alliance,
                      selection_epoch=selection_epoch, start_epoch=start_epoch,
                      stm_boot_id=stm_boot_id)
    elif message_id == MESSAGE_ODOMETRY:
        left, right, yaw_rate, sample_sequence = struct.unpack("<hhhH", payload)
        result.update(type="odometry", left_speed_mm_s=left,
                      right_speed_mm_s=right, yaw_rate_ddeg_s=yaw_rate,
                      sample_sequence=sample_sequence)
    elif message_id == MESSAGE_FAULT_EVENT:
        fault, detail, state, severity = struct.unpack("<HHBB", payload[:6])
        if payload[6:] != b"\0\0":
            raise ValueError("FAULT_EVENT reserved bytes are nonzero")
        result.update(type="fault_event", fault_code=fault, detail=detail,
                      state_before_fault=state, severity=severity)
    elif message_id == MESSAGE_DIAGNOSTICS:
        raw_adc, battery_state, calibrated = struct.unpack("<HBB", payload[:4])
        if calibrated not in (0, 1):
            raise ValueError("DIAGNOSTICS calibrated field invalid")
        result.update(type="diagnostics", battery_adc_raw=raw_adc,
                      battery_state=battery_state,
                      battery_calibrated=calibrated,
                      heartbeat_age_10ms=int.from_bytes(payload[4:6], "little"),
                      remote_control_ready=payload[6],
                      heartbeat_seen=payload[7])
    elif message_id == MESSAGE_CONTROL_DEBUG:
        left_target, right_target, left_pwm, right_pwm = struct.unpack(
            "<hhHH", payload)
        result.update(type="control_debug", left_target_x100=left_target,
                      right_target_x100=right_target, left_pwm=left_pwm,
                      right_pwm=right_pwm)
    elif message_id == MESSAGE_ACK_NACK:
        acked_id, acked_sequence, ack_result, detail = struct.unpack(
            "<BBBB", payload[:4])
        if payload[4:] != b"\0\0\0\0":
            raise ValueError("ACK_NACK reserved bytes are nonzero")
        result.update(type="ack_nack", acked_message_id=acked_id,
                      acked_sequence=acked_sequence, result=ack_result,
                      detail=detail)
    else:
        raise ValueError(f"unsupported STM32 message id 0x{message_id:02X}")
    return result


class FrameStreamParser:
    """Resynchronize a UART byte stream and return only valid V1 frames."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.invalid_frames = 0

    def feed(self, data: bytes) -> list[dict[str, int | str]]:
        self.buffer.extend(data)
        messages: list[dict[str, int | str]] = []
        while True:
            start = self.buffer.find(b"\xA5\x5A")
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b"\xA5" else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < FRAME_LENGTH:
                break
            candidate = bytes(self.buffer[:FRAME_LENGTH])
            try:
                messages.append(parse_frame(candidate))
                del self.buffer[:FRAME_LENGTH]
            except ValueError:
                self.invalid_frames += 1
                del self.buffer[0]
        return messages


def parse_spd4(line: str) -> dict[str, str]:
    if not line.startswith("SPD4,"):
        return {}
    fields: dict[str, str] = {}
    for item in line.split(",")[1:]:
        if "=" in item:
            key, value = item.split("=", 1)
            fields[key] = value
    return fields
