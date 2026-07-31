"""RDK-STM32 UART4 诊断链路使用的可移植帧编码与流解析。"""

from __future__ import annotations

from dataclasses import dataclass

HEADER = bytes((0xA5, 0x5A))
FRAME_LENGTH = 12
PAYLOAD_LENGTH = 7
COMMAND_PING = 0x70
COMMAND_PONG = 0x71


@dataclass(frozen=True)
class LinkFrame:
    sequence: int
    command: int
    payload: bytes


def crc8(data: bytes) -> int:
    """CRC-8/poly=0x07, init=0, refin=false, refout=false, xorout=0."""

    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_frame(sequence: int, command: int, payload: bytes) -> bytes:
    if not 0 <= sequence <= 0xFF:
        raise ValueError("sequence must fit in one byte")
    if not 0 <= command <= 0xFF:
        raise ValueError("command must fit in one byte")
    if len(payload) != PAYLOAD_LENGTH:
        raise ValueError(f"payload must be exactly {PAYLOAD_LENGTH} bytes")

    body = HEADER + bytes((sequence, command)) + payload
    return body + bytes((crc8(body),))


def decode_frame(frame: bytes) -> LinkFrame:
    if len(frame) != FRAME_LENGTH:
        raise ValueError(f"frame must be exactly {FRAME_LENGTH} bytes")
    if frame[:2] != HEADER:
        raise ValueError("invalid frame header")
    if crc8(frame[:-1]) != frame[-1]:
        raise ValueError("invalid frame CRC")
    return LinkFrame(frame[2], frame[3], frame[4:11])


class StreamParser:
    """从可能含噪声或半帧的字节流中恢复固定长度诊断帧。"""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.rejected_candidates = 0

    def feed(self, data: bytes) -> list[LinkFrame]:
        frames: list[LinkFrame] = []
        self._buffer.extend(data)

        while True:
            header_index = self._buffer.find(HEADER)
            if header_index < 0:
                # 保留末尾单独的 0xA5，使跨读取边界的帧头仍能被识别。
                keep = bytes((HEADER[0],)) if self._buffer[-1:] == HEADER[:1] else b""
                self._buffer.clear()
                self._buffer.extend(keep)
                break

            if header_index:
                del self._buffer[:header_index]

            if len(self._buffer) < FRAME_LENGTH:
                break

            candidate = bytes(self._buffer[:FRAME_LENGTH])
            try:
                frames.append(decode_frame(candidate))
            except ValueError:
                self.rejected_candidates += 1
                del self._buffer[0]
            else:
                del self._buffer[:FRAME_LENGTH]

        return frames
