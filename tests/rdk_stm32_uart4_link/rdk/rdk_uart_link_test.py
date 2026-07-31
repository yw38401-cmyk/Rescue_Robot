#!/usr/bin/env python3
"""在 RDK X5 上执行 UART1 本地回环或 STM32 PING/PONG 测试。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys
import time

from link_protocol import (
    COMMAND_PING,
    COMMAND_PONG,
    StreamParser,
    encode_frame,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("loopback", "peer"), required=True)
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--interval", type=float, default=0.2)
    parser.add_argument("--timeout", type=float, default=0.5)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    if args.count <= 0:
        parser.error("--count must be greater than zero")
    if args.interval < 0:
        parser.error("--interval cannot be negative")
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")
    return args


def read_matching_frame(
    serial_port,
    stream_parser: StreamParser,
    deadline: float,
    expected_command: int,
    expected_sequence: int,
    expected_payload: bytes,
):
    while time.monotonic() < deadline:
        available = serial_port.in_waiting
        chunk = serial_port.read(available if available > 0 else 1)
        for frame in stream_parser.feed(chunk):
            if (
                frame.command == expected_command
                and frame.sequence == expected_sequence
                and frame.payload == expected_payload
            ):
                return frame
    return None


def main() -> int:
    args = parse_args()

    try:
        import serial
    except ImportError:
        print(
            "pyserial is required; run: python3 -m pip install --user pyserial",
            file=sys.stderr,
        )
        return 2

    try:
        serial_port = serial.Serial(
            port=args.port,
            baudrate=args.baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.02,
            write_timeout=args.timeout,
        )
    except Exception as exc:
        print(f"cannot open {args.port}: {exc}", file=sys.stderr)
        return 2

    output_file = None
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        output_file = args.output.open("w", encoding="utf-8")

    passed = 0
    failed = 0
    round_trip_times: list[float] = []
    stream_parser = StreamParser()
    expected_command = COMMAND_PING if args.mode == "loopback" else COMMAND_PONG

    try:
        serial_port.reset_input_buffer()
        serial_port.reset_output_buffer()

        for index in range(args.count):
            sequence = index & 0xFF
            timestamp_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
            payload = struct.pack("<I", timestamp_ms) + b"RDK"
            packet = encode_frame(sequence, COMMAND_PING, payload)

            started = time.monotonic()
            serial_port.write(packet)
            serial_port.flush()
            response = read_matching_frame(
                serial_port,
                stream_parser,
                started + args.timeout,
                expected_command,
                sequence,
                payload,
            )

            elapsed_ms = (time.monotonic() - started) * 1000.0
            success = response is not None
            if success:
                passed += 1
                round_trip_times.append(elapsed_ms)
                print(f"seq={sequence:03d} status=PASS rtt_ms={elapsed_ms:.2f}")
            else:
                failed += 1
                print(f"seq={sequence:03d} status=FAIL reason=timeout_or_mismatch")

            if output_file is not None:
                output_file.write(
                    json.dumps(
                        {
                            "sequence": sequence,
                            "status": "PASS" if success else "FAIL",
                            "rtt_ms": round(elapsed_ms, 3) if success else None,
                        },
                        ensure_ascii=False,
                    )
                    + "\n"
                )
                output_file.flush()

            if index + 1 < args.count and args.interval:
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("test interrupted by user", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"serial test failed: {exc}", file=sys.stderr)
        return 2
    finally:
        serial_port.close()
        if output_file is not None:
            output_file.close()

    success_rate = passed * 100.0 / args.count
    print(
        f"summary sent={args.count} passed={passed} failed={failed} "
        f"success_rate={success_rate:.2f}%"
    )
    if round_trip_times:
        print(
            "rtt_ms "
            f"min={min(round_trip_times):.2f} "
            f"avg={sum(round_trip_times) / len(round_trip_times):.2f} "
            f"max={max(round_trip_times):.2f}"
        )
    print(f"parser_rejected_candidates={stream_parser.rejected_candidates}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
