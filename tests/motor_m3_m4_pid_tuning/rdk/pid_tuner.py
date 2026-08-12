#!/usr/bin/env python3
"""RDK X5 UART4 PID telemetry logger and guarded tuning command client."""

from __future__ import annotations

import argparse
import csv
import struct
import sys
import time
from pathlib import Path

FRAME_SIZE = 16
VERSION = 0xD1
CMD_SET_GAINS = 0x72
CMD_SET_TARGET = 0x73
CMD_ARM = 0x74
CMD_START = 0x75
CMD_STOP = 0x76
MAGIC = 0x50494431

STATE_NAMES = {
    0: "WAITING_START",
    1: "RUNNING",
    2: "COMPLETE",
    3: "ABORTED",
    4: "STALL_FAULT",
    5: "INIT_FAULT",
}

RESULT_NAMES = {
    0: "OK",
    1: "BAD_FRAME",
    2: "BAD_STATE",
    3: "OUT_OF_RANGE",
    4: "NOT_ARMED",
    5: "DUPLICATE",
    6: "UNSUPPORTED",
}

CSV_FIELDS = [
    "host_time",
    "state",
    "elapsed_ms",
    "target_x100",
    "m3_target_x100",
    "m4_target_x100",
    "kp_x100",
    "ki_x100",
    "kd_x100",
    "m3_speed_x100",
    "m4_speed_x100",
    "m3_error_x100",
    "m4_error_x100",
    "m3_pwm",
    "m4_pwm",
    "log_count",
    "invalid_m3",
    "key_start",
    "key_red",
    "key_blue",
    "buzzer",
    "press_count",
    "armed",
    "rx_ok",
    "rx_bad",
    "overflow",
    "uart_err",
    "last_cmd",
    "last_result",
]


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(sequence: int, command: int, payload: bytes) -> bytes:
    if len(payload) != 8:
        raise ValueError("PID debug payload must be exactly 8 bytes")
    prefix = bytes((0xA5, 0x5A, VERSION, sequence & 0xFF, command, 8))
    without_crc = prefix + payload
    crc = crc16_ccitt_false(without_crc)
    return without_crc + struct.pack("<H", crc)


def parse_telemetry(line: str) -> dict[str, str] | None:
    line = line.strip()
    if not line.startswith("PID "):
        return None
    result: dict[str, str] = {}
    for item in line[4:].split():
        if "=" not in item:
            return None
        key, value = item.split("=", 1)
        result[key] = value
    if "state" not in result:
        return None
    return result


def checked_x100(value: float, minimum: float, maximum: float, name: str) -> int:
    if value < minimum or value > maximum:
        raise ValueError(f"{name} must be between {minimum} and {maximum}")
    return round(value * 100.0)


class CommandSender:
    def __init__(self, port: serial.Serial) -> None:
        self.port = port
        self.sequence = 0

    def send(self, command: int, payload: bytes) -> None:
        frame = build_frame(self.sequence, command, payload)
        self.sequence = (self.sequence + 1) & 0xFF
        self.port.write(frame)
        self.port.flush()

    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        payload = struct.pack(
            "<hhhxx",
            checked_x100(kp, 0.0, 50.0, "Kp"),
            checked_x100(ki, 0.0, 50.0, "Ki"),
            checked_x100(kd, 0.0, 5.0, "Kd"),
        )
        self.send(CMD_SET_GAINS, payload)

    def set_target(self, target: float, feedforward: int,
                   left_target: float | None = None,
                   right_target: float | None = None) -> None:
        if feedforward < 0 or feedforward > 320:
            raise ValueError("feedforward must be between 0 and 320")
        if left_target is None:
            left_x100 = 0
            right_x100 = 0
        else:
            left_x100 = checked_x100(left_target, 0.01, 20.0, "left target")
            right_x100 = checked_x100(right_target, 0.01, 20.0, "right target")
        payload = struct.pack(
            "<hHhh",
            checked_x100(target, 0.01, 20.0, "target"),
            feedforward,
            left_x100,
            right_x100,
        )
        self.send(CMD_SET_TARGET, payload)

    def arm(self) -> None:
        self.send(CMD_ARM, struct.pack("<Ixxxx", MAGIC))

    def start(self) -> None:
        self.send(CMD_START, struct.pack("<Ixxxx", MAGIC))

    def stop(self, reason: int = 0) -> None:
        self.send(CMD_STOP, struct.pack("<Hxxxxxx", reason & 0xFFFF))


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", type=Path, default=Path("pid_telemetry.csv"))
    parser.add_argument("--duration", type=float, default=0.0,
                        help="seconds to monitor; 0 means until Ctrl+C")
    parser.add_argument("--kp", type=float)
    parser.add_argument("--ki", type=float)
    parser.add_argument("--kd", type=float)
    parser.add_argument("--target", type=float)
    parser.add_argument("--left-target", type=float)
    parser.add_argument("--right-target", type=float)
    parser.add_argument("--feedforward", type=int)
    parser.add_argument("--start", action="store_true")
    parser.add_argument("--stop", action="store_true")
    parser.add_argument(
        "--i-understand-wheels-must-be-lifted",
        action="store_true",
        help="required with --start",
    )
    return parser


def validate_arguments(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    gains = (args.kp, args.ki, args.kd)
    if any(value is not None for value in gains) and not all(
        value is not None for value in gains
    ):
        parser.error("--kp, --ki and --kd must be supplied together")
    if (args.target is None) != (args.feedforward is None):
        parser.error("--target and --feedforward must be supplied together")
    if (args.left_target is None) != (args.right_target is None):
        parser.error("--left-target and --right-target must be supplied together")
    if args.left_target is not None and args.target is None:
        parser.error("wheel targets require --target and --feedforward")
    if args.start and not args.i_understand_wheels_must_be_lifted:
        parser.error(
            "--start requires --i-understand-wheels-must-be-lifted"
        )
    if args.start and args.stop:
        parser.error("--start and --stop cannot be used together")


def print_telemetry(values: dict[str, str]) -> None:
    state = int(values.get("state", "-1"))
    result = int(values.get("last_result", "-1"))
    state_name = STATE_NAMES.get(state, f"UNKNOWN_{state}")
    result_name = RESULT_NAMES.get(result, f"UNKNOWN_{result}")
    print(
        f"state={state_name:<13} t={values.get('elapsed_ms', '?'):>5}ms "
        f"speed=({values.get('m3_speed_x100', '?')},"
        f"{values.get('m4_speed_x100', '?')})/100 "
        f"pwm=({values.get('m3_pwm', '?')},{values.get('m4_pwm', '?')}) "
        f"keys={values.get('key_start', '?')}/"
        f"{values.get('key_red', '?')}/"
        f"{values.get('key_blue', '?')} "
        f"buzzer={values.get('buzzer', '?')} result={result_name}"
    )


def main() -> int:
    import serial

    parser = build_argument_parser()
    args = parser.parse_args()
    validate_arguments(parser, args)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    last_state = -1
    remote_started = False
    start_time = time.monotonic()

    with serial.Serial(args.port, args.baud, timeout=0.5) as port, args.output.open(
        "w", newline="", encoding="utf-8"
    ) as output_file:
        sender = CommandSender(port)
        writer = csv.DictWriter(output_file, fieldnames=CSV_FIELDS)
        writer.writeheader()

        if args.stop:
            sender.stop(reason=1)
        if args.kp is not None:
            sender.set_gains(args.kp, args.ki, args.kd)
            time.sleep(0.1)
        if args.target is not None:
            sender.set_target(args.target, args.feedforward,
                              args.left_target, args.right_target)
            time.sleep(0.1)
        if args.start:
            sender.arm()
            time.sleep(0.2)
            sender.start()
            remote_started = True

        try:
            while args.duration <= 0.0 or time.monotonic() - start_time < args.duration:
                raw_line = port.readline()
                if not raw_line:
                    continue
                line = raw_line.decode("ascii", errors="replace")
                values = parse_telemetry(line)
                if values is None:
                    print(f"ignored: {line.rstrip()}", file=sys.stderr)
                    continue

                last_state = int(values["state"])
                row = {field: values.get(field, "") for field in CSV_FIELDS}
                row["host_time"] = f"{time.time():.3f}"
                writer.writerow(row)
                output_file.flush()
                print_telemetry(values)

                if remote_started and last_state in (2, 3, 4, 5):
                    break
        except KeyboardInterrupt:
            print("monitor interrupted", file=sys.stderr)
        finally:
            if remote_started and last_state == 1:
                sender.stop(reason=2)
                print("STOP sent because monitor ended while PID was running", file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
