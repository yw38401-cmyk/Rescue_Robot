#!/usr/bin/env python3
"""读取STM32 UART4板载IMU诊断行，并原样显示和保存。"""

import argparse
import csv
import sys
import time

import serial


def parse_arguments():
    parser = argparse.ArgumentParser(description="Monitor onboard LSM6DS3TR-C telemetry")
    parser.add_argument("--port", default="/dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", default="imu_raw.csv")
    return parser.parse_args()


def main():
    args = parse_arguments()
    with serial.Serial(args.port, args.baud, timeout=1.0) as uart, open(
        args.output, "a", newline="", encoding="utf-8"
    ) as output_file:
        writer = csv.writer(output_file)
        if output_file.tell() == 0:
            writer.writerow(["host_time", "telemetry"])

        print(f"Monitoring {args.port} at {args.baud} baud; Ctrl+C stops safely.")
        while True:
            raw_line = uart.readline()
            if not raw_line:
                continue
            line = raw_line.decode("ascii", errors="replace").strip()
            if not line:
                continue
            host_time = time.strftime("%Y-%m-%d %H:%M:%S")
            print(f"{host_time} {line}")
            writer.writerow([host_time, line])
            output_file.flush()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nMonitor stopped. This script never controls motor power.")
    except serial.SerialException as error:
        print(f"Serial error: {error}", file=sys.stderr)
        sys.exit(1)
