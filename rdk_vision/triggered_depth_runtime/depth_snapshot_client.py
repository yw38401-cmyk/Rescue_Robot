#!/usr/bin/env python3
"""Collect distinct, stable depth results from the temporary DEPTH web node."""

import argparse
import json
import math
import statistics
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path


def stable_measurement(values, required, absolute_spread, relative_spread):
    if len(values) < required:
        return None
    recent = [float(value) for value in values[-required:]]
    if not all(math.isfinite(value) and value > 0.0 for value in recent):
        return None
    median = float(statistics.median(recent))
    spread = max(recent) - min(recent)
    allowed_spread = max(absolute_spread, median * relative_spread)
    if spread > allowed_spread:
        return None
    return {
        "range_m": median,
        "spread_m": float(spread),
        "samples": len(recent),
    }


def write_result(path, result):
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    temporary.write_text(
        json.dumps(result, ensure_ascii=False, separators=(",", ":")) + "\n",
        encoding="utf-8",
    )
    temporary.replace(target)


def fetch_json(url, timeout):
    request = urllib.request.Request(url, headers={"Cache-Control": "no-store"})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.load(response)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8086/alignment.json")
    parser.add_argument("--output", required=True)
    parser.add_argument("--required", type=int, default=3)
    parser.add_argument("--absolute-spread", type=float, default=0.10)
    parser.add_argument("--relative-spread", type=float, default=0.08)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--poll", type=float, default=0.05)
    parser.add_argument("--require-target-lock", action="store_true")
    parser.add_argument(
        "--after-frame",
        type=int,
        default=-1,
        help="ignore DEPTH results at or before this completed frame counter",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.required < 2 or args.timeout <= 0.0 or args.poll <= 0.0:
        raise ValueError("required must be >=2 and timing values must be positive")
    if args.absolute_spread < 0.0 or args.relative_spread < 0.0:
        raise ValueError("spread limits must be non-negative")

    deadline = time.monotonic() + args.timeout
    last_completed_frame = args.after_frame
    ranges = []
    latest = {}
    while time.monotonic() < deadline:
        try:
            latest = fetch_json(args.url, timeout=min(0.5, args.poll * 4.0))
        except (OSError, ValueError, urllib.error.URLError):
            time.sleep(args.poll)
            continue

        completed_frame = int(latest.get("completed_frames", -1))
        if completed_frame <= args.after_frame:
            time.sleep(args.poll)
            continue

        state = latest.get("state")
        if state == "hazard_rejected" or latest.get("hazard_detected") is True:
            result = {
                "status": "hazard_rejected",
                "timestamp": time.time(),
                "message": latest.get("message", "centered hazard rejected"),
            }
            write_result(args.output, result)
            return 2

        target_lock_valid = (
            not args.require_target_lock
            or latest.get("target_lock_matched") is True
        )
        measured_range = latest.get("range") if target_lock_valid else None
        if completed_frame != last_completed_frame and measured_range is not None:
            last_completed_frame = completed_frame
            try:
                measured_range = float(measured_range)
            except (TypeError, ValueError):
                measured_range = float("nan")
            if math.isfinite(measured_range) and measured_range > 0.0:
                ranges.append(measured_range)
                stable = stable_measurement(
                    ranges,
                    args.required,
                    args.absolute_spread,
                    args.relative_spread,
                )
                if stable is not None:
                    result = {
                        "status": "confirmed",
                        "timestamp": time.time(),
                        **stable,
                        "z_m": latest.get("z"),
                        "completed_frames": completed_frame,
                        "target_name": latest.get("expected_target_name"),
                        "target_lock_sequence": latest.get(
                            "target_lock_sequence"
                        ),
                    }
                    write_result(args.output, result)
                    return 0
        time.sleep(args.poll)

    result = {
        "status": "timeout",
        "timestamp": time.time(),
        "valid_ranges": len(ranges),
        "message": latest.get("message", "no stable depth measurement"),
    }
    write_result(args.output, result)
    print("No stable depth snapshot before timeout", file=sys.stderr)
    return 3


if __name__ == "__main__":
    raise SystemExit(main())
