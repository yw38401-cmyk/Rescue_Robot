#!/usr/bin/env python3
"""Read-only SEARCH throughput measurement; never starts vehicle motion."""

import argparse
import json
import time
from urllib.request import urlopen


def interval_rates(previous, current, elapsed):
    """Reject paused, restarted or non-SEARCH intervals instead of inflating FPS."""
    for sample in (previous, current):
        if sample.get("operation_mode") != "search" or sample.get("inference_paused"):
            return None
    if elapsed <= 0:
        return None
    result = {}
    for counter, label in (("completed_frames", "processed_fps"),
                           ("received_frames", "received_fps"),
                           ("input_dropped", "dropped_per_second")):
        before = previous.get(counter)
        after = current.get(counter)
        if not isinstance(before, (int, float)) or not isinstance(after, (int, float)):
            return None
        if after < before:
            return None
        result[label] = (after - before) / elapsed
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8086/alignment.json")
    parser.add_argument("--seconds", type=float, default=60)
    args = parser.parse_args()
    if args.seconds < 2:
        parser.error("--seconds must be at least 2")
    deadline = time.monotonic() + args.seconds
    previous = None
    previous_time = None
    totals = {}
    valid_seconds = 0.0
    while time.monotonic() < deadline:
        try:
            with urlopen(args.url, timeout=2) as response:
                sample = json.load(response)
            now = time.monotonic()
            if previous is not None:
                elapsed = now - previous_time
                rates = interval_rates(previous, sample, elapsed)
                if rates is not None:
                    valid_seconds += elapsed
                    for key, value in rates.items():
                        totals[key] = totals.get(key, 0.0) + value * elapsed
                    timings = {key: sample.get(key) for key in (
                        "preprocess_ms", "inference_ms", "postprocess_ms", "jpeg_ms",
                        "yolo_decode_ms", "nms_ms", "target_select_ms", "alignment_ms",
                        "input_messages", "duplicate_stamps", "performance_version")}
                    print(json.dumps(dict(rates, **timings)), flush=True)
                else:
                    print("Skipped: pause, phase change, missing counters or restart", flush=True)
            previous, previous_time = sample, now
        except (OSError, ValueError) as error:
            print("Status unavailable: " + str(error), flush=True)
            previous = None
        time.sleep(min(1.0, max(0.0, deadline - time.monotonic())))
    summary = {key: value / valid_seconds for key, value in totals.items()} if valid_seconds else {}
    print(json.dumps({"valid_search_seconds": valid_seconds, "mean": summary}))
    print("Received FPS is application callback throughput, not a hardware sensor measurement.")


if __name__ == "__main__":
    main()
