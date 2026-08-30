#!/usr/bin/env python3
"""Capture one fresh aligned SEARCH target for the gated DEPTH stage."""

import argparse
import json
import math
import time
import urllib.request
from pathlib import Path


def build_target_lock(alignment, now, max_age):
    if alignment.get("aligned") is not True:
        raise ValueError("SEARCH target is not aligned")
    name = str(alignment.get("name", ""))
    sequence = int(alignment.get("observation_sequence", -1))
    observed = float(alignment.get("observed_monotonic_s", float("nan")))
    age = float(now) - observed
    if not name or sequence < 0 or not math.isfinite(observed):
        raise ValueError("SEARCH target identity is incomplete")
    if age < -0.25 or age > max_age:
        raise ValueError(f"SEARCH target is stale: {age:.3f}s")
    return {
        "name": name,
        "observation_sequence": sequence,
        "observed_monotonic_s": observed,
        "captured_monotonic_s": float(now),
    }


def write_atomic(path, values):
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    temporary.write_text(
        json.dumps(values, ensure_ascii=False, separators=(",", ":")) + "\n",
        encoding="utf-8",
    )
    temporary.replace(target)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8086/alignment.json")
    parser.add_argument("--output", required=True)
    parser.add_argument("--max-age", type=float, default=1.0)
    parser.add_argument("--timeout", type=float, default=1.0)
    args = parser.parse_args()
    if args.max_age <= 0.0 or args.timeout <= 0.0:
        raise ValueError("age and timeout limits must be positive")

    request = urllib.request.Request(
        args.url,
        headers={"Cache-Control": "no-store"},
    )
    with urllib.request.urlopen(request, timeout=args.timeout) as response:
        alignment = json.load(response)
    target_lock = build_target_lock(alignment, time.monotonic(), args.max_age)
    write_atomic(args.output, target_lock)
    print(json.dumps(target_lock, ensure_ascii=False, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
