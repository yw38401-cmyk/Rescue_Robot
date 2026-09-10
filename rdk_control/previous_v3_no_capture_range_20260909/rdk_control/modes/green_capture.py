#!/usr/bin/env python3
"""Run one bounded green-payload lock, approach, and enclosure operation.

The mode reuses the tested materials-approach controller, but fixes the task
scope to one ``ordinary_green_cube`` and enables the calibrated box sequence:
135 degrees normal -> 160 degrees raised -> 135 degrees enclosed.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import materials_approach
from simple_target_policy import ORDINARY_GREEN, SimpleTargetPolicy


CAPTURE_FORWARD_OFFSET_MM = 90


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--gateway", type=Path,
        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument(
        "--alignment-url",
        default="http://127.0.0.1:8086/alignment.json")
    parser.add_argument(
        "--permit-motion", action="store_true",
        help="required acknowledgement for real chassis and servo motion")
    parser.add_argument(
        "--diagnose", action="store_true",
        help="inspect live perception without connecting to the gateway")
    parser.add_argument(
        "--diagnose-seconds", type=float, default=10.0)
    return parser.parse_args()


def build_materials_arguments(args: argparse.Namespace) -> list[str]:
    """Build the fixed one-green invocation for the existing controller."""

    policy = SimpleTargetPolicy()
    if policy.allowed_names() != (ORDINARY_GREEN,):
        raise RuntimeError("one-green mode policy unexpectedly allows another class")

    forwarded = [
        "green_capture",
        "--gateway", str(args.gateway),
        "--alignment-url", args.alignment_url,
    ]
    if args.diagnose:
        forwarded.extend((
            "--diagnose",
            "--diagnose-seconds", str(args.diagnose_seconds),
        ))
        return forwarded

    if not args.permit_motion:
        raise SystemExit(
            "refusing motion: set RESCUE_GREEN_CAPTURE_ENABLED=true only "
            "after the vehicle and target are ready")

    forwarded.extend((
        "--permit-motion",
        "--capture-box",
        "--initialize-box-normal",
        "--target-name", ORDINARY_GREEN,
        "--capture-forward-offset-mm", str(CAPTURE_FORWARD_OFFSET_MM),
    ))
    return forwarded


def main() -> int:
    args = parse_args()
    sys.argv = build_materials_arguments(args)
    return materials_approach.main()


if __name__ == "__main__":
    raise SystemExit(main())
