#!/usr/bin/env python3
"""Dispatch one named RDK mode without allowing it to open UART4."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))


def main() -> int:
    parser = argparse.ArgumentParser(description="Rescue Robot RDK mode runner")
    parser.add_argument(
        "mode", choices=("remote", "autonomous", "chassis-test", "servo-test"))
    parser.add_argument("--gateway", default="/run/rescue-robot/control.sock")
    args, remaining = parser.parse_known_args()

    if args.mode in ("remote", "chassis-test", "servo-test"):
        from remote_control import main as mode_main
        profile = {
            "remote": "all",
            "chassis-test": "chassis",
            "servo-test": "servo",
        }[args.mode]
        sys.argv = [sys.argv[0], "--gateway", args.gateway,
                    "--mode-name", args.mode, "--profile", profile, *remaining]
        return mode_main()

    from autonomous import main as mode_main
    mission = os.environ.get(
        "RESCUE_AUTONOMOUS_MISSION",
        "/home/sunrise/rdk_control/missions/autonomous.json")
    sys.argv = [sys.argv[0], "--gateway", args.gateway,
                "--mission", mission, *remaining]
    return mode_main()


if __name__ == "__main__":
    raise SystemExit(main())
