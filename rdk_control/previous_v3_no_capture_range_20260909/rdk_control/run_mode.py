#!/usr/bin/env python3
"""Dispatch one named RDK mode without allowing it to open the control link."""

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
        "mode", choices=("remote", "autonomous", "materials-approach",
                         "green-capture",
                         "chassis-test", "servo-test", "gamepad",
                         "imu-bump-test", "straight-forward-3s",
                         "safe-zone-exit-b-test"))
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

    if args.mode == "gamepad":
        from gamepad_control import main as mode_main
        sys.argv = [sys.argv[0], "--gateway", args.gateway, *remaining]
        return mode_main()

    if args.mode == "materials-approach":
        from materials_approach import main as mode_main
        alignment_url = os.environ.get(
            "RESCUE_ALIGNMENT_URL",
            "http://127.0.0.1:8086/alignment.json")
        sys.argv = [sys.argv[0], "--gateway", args.gateway,
                    "--alignment-url", alignment_url, *remaining]
        exit_option_supplied = any(
            option in remaining
            for option in ("--safe-zone-exit-b", "--safe-zone-exit-c")
        )
        if not exit_option_supplied:
            if os.environ.get("RESCUE_SAFE_ZONE_EXIT_C") == "true":
                sys.argv.append("--safe-zone-exit-c")
            elif os.environ.get("RESCUE_SAFE_ZONE_EXIT_B") != "false":
                # 用户冻结的默认方案：垂直摆放，原地右转约45度后直出。
                # 只有显式设置RESCUE_SAFE_ZONE_EXIT_B=false才跳过出区动作。
                sys.argv.append("--safe-zone-exit-b")
        if os.environ.get("RESCUE_MATERIAL_APPROACH_ENABLED") == "true":
            sys.argv.append("--permit-motion")
        if os.environ.get("RESCUE_MATERIAL_CAPTURE_ENABLED") == "true":
            sys.argv.append("--capture-box")
        capture_forward_offset = os.environ.get(
            "RESCUE_MATERIAL_CAPTURE_FORWARD_OFFSET_MM")
        if (capture_forward_offset and
                "--capture-forward-offset-mm" not in remaining):
            sys.argv.extend((
                "--capture-forward-offset-mm",
                capture_forward_offset,
            ))
        return mode_main()

    if args.mode == "green-capture":
        from green_capture import main as mode_main
        alignment_url = os.environ.get(
            "RESCUE_ALIGNMENT_URL",
            "http://127.0.0.1:8086/alignment.json")
        sys.argv = [sys.argv[0], "--gateway", args.gateway,
                    "--alignment-url", alignment_url, *remaining]
        if os.environ.get("RESCUE_GREEN_CAPTURE_ENABLED") == "true":
            sys.argv.append("--permit-motion")
        return mode_main()

    if args.mode == "imu-bump-test":
        from imu_bump_test import main as mode_main
        sys.argv = [sys.argv[0], "--gateway", args.gateway, *remaining]
        environment_arguments = {
            "RESCUE_IMU_BUMP_SPEED_MM_S": "--speed-mm-s",
            "RESCUE_IMU_BUMP_DRIVE_SECONDS": "--drive-seconds",
            "RESCUE_IMU_BUMP_BASELINE_SECONDS": "--baseline-seconds",
            "RESCUE_IMU_BUMP_SETTLE_SECONDS": "--settle-seconds",
            "RESCUE_IMU_BUMP_POST_SECONDS": "--post-seconds",
            "RESCUE_IMU_BUMP_MAX_BIAS_SHIFT_DPS":
                "--maximum-bias-shift-dps",
            "RESCUE_IMU_BUMP_MAX_POST_DRIFT_DEG":
                "--maximum-post-drift-deg",
        }
        supplied_options = {
            item for item in remaining if item.startswith("--")}
        for environment_name, option_name in environment_arguments.items():
            value = os.environ.get(environment_name)
            if value and option_name not in supplied_options:
                sys.argv.extend((option_name, value))
        if (os.environ.get("RESCUE_IMU_BUMP_TEST_ENABLED") == "true" and
                "--permit-motion" not in remaining):
            sys.argv.append("--permit-motion")
        return mode_main()

    if args.mode == "straight-forward-3s":
        from straight_forward_3s import main as mode_main
        sys.argv = [sys.argv[0], "--gateway", args.gateway, *remaining]
        speed = os.environ.get("RESCUE_STRAIGHT_FORWARD_3S_SPEED_MM_S")
        if speed and "--speed-mm-s" not in remaining:
            sys.argv.extend(("--speed-mm-s", speed))
        return mode_main()

    if args.mode == "safe-zone-exit-b-test":
        from safe_zone_exit_b_test import main as mode_main
        sys.argv = [sys.argv[0], "--gateway", args.gateway, *remaining]
        if (
                os.environ.get("RESCUE_SAFE_ZONE_EXIT_B_TEST_ENABLED") == "true"
                and "--permit-motion" not in remaining):
            sys.argv.append("--permit-motion")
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
