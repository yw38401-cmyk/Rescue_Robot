#!/usr/bin/env python3
"""Bounded autonomous action runner using the shared RDK gateway."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
from typing import Any

from gateway_client import GatewayClient
from protocol import parse_spd4

COMMAND_PERIOD_S = 0.05


def load_mission(path: Path) -> list[dict[str, Any]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("schema") != 1:
        raise ValueError("mission schema must be 1")
    if data.get("enabled") is not True:
        raise ValueError("mission file is disabled")
    actions = data.get("actions")
    if not isinstance(actions, list) or not actions:
        raise ValueError("mission requires at least one action")
    if len(actions) > 100:
        raise ValueError("mission contains too many actions")
    if not all(isinstance(action, dict) for action in actions):
        raise ValueError("each mission action must be an object")
    return actions


class AutonomousRunner:
    def __init__(self, gateway: GatewayClient) -> None:
        self.gateway = gateway

    def drain_messages(self) -> list[dict[str, Any]]:
        messages = self.gateway.receive_available()
        for message in messages:
            if message.get("type") in ("fault", "error"):
                raise RuntimeError(str(message.get("message", "gateway fault")))
        return messages

    def run_for(self, duration_ms: int, linear: int = 0,
                angular: int = 0) -> None:
        if not 0 <= duration_ms <= 30000:
            raise ValueError("single timed action must be 0..30000 ms")
        deadline = time.monotonic() + duration_ms / 1000.0
        while time.monotonic() < deadline:
            moving = linear != 0 or angular != 0
            self.gateway.send_command(linear, angular, moving)
            self.drain_messages()
            time.sleep(COMMAND_PERIOD_S)
        self.gateway.cancel()

    def wait_for_distance(self, action: dict[str, Any]) -> None:
        motion_id = int(action["motion_id"])
        distance_mm = int(action["distance_mm"])
        maximum_speed = int(action["maximum_speed_mm_s"])
        timeout_ms = int(action.get("timeout_ms", 30000))
        if not 1000 <= timeout_ms <= 60000:
            raise ValueError("distance timeout must be 1000..60000 ms")
        deadline = time.monotonic() + timeout_ms / 1000.0
        while time.monotonic() < deadline:
            self.gateway.send_distance(motion_id, distance_mm, maximum_speed)
            for message in self.drain_messages():
                if message.get("type") != "telemetry":
                    continue
                line = str(message.get("line", ""))
                fields = parse_spd4(line)
                distance_target = int(fields.get("dtgt", "0"))
                distance_progress = int(fields.get("dprog", "0"))
                distance_finished = (
                    fields.get("state") == "3" and distance_target > 0 and
                    distance_progress >= distance_target)
                if distance_finished:
                    self.gateway.cancel()
                    return
            time.sleep(COMMAND_PERIOD_S)
        self.gateway.cancel()
        raise TimeoutError("distance action did not report state=3 before timeout")

    def execute(self, actions: list[dict[str, Any]]) -> None:
        for index, action in enumerate(actions):
            kind = action.get("type")
            print(f"autonomous action {index}: {kind}", flush=True)
            if kind == "stop":
                self.run_for(int(action.get("duration_ms", 500)))
            elif kind == "velocity":
                self.run_for(
                    int(action["duration_ms"]),
                    int(action["linear_mm_s"]),
                    int(action["angular_ddeg_s"]))
            elif kind == "distance":
                self.wait_for_distance(action)
            elif kind == "actuator":
                self.gateway.cancel()
                self.gateway.send_actuator(
                    int(action["actuator_id"]), 1,
                    int(action["target_ddeg"]),
                    int(action["maximum_rate_ddeg_s"]))
                self.run_for(int(action.get("settle_ms", 1000)))
            else:
                raise ValueError(f"unsupported autonomous action: {kind}")
        self.gateway.cancel()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rescue Robot autonomous mode")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--mission", type=Path, required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    actions = load_mission(args.mission)
    gateway = GatewayClient("autonomous", args.gateway)
    gateway.connect()
    try:
        AutonomousRunner(gateway).execute(actions)
    except Exception:
        try:
            gateway.cancel()
            gateway.send_actuator(1, 0, 0, 0)
            gateway.send_actuator(2, 0, 0, 0)
        finally:
            gateway.close()
        raise
    gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
