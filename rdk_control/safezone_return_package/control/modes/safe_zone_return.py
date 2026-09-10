#!/usr/bin/env python3
"""Return one enclosed payload to the safe-zone material area.

The vehicle starts with the payload already enclosed and the PC0 frame down.
It reuses the proven material alignment controller, but replaces the final
capture sequence with: approach a calibrated safe-zone standoff, confirm zero
wheel speed, raise the frame, then push forward a separately calibrated
distance.  The frame is not lowered again by this one-shot mode.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import materials_approach


SAFE_ZONE_MATERIAL_TARGET = "safe_zone_material_area"
MIN_PUSH_DISTANCE_MM = 21
MAX_PUSH_DISTANCE_MM = 200
MIN_STANDOFF_MM = 100
MAX_STANDOFF_MM = 800
STOP_REQUEST_FILE = Path("/tmp/safezone_return.stop_request")
STOP_READY_FILE = Path("/tmp/safezone_return.vehicle_stopped")
DEPTH_RESULT_FILE = Path("/tmp/safezone_return.depth.result.json")

# Set by main before the inherited controller is constructed. Keeping these
# values explicit avoids silently inventing field geometry in the base class.
CONFIGURED_STANDOFF_MM = 0
CONFIGURED_PUSH_DISTANCE_MM = 0


class SafeZoneReturnController(materials_approach.MaterialsApproachController):
    """Material controller with a raise-then-push terminal sequence."""

    def __init__(self, *args, **kwargs):
        if not MIN_STANDOFF_MM <= CONFIGURED_STANDOFF_MM <= MAX_STANDOFF_MM:
            raise ValueError("safe-zone standoff is not configured")
        if not MIN_PUSH_DISTANCE_MM <= CONFIGURED_PUSH_DISTANCE_MM <= MAX_PUSH_DISTANCE_MM:
            raise ValueError("safe-zone push distance is not configured")
        kwargs["capture_box"] = True
        kwargs["target_name"] = SAFE_ZONE_MATERIAL_TARGET
        kwargs["capture_forward_offset_mm"] = CONFIGURED_PUSH_DISTANCE_MM
        super().__init__(*args, **kwargs)
        self.safe_zone_standoff_mm = CONFIGURED_STANDOFF_MM
        self.safe_zone_push_distance_mm = CONFIGURED_PUSH_DISTANCE_MM
        self.payload_released = False

    def _start_approach_plan(self, final_distance_mm: int, now: float) -> str:
        """Approach to the calibrated release point, then push exact distance."""
        if self.measured_depth_mm is None:
            self._fail("safe-zone return has no measured depth")
            return self.state
        expected_first_leg = max(
            0, self.measured_depth_mm - self.safe_zone_standoff_mm)
        if abs(int(final_distance_mm) - expected_first_leg) > materials_approach.APPROACH_DEADBAND_MM:
            self._fail("vision standoff does not match safe-zone return configuration")
            return self.state
        self.total_commanded_distance_mm = 0
        self.capture_final_distance_mm = self.safe_zone_push_distance_mm
        if expected_first_leg <= materials_approach.APPROACH_DEADBAND_MM:
            return self._begin_box_raise(now)
        return self._start_distance_action(expected_first_leg, now)

    def _finish_approach(self, now: float) -> str:
        """Raise before the push; finish parked without lowering the frame."""
        self._cancel()
        if self.distance_mm > materials_approach.APPROACH_DEADBAND_MM:
            physically_stopped = (
                self.motion_seen
                and self.settled_samples >= materials_approach.SETTLED_SAMPLES)
            if not physically_stopped:
                self._fail(
                    "safe-zone distance action lacks encoder stop confirmation")
                return self.state
        if not self.capture_box_prepared:
            return self._begin_box_raise(now)
        self.payload_released = True
        self.state = "complete"
        return self.state


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    parser.add_argument("--alignment-url",
                        default="http://127.0.0.1:8090/alignment.json")
    parser.add_argument("--standoff-mm", type=int)
    parser.add_argument("--push-distance-mm", type=int)
    parser.add_argument("--permit-motion", action="store_true")
    parser.add_argument("--diagnose", action="store_true")
    parser.add_argument("--diagnose-seconds", type=float, default=10.0)
    return parser.parse_args()


def build_materials_arguments(args):
    forwarded = [
        "safe_zone_return",
        "--gateway", str(args.gateway),
        "--alignment-url", args.alignment_url,
        "--target-name", SAFE_ZONE_MATERIAL_TARGET,
        "--depth-stop-request-file", str(STOP_REQUEST_FILE),
        "--depth-stop-ready-file", str(STOP_READY_FILE),
        "--depth-result-file", str(DEPTH_RESULT_FILE),
    ]
    if args.diagnose:
        forwarded.extend(("--diagnose", "--diagnose-seconds",
                          str(args.diagnose_seconds)))
        return forwarded
    if not args.permit_motion:
        raise SystemExit(
            "refusing motion: RESCUE_SAFE_ZONE_RETURN_ENABLED must be true")
    if args.standoff_mm is None or args.push_distance_mm is None:
        raise SystemExit(
            "refusing motion: configure both safe-zone standoff and push distance")
    if not MIN_STANDOFF_MM <= args.standoff_mm <= MAX_STANDOFF_MM:
        raise SystemExit("safe-zone standoff must be within 100..800 mm")
    if not MIN_PUSH_DISTANCE_MM <= args.push_distance_mm <= MAX_PUSH_DISTANCE_MM:
        raise SystemExit("safe-zone push distance must be within 21..200 mm")
    forwarded.extend((
        "--permit-motion",
        "--capture-box",
        "--capture-forward-offset-mm", str(args.push_distance_mm),
    ))
    return forwarded


def main():
    global CONFIGURED_STANDOFF_MM, CONFIGURED_PUSH_DISTANCE_MM
    args = parse_args()
    forwarded = build_materials_arguments(args)
    if args.diagnose:
        # Geometry values are never used for real motion in diagnosis, but the
        # specialised controller still needs internally consistent values.
        CONFIGURED_STANDOFF_MM = 300
        CONFIGURED_PUSH_DISTANCE_MM = 120
    else:
        CONFIGURED_STANDOFF_MM = int(args.standoff_mm)
        CONFIGURED_PUSH_DISTANCE_MM = int(args.push_distance_mm)
        materials_approach.BOX_RAISE_STANDOFF_MM = CONFIGURED_STANDOFF_MM
    materials_approach.MaterialsApproachController = SafeZoneReturnController
    sys.argv = forwarded
    return materials_approach.main()


if __name__ == "__main__":
    raise SystemExit(main())
