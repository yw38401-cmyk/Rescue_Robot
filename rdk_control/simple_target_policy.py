"""Simple competition target rule: first capture green, then green or orange.

The four YOLO class names are fixed by the new model.  This module only decides
which detection may enter search/alignment/capture.  It does not open the
gateway and does not generate chassis commands.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Iterable


ORDINARY_GREEN = "ordinary_green_cube"
CORE_BLACK = "core_black_triangular_pyramid"
HAZARD_LIGHTBLUE = "hazard_lightblue_cube"
CASUALTY_ORANGE = "casualty_orange_cuboid"

MODEL_CLASS_NAMES = (
    ORDINARY_GREEN,
    CORE_BLACK,
    HAZARD_LIGHTBLUE,
    CASUALTY_ORANGE,
)

MINIMUM_CONTROL_SCORE = 0.60


@dataclass(frozen=True)
class TargetDecision:
    state: str
    target: dict[str, Any] | None
    reason: str


class SimpleTargetPolicy:
    """Remember only whether the mandatory first green capture is complete."""

    def __init__(self, first_green_captured: bool = False) -> None:
        self.first_green_captured = bool(first_green_captured)
        self.completed_captures = 1 if self.first_green_captured else 0

    def allowed_names(self) -> tuple[str, ...]:
        if not self.first_green_captured:
            return (ORDINARY_GREEN,)
        return (ORDINARY_GREEN, CASUALTY_ORANGE)

    def record_capture(self, target_name: str) -> None:
        """Advance only after the capture mechanism confirms completion."""

        if target_name not in (ORDINARY_GREEN, CASUALTY_ORANGE):
            raise ValueError("black and light-blue targets can never be captured")
        if not self.first_green_captured and target_name != ORDINARY_GREEN:
            raise ValueError("the first captured target must be green")
        self.completed_captures += 1
        if target_name == ORDINARY_GREEN:
            self.first_green_captured = True

    def choose_target(
            self,
            detections: Iterable[dict[str, Any]],
            minimum_score: float = MINIMUM_CONTROL_SCORE) -> TargetDecision:
        """Choose the closest-to-centre allowed detection.

        The current visual layer uses ``center_inside_corridor`` and
        ``axis_error``.  The older ``inside_center_corridor`` and ``error_px``
        spellings remain accepted so this small policy can also consume saved
        diagnostic samples.  A central light-blue target blocks motion; a side
        light-blue detection is displayed and ignored.  Black is always ignored.
        """

        if not 0.0 <= minimum_score <= 1.0:
            raise ValueError("minimum score must be within 0..1")

        allowed = set(self.allowed_names())
        candidates: list[dict[str, Any]] = []

        for detection in detections:
            if not isinstance(detection, dict):
                continue
            name = str(detection.get("name", ""))
            score = _finite_float(detection.get("score"))
            if score is None or score < minimum_score:
                continue

            if name == HAZARD_LIGHTBLUE:
                inside_corridor = detection.get("center_inside_corridor")
                if inside_corridor is None:
                    inside_corridor = detection.get("inside_center_corridor")
                if inside_corridor is True:
                    return TargetDecision(
                        state="hazard_rejected",
                        target=None,
                        reason="light-blue hazard is inside the vehicle corridor",
                    )
                continue

            if name == CORE_BLACK:
                continue
            if name not in allowed:
                continue

            axis_error = detection.get("axis_error")
            if axis_error is None:
                axis_error = detection.get("error_px")
            if _finite_float(axis_error) is None:
                continue
            candidate = dict(detection)
            candidate["axis_error"] = float(axis_error)
            candidates.append(candidate)

        if not candidates:
            expected = "green" if not self.first_green_captured else "green or orange"
            return TargetDecision(
                state="waiting",
                target=None,
                reason=f"no eligible {expected} target",
            )

        selected = min(
            candidates,
            key=lambda item: (
                abs(float(item["axis_error"])),
                -float(item["score"]),
            ),
        )
        return TargetDecision(
            state="target_selected",
            target=selected,
            reason=f"selected allowed target {selected['name']}",
        )


def _finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(result):
        return None
    return result
