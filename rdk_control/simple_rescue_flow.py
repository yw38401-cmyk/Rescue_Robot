"""Straight-line rescue mission flow without a general state machine.

This module deliberately contains only the competition sequence and one small
piece of memory: whether the first green payload has been captured.  Hardware
details stay behind ``MissionActions`` so incomplete safe-zone navigation can
never be replaced by an unreviewed timed drive in this high-level flow.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from simple_target_policy import SimpleTargetPolicy


@dataclass(frozen=True)
class SimpleMissionConfig:
    """The number of payloads is explicit because the field value is not frozen."""

    delivery_count: int

    def __post_init__(self) -> None:
        if not 1 <= self.delivery_count <= 20:
            raise ValueError("delivery_count must be within 1..20")


@dataclass(frozen=True)
class SimpleMissionResult:
    delivered_targets: tuple[str, ...]
    first_green_captured: bool


class MissionActions(Protocol):
    """Concrete, safety-checked actions required by the sequential flow.

    ``capture_next_target`` may return only after SEARCH, alignment, DEPTH,
    the two approach segments and the 160->135 degree enclosure have all
    completed.  ``enter_safe_zone`` may return only after the chassis has
    stopped inside the safe zone.  Implementations must raise on any target
    loss, hazard, timeout, thermal, link, voltage, IMU or chassis fault.
    """

    def stop_chassis(self) -> None:
        ...

    def set_box_normal(self) -> None:
        """Set PC0 to the calibrated 135-degree normal position."""
        ...

    def leave_safe_zone(self) -> None:
        ...

    def capture_next_target(self, policy: SimpleTargetPolicy) -> str:
        """Return the model name only after physical capture has completed."""
        ...

    def enter_safe_zone(self) -> None:
        ...

    def release_payload(self) -> None:
        """Stop, raise PC0 to 160 degrees, and release/push the payload."""
        ...

    def disable_box_output(self) -> None:
        ...


class SimpleRescueFlow:
    """Run the fixed contest sequence using ordinary sequential Python."""

    def __init__(self, actions: MissionActions,
                 config: SimpleMissionConfig) -> None:
        self.actions = actions
        self.config = config
        self.policy = SimpleTargetPolicy()

    def run(self) -> SimpleMissionResult:
        delivered: list[str] = []

        try:
            # Start from a known stopped chassis and the calibrated normal box.
            self.actions.stop_chassis()
            self.actions.set_box_normal()
            self.actions.leave_safe_zone()

            for delivery_index in range(self.config.delivery_count):
                target_name = self.actions.capture_next_target(self.policy)

                # This validation and flag update happen only after the action
                # adapter has confirmed the complete 160->135 enclosure.
                self.policy.record_capture(target_name)

                self.actions.enter_safe_zone()
                self.actions.stop_chassis()
                self.actions.release_payload()
                delivered.append(target_name)

                last_delivery = (
                    delivery_index + 1 == self.config.delivery_count
                )
                if last_delivery:
                    break

                # Leave with the box raised so the deposited payload is not
                # caught again.  Return to 135 degrees only after exiting.
                self.actions.leave_safe_zone()
                self.actions.set_box_normal()

            self.actions.stop_chassis()
            self.actions.disable_box_output()
            return SimpleMissionResult(
                delivered_targets=tuple(delivered),
                first_green_captured=self.policy.first_green_captured,
            )
        except Exception:
            # Failure never advances to another target.  Default to stopped
            # chassis and remove both continuous servo drive and holding pulse.
            try:
                self.actions.stop_chassis()
            finally:
                self.actions.disable_box_output()
            raise
