#!/usr/bin/env python3
"""Pure helpers for continuous nearest-target selection."""

import math


def select_nearest_valid_targets(targets, limit):
    """Return up to ``limit`` targets ordered by finite positive range."""
    if limit < 1:
        raise ValueError("limit must be positive")
    valid_targets = []
    for target in targets:
        target_range = target.get("range")
        if target_range is None:
            continue
        target_range = float(target_range)
        if not math.isfinite(target_range) or target_range <= 0.0:
            continue
        valid_targets.append(target)
    valid_targets.sort(key=lambda item: float(item["range"]))
    return valid_targets[:limit]
