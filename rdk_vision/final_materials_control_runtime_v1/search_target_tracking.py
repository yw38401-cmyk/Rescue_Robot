"""Pure helpers for safe SEARCH target acquisition and lock matching."""

from __future__ import annotations

import math


LOCK_CENTER_DISTANCE_RATIO_MAX = 0.75
LOCK_AREA_SIMILARITY_MIN = 0.35


def _box_geometry(box):
    x1, y1, x2, y2 = box
    width = max(1.0, float(x2) - float(x1))
    height = max(1.0, float(y2) - float(y1))
    center_x = (float(x1) + float(x2)) * 0.5
    center_y = (float(y1) + float(y2)) * 0.5
    return center_x, center_y, width, height


def _motion_metrics(lock_box, candidate_box):
    lock_x, lock_y, lock_width, lock_height = _box_geometry(lock_box)
    new_x, new_y, new_width, new_height = _box_geometry(candidate_box)

    center_distance = math.hypot(new_x - lock_x, new_y - lock_y)
    reference_diagonal = max(
        math.hypot(lock_width, lock_height),
        math.hypot(new_width, new_height),
    )
    center_distance_ratio = center_distance / reference_diagonal

    lock_area = lock_width * lock_height
    new_area = new_width * new_height
    area_similarity = min(lock_area, new_area) / max(lock_area, new_area)
    return center_distance_ratio, area_similarity


def choose_locked_candidate(candidates, lock_box, minimum_iou):
    """Select a same-class detection without allowing an unbounded lock jump."""
    if not candidates:
        return None, "missing"

    by_iou = sorted(
        candidates,
        key=lambda item: (float(item["overlap"]), float(item["score"])),
        reverse=True,
    )
    if float(by_iou[0]["overlap"]) >= float(minimum_iou):
        return by_iou[0], "iou"

    bounded = []
    for candidate in candidates:
        distance_ratio, area_similarity = _motion_metrics(
            lock_box, candidate["box"]
        )
        if distance_ratio > LOCK_CENTER_DISTANCE_RATIO_MAX:
            continue
        if area_similarity < LOCK_AREA_SIMILARITY_MIN:
            continue
        bounded.append((distance_ratio, candidate))

    if not bounded:
        return None, "out_of_bounds"

    bounded.sort(
        key=lambda item: (
            item[0],
            -float(item[1]["overlap"]),
            -float(item[1]["score"]),
        )
    )
    return bounded[0][1], "center_motion"


def filter_acquisition_candidates(candidates, requested_prefix):
    """Apply the configured class prefix and always reject the blue hazard."""
    prefix = str(requested_prefix or "").strip()
    eligible = []
    for candidate in candidates:
        if int(candidate["class_id"]) == 2:
            continue
        if prefix and not str(candidate["name"]).startswith(prefix):
            continue
        eligible.append(candidate)
    return eligible
