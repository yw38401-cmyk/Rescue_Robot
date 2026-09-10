#!/usr/bin/env python3
"""Load, validate and atomically save the four-point capture range."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any


SCHEMA_VERSION = 1
POINT_ORDER = ("top_left", "top_right", "bottom_right", "bottom_left")
COORDINATE_SPACE = "normalized_single_left_search_640x544"
FRAME_WIDTH = 640
FRAME_HEIGHT = 544
MIN_AREA = 0.0025
MIN_EDGE_LENGTH = 0.02


def default_capture_config() -> dict[str, Any]:
    """Return a visible placeholder; calibrated=false prevents control use."""
    return {
        "schema_version": SCHEMA_VERSION,
        "coordinate_space": COORDINATE_SPACE,
        "calibrated": False,
        "frame_width": FRAME_WIDTH,
        "frame_height": FRAME_HEIGHT,
        "point_order": list(POINT_ORDER),
        "points": [
            {"x": 0.40, "y": 0.42},
            {"x": 0.60, "y": 0.42},
            {"x": 0.76, "y": 0.94},
            {"x": 0.24, "y": 0.94},
        ],
    }


def _cross(first: dict[str, float], second: dict[str, float],
           third: dict[str, float]) -> float:
    first_edge_x = second["x"] - first["x"]
    first_edge_y = second["y"] - first["y"]
    second_edge_x = third["x"] - second["x"]
    second_edge_y = third["y"] - second["y"]
    return first_edge_x * second_edge_y - first_edge_y * second_edge_x


def _polygon_area(points: list[dict[str, float]]) -> float:
    doubled_area = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        doubled_area += point["x"] * following["y"]
        doubled_area -= following["x"] * point["y"]
    return doubled_area / 2.0


def validate_capture_config(values: Any,
                            require_calibrated: bool = False) -> dict[str, Any]:
    if not isinstance(values, dict):
        raise ValueError("capture-range config must be a JSON object")
    if int(values.get("schema_version", 0)) != SCHEMA_VERSION:
        raise ValueError(f"capture-range schema_version must be {SCHEMA_VERSION}")
    if values.get("coordinate_space") != COORDINATE_SPACE:
        raise ValueError(f"coordinate_space must be {COORDINATE_SPACE}")
    if tuple(values.get("point_order", ())) != POINT_ORDER:
        raise ValueError("point_order must be top_left, top_right, bottom_right, bottom_left")

    calibrated = values.get("calibrated")
    if not isinstance(calibrated, bool):
        raise ValueError("calibrated must be a boolean")
    if require_calibrated and not calibrated:
        raise ValueError("capture range has not been calibrated")

    width = int(values.get("frame_width", 0))
    height = int(values.get("frame_height", 0))
    if width != FRAME_WIDTH or height != FRAME_HEIGHT:
        raise ValueError(
            f"capture-range frame must be {FRAME_WIDTH}x{FRAME_HEIGHT}, "
            f"got {width}x{height}"
        )

    raw_points = values.get("points")
    if not isinstance(raw_points, list) or len(raw_points) != 4:
        raise ValueError("capture range must contain exactly four points")
    points = []
    for raw_point in raw_points:
        if not isinstance(raw_point, dict):
            raise ValueError("each capture-range point must be an object")
        x = float(raw_point.get("x", float("nan")))
        y = float(raw_point.get("y", float("nan")))
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("capture-range coordinates must be finite")
        if not 0.0 <= x <= 1.0 or not 0.0 <= y <= 1.0:
            raise ValueError("capture-range coordinates must be within [0, 1]")
        points.append({"x": x, "y": y})

    if abs(_polygon_area(points)) < MIN_AREA:
        raise ValueError("capture-range polygon is too small")
    cross_sign = 0
    for index, point in enumerate(points):
        following = points[(index + 1) % 4]
        edge_length = math.hypot(
            following["x"] - point["x"],
            following["y"] - point["y"],
        )
        if edge_length < MIN_EDGE_LENGTH:
            raise ValueError("capture-range polygon edge is too short")
        cross = _cross(point, following, points[(index + 2) % 4])
        if abs(cross) < 1e-6:
            raise ValueError("capture-range polygon contains collinear corners")
        current_sign = 1 if cross > 0.0 else -1
        if cross_sign == 0:
            cross_sign = current_sign
        elif current_sign != cross_sign:
            raise ValueError("capture-range polygon must be convex and non-crossing")

    top_y = (points[0]["y"] + points[1]["y"]) / 2.0
    bottom_y = (points[2]["y"] + points[3]["y"]) / 2.0
    left_x = (points[0]["x"] + points[3]["x"]) / 2.0
    right_x = (points[1]["x"] + points[2]["x"]) / 2.0
    if top_y >= bottom_y:
        raise ValueError("top capture-range corners must be above bottom corners")
    if left_x >= right_x:
        raise ValueError("left capture-range corners must be left of right corners")

    return {
        "schema_version": SCHEMA_VERSION,
        "coordinate_space": COORDINATE_SPACE,
        "calibrated": calibrated,
        "frame_width": width,
        "frame_height": height,
        "point_order": list(POINT_ORDER),
        "points": points,
    }


def load_capture_config(path: str | Path,
                        allow_missing: bool = False) -> tuple[Path, dict[str, Any] | None]:
    config_path = Path(path).expanduser().resolve()
    if not config_path.exists():
        if allow_missing:
            return config_path, None
        raise FileNotFoundError(config_path)
    values = json.loads(config_path.read_text(encoding="utf-8"))
    return config_path, validate_capture_config(values)


def save_capture_config(path: str | Path, values: Any) -> dict[str, Any]:
    config = validate_capture_config(values, require_calibrated=True)
    config_path = Path(path).expanduser().resolve()
    config_path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = config_path.with_suffix(config_path.suffix + ".tmp")
    temporary_path.write_text(
        json.dumps(config, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary_path, config_path)
    return config


def capture_polygon_pixels(config: dict[str, Any], width: int,
                           height: int) -> list[list[float]]:
    validated = validate_capture_config(config, require_calibrated=True)
    return [
        [point["x"] * float(width), point["y"] * float(height)]
        for point in validated["points"]
    ]
