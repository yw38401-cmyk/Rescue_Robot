"""Host regression tests for the independent safe-zone result contract."""

from __future__ import annotations

import ast
from pathlib import Path
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
MATERIALS_SCRIPT = (
    ROOT / "rdk_vision" / "materials_alignment"
    / "ordinary_core_nearest_align_web.py"
)
TRIGGERED_SCRIPT = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "ordinary_core_nearest_align_web.py"
)
TRIGGERED_LAUNCHER = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "start_ordinary_core_triggered_depth.sh"
)


def extract_track_helpers(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    wanted = {"box_iou_xyxy", "update_safe_zone_track"}
    helpers = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name in wanted
    ]
    if {node.name for node in helpers} != wanted:
        raise AssertionError(f"safe-zone tracking helpers missing from {path}")
    module = ast.Module(body=helpers, type_ignores=[])
    ast.fix_missing_locations(module)
    namespace: dict[str, object] = {}
    exec(compile(module, str(path), "exec"), namespace)
    return namespace["update_safe_zone_track"]


def extract_nms_helpers(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    wanted = {"nms", "safe_zone_nms"}
    helpers = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name in wanted
    ]
    if {node.name for node in helpers} != wanted:
        raise AssertionError(f"safe-zone NMS helpers missing from {path}")
    module = ast.Module(body=helpers, type_ignores=[])
    ast.fix_missing_locations(module)
    namespace: dict[str, object] = {"np": np}
    exec(compile(module, str(path), "exec"), namespace)
    return namespace["safe_zone_nms"]


class SafeZoneContractTests(unittest.TestCase):
    def setUp(self):
        self.update_track = extract_track_helpers(MATERIALS_SCRIPT)
        self.safe_zone_nms = extract_nms_helpers(MATERIALS_SCRIPT)

    def test_safe_zone_nms_keeps_only_class_three_above_threshold(self):
        boxes = np.asarray(
            [
                [0.0, 0.0, 100.0, 100.0],
                [2.0, 2.0, 102.0, 102.0],
                [200.0, 50.0, 260.0, 110.0],
                [300.0, 60.0, 360.0, 120.0],
            ],
            dtype=np.float32,
        )
        scores = np.asarray([0.90, 0.80, 0.95, 0.20], dtype=np.float32)
        class_ids = np.asarray([3, 3, 1, 3], dtype=np.int64)

        selected = self.safe_zone_nms(
            boxes, scores, class_ids, 0.25, 0.45, 10)

        self.assertEqual(selected.tolist(), [0])

    def test_requires_consecutive_matching_frames(self):
        box = (100, 80, 300, 240)
        tracked, count, missed, overlap, stable, held = self.update_track(
            None, 0, 0, box, 3, 0.30, 5)
        self.assertEqual(tracked, box)
        self.assertEqual(count, 1)
        self.assertEqual(missed, 0)
        self.assertEqual(overlap, 0.0)
        self.assertFalse(stable)
        self.assertFalse(held)

        tracked, count, missed, overlap, stable, held = self.update_track(
            tracked, count, missed, (104, 82, 304, 242), 3, 0.30, 5)
        self.assertEqual(count, 2)
        self.assertEqual(missed, 0)
        self.assertGreater(overlap, 0.90)
        self.assertFalse(stable)
        self.assertFalse(held)

        tracked, count, missed, _overlap, stable, held = self.update_track(
            tracked, count, missed, (108, 84, 308, 244), 3, 0.30, 5)
        self.assertEqual(count, 3)
        self.assertEqual(missed, 0)
        self.assertTrue(stable)
        self.assertFalse(held)

    def test_different_zone_restarts_confirmation(self):
        tracked, count, missed, _overlap, stable, held = self.update_track(
            (10, 10, 110, 110), 4, 0,
            (400, 200, 500, 300), 3, 0.30, 5)
        self.assertEqual(tracked, (400, 200, 500, 300))
        self.assertEqual(count, 1)
        self.assertEqual(missed, 0)
        self.assertFalse(stable)
        self.assertFalse(held)

    def test_stable_result_tolerates_bounded_missing_frames(self):
        box = (10, 10, 110, 110)
        tracked, count, missed, overlap, stable, held = self.update_track(
            box, 4, 0, None, 3, 0.30, 5)
        self.assertEqual(tracked, box)
        self.assertEqual(count, 4)
        self.assertEqual(missed, 1)
        self.assertEqual(overlap, 0.0)
        self.assertTrue(stable)
        self.assertTrue(held)

        for expected_missed in range(2, 6):
            tracked, count, missed, overlap, stable, held = self.update_track(
                tracked, count, missed, None, 3, 0.30, 5)
            self.assertEqual(tracked, box)
            self.assertEqual(count, 4)
            self.assertEqual(missed, expected_missed)
            self.assertEqual(overlap, 0.0)
            self.assertTrue(stable)
            self.assertTrue(held)

        tracked, count, missed, overlap, stable, held = self.update_track(
            tracked, count, missed, None, 3, 0.30, 5)
        self.assertIsNone(tracked)
        self.assertEqual(count, 0)
        self.assertEqual(missed, 0)
        self.assertEqual(overlap, 0.0)
        self.assertFalse(stable)
        self.assertFalse(held)

    def test_candidate_missing_frame_still_fails_closed(self):
        tracked, count, missed, overlap, stable, held = self.update_track(
            (10, 10, 110, 110), 2, 0, None, 3, 0.30, 5)
        self.assertIsNone(tracked)
        self.assertEqual(count, 0)
        self.assertEqual(missed, 0)
        self.assertEqual(overlap, 0.0)
        self.assertFalse(stable)
        self.assertFalse(held)

    def test_reacquisition_clears_missed_frame_counter(self):
        tracked, count, missed, _overlap, stable, held = self.update_track(
            (10, 10, 110, 110), 4, 2,
            (12, 11, 112, 111), 3, 0.30, 5)
        self.assertEqual(count, 5)
        self.assertEqual(missed, 0)
        self.assertTrue(stable)
        self.assertFalse(held)

    def test_http_contract_is_independent_from_material_target(self):
        source = MATERIALS_SCRIPT.read_text(encoding="utf-8")
        self.assertIn('self.path == "/safe-zone.json"', source)
        self.assertIn('"observed_monotonic_s": float(now)', source)
        self.assertIn('"observation_sequence": int(self.completed_frames + 1)', source)
        self.assertIn("material_indices = np.flatnonzero(class_ids != 3)", source)
        self.assertIn("safe_zone_selected = safe_zone_nms(", source)
        self.assertIn('"partition_method": "projective_geometry_required"', source)
        self.assertIn('"partition_configured": False', source)
        self.assertIn('"partition_state": (', source)
        self.assertIn('"geometry_unverified"', source)
        self.assertIn('"zone_order_configured": (', source)
        self.assertNotIn('build_safe_zone_partitions(', source)
        self.assertNotIn('"divider_x_px":', source)
        self.assertNotIn('"material_zone": self.describe_safe_subzone(', source)
        self.assertNotIn('"casualty_zone": self.describe_safe_subzone(', source)
        self.assertIn('"--safe-zone-material-side"', source)
        self.assertIn('"--safe-zone-lost-frames"', source)
        self.assertIn('"held_during_dropout": bool(held_during_dropout)', source)
        self.assertIn('default="left"', source)

    def test_runtime_copies_are_identical(self):
        self.assertEqual(
            MATERIALS_SCRIPT.read_bytes(), TRIGGERED_SCRIPT.read_bytes())

    def test_triggered_launcher_passes_safe_zone_contract_parameters(self):
        source = TRIGGERED_LAUNCHER.read_text(encoding="utf-8")
        self.assertIn('SAFE_ZONE_MATERIAL_SIDE="${SAFE_ZONE_MATERIAL_SIDE:-left}"', source)
        self.assertIn('SAFE_ZONE_LOST_FRAMES="${SAFE_ZONE_LOST_FRAMES:-5}"', source)
        self.assertEqual(source.count('--safe-zone-lost-frames "$SAFE_ZONE_LOST_FRAMES"'), 2)
        self.assertEqual(source.count('--safe-zone-material-side "$SAFE_ZONE_MATERIAL_SIDE"'), 2)


if __name__ == "__main__":
    unittest.main()
