"""Host regressions for SEARCH identity handoff into gated DEPTH."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import time
import unittest


ROOT = Path(__file__).resolve().parents[2]
APP = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "ordinary_core_nearest_align_web.py"
)
CAPTURE = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "capture_target_lock.py"
)
SNAPSHOT = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "depth_snapshot_client.py"
)
SUPERVISOR = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "start_ordinary_core_triggered_depth.sh"
)


def extract_functions(path, names):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    members = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name in names
    ]
    module = ast.Module(body=members, type_ignores=[])
    ast.fix_missing_locations(module)
    namespace = {
        "json": json,
        "math": math,
        "Path": Path,
        "time": time,
    }
    exec(compile(module, str(path), "exec"), namespace)
    return namespace


def load_capture_module():
    spec = importlib.util.spec_from_file_location("capture_target_lock", CAPTURE)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class TargetLockTests(unittest.TestCase):
    def test_capture_requires_fresh_aligned_named_target(self):
        capture = load_capture_module()
        alignment = {
            "aligned": True,
            "name": "ordinary_green_cube",
            "observation_sequence": 42,
            "observed_monotonic_s": 99.8,
        }
        target = capture.build_target_lock(alignment, 100.0, 1.0)
        self.assertEqual(target["name"], "ordinary_green_cube")
        self.assertEqual(target["observation_sequence"], 42)
        self.assertEqual(target["captured_monotonic_s"], 100.0)
        with self.assertRaises(ValueError):
            capture.build_target_lock({**alignment, "aligned": False}, 100.0, 1.0)
        with self.assertRaises(ValueError):
            capture.build_target_lock(alignment, 101.0, 0.5)

    def test_depth_accepts_exactly_one_identity_match(self):
        helpers = extract_functions(
            APP,
            {"select_locked_depth_target"},
        )
        select = helpers["select_locked_depth_target"]
        expected = {"name": "ordinary_green_cube"}
        target = {"name": "ordinary_green_cube", "range": 0.7}
        other = {"name": "casualty_orange_cuboid", "range": 0.4}
        selected, count = select([other, target], expected)
        self.assertIs(selected, target)
        self.assertEqual(count, 1)
        duplicate_off_axis = {
            **target,
            "range": 0.5,
            "center_inside_corridor": False,
            "axis_error_px": 120.0,
        }
        aligned_target = {
            **target,
            "center_inside_corridor": True,
            "axis_error_px": 4.0,
        }
        selected, count = select(
            [duplicate_off_axis, aligned_target], expected)
        self.assertIs(selected, aligned_target)
        self.assertEqual(count, 2)
        self.assertEqual(
            select([duplicate_off_axis, dict(duplicate_off_axis)], expected),
            (None, 2),
        )
        self.assertEqual(select([other], expected), (None, 0))

        rectified_target = {
            "name": "ordinary_green_cube_color_unknown",
            "model_name": "ordinary_green_cube",
            "range": 0.7,
        }
        selected, count = select([rectified_target], expected)
        self.assertIs(selected, rectified_target)
        self.assertEqual(count, 1)

    def test_target_lock_file_must_be_fresh(self):
        helpers = extract_functions(APP, {"load_expected_target"})
        load = helpers["load_expected_target"]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "target.json"
            path.write_text(
                json.dumps(
                    {
                        "name": "ordinary_green_cube",
                        "observation_sequence": 9,
                        "captured_monotonic_s": 20.0,
                    }
                ),
                encoding="utf-8",
            )
            self.assertIsNotNone(load(path, 10.0, 25.0))
            self.assertIsNone(load(path, 2.0, 25.0))

    def test_supervisor_and_snapshot_require_lock(self):
        supervisor = SUPERVISOR.read_text(encoding="utf-8")
        snapshot = SNAPSHOT.read_text(encoding="utf-8")
        self.assertIn("capture_search_target_lock", supervisor)
        self.assertIn('--expected-target-file "$TARGET_LOCK_FILE"', supervisor)
        self.assertIn(
            '--model "$MODEL" --score "$SEARCH_ACQUIRE_SCORE"',
            supervisor,
        )
        self.assertIn("--require-target-lock", supervisor)
        self.assertIn('latest.get("target_lock_matched") is True', snapshot)


if __name__ == "__main__":
    unittest.main()
