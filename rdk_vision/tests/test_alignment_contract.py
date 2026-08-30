"""Regression checks for the visual-to-motion JSON contract.

The production vision module imports ROS and RDK-only libraries, so these host
tests extract only the small metadata helper from its syntax tree.  This keeps
the contract test runnable on Windows without pretending to execute BPU code.
"""

from __future__ import annotations

import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[2]
MATERIALS_SCRIPT = (
    ROOT / "rdk_vision" / "materials_alignment"
    / "ordinary_core_nearest_align_web.py"
)
TRIGGERED_SCRIPT = (
    ROOT / "rdk_vision" / "triggered_depth_runtime"
    / "ordinary_core_nearest_align_web.py"
)


def extract_contract_helper(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == "Yolov5CameraNode":
            for member in node.body:
                if (
                        isinstance(member, ast.FunctionDef)
                        and member.name == "add_control_contract"):
                    module = ast.Module(body=[member], type_ignores=[])
                    ast.fix_missing_locations(module)
                    namespace: dict[str, object] = {}
                    exec(compile(module, str(path), "exec"), namespace)
                    return namespace["add_control_contract"]
    raise AssertionError(f"control contract helper missing from {path}")


class AlignmentContractTests(unittest.TestCase):
    def test_runtime_copies_are_identical(self):
        self.assertEqual(
            MATERIALS_SCRIPT.read_bytes(), TRIGGERED_SCRIPT.read_bytes())

    def test_contract_publishes_freshness_sequence_and_standoff(self):
        helper = extract_contract_helper(MATERIALS_SCRIPT)
        owner = SimpleNamespace(
            completed_frames=41,
            args=SimpleNamespace(
                near_cm=30.0,
                align_box_inside_ratio=0.90,
            ),
        )
        alignment = {"state": "right"}

        returned = helper(owner, alignment, 123.25)

        self.assertIs(returned, alignment)
        self.assertEqual(alignment["observation_sequence"], 42)
        self.assertEqual(alignment["observed_monotonic_s"], 123.25)
        self.assertEqual(alignment["standoff_mm"], 300)
        self.assertEqual(alignment["required_box_inside_ratio"], 0.90)

    def test_alignment_requires_configured_box_coverage(self):
        source = MATERIALS_SCRIPT.read_text(encoding="utf-8")
        self.assertIn('"--align-box-inside-ratio"', source)
        self.assertEqual(
            source.count(
                "box_inside_ratio >= self.args.align_box_inside_ratio"),
            2,
        )


if __name__ == "__main__":
    unittest.main()
