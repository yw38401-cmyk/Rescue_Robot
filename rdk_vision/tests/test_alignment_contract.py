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


def extract_top_level_function(path: Path, function_name: str):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == function_name:
            module = ast.Module(body=[node], type_ignores=[])
            ast.fix_missing_locations(module)
            namespace: dict[str, object] = {}
            exec(compile(module, str(path), "exec"), namespace)
            return namespace[function_name]
    raise AssertionError(f"helper {function_name} missing from {path}")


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

    def test_optional_prefix_filter_keeps_only_requested_material(self):
        helper = extract_top_level_function(
            MATERIALS_SCRIPT, "filter_targets_by_name_prefix")
        targets = [
            {"name": "ordinary_green_cube"},
            {"name": "casualty_orange_cuboid"},
            {"name": "core_black_triangular_pyramid"},
        ]

        self.assertEqual(
            helper(targets, "ordinary_"),
            [{"name": "ordinary_green_cube"}],
        )
        self.assertEqual(helper(targets, ""), targets)

    def test_search_alignment_exposes_color_diagnosis(self):
        source = MATERIALS_SCRIPT.read_text(encoding="utf-8")
        self.assertIn('"model_name": nearest.get("model_name", "")', source)
        self.assertIn(
            '"detected_color": nearest.get("detected_color", "")',
            source,
        )
        self.assertIn(
            '"color_ratios": dict(nearest.get("color_ratios", {}))',
            source,
        )

    def test_green_model_breaks_only_close_green_lightblue_tie(self):
        helper = extract_top_level_function(
            MATERIALS_SCRIPT, "choose_validated_color")
        helper.__globals__.update({
            "GREEN_MIN_RATIO": 0.18,
            "LIGHTBLUE_MIN_RATIO": 0.18,
            "BLACK_MIN_RATIO": 0.25,
            "ORANGE_MIN_RATIO": 0.18,
            "COLOR_DOMINANCE_RATIO": 1.35,
            "ORDINARY_GREEN_NEAR_TIE_RATIO": 0.90,
        })
        observed_green = {
            "green": 0.359375,
            "lightblue": 0.375,
            "black": 0.765625,
            "orange": 0.0,
        }
        self.assertEqual(
            helper(observed_green, "ordinary_green_cube"), "green")
        self.assertEqual(helper(observed_green, ""), "black")

        clear_lightblue = dict(
            green=0.20, lightblue=0.40, black=0.50, orange=0.0)
        self.assertEqual(
            helper(clear_lightblue, "ordinary_green_cube"), "lightblue")

        true_black = dict(
            green=0.05, lightblue=0.03, black=0.80, orange=0.0)
        self.assertEqual(
            helper(true_black, "ordinary_green_cube"), "black")


if __name__ == "__main__":
    unittest.main()
