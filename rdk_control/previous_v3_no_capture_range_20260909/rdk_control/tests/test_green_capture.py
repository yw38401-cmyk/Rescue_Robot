import argparse
from pathlib import Path
import sys
import unittest

TEST_ROOT = Path(__file__).resolve().parents[1]
MODES = TEST_ROOT / "modes"
for path in (str(TEST_ROOT), str(MODES)):
    if path not in sys.path:
        sys.path.insert(0, path)

import green_capture
import materials_approach


class GreenCaptureTests(unittest.TestCase):
    def make_args(self, **overrides):
        values = {
            "gateway": Path("/tmp/test.sock"),
            "alignment_url": "http://127.0.0.1:8086/alignment.json",
            "permit_motion": True,
            "diagnose": False,
            "diagnose_seconds": 10.0,
        }
        values.update(overrides)
        return argparse.Namespace(**values)

    def test_real_run_is_fixed_to_capture_and_90_mm_offset(self):
        arguments = green_capture.build_materials_arguments(self.make_args())
        self.assertIn("--capture-box", arguments)
        self.assertIn("--initialize-box-normal", arguments)
        target_index = arguments.index("--target-name")
        self.assertEqual(arguments[target_index + 1], "ordinary_green_cube")
        offset_index = arguments.index("--capture-forward-offset-mm")
        self.assertEqual(arguments[offset_index + 1], "90")
        self.assertNotIn("--safe-zone-exit-b", arguments)
        self.assertNotIn("--safe-zone-exit-c", arguments)

    def test_motion_requires_explicit_permission(self):
        with self.assertRaisesRegex(SystemExit, "refusing motion"):
            green_capture.build_materials_arguments(
                self.make_args(permit_motion=False))

    def test_diagnose_never_forwards_motion_permission(self):
        arguments = green_capture.build_materials_arguments(
            self.make_args(diagnose=True))
        self.assertIn("--diagnose", arguments)
        self.assertNotIn("--permit-motion", arguments)
        self.assertNotIn("--capture-box", arguments)

    def test_controller_accepts_only_exact_green_class(self):
        class Gateway:
            def cancel(self):
                pass

        controller = materials_approach.MaterialsApproachController(
            Gateway(), target_name="ordinary_green_cube")
        now = 20.0
        base = {
            "observed_monotonic_s": now,
            "state": "aligned",
            "operation_mode": "search",
        }
        self.assertTrue(controller._fresh_target(
            {**base, "name": "ordinary_green_cube"}, now))
        self.assertFalse(controller._fresh_target(
            {**base, "name": "ordinary_fake_target"}, now))
        self.assertFalse(controller._fresh_target(
            {**base, "name": "casualty_orange_cuboid"}, now))

    def test_calibrated_servo_parameters_are_frozen(self):
        self.assertEqual(materials_approach.BOX_NORMAL_TARGET_DDEG, 1350)
        self.assertEqual(materials_approach.BOX_RAISE_TARGET_DDEG, 1600)
        self.assertEqual(materials_approach.BOX_CAPTURE_TARGET_DDEG, 1350)
        self.assertEqual(materials_approach.BOX_CAPTURE_RATE_DDEG_S, 100)
        self.assertEqual(materials_approach.BOX_RAISE_WAIT_S, 3.0)
        self.assertEqual(materials_approach.BOX_CAPTURE_WAIT_S, 3.0)

    def test_controller_prepares_135_degree_pose_before_search(self):
        class Gateway:
            def __init__(self):
                self.actuators = []

            def cancel(self):
                pass

            def send_actuator(self, *values):
                self.actuators.append(values)

        gateway = Gateway()
        controller = materials_approach.MaterialsApproachController(
            gateway,
            capture_box=True,
            initialize_box_normal=True,
            target_name="ordinary_green_cube",
        )
        ready = {
            "type": "stm32_status",
            "stm_state": 5,
            "status_flags": materials_approach.REQUIRED_STATUS_FLAGS,
            "fault_code": 0,
        }

        now = 1.0
        for _ in range(3):
            controller.step(
                {},
                [ready, {
                    "type": "odometry",
                    "left_speed_mm_s": 0,
                    "right_speed_mm_s": 0,
                }],
                now,
            )
            now += 0.05

        self.assertEqual(controller.state, "box_normalizing")
        self.assertEqual(
            gateway.actuators[-1],
            (materials_approach.BOX_ACTUATOR_ID, 1, 1350, 100),
        )

        now += materials_approach.BOX_CAPTURE_WAIT_S
        controller.step(
            {},
            [ready, {
                "type": "odometry",
                "left_speed_mm_s": 0,
                "right_speed_mm_s": 0,
            }],
            now,
        )
        self.assertEqual(controller.state, "searching")
        self.assertEqual(gateway.actuators[-1], (1, 0, 0, 0))


if __name__ == "__main__":
    unittest.main()
