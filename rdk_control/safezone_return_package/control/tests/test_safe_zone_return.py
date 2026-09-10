"""Host tests for the one-shot safe-zone return mode."""

from pathlib import Path
import sys
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "modes"))

import safe_zone_return as mode


class FakeGateway:
    def __init__(self):
        self.commands = []
        self.pivots = []
        self.distances = []
        self.actuators = []
        self.cancel_count = 0

    def send_command(self, linear, angular, deadman):
        self.commands.append((linear, angular, deadman))

    def send_pivot(self, direction, speed, deadman):
        self.pivots.append((direction, speed, deadman))

    def send_distance(self, motion_id, distance, speed):
        self.distances.append((motion_id, distance, speed))

    def send_actuator(self, actuator, control, target, rate):
        self.actuators.append((actuator, control, target, rate))

    def cancel(self):
        self.cancel_count += 1


class SafeZoneReturnTests(unittest.TestCase):
    def setUp(self):
        mode.CONFIGURED_STANDOFF_MM = 300
        mode.CONFIGURED_PUSH_DISTANCE_MM = 120

    def test_requires_motion_permission_and_both_calibrations(self):
        args = mode.parse_args.__globals__["argparse"].Namespace(
            gateway=Path("socket"), alignment_url="http://vision",
            standoff_mm=None, push_distance_mm=None,
            permit_motion=False, diagnose=False, diagnose_seconds=10.0)
        with self.assertRaises(SystemExit):
            mode.build_materials_arguments(args)
        args.permit_motion = True
        with self.assertRaises(SystemExit):
            mode.build_materials_arguments(args)

    def test_diagnosis_never_requests_motion_permission(self):
        args = mode.parse_args.__globals__["argparse"].Namespace(
            gateway=Path("socket"), alignment_url="http://vision",
            standoff_mm=None, push_distance_mm=None,
            permit_motion=False, diagnose=True, diagnose_seconds=5.0)
        forwarded = mode.build_materials_arguments(args)
        self.assertIn("--diagnose", forwarded)
        self.assertNotIn("--permit-motion", forwarded)

    def test_first_leg_uses_standoff_and_second_leg_is_exact_push(self):
        gateway = FakeGateway()
        ids = iter((10, 11))
        controller = mode.SafeZoneReturnController(
            gateway, motion_id_factory=lambda: next(ids))
        controller.measured_depth_mm = 800
        state = controller._start_approach_plan(500, 1.0)
        self.assertEqual(state, "approaching")
        self.assertEqual(gateway.distances[-1][0:2], (10, 500))
        controller.motion_seen = True
        controller.settled_samples = 3
        state = controller._finish_approach(2.0)
        self.assertEqual(state, "capture_raise_waiting_stop")
        self.assertEqual(controller.capture_final_distance_mm, 120)
        controller.capture_box_prepared = True
        state = controller._start_distance_action(120, 3.0)
        self.assertEqual(gateway.distances[-1][0:2], (11, 120))
        controller.motion_seen = True
        controller.settled_samples = 3
        state = controller._finish_approach(4.0)
        self.assertEqual(state, "complete")
        self.assertTrue(controller.payload_released)

    def test_standoff_contract_mismatch_faults_without_distance(self):
        gateway = FakeGateway()
        controller = mode.SafeZoneReturnController(
            gateway, motion_id_factory=lambda: 10)
        controller.measured_depth_mm = 800
        state = controller._start_approach_plan(400, 1.0)
        self.assertEqual(state, "fault")
        self.assertEqual(gateway.distances, [])

    def test_elapsed_deadline_cannot_replace_encoder_stop(self):
        gateway = FakeGateway()
        controller = mode.SafeZoneReturnController(
            gateway, motion_id_factory=lambda: 10)
        controller.measured_depth_mm = 800
        controller._start_approach_plan(500, 1.0)
        state = controller._finish_approach(20.0)
        self.assertEqual(state, "fault")
        self.assertIn("encoder stop confirmation", controller.failure)
        self.assertEqual(gateway.actuators, [])

    def test_packaged_runner_refuses_motion_without_permission(self):
        result = subprocess.run(
            [sys.executable, "-B", str(ROOT.parent / "run_control.py")],
            capture_output=True, text=True, timeout=10)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("refusing motion", result.stderr)


if __name__ == "__main__":
    unittest.main()
