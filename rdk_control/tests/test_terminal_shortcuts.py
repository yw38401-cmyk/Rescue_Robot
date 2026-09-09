"""Static safety contract for the RDK terminal shortcut layer."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[2]
COMMAND = ROOT / "rdk_control" / "rescue-terminal"
ALIASES = ROOT / "rdk_control" / "rescue-terminal-aliases.sh"
INSTALLER = ROOT / "rdk_control" / "install-terminal-shortcuts.sh"


class TerminalShortcutTests(unittest.TestCase):
    def test_remote_mode_reuses_robot_mode(self):
        source = COMMAND.read_text(encoding="utf-8")
        self.assertIn('"$ROBOT_MODE" remote', source)
        self.assertNotIn("/dev/ttyS1", source)

    def test_camera_uses_managed_visual_service(self):
        source = COMMAND.read_text(encoding="utf-8")
        self.assertIn("rescue-triggered-depth-verify.service", source)
        self.assertIn('systemctl start "$CAMERA_SERVICE"', source)
        self.assertIn('systemctl stop "$CAMERA_SERVICE"', source)

    def test_existing_modes_are_only_started_through_robot_mode(self):
        source = COMMAND.read_text(encoding="utf-8")
        for phrase, mode in (
            ('"gamepad mode"', "gamepad"),
            ('"materials test"', "materials-approach"),
            ('"chassis test"', "chassis-test"),
            ('"servo test"', "servo-test"),
            ('"autonomous mode"', "autonomous"),
        ):
            self.assertIn(phrase, source)
            self.assertIn(f"start_mode {mode}", source)
        self.assertNotIn("run_mode.py", source)

    def test_stop_all_stops_motion_before_camera(self):
        source = COMMAND.read_text(encoding="utf-8")
        body = source.split("stop_all() {", 1)[1].split("}", 1)[0]
        self.assertLess(
            body.index('"$ROBOT_MODE" stop'),
            body.index('systemctl stop "$CAMERA_SERVICE"'),
        )

    def test_open_preserves_normal_system_open(self):
        source = ALIASES.read_text(encoding="utf-8")
        self.assertIn('if [[ "$#" -eq 1 && "$1" == "camera" ]]', source)
        self.assertIn('/usr/bin/open "$@"', source)
        self.assertIn('xdg-open "$@"', source)

    def test_all_requested_exact_phrases_have_shell_functions(self):
        source = ALIASES.read_text(encoding="utf-8")
        for function_name in (
                "remote", "gamepad", "materials", "chassis", "servo",
                "autonomous", "open", "close", "stop", "show", "restart"):
            self.assertIn(f"{function_name}() {{", source)

    def test_gateway_restart_stops_modes_first(self):
        source = COMMAND.read_text(encoding="utf-8")
        body = source.split("restart_gateway() {", 1)[1].split("}", 1)[0]
        self.assertLess(
            body.index('"$ROBOT_MODE" stop'),
            body.index("systemctl restart robot-gateway.service"),
        )

    def test_installer_is_idempotent_and_does_not_start_services(self):
        source = INSTALLER.read_text(encoding="utf-8")
        self.assertIn("grep -Fq '.rescue-terminal-aliases.sh'", source)
        self.assertNotIn("systemctl start", source)
        self.assertNotIn("systemctl restart", source)


if __name__ == "__main__":
    unittest.main()
