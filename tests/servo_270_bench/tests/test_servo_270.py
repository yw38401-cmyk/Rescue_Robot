from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / "stm32_firmware/Core/Inc/servo_test.h").read_text(encoding="utf-8")
SOURCE = (ROOT / "stm32_firmware/Core/Src/servo_test.c").read_text(encoding="utf-8")


def macro(name: str) -> int:
    match = re.search(rf"^#define\s+{name}\s+(\d+)U", HEADER, re.MULTILINE)
    if match is None:
        raise AssertionError(f"missing integer macro {name}")
    return int(match.group(1))


class Servo270StaticTest(unittest.TestCase):
    def test_user_supplied_pulse_mapping(self):
        self.assertEqual(macro("SERVO_TEST_MIN_PULSE_US"), 500)
        self.assertEqual(macro("SERVO_TEST_CENTER_PULSE_US"), 1500)
        self.assertEqual(macro("SERVO_TEST_MAX_PULSE_US"), 2500)
        self.assertEqual((1500 - 500) * 135, 135000)
        self.assertEqual((2500 - 500) * 135, 270000)

    def test_both_reset_positions_are_electrical_center(self):
        self.assertEqual(macro("SERVO_BOX_RESET_PULSE_US"), 1500)
        self.assertEqual(macro("SERVO_CAMERA_RESET_PULSE_US"), 1500)

    def test_confirmed_physical_mapping_is_explicit(self):
        self.assertIn("PC0/JP307驱动下方方框", HEADER)
        self.assertIn("PC1/JP308驱动云台", HEADER)
        self.assertIn("ServoTest_SetBothOutputsHigh();", SOURCE)
        self.assertIn("ServoTest_SetBoxOutputLow();", SOURCE)
        self.assertIn("ServoTest_SetCameraOutputLow();", SOURCE)

    def test_default_is_disabled_and_dual_button_locks(self):
        self.assertIn("volatile uint8_t g_servo_test_enabled = 0U;", SOURCE)
        self.assertIn("ServoTest_SetAllOutputsLow();", SOURCE)
        self.assertIn("g_servo_test_locked = 1U;", SOURCE)
        self.assertIn("HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin)", SOURCE)
        self.assertIn("HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin)", SOURCE)

    def test_pb3_commands_both_reset_pulses(self):
        self.assertIn("g_servo_box_pulse_us = SERVO_BOX_RESET_PULSE_US;", SOURCE)
        self.assertIn("g_servo_camera_pulse_us = SERVO_CAMERA_RESET_PULSE_US;", SOURCE)
        self.assertIn("g_servo_test_enabled = 1U;", SOURCE)

    def test_camera_step_is_five_degrees_and_bounded(self):
        self.assertIn("#define SERVO_CAMERA_STEP_MDEG          5000L", HEADER)
        self.assertIn("#define SERVO_MIN_ANGLE_MDEG               0L", HEADER)
        self.assertIn("#define SERVO_MAX_ANGLE_MDEG          270000L", HEADER)
        self.assertIn("ServoTest_MoveCameraOneStep(1L);", SOURCE)
        self.assertIn("ServoTest_MoveCameraOneStep(-1L);", SOURCE)
        self.assertIn("g_servo_camera_pulse_us =", SOURCE)

    def test_angle_to_pulse_examples(self):
        def pulse(angle_mdeg: int) -> int:
            if angle_mdeg <= 0:
                return 500
            if angle_mdeg >= 270000:
                return 2500
            return 500 + (angle_mdeg + 67) // 135

        self.assertEqual(pulse(0), 500)
        self.assertEqual(pulse(135000), 1500)
        self.assertEqual(pulse(140000), 1537)
        self.assertEqual(pulse(130000), 1463)
        self.assertEqual(pulse(270000), 2500)

    def test_interrupt_contains_no_blocking_calls(self):
        callback = SOURCE.split("void HAL_TIM_PeriodElapsedCallback", 1)[1]
        callback = callback.split("void HAL_TIM_OC_DelayElapsedCallback", 1)[0]
        self.assertNotIn("HAL_Delay", callback)
        self.assertNotIn("HAL_UART_Transmit", callback)


if __name__ == "__main__":
    unittest.main()
