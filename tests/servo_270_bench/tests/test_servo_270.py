from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / "stm32_firmware/Core/Inc/pc0_servo_center.h").read_text(
    encoding="utf-8"
)
SOURCE = (ROOT / "stm32_firmware/Core/Src/pc0_servo_center.c").read_text(
    encoding="utf-8"
)
MAIN = (ROOT / "stm32_firmware/Core/Src/main.c").read_text(encoding="utf-8")
GPIO = (ROOT / "stm32_firmware/Core/Src/gpio.c").read_text(encoding="utf-8")


def unsigned_macro(name: str) -> int:
    match = re.search(rf"^#define\s+{name}\s+(\d+)U", HEADER, re.MULTILINE)
    if match is None:
        raise AssertionError(f"missing unsigned macro {name}")
    return int(match.group(1))


def signed_macro(name: str) -> int:
    match = re.search(rf"^#define\s+{name}\s+(\d+)L", HEADER, re.MULTILINE)
    if match is None:
        raise AssertionError(f"missing signed macro {name}")
    return int(match.group(1))


class PC0ServoCenterStaticTest(unittest.TestCase):
    def test_center_is_user_confirmed_135_degrees_and_1500_us(self):
        self.assertEqual(signed_macro("PC0_SERVO_CENTER_ANGLE_MDEG"), 135000)
        self.assertEqual(unsigned_macro("PC0_SERVO_CENTER_PULSE_US"), 1500)
        self.assertEqual(unsigned_macro("PC0_SERVO_FRAME_US"), 20000)

    def test_pc0_starts_automatically_without_button_gate(self):
        self.assertIn("PC0ServoCenter_Init()", MAIN)
        self.assertIn("g_pc0_servo_enabled = 1U;", SOURCE)
        self.assertNotIn("HAL_GPIO_ReadPin", SOURCE)

    def test_only_pc0_is_pulsed(self):
        callback = SOURCE.split("void HAL_TIM_PeriodElapsedCallback", 1)[1]
        callback = callback.split("void HAL_TIM_OC_DelayElapsedCallback", 1)[0]
        self.assertIn("PC0ServoCenter_SetPC0High();", callback)
        self.assertIn("PC0ServoCenter_SetPC1Low();", callback)

    def test_pc0_is_lowered_at_compare_edge(self):
        callback = SOURCE.split("void HAL_TIM_OC_DelayElapsedCallback", 1)[1]
        self.assertIn("HAL_TIM_ACTIVE_CHANNEL_1", callback)
        self.assertIn("PC0ServoCenter_SetPC0Low();", callback)

    def test_gpio_default_keeps_servos_and_motor_directions_low(self):
        self.assertIn(
            "SERVO_1_Pin|SERVO_2_Pin|M3_IN2_Pin|M4_IN1_Pin", GPIO
        )
        self.assertIn("GPIO_PIN_RESET", GPIO)

    def test_error_path_disables_the_servo_signal(self):
        self.assertIn("PC0ServoCenter_EmergencyStop();", MAIN)
        emergency = SOURCE.split("void PC0ServoCenter_EmergencyStop", 1)[1]
        emergency = emergency.split("void HAL_TIM_PeriodElapsedCallback", 1)[0]
        self.assertIn("g_pc0_servo_enabled = 0U;", emergency)
        self.assertIn("PC0ServoCenter_SetPC0Low();", emergency)

    def test_interrupt_callbacks_have_no_blocking_calls(self):
        callbacks = SOURCE.split("void HAL_TIM_PeriodElapsedCallback", 1)[1]
        self.assertNotIn("HAL_Delay", callbacks)
        self.assertNotIn("HAL_UART_Transmit", callbacks)


if __name__ == "__main__":
    unittest.main()
