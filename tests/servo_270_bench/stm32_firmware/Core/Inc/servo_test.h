#ifndef SERVO_TEST_H
#define SERVO_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* 用户提供的270度舵机资料：500~2500 us线性对应0~270度。 */
#define SERVO_TEST_MIN_PULSE_US     500U
#define SERVO_TEST_CENTER_PULSE_US 1500U
#define SERVO_TEST_MAX_PULSE_US    2500U

/*
 * 用户确认：PC0/JP307驱动下方方框，PC1/JP308驱动云台。
 * 当前“复位”定义为两个舵机都回到电气中位1500 us，约135度。
 * 两个值独立保留，机械零位标定后可以分别修改。
 */
#define SERVO_BOX_RESET_PULSE_US    1500U
#define SERVO_CAMERA_RESET_PULSE_US 1500U

/* 云台每次按键移动5度；首次实物只允许单击一次核对方向。 */
#define SERVO_CAMERA_STEP_MDEG          5000L
#define SERVO_MIN_ANGLE_MDEG               0L
#define SERVO_MAX_ANGLE_MDEG          270000L

/*
 * 当前只规定PB4增加云台脉宽、PB5减小云台脉宽。
 * 云台转轴和观察方向尚未确认，因此不在代码里猜“上/下”或“左/右”。
 */
#define SERVO_CAMERA_PB4_INCREASES_PULSE 1U

extern volatile uint16_t g_servo_box_pulse_us;
extern volatile uint16_t g_servo_camera_pulse_us;
extern volatile int32_t g_servo_box_nominal_angle_mdeg;
extern volatile int32_t g_servo_camera_nominal_angle_mdeg;
extern volatile uint8_t g_servo_test_enabled;
extern volatile uint8_t g_servo_test_locked;

uint32_t ServoTest_PulseToAngleMilliDeg(uint16_t pulse_us);
uint16_t ServoTest_AngleMilliDegToPulse(int32_t angle_mdeg);
HAL_StatusTypeDef ServoTest_Init(void);
void ServoTest_Task(void);
void ServoTest_EmergencyStop(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_TEST_H */
