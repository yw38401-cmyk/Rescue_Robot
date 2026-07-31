#ifndef SERVO_TEST_H
#define SERVO_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/*
 * TODO: PC0/PC1 与方框舵机、云台舵机的实物对应关系尚未冻结。
 * 默认只输出 PC0；如需单独测试 PC1，改为 2U 后重新编译。
 */
#define SERVO_TEST_OUTPUT             1U

#define SERVO_TEST_MIN_PULSE_US     500U
#define SERVO_TEST_CENTER_PULSE_US 1500U
#define SERVO_TEST_MAX_PULSE_US    2500U
#define SERVO_TEST_LOW_PULSE_US    1000U
#define SERVO_TEST_HIGH_PULSE_US   2000U

extern volatile uint16_t g_servo_test_pulse_us;
extern volatile uint8_t g_servo_test_enabled;
extern volatile uint8_t g_servo_test_locked;

HAL_StatusTypeDef ServoTest_Init(void);
void ServoTest_Task(void);
void ServoTest_EmergencyStop(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_TEST_H */
