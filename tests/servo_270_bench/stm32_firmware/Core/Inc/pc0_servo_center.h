#ifndef PC0_SERVO_CENTER_H
#define PC0_SERVO_CENTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/*
 * 实车已确认PC0/JP307是方框舵机信号。
 * 舵机资料规定500~2500 us线性对应0~270度。
 */
#define PC0_SERVO_FRAME_US                 20000U
#define PC0_SERVO_MIN_PULSE_US               500U
#define PC0_SERVO_MAX_PULSE_US              2500U

/* 用户确认的电气中位：135度、1500 us。 */
#define PC0_SERVO_CENTER_ANGLE_MDEG       135000L
#define PC0_SERVO_CENTER_PULSE_US           1500U

extern volatile int32_t g_pc0_servo_angle_mdeg;
extern volatile uint16_t g_pc0_servo_pulse_us;
extern volatile uint8_t g_pc0_servo_enabled;
extern volatile uint8_t g_pc0_servo_locked;

uint16_t PC0ServoCenter_AngleMilliDegToPulse(int32_t angle_mdeg);
HAL_StatusTypeDef PC0ServoCenter_Init(void);
void PC0ServoCenter_Task(void);
void PC0ServoCenter_EmergencyStop(void);

#ifdef __cplusplus
}
#endif

#endif /* PC0_SERVO_CENTER_H */
