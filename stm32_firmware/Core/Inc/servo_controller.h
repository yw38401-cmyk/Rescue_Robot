#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

/*
 * PC0/JP307=方框，PC1/JP308=云台。
 * 当前仅开放脱杆标定范围：105~162度，对应约1278~1700 us。
 * 这不是机构最终机械极限；完成实物标定后再冻结各自独立软限位。
 */
#define SERVO_ACTUATOR_BOX                 1U
#define SERVO_ACTUATOR_CAMERA              2U
#define SERVO_CONTROL_DISABLE              0U
#define SERVO_CONTROL_ANGLE                1U
#define SERVO_COMMISSION_MIN_DDEG       1050
#define SERVO_COMMISSION_MAX_DDEG       1620
#define SERVO_CENTER_DDEG               1350
#define SERVO_MIN_RATE_DDEG_S             10U
#define SERVO_MAX_RATE_DDEG_S            600U

typedef struct
{
  bool box_enabled;
  bool camera_enabled;
  int16_t box_current_ddeg;
  int16_t camera_current_ddeg;
  int16_t box_target_ddeg;
  int16_t camera_target_ddeg;
} ServoControllerStatus;

HAL_StatusTypeDef ServoController_Init(void);
void ServoController_Task(void);
bool ServoController_SetCommand(uint8_t actuator_id,
                                uint8_t control_mode,
                                int16_t target_ddeg,
                                uint16_t maximum_rate_ddeg_s);
void ServoController_DisableAll(void);
void ServoController_EmergencyStop(void);
void ServoController_OnTimerTick(TIM_HandleTypeDef *timer);
void ServoController_GetStatus(ServoControllerStatus *status);

#endif
