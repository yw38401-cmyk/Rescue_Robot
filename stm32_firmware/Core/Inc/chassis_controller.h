/**
  ******************************************************************************
  * @file    chassis_controller.h
  * @brief   四轮速度、板载IMU角速度和航向角三环底盘控制接口。
  *
  * 当前只迁入已经实车验证的“按时间直行保持航向”“相对角度弧线转向”
  * 和“单侧驱动小半径转向”。定距离停车及mm/s换算尚未标定，禁止
  * 用本接口冒充距离闭环。
  ******************************************************************************
  */

#ifndef CHASSIS_CONTROLLER_H
#define CHASSIS_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

#define CHASSIS_WHEEL_COUNT 4U

/** 数值会进入日志/上位机，必须显式固定。 */
typedef enum
{
  CHASSIS_STATE_UNINITIALIZED = 0,
  CHASSIS_STATE_IDLE = 1,
  CHASSIS_STATE_RUNNING = 2,
  CHASSIS_STATE_COMPLETE = 3,
  CHASSIS_STATE_ABORTED = 4,
  CHASSIS_STATE_M1_STALL = 5,
  CHASSIS_STATE_M2_STALL = 6,
  CHASSIS_STATE_M3_STALL = 7,
  CHASSIS_STATE_M4_STALL = 8,
  CHASSIS_STATE_IMU_FAULT = 9,
  CHASSIS_STATE_INIT_FAULT = 10,
  CHASSIS_STATE_MOTION_TIMEOUT = 11
} ChassisState;

typedef enum
{
  CHASSIS_MODE_STOPPED = 0,
  CHASSIS_MODE_HEADING_HOLD_TIMED = 1,
  CHASSIS_MODE_RELATIVE_ARC_TURN = 2,
  CHASSIS_MODE_RELATIVE_SIDE_PIVOT = 3
} ChassisMode;

typedef struct
{
  ChassisState state;
  ChassisMode mode;
  uint32_t elapsed_ms;
  int32_t encoder_count[CHASSIS_WHEEL_COUNT];
  int32_t speed_x100[CHASSIS_WHEEL_COUNT];
  uint16_t pwm[CHASSIS_WHEEL_COUNT];
  int32_t left_target_x100;
  int32_t right_target_x100;
  int32_t relative_yaw_mdeg;
  int32_t target_yaw_mdeg;
  int32_t target_yaw_rate_mdps;
  int32_t filtered_yaw_rate_mdps;
  uint32_t invalid_m1;
  uint32_t invalid_m3;
} ChassisStatus;

HAL_StatusTypeDef ChassisController_Init(void);
void ChassisController_Task(void);

/**
  * 上层安全链统一许可。false 会立即停车；正式固件当前保持 false，
  * 直到UART4看门狗和低电压保护接入并验证。
  */
void ChassisController_SetSafetyPermit(bool permitted);

/** 高速直行航向保持；速度单位仍是每20ms编码器计数，不是mm/s。 */
bool ChassisController_StartTimedHeadingHold(float target_counts_per_sample,
                                             uint32_t duration_ms);

/** 保持向前滚动的相对角度弧线转向，正角为从车顶看逆时针。 */
bool ChassisController_StartRelativeArcTurn(float base_counts_per_sample,
                                            int32_t relative_yaw_mdeg,
                                            uint32_t timeout_ms);

/** 内侧两轮停车、外侧两轮驱动的小半径转向，正角为逆时针。 */
bool ChassisController_StartRelativeSidePivot(int32_t relative_yaw_mdeg,
                                              uint32_t timeout_ms);

void ChassisController_EmergencyStop(void);
void ChassisController_GetStatus(ChassisStatus *status);

/** 由HAL的GPIO EXTI回调转入，ISR中只做软件正交计数。 */
void ChassisController_OnEncoderEdge(uint16_t pin);

#endif /* CHASSIS_CONTROLLER_H */
