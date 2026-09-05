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
  CHASSIS_STATE_MOTION_TIMEOUT = 11,
  CHASSIS_STATE_TURN_AUTHORITY_FAULT = 12
} ChassisState;

typedef enum
{
  CHASSIS_MODE_STOPPED = 0,
  CHASSIS_MODE_HEADING_HOLD_TIMED = 1,
  CHASSIS_MODE_RELATIVE_ROLLING_TURN = 2,
  CHASSIS_MODE_DISTANCE = 3,
  CHASSIS_MODE_VELOCITY = 4,
  CHASSIS_MODE_PIVOT = 5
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
  int32_t distance_target_counts;
  int32_t distance_progress_counts;
  int32_t distance_remaining_counts;
  int8_t motion_direction;
  /* 原地差速时motion_direction固定为0，左右轮符号由本字段决定。 */
  int8_t pivot_direction;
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

/** 四轮同向滚动的相对角度转向，正角为从车顶看逆时针。 */
bool ChassisController_StartRelativeArcTurn(float base_counts_per_sample,
                                            int32_t relative_yaw_mdeg,
                                            uint32_t timeout_ms);

/**
 * 65 mm轮定距离动作。distance_mm正数前进、负数倒车；最大速度80～300 mm/s。
 * 倒车自动采用+2.5度蟹行并在末3000 counts线性回正。
 */
bool ChassisController_StartDistance(int32_t distance_mm,
                                     uint16_t maximum_speed_mm_s,
                                     uint32_t timeout_ms);

/**
 * 正式V1连续速度接口。非零线速度范围-800..3000mm/s，角速度范围
 * -600..600 ddeg/s（实测60°/s基线）；禁止原地转。零/零为受控停车。
 */
bool ChassisController_SetVelocityCommand(int16_t linear_mm_s,
                                          int16_t angular_ddeg_s);

/**
 * 原地差速旋转。direction=+1左转、-1右转；轮缘速度仅允许已经验证的
 * 800..900 mm/s（约80..90 counts/20 ms）。换向前强制零PWM静置800 ms。
 */
bool ChassisController_SetPivotCommand(int8_t direction,
                                       uint16_t wheel_speed_mm_s);

void ChassisController_EmergencyStop(void);
void ChassisController_GetStatus(ChassisStatus *status);

/** 由HAL的GPIO EXTI回调转入，ISR中只做软件正交计数。 */
void ChassisController_OnEncoderEdge(uint16_t pin);

#endif /* CHASSIS_CONTROLLER_H */
