#ifndef MOTOR_FORWARD_20S_TEST_H
#define MOTOR_FORWARD_20S_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * 已验证的低PWM上限：160/1049，约15%。任何调用都不能突破该上限。
 */
#define MOTOR_FORWARD_20S_PWM_COUNTS           160U

/* 第一次按PB3只做1秒方向确认，第二次按PB3才执行20秒测试。 */
#define MOTOR_FORWARD_20S_CHECK_TIME_MS        1000U
#define MOTOR_FORWARD_20S_RUN_TIME_MS         20000U

/* 任一路编码器连续500 ms没有变化就锁止停车。 */
#define MOTOR_FORWARD_20S_STALL_TIMEOUT_MS      500U

/*
 * 2026-08-04架空实测：M3方向A + M4方向B相对实际车头是倒车。
 * 因此同时反转为M3方向B（外侧观察逆时针）+ M4方向A（外侧观察顺时针）。
 * TODO(实车)：重新烧录后仍须先执行1秒检查，确认新组合确实向车头前进。
 * 禁止只反转一侧，否则底盘会转向而不是直行。
 */
#define MOTOR_FORWARD_20S_M3_DIRECTION          -1
#define MOTOR_FORWARD_20S_M4_DIRECTION           1

typedef enum
{
  MOTOR_FORWARD_20S_WAITING_CHECK = 0,
  MOTOR_FORWARD_20S_CHECK_RUNNING,
  MOTOR_FORWARD_20S_WAITING_CONFIRM,
  MOTOR_FORWARD_20S_RUNNING,
  MOTOR_FORWARD_20S_COMPLETE,
  MOTOR_FORWARD_20S_ABORTED,
  MOTOR_FORWARD_20S_STALL_FAULT,
  MOTOR_FORWARD_20S_DIRECTION_FAULT,
  MOTOR_FORWARD_20S_INIT_FAULT
} MotorForward20sState;

extern volatile MotorForward20sState g_motor_forward_20s_state;
extern volatile uint32_t g_motor_forward_20s_elapsed_ms;
extern volatile int32_t g_motor_forward_20s_m3_encoder_total;
extern volatile int32_t g_motor_forward_20s_m4_encoder_total;
extern volatile int32_t g_motor_forward_20s_last_m3_delta;
extern volatile int32_t g_motor_forward_20s_last_m4_delta;
extern volatile uint32_t g_motor_forward_20s_m3_invalid_transitions;

bool MotorForward20s_Init(void);
void MotorForward20s_Task(void);
void MotorForward20s_EmergencyStop(void);

#endif /* MOTOR_FORWARD_20S_TEST_H */
