#ifndef MOTOR_FORWARD_20S_TEST_H
#define MOTOR_FORWARD_20S_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * 说明：模块名称中的“20S”来自早期20秒测试版本，为避免工程引用大范围改名而保留。
 * 当前实际流程已经改为：低PWM检查1秒 + 全PWM运行5秒。
 */

/* TIM3 ARR=1049。方向检查保持低PWM，正式阶段才允许100% PWM。 */
#define MOTOR_FORWARD_20S_PWM_MAX_COUNTS      1049U
#define MOTOR_FORWARD_20S_CHECK_PWM_COUNTS     160U
#define MOTOR_FORWARD_20S_RUN_PWM_COUNTS      1049U

/* 第一次按PB3只做1秒方向确认，第二次才执行5秒100% PWM。 */
#define MOTOR_FORWARD_20S_CHECK_TIME_MS        1000U
#define MOTOR_FORWARD_20S_RUN_TIME_MS          5000U

/* 任一路编码器连续500 ms没有变化就锁止停车。 */
#define MOTOR_FORWARD_20S_STALL_TIMEOUT_MS      500U

/*
 * 2026-08-04架空实测：M3方向A + M4方向B相对实际车头是倒车。
 * 因此同时反转为M3方向B（外侧观察逆时针）+ M4方向A（外侧观察顺时针）。
 * TODO(实车)：重新烧录后仍须先执行1秒检查，确认新组合确实向车头前进。
 * 禁止只反转一侧，否则底盘会转向而不是直行。
 */
/* 方向参数单独表达，不再使用正负PWM同时表示方向和速度。 */
#define MOTOR_FORWARD_20S_DIRECTION_A            0U
#define MOTOR_FORWARD_20S_DIRECTION_B            1U
#define MOTOR_FORWARD_20S_M3_DIRECTION \
        MOTOR_FORWARD_20S_DIRECTION_B
#define MOTOR_FORWARD_20S_M4_DIRECTION \
        MOTOR_FORWARD_20S_DIRECTION_A

typedef enum
{
  /* 上电安全状态，等待第一次按PB3。 */
  MOTOR_FORWARD_20S_WAITING_CHECK = 0,
  /* 正在以160/1049低PWM运行1秒。 */
  MOTOR_FORWARD_20S_CHECK_RUNNING = 1,
  /* 方向检查通过，等待第二次按PB3。 */
  MOTOR_FORWARD_20S_WAITING_CONFIRM = 2,
  /* 正在以1049/1049全PWM运行5秒。 */
  MOTOR_FORWARD_20S_RUNNING = 3,
  /* 5秒运行正常完成并已停车。 */
  MOTOR_FORWARD_20S_COMPLETE = 4,
  /* 被PB3/PB4/PB5或外部调用中止。 */
  MOTOR_FORWARD_20S_ABORTED = 5,
  /* 任一路编码器连续500 ms没有变化。 */
  MOTOR_FORWARD_20S_STALL_FAULT = 6,
  /* 低PWM检查得到的编码器方向符号不正确。 */
  MOTOR_FORWARD_20S_DIRECTION_FAULT = 7,
  /* PWM或编码器定时器初始化失败。 */
  MOTOR_FORWARD_20S_INIT_FAULT = 8
} MotorForward20sState;

typedef enum
{
  /* 没有发生中止。 */
  MOTOR_FORWARD_20S_ABORT_NONE = 0,
  /* 电机运行时PB3再次产生有效按下沿。 */
  MOTOR_FORWARD_20S_ABORT_START_REPRESS = 1,
  /* PB4原始输入为低电平。 */
  MOTOR_FORWARD_20S_ABORT_RED_LOW = 2,
  /* PB5原始输入为低电平。 */
  MOTOR_FORWARD_20S_ABORT_BLUE_LOW = 3,
  /* PB4和PB5同时为低电平。 */
  MOTOR_FORWARD_20S_ABORT_RED_BLUE_LOW = 4,
  /* 初始化错误等外部代码主动要求停车。 */
  MOTOR_FORWARD_20S_ABORT_EXTERNAL_STOP = 5
} MotorForward20sAbortReason;

/* 当前状态，数值与RDK脚本STATE_NAMES保持一致。 */
extern volatile MotorForward20sState g_motor_forward_20s_state;
/* 当前或最近一个运行阶段的时间。 */
extern volatile uint32_t g_motor_forward_20s_elapsed_ms;
/* 上电以来两路编码器累计值。 */
extern volatile int32_t g_motor_forward_20s_m3_encoder_total;
extern volatile int32_t g_motor_forward_20s_m4_encoder_total;
/* 最近一个完成阶段内的两路编码器增量。 */
extern volatile int32_t g_motor_forward_20s_last_m3_delta;
extern volatile int32_t g_motor_forward_20s_last_m4_delta;
/* M3编码器发生非法跨状态跳变的累计次数。 */
extern volatile uint32_t g_motor_forward_20s_m3_invalid_transitions;
/* 首次中止原因，停车后保持不变直到复位。 */
extern volatile MotorForward20sAbortReason g_motor_forward_20s_abort_reason;

/* 初始化一次，然后在while(1)中持续调用Task。 */
bool MotorForward20s_Init(void);
void MotorForward20s_Task(void);
/* 初始化或其他严重错误发生时调用。 */
void MotorForward20s_EmergencyStop(void);

#endif /* MOTOR_FORWARD_20S_TEST_H */
