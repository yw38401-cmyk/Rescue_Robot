#ifndef MOTOR_15S_TEST_H
#define MOTOR_15S_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* 可选目标：默认只测试已确认的 M3 左轮。 */
#define MOTOR_15S_TEST_TARGET_M3    1U
#define MOTOR_15S_TEST_TARGET_M4    2U
#define MOTOR_15S_TEST_TARGET_BOTH  3U

#ifndef MOTOR_15S_TEST_TARGET
#define MOTOR_15S_TEST_TARGET       MOTOR_15S_TEST_TARGET_M3
#endif

/* +1 为方向 A（IN1=1、IN2=0），-1 为方向 B。 */
#ifndef MOTOR_15S_TEST_DIRECTION
#define MOTOR_15S_TEST_DIRECTION    1
#endif

/* 已在架空测试中使用过的低速值：160/1049，约 15% 占空比。 */
#ifndef MOTOR_15S_TEST_PWM_COUNTS
#define MOTOR_15S_TEST_PWM_COUNTS   160U
#endif

#define MOTOR_15S_TEST_RUN_TIME_MS  15000U

typedef enum
{
  MOTOR_15S_TEST_WAITING = 0,
  MOTOR_15S_TEST_RUNNING,
  MOTOR_15S_TEST_COMPLETE,
  MOTOR_15S_TEST_ABORTED,
  MOTOR_15S_TEST_FAULT
} Motor15sTestState;

extern volatile Motor15sTestState g_motor_15s_test_state;
extern volatile uint32_t g_motor_15s_test_elapsed_ms;

bool Motor15sTest_Init(void);
void Motor15sTest_Task(void);
void Motor15sTest_EmergencyStop(void);

#endif /* MOTOR_15S_TEST_H */


