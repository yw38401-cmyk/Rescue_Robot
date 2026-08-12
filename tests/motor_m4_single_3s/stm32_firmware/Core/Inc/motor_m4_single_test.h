#ifndef MOTOR_M4_SINGLE_TEST_H
#define MOTOR_M4_SINGLE_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* M4右前单电机首测：低PWM、短时间、必须按PB3启动。 */
#define MOTOR_M4_SINGLE_PWM_COUNTS        160U
#define MOTOR_M4_SINGLE_RUN_TIME_MS      3000U
#define MOTOR_M4_SINGLE_STALL_TIME_MS     400U
#define MOTOR_M4_SINGLE_DEBOUNCE_MS        30U

/* 实测方向A相对车头前进方向相反；改用方向B，已架空确认。 */
#define MOTOR_M4_SINGLE_DIRECTION          -1

typedef enum
{
  MOTOR_M4_SINGLE_WAITING_START = 0,
  MOTOR_M4_SINGLE_RUNNING = 1,
  MOTOR_M4_SINGLE_COMPLETE = 2,
  MOTOR_M4_SINGLE_ABORTED = 3,
  MOTOR_M4_SINGLE_STALL_FAULT = 4,
  MOTOR_M4_SINGLE_INIT_FAULT = 5
} MotorM4SingleState;

extern volatile MotorM4SingleState g_motor_m4_single_state;
extern volatile uint32_t g_motor_m4_single_elapsed_ms;
extern volatile int32_t g_motor_m4_single_encoder_total;
extern volatile int32_t g_motor_m4_single_run_delta;

bool MotorM4Single_Init(void);
void MotorM4Single_Task(void);
void MotorM4Single_EmergencyStop(void);

#endif /* MOTOR_M4_SINGLE_TEST_H */
