#ifndef MOTOR_M2_SINGLE_TEST_H
#define MOTOR_M2_SINGLE_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* M2右后单电机复测：低PWM、短时间、必须按PB3启动。 */
#define MOTOR_M2_SINGLE_PWM_COUNTS        160U
#define MOTOR_M2_SINGLE_RUN_TIME_MS      3000U
#define MOTOR_M2_SINGLE_STALL_TIME_MS     400U
#define MOTOR_M2_SINGLE_DEBOUNCE_MS        30U

/* 方向A实测反向；方向B已架空复测确认为相对车头前进。 */
#define MOTOR_M2_SINGLE_DIRECTION          -1

typedef enum
{
  MOTOR_M2_SINGLE_WAITING_START = 0,
  MOTOR_M2_SINGLE_RUNNING = 1,
  MOTOR_M2_SINGLE_COMPLETE = 2,
  MOTOR_M2_SINGLE_ABORTED = 3,
  MOTOR_M2_SINGLE_STALL_FAULT = 4,
  MOTOR_M2_SINGLE_INIT_FAULT = 5
} MotorM2SingleState;

extern volatile MotorM2SingleState g_motor_m2_single_state;
extern volatile uint32_t g_motor_m2_single_elapsed_ms;
extern volatile int32_t g_motor_m2_single_encoder_total;
extern volatile int32_t g_motor_m2_single_run_delta;

bool MotorM2Single_Init(void);
void MotorM2Single_Task(void);
void MotorM2Single_EmergencyStop(void);

#endif /* MOTOR_M2_SINGLE_TEST_H */
