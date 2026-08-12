#ifndef MOTOR_M1_SINGLE_TEST_H
#define MOTOR_M1_SINGLE_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* M1左后单电机首测：低PWM、短时间、必须按PB3启动。 */
#define MOTOR_M1_SINGLE_PWM_COUNTS        160U
#define MOTOR_M1_SINGLE_RUN_TIME_MS      3000U
#define MOTOR_M1_SINGLE_STALL_TIME_MS     400U
#define MOTOR_M1_SINGLE_MIN_START_EDGES    20U
#define MOTOR_M1_SINGLE_DEBOUNCE_MS        30U

/* 方向A已实测为M1左后相对车头前进。 */
#define MOTOR_M1_SINGLE_DIRECTION           1

typedef enum
{
  MOTOR_M1_SINGLE_WAITING_START = 0,
  MOTOR_M1_SINGLE_RUNNING = 1,
  MOTOR_M1_SINGLE_COMPLETE = 2,
  MOTOR_M1_SINGLE_ABORTED = 3,
  MOTOR_M1_SINGLE_STALL_FAULT = 4,
  MOTOR_M1_SINGLE_INIT_FAULT = 5
} MotorM1SingleState;

extern volatile MotorM1SingleState g_motor_m1_single_state;
extern volatile uint32_t g_motor_m1_single_elapsed_ms;
extern volatile int32_t g_motor_m1_single_encoder_total;
extern volatile int32_t g_motor_m1_single_run_delta;
extern volatile uint32_t g_motor_m1_single_invalid_transitions;

bool MotorM1Single_Init(void);
void MotorM1Single_Task(void);
void MotorM1Single_EmergencyStop(void);

#endif /* MOTOR_M1_SINGLE_TEST_H */
