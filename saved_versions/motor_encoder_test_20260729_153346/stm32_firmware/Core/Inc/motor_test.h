#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  MOTOR_TEST_STEP_WAITING = 0,
  MOTOR_TEST_STEP_M3_DIRECTION_A,
  MOTOR_TEST_STEP_M3_DIRECTION_B,
  MOTOR_TEST_STEP_M4_DIRECTION_A,
  MOTOR_TEST_STEP_M4_DIRECTION_B,
  MOTOR_TEST_STEP_COMPLETE,
  MOTOR_TEST_STEP_ABORTED,
  MOTOR_TEST_STEP_FAULT
} MotorTestStep;

/*
 * These variables are intentionally global so they can be observed in the
 * Keil debugger without adding blocking serial output to the control loop.
 */
extern volatile MotorTestStep g_motor_test_step;
extern volatile bool g_motor_test_running;
extern volatile int32_t g_motor_test_m3_encoder_total;
extern volatile int32_t g_motor_test_m4_encoder_total;
extern volatile int32_t g_motor_test_last_m3_delta;
extern volatile int32_t g_motor_test_last_m4_delta;
extern volatile uint32_t g_motor_test_m3_encoder_edges;
extern volatile uint32_t g_motor_test_m3_encoder_invalid_transitions;

bool MotorTest_Init(void);
void MotorTest_Task(void);
void MotorTest_EmergencyStop(void);

#endif
