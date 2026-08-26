#ifndef MOTOR_FOUR_WHEEL_TEST_H
#define MOTOR_FOUR_WHEEL_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_FOUR_PWM_COUNTS             1049U
#define MOTOR_FOUR_RAMP_TIME_MS             500U
#define MOTOR_FOUR_FULL_SPEED_TIME_MS     10000U
#define MOTOR_FOUR_RUN_TIME_MS             (MOTOR_FOUR_RAMP_TIME_MS + MOTOR_FOUR_FULL_SPEED_TIME_MS)
#define MOTOR_FOUR_STALL_TIME_MS            600U
#define MOTOR_FOUR_MIN_START_COUNTS          20U
#define MOTOR_FOUR_ENCODER_SAMPLE_MS         10U
#define MOTOR_FOUR_DEBOUNCE_MS               30U

typedef enum
{
  MOTOR_FOUR_WAITING_START = 0,
  MOTOR_FOUR_RUNNING = 1,
  MOTOR_FOUR_COMPLETE = 2,
  MOTOR_FOUR_ABORTED = 3,
  MOTOR_FOUR_M1_STALL = 4,
  MOTOR_FOUR_M2_STALL = 5,
  MOTOR_FOUR_M3_STALL = 6,
  MOTOR_FOUR_M4_STALL = 7,
  MOTOR_FOUR_INIT_FAULT = 8,
  MOTOR_FOUR_LOW_VOLTAGE = 9
} MotorFourState;

extern volatile MotorFourState g_motor_four_state;
extern volatile uint32_t g_motor_four_elapsed_ms;
extern volatile uint16_t g_motor_four_command_pwm;
extern volatile int32_t g_motor_four_encoder[4];
extern volatile int32_t g_motor_four_delta[4];
extern volatile uint32_t g_motor_four_invalid_m1;
extern volatile uint32_t g_motor_four_invalid_m3;

bool MotorFour_Init(void);
void MotorFour_Task(void);
void MotorFour_EmergencyStop(void);
void MotorFour_LowVoltageStop(void);

#endif
