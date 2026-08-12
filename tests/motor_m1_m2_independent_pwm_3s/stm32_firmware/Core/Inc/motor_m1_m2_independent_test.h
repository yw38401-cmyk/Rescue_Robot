#ifndef MOTOR_M1_M2_INDEPENDENT_TEST_H
#define MOTOR_M1_M2_INDEPENDENT_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* 两个后轮使用不同占空比，以实车证明PA0和PA5能够独立调速。 */
#define MOTOR_PAIR_M1_PWM_COUNTS          160U
#define MOTOR_PAIR_M2_PWM_COUNTS          240U
#define MOTOR_PAIR_RUN_TIME_MS           3000U
#define MOTOR_PAIR_STALL_TIME_MS          400U
#define MOTOR_PAIR_MIN_START_COUNTS        20U
#define MOTOR_PAIR_ENCODER_SAMPLE_MS       10U
#define MOTOR_PAIR_DEBOUNCE_MS             30U

typedef enum
{
  MOTOR_PAIR_WAITING_START = 0,
  MOTOR_PAIR_RUNNING = 1,
  MOTOR_PAIR_COMPLETE = 2,
  MOTOR_PAIR_ABORTED = 3,
  MOTOR_PAIR_M1_STALL_FAULT = 4,
  MOTOR_PAIR_M2_STALL_FAULT = 5,
  MOTOR_PAIR_INIT_FAULT = 6
} MotorPairState;

extern volatile MotorPairState g_motor_pair_state;
extern volatile uint32_t g_motor_pair_elapsed_ms;
extern volatile int32_t g_motor_pair_m1_encoder;
extern volatile int32_t g_motor_pair_m1_delta;
extern volatile uint32_t g_motor_pair_m1_invalid;
extern volatile int32_t g_motor_pair_m2_encoder;
extern volatile int32_t g_motor_pair_m2_delta;

bool MotorPair_Init(void);
void MotorPair_Task(void);
void MotorPair_EmergencyStop(void);

#endif
