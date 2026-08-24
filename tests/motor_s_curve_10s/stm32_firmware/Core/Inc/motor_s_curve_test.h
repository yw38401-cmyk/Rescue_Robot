#ifndef MOTOR_S_CURVE_TEST_H
#define MOTOR_S_CURVE_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* TIM PWM周期为1049。首次落地测试使用保守占空比。 */
#define MOTOR_S_CURVE_OUTER_PWM_COUNTS       420U
#define MOTOR_S_CURVE_INNER_PWM_COUNTS         0U
#define MOTOR_S_CURVE_STRAIGHT_PWM_COUNTS    280U
#define MOTOR_S_CURVE_RAMP_TIME_MS            500U
#define MOTOR_S_CURVE_STRAIGHT_END_MS        1000U
#define MOTOR_S_CURVE_LEFT_1_END_MS          3250U
#define MOTOR_S_CURVE_RIGHT_1_END_MS         5500U
#define MOTOR_S_CURVE_LEFT_2_END_MS          7750U
#define MOTOR_S_CURVE_RUN_TIME_MS           10000U
#define MOTOR_S_CURVE_STALL_TIME_MS           600U
#define MOTOR_S_CURVE_MIN_START_COUNTS         20U
#define MOTOR_S_CURVE_ENCODER_SAMPLE_MS         10U
#define MOTOR_S_CURVE_DEBOUNCE_MS               30U

typedef enum
{
  MOTOR_S_CURVE_WAITING_START = 0,
  MOTOR_S_CURVE_RUNNING = 1,
  MOTOR_S_CURVE_COMPLETE = 2,
  MOTOR_S_CURVE_ABORTED = 3,
  MOTOR_S_CURVE_M1_STALL = 4,
  MOTOR_S_CURVE_M2_STALL = 5,
  MOTOR_S_CURVE_M3_STALL = 6,
  MOTOR_S_CURVE_M4_STALL = 7,
  MOTOR_S_CURVE_INIT_FAULT = 8
} MotorSCurveState;

typedef enum
{
  MOTOR_S_CURVE_PHASE_WAITING = 0,
  MOTOR_S_CURVE_PHASE_RAMP = 1,
  MOTOR_S_CURVE_PHASE_STRAIGHT = 2,
  MOTOR_S_CURVE_PHASE_LEFT = 3,
  MOTOR_S_CURVE_PHASE_RIGHT = 4,
  MOTOR_S_CURVE_PHASE_STOPPED = 5
} MotorSCurvePhase;

extern volatile MotorSCurveState g_motor_s_curve_state;
extern volatile MotorSCurvePhase g_motor_s_curve_phase;
extern volatile uint32_t g_motor_s_curve_elapsed_ms;
extern volatile uint16_t g_motor_s_curve_left_pwm;
extern volatile uint16_t g_motor_s_curve_right_pwm;
extern volatile int32_t g_motor_s_curve_encoder[4];
extern volatile int32_t g_motor_s_curve_delta[4];
extern volatile uint32_t g_motor_s_curve_invalid_m1;
extern volatile uint32_t g_motor_s_curve_invalid_m3;

bool MotorSCurve_Init(void);
void MotorSCurve_Task(void);
void MotorSCurve_EmergencyStop(void);

#endif
