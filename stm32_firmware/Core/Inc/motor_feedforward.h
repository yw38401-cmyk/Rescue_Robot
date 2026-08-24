#ifndef MOTOR_FEEDFORWARD_H
#define MOTOR_FEEDFORWARD_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  MOTOR_FEEDFORWARD_REVERSE = -1,
  MOTOR_FEEDFORWARD_STOP = 0,
  MOTOR_FEEDFORWARD_FORWARD = 1
} MotorFeedforwardDirection;

typedef struct
{
  float ks_volts;
  float kv_volts_per_count;
  float ka_volts_per_count_per_second;
} MotorFeedforwardCoefficients;

typedef struct
{
  MotorFeedforwardCoefficients forward;
  MotorFeedforwardCoefficients reverse;
  float minimum_battery_volts;
  uint16_t pwm_period_counts;
  uint16_t pwm_limit_counts;
} MotorFeedforwardConfig;

typedef struct
{
  bool valid;
  bool saturated;
  float requested_volts;
  uint16_t pwm_counts;
} MotorFeedforwardOutput;

MotorFeedforwardOutput MotorFeedforward_Calculate(
    const MotorFeedforwardConfig *config,
    MotorFeedforwardDirection direction,
    float target_counts_per_sample,
    /* 沿当前direction的速度幅值变化率：加速为正，制动为负。 */
    float target_acceleration_counts_per_sample_per_second,
    float battery_volts);

#endif
