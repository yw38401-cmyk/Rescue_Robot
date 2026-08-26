#include "motor_feedforward.h"

#include "chassis_calibration_65mm.h"

typedef struct
{
  float ks;
  float kv;
} MotorFeedforwardCoefficients;

static const MotorFeedforwardCoefficients forward_coefficients[4] =
{
  {CHASSIS65_M1_FORWARD_KS, CHASSIS65_M1_FORWARD_KV},
  {CHASSIS65_M2_FORWARD_KS, CHASSIS65_M2_FORWARD_KV},
  {CHASSIS65_M3_FORWARD_KS, CHASSIS65_M3_FORWARD_KV},
  {CHASSIS65_M4_FORWARD_KS, CHASSIS65_M4_FORWARD_KV}
};

static const MotorFeedforwardCoefficients reverse_coefficients[4] =
{
  {CHASSIS65_M1_REVERSE_KS, CHASSIS65_M1_REVERSE_KV},
  {CHASSIS65_M2_REVERSE_KS, CHASSIS65_M2_REVERSE_KV},
  {CHASSIS65_M3_REVERSE_KS, CHASSIS65_M3_REVERSE_KV},
  {CHASSIS65_M4_REVERSE_KS, CHASSIS65_M4_REVERSE_KV}
};

uint16_t MotorFeedforward_Calculate(uint8_t wheel_index,
                                    MotorFeedforwardDirection direction,
                                    float target_counts_per_20ms,
                                    uint16_t pwm_limit_counts)
{
  const MotorFeedforwardCoefficients *coefficient;
  float speed = target_counts_per_20ms;
  float pwm;

  if ((wheel_index >= 4U) || (pwm_limit_counts == 0U) ||
      (direction == MOTOR_FEEDFORWARD_STOP) || (speed == 0.0f))
  {
    return 0U;
  }
  if (speed < 0.0f)
  {
    speed = -speed;
  }
  if (direction == MOTOR_FEEDFORWARD_FORWARD)
  {
    coefficient = &forward_coefficients[wheel_index];
  }
  else if (direction == MOTOR_FEEDFORWARD_REVERSE)
  {
    coefficient = &reverse_coefficients[wheel_index];
  }
  else
  {
    return 0U;
  }

  pwm = coefficient->ks + coefficient->kv * speed;
  if (pwm <= 0.0f)
  {
    return 0U;
  }
  if (pwm >= (float)pwm_limit_counts)
  {
    return pwm_limit_counts;
  }
  return (uint16_t)(pwm + 0.5f);
}
