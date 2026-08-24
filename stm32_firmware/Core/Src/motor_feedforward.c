#include "motor_feedforward.h"

static float AbsoluteFloat(float value)
{
  if (value < 0.0f)
  {
    return -value;
  }
  return value;
}

MotorFeedforwardOutput MotorFeedforward_Calculate(
    const MotorFeedforwardConfig *config,
    MotorFeedforwardDirection direction,
    float target_counts_per_sample,
    float target_acceleration_counts_per_sample_per_second,
    float battery_volts)
{
  MotorFeedforwardOutput output = {false, false, 0.0f, 0U};
  const MotorFeedforwardCoefficients *coefficients;
  float target_magnitude;
  float pwm_float;

  if (config == 0)
  {
    return output;
  }
  if (direction == MOTOR_FEEDFORWARD_STOP || target_counts_per_sample == 0.0f)
  {
    output.valid = true;
    return output;
  }
  if (battery_volts < config->minimum_battery_volts ||
      config->pwm_period_counts == 0U || config->pwm_limit_counts == 0U)
  {
    return output;
  }

  if (direction == MOTOR_FEEDFORWARD_FORWARD)
  {
    coefficients = &config->forward;
  }
  else if (direction == MOTOR_FEEDFORWARD_REVERSE)
  {
    coefficients = &config->reverse;
  }
  else
  {
    return output;
  }

  target_magnitude = AbsoluteFloat(target_counts_per_sample);
  output.requested_volts = coefficients->ks_volts;
  output.requested_volts += coefficients->kv_volts_per_count * target_magnitude;
  output.requested_volts +=
      coefficients->ka_volts_per_count_per_second *
      target_acceleration_counts_per_sample_per_second;

  if (output.requested_volts < 0.0f)
  {
    output.requested_volts = 0.0f;
  }

  pwm_float = output.requested_volts * (float)config->pwm_period_counts;
  pwm_float /= battery_volts;
  if (pwm_float > (float)config->pwm_limit_counts)
  {
    pwm_float = (float)config->pwm_limit_counts;
    output.saturated = true;
  }
  output.pwm_counts = (uint16_t)(pwm_float + 0.5f);
  output.valid = true;
  return output;
}
