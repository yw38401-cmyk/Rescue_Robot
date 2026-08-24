#include <assert.h>
#include <stdio.h>

#include "motor_feedforward.h"

int main(void)
{
  MotorFeedforwardConfig config = {
      {1.0f, 0.10f, 0.02f},
      {1.5f, 0.20f, 0.03f},
      6.0f,
      1000U,
      240U};
  MotorFeedforwardOutput output;

  output = MotorFeedforward_Calculate(
      &config, MOTOR_FEEDFORWARD_STOP, 0.0f, 0.0f, 12.0f);
  assert(output.valid && output.pwm_counts == 0U);

  output = MotorFeedforward_Calculate(
      &config, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 5.0f, 10.0f);
  assert(output.valid);
  assert(output.requested_volts > 2.09f && output.requested_volts < 2.11f);
  assert(output.pwm_counts == 210U);

  output = MotorFeedforward_Calculate(
      &config, MOTOR_FEEDFORWARD_REVERSE, -5.0f, -2.0f, 12.0f);
  assert(output.valid);
  assert(output.pwm_counts == 203U);

  /* 同一速度下制动的前馈必须小于加速前馈，不能对kA取绝对值。 */
  {
    MotorFeedforwardOutput accelerating = MotorFeedforward_Calculate(
        &config, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 5.0f, 12.0f);
    MotorFeedforwardOutput braking = MotorFeedforward_Calculate(
        &config, MOTOR_FEEDFORWARD_FORWARD, 10.0f, -5.0f, 12.0f);
    assert(braking.pwm_counts < accelerating.pwm_counts);
  }

  output = MotorFeedforward_Calculate(
      &config, MOTOR_FEEDFORWARD_FORWARD, 100.0f, 0.0f, 12.0f);
  assert(output.valid && output.saturated && output.pwm_counts == 240U);

  output = MotorFeedforward_Calculate(
      &config, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 0.0f, 5.0f);
  assert(!output.valid && output.pwm_counts == 0U);

  puts("motor feedforward tests passed");
  return 0;
}
