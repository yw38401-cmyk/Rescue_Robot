#include <assert.h>
#include <stdio.h>

#include "motor_feedforward.h"

int main(void)
{
  assert(MotorFeedforward_Calculate(
      0U, MOTOR_FEEDFORWARD_STOP, 0.0f, 275U) == 0U);
  assert(MotorFeedforward_Calculate(
      0U, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 275U) == 78U);
  assert(MotorFeedforward_Calculate(
      1U, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 275U) == 77U);
  assert(MotorFeedforward_Calculate(
      2U, MOTOR_FEEDFORWARD_REVERSE, -10.0f, 275U) == 76U);
  assert(MotorFeedforward_Calculate(
      3U, MOTOR_FEEDFORWARD_REVERSE, 100.0f, 275U) == 275U);
  assert(MotorFeedforward_Calculate(
      4U, MOTOR_FEEDFORWARD_FORWARD, 10.0f, 275U) == 0U);

  puts("motor feedforward tests passed");
  return 0;
}
