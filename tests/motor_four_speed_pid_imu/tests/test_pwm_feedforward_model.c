#include <assert.h>
#include <stdio.h>

#include "pwm_feedforward_model.h"

int main(void)
{
  static const uint16_t expected_forward_15[4] = {88U, 89U, 88U, 89U};
  static const uint16_t expected_forward_30[4] = {139U, 139U, 139U, 140U};
  static const uint16_t expected_forward_50[4] = {208U, 207U, 208U, 207U};
  static const uint16_t expected_reverse_15[4] = {94U, 92U, 93U, 93U};
  static const uint16_t expected_reverse_30[4] = {142U, 141U, 141U, 141U};
  static const uint16_t expected_reverse_50[4] = {205U, 206U, 205U, 205U};
  unsigned int index;

  for (index = 0U; index < 4U; ++index)
  {
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_FORWARD, 15.0f, 240U) ==
        expected_forward_15[index]);
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_FORWARD, 30.0f, 240U) ==
        expected_forward_30[index]);
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_FORWARD, 50.0f, 240U) ==
        expected_forward_50[index]);
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_REVERSE, 15.0f, 240U) ==
        expected_reverse_15[index]);
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_REVERSE, 30.0f, 240U) ==
        expected_reverse_30[index]);
    assert(PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_REVERSE, 50.0f, 240U) ==
        expected_reverse_50[index]);
  }

  assert(PwmFeedforwardModel_Calculate(
      0U, PWM_FEEDFORWARD_STOP, 30.0f, 240U) == 0U);
  assert(PwmFeedforwardModel_Calculate(
      4U, PWM_FEEDFORWARD_FORWARD, 30.0f, 240U) == 0U);
  assert(PwmFeedforwardModel_Calculate(
      0U, PWM_FEEDFORWARD_FORWARD, 100.0f, 240U) == 240U);
  assert(PwmFeedforwardModel_Calculate(
      0U, PWM_FEEDFORWARD_FORWARD, -30.0f, 240U) == 139U);

  puts("PWM feedforward model tests passed");
  return 0;
}
