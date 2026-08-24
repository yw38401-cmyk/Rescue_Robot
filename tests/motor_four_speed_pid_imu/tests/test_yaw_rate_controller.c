#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "yaw_rate_controller.h"

static void AssertNear(float actual, float expected, float tolerance)
{
  assert(fabsf(actual - expected) <= tolerance);
}

int main(void)
{
  YawRateController controller;
  float difference;
  unsigned int sample;

  YawRateController_Init(
      &controller, 4.0f, 8.0f, 1.0f, 0.0f, 4.0f, 1.0f, 10.0f, 0.2f);

  difference = YawRateController_Update(&controller, 0L, 0.02f);
  AssertNear(difference, 10.0f, 0.01f);

  for (sample = 0U; sample < 30U; ++sample)
  {
    difference = YawRateController_Update(&controller, 4000L, 0.02f);
  }
  AssertNear(difference, 8.0f, 0.02f);

  for (sample = 0U; sample < 30U; ++sample)
  {
    difference = YawRateController_Update(&controller, 8000L, 0.02f);
  }
  AssertNear(difference, 4.0f, 0.02f);

  for (sample = 0U; sample < 30U; ++sample)
  {
    difference = YawRateController_Update(&controller, 20000L, 0.02f);
  }
  AssertNear(difference, 0.0f, 0.01f);

  YawRateController_Init(
      &controller, 4.0f, 6.0f, 1.0f, 0.5f, 4.0f, 1.0f, 10.0f, 0.2f);
  for (sample = 0U; sample < 100U; ++sample)
  {
    difference = YawRateController_Update(&controller, 0L, 0.02f);
  }
  AssertNear(controller.integral_dps_second, 0.0f, 0.01f);

  YawRateController_Init(
      &controller, 4.0f, 6.0f, 1.0f, 0.5f, 4.0f, 1.0f, 10.0f, 0.2f);
  for (sample = 0U; sample < 200U; ++sample)
  {
    difference = YawRateController_Update(&controller, 5000L, 0.02f);
  }
  AssertNear(controller.integral_dps_second, -4.0f, 0.02f);
  AssertNear(difference, 3.0f, 0.03f);

  YawRateController_Init(
      &controller, 8.0f, 12.0f, 2.0f, 1.0f, 3.0f, 2.0f, 15.0f, 0.2f);
  difference = YawRateController_Update(&controller, 0L, 0.02f);
  AssertNear(difference, 15.0f, 0.01f);
  AssertNear(controller.integral_dps_second, 0.0f, 0.01f);
  for (sample = 0U; sample < 200U; ++sample)
  {
    difference = YawRateController_Update(&controller, 10000L, 0.02f);
  }
  AssertNear(controller.integral_dps_second, -3.0f, 0.03f);
  AssertNear(difference, 5.0f, 0.05f);

  YawRateController_Init(
      &controller, -8.0f, -12.0f, 2.0f, 0.0f, 3.0f, 2.0f, 15.0f, 0.2f);
  difference = YawRateController_Update(&controller, 0L, 0.02f);
  AssertNear(difference, -15.0f, 0.01f);
  for (sample = 0U; sample < 100U; ++sample)
  {
    difference = YawRateController_Update(&controller, -8000L, 0.02f);
  }
  AssertNear(difference, -12.0f, 0.05f);
  controller.integral_dps_second = 1.25f;
  YawRateController_SetTarget(&controller, -4.0f, -6.0f);
  AssertNear(controller.integral_dps_second, 1.25f, 0.001f);

  puts("yaw-rate controller tests passed");
  return 0;
}
