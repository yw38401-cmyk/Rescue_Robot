#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "processed_imu_yaw.h"

static void TestBiasIsBoundedAndReducesStraightDrift(void)
{
  ProcessedImuYaw estimator;
  unsigned int sample;
  ProcessedImuYaw_Init(&estimator);
  for (sample = 0U; sample < 500U; ++sample)
  {
    ProcessedImuYaw_Update(&estimator, 400L, 20U, true, true);
  }
  assert(ProcessedImuYaw_GetBiasMdps(&estimator) > 300L);
  assert(ProcessedImuYaw_GetBiasMdps(&estimator) <= 750L);
  assert(ProcessedImuYaw_GetCorrectedRateMdps(&estimator) < 100L);
  assert(ProcessedImuYaw_GetConfidenceX1000(&estimator) > 600U);
}

static void TestTurnFreezesBiasAndKeepsDirection(void)
{
  ProcessedImuYaw estimator;
  int32_t bias_before_turn;
  unsigned int sample;
  ProcessedImuYaw_Init(&estimator);
  for (sample = 0U; sample < 250U; ++sample)
  {
    ProcessedImuYaw_Update(&estimator, 300L, 20U, true, true);
  }
  bias_before_turn = ProcessedImuYaw_GetBiasMdps(&estimator);
  ProcessedImuYaw_ZeroRelativeYaw(&estimator);
  for (sample = 0U; sample < 100U; ++sample)
  {
    ProcessedImuYaw_Update(&estimator, 15000L, 20U, true, false);
  }
  assert(ProcessedImuYaw_GetBiasMdps(&estimator) == bias_before_turn);
  assert(ProcessedImuYaw_GetRelativeYawMdeg(&estimator) > 9000L);
}

static void TestBadTimingOrSensorCannotAccumulate(void)
{
  ProcessedImuYaw estimator;
  ProcessedImuYaw_Init(&estimator);
  ProcessedImuYaw_Update(&estimator, 10000L, 200U, true, true);
  ProcessedImuYaw_Update(&estimator, 10000L, 20U, false, true);
  assert(ProcessedImuYaw_GetRelativeYawMdeg(&estimator) == 0L);
  assert(ProcessedImuYaw_GetConfidenceX1000(&estimator) == 0U);
}

int main(void)
{
  TestBiasIsBoundedAndReducesStraightDrift();
  TestTurnFreezesBiasAndKeepsDirection();
  TestBadTimingOrSensorCannotAccumulate();
  puts("processed IMU yaw C tests passed");
  return 0;
}
