#include <assert.h>
#include <stdio.h>

#include "hybrid_speed_estimator.h"

int main(void)
{
  HybridSpeedEstimator estimator;
  HybridSpeedEstimatorConfig config = {20U, 100U, 200U, 3, 1.0f};
  float speed;

  HybridSpeedEstimator_Init(&estimator, &config);
  speed = HybridSpeedEstimator_Update(&estimator, 0, 20U);
  assert(speed == 0.0f);
  speed = HybridSpeedEstimator_Update(&estimator, 1, 20U);
  assert(speed == 0.0f);
  speed = HybridSpeedEstimator_Update(&estimator, 1, 20U);
  assert(speed == 0.0f);
  speed = HybridSpeedEstimator_Update(&estimator, 1, 20U);
  assert(speed > 0.74f && speed < 0.76f);

  speed = HybridSpeedEstimator_Update(&estimator, 6, 20U);
  assert(speed > 5.99f && speed < 6.01f);

  HybridSpeedEstimator_Init(&estimator, &config);
  (void)HybridSpeedEstimator_Update(&estimator, -1, 20U);
  (void)HybridSpeedEstimator_Update(&estimator, -1, 20U);
  speed = HybridSpeedEstimator_Update(&estimator, -1, 20U);
  assert(speed < -0.99f && speed > -1.01f);

  for (int index = 0; index < 10; ++index)
  {
    speed = HybridSpeedEstimator_Update(&estimator, 0, 20U);
  }
  assert(speed == 0.0f);

  puts("hybrid speed estimator tests passed");
  return 0;
}
