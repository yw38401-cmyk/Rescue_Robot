#include <assert.h>
#include <stdio.h>

#include "distance_profile_controller.h"

int main(void)
{
  DistanceProfileController controller;
  float target;

  DistanceProfileController_Init(&controller,
                                 4000L, 1000L, 400U, 10.0f, 30.0f);

  target = DistanceProfileController_Update(&controller, 0L, 0U);
  assert(target == 10.0f);
  target = DistanceProfileController_Update(&controller, 0L, 200U);
  assert(target == 20.0f);
  target = DistanceProfileController_Update(&controller, 0L, 400U);
  assert(target == 30.0f);

  target = DistanceProfileController_Update(&controller, 3000L, 1000U);
  assert(target == 30.0f);
  target = DistanceProfileController_Update(&controller, 3500L, 1000U);
  assert(target == 20.0f);
  target = DistanceProfileController_Update(&controller, 3900L, 1000U);
  assert(target > 11.9f && target < 12.1f);
  target = DistanceProfileController_Update(&controller, 4000L, 1000U);
  assert(target == 0.0f);

  assert(!DistanceProfileController_IsComplete(&controller, 3999L));
  assert(DistanceProfileController_IsComplete(&controller, 4000L));
  assert(DistanceProfileController_IsComplete(&controller, 4010L));

  puts("distance profile controller tests passed");
  return 0;
}
