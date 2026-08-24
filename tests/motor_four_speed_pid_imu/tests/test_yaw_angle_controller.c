#include <assert.h>
#include <stdio.h>

#include "yaw_angle_controller.h"

int main(void)
{
  YawAngleController controller;

  YawAngleController_Init(&controller, 30000L, 1000L, 0.5f, 8000L);
  assert(YawAngleController_Update(&controller, 0L) == 8000L);
  assert(YawAngleController_Update(&controller, 14000L) == 8000L);
  assert(YawAngleController_Update(&controller, 20000L) == 5000L);
  assert(YawAngleController_Update(&controller, 28000L) == 1000L);
  assert(!YawAngleController_IsComplete(&controller, 28999L));
  assert(YawAngleController_IsComplete(&controller, 29000L));
  assert(YawAngleController_Update(&controller, 29000L) == 0L);
  assert(YawAngleController_Update(&controller, 31000L) == 0L);

  YawAngleController_Init(&controller, -30000L, 1000L, 1.0f, 8000L);
  assert(YawAngleController_Update(&controller, 0L) == -8000L);
  assert(YawAngleController_Update(&controller, -24000L) == -6000L);
  assert(!YawAngleController_IsComplete(&controller, -28999L));
  assert(YawAngleController_IsComplete(&controller, -29000L));
  assert(YawAngleController_Update(&controller, -29000L) == 0L);
  assert(YawAngleController_IsComplete(&controller, -31000L));

  YawAngleController_SetTarget(&controller, 2000L);
  assert(controller.target_mdeg == 2000L);
  assert(YawAngleController_Update(&controller, 0L) == 2000L);

  puts("yaw-angle controller tests passed");
  return 0;
}
