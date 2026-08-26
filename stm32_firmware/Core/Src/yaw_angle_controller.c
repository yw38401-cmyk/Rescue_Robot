#include "yaw_angle_controller.h"

void YawAngleController_Init(YawAngleController *controller,
                             int32_t target_mdeg,
                             int32_t tolerance_mdeg,
                             float kp_mdps_per_mdeg,
                             int32_t maximum_rate_mdps)
{
  controller->target_mdeg = target_mdeg;
  controller->tolerance_mdeg = tolerance_mdeg;
  controller->kp_mdps_per_mdeg = kp_mdps_per_mdeg;
  controller->maximum_rate_mdps = maximum_rate_mdps;
}

void YawAngleController_SetTarget(YawAngleController *controller,
                                  int32_t target_mdeg)
{
  controller->target_mdeg = target_mdeg;
}

int32_t YawAngleController_Update(const YawAngleController *controller,
                                  int32_t relative_yaw_mdeg)
{
  int32_t error_mdeg = controller->target_mdeg - relative_yaw_mdeg;
  int32_t absolute_error_mdeg = error_mdeg;
  float target_rate_mdps;

  if (absolute_error_mdeg < 0L)
  {
    absolute_error_mdeg = -absolute_error_mdeg;
  }
  if (absolute_error_mdeg <= controller->tolerance_mdeg)
  {
    return 0L;
  }

  target_rate_mdps = controller->kp_mdps_per_mdeg * (float)error_mdeg;
  if (target_rate_mdps > (float)controller->maximum_rate_mdps)
  {
    target_rate_mdps = (float)controller->maximum_rate_mdps;
  }
  if (target_rate_mdps < (float)-controller->maximum_rate_mdps)
  {
    target_rate_mdps = (float)-controller->maximum_rate_mdps;
  }
  return (int32_t)target_rate_mdps;
}

bool YawAngleController_IsComplete(const YawAngleController *controller,
                                   int32_t relative_yaw_mdeg)
{
  int32_t error_mdeg = controller->target_mdeg - relative_yaw_mdeg;
  if (error_mdeg < 0L)
  {
    error_mdeg = -error_mdeg;
  }
  return error_mdeg <= controller->tolerance_mdeg;
}
