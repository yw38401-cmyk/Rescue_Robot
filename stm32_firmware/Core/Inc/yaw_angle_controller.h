#ifndef YAW_ANGLE_CONTROLLER_H
#define YAW_ANGLE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/** 航向角外环，输入相对角度，输出目标角速度。 */
typedef struct
{
  int32_t target_mdeg;
  int32_t tolerance_mdeg;
  float kp_mdps_per_mdeg;
  int32_t maximum_rate_mdps;
} YawAngleController;

void YawAngleController_Init(YawAngleController *controller,
                             int32_t target_mdeg,
                             int32_t tolerance_mdeg,
                             float kp_mdps_per_mdeg,
                             int32_t maximum_rate_mdps);
void YawAngleController_SetTarget(YawAngleController *controller,
                                  int32_t target_mdeg);
int32_t YawAngleController_Update(const YawAngleController *controller,
                                  int32_t relative_yaw_mdeg);
bool YawAngleController_IsComplete(const YawAngleController *controller,
                                   int32_t relative_yaw_mdeg);

#endif /* YAW_ANGLE_CONTROLLER_H */
