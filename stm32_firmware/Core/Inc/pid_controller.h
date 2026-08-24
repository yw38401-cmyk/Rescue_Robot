#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>

/** 通用带条件积分抗饱和的 PID；当前底盘内层实际使用 PI。 */
typedef struct
{
  float kp;
  float ki;
  float kd;
  float integral;
  float previous_error;
  float integral_min;
  float integral_max;
  float output_min;
  float output_max;
  bool has_previous_error;
} PidController;

void PidController_Init(PidController *controller,
                        float kp,
                        float ki,
                        float kd,
                        float integral_min,
                        float integral_max,
                        float output_min,
                        float output_max);
void PidController_Reset(PidController *controller);
float PidController_Update(PidController *controller,
                           float target,
                           float measurement,
                           float dt_seconds);

#endif /* PID_CONTROLLER_H */
