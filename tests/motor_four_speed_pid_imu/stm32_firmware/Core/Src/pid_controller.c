#include "pid_controller.h"

static float LimitFloat(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

void PidController_Init(PidController *controller,
                        float kp,
                        float ki,
                        float kd,
                        float integral_min,
                        float integral_max,
                        float output_min,
                        float output_max)
{
  controller->kp = kp;
  controller->ki = ki;
  controller->kd = kd;
  controller->integral_min = integral_min;
  controller->integral_max = integral_max;
  controller->output_min = output_min;
  controller->output_max = output_max;
  PidController_Reset(controller);
}

void PidController_Reset(PidController *controller)
{
  controller->integral = 0.0f;
  controller->previous_error = 0.0f;
  controller->has_previous_error = false;
}

float PidController_Update(PidController *controller,
                           float target,
                           float measurement,
                           float dt_seconds)
{
  float error;
  float derivative;
  float proposed_integral;
  float unclamped_output;
  float output;
  bool saturated_high;
  bool saturated_low;

  if (dt_seconds <= 0.0f)
  {
    return 0.0f;
  }

  error = target - measurement;
  derivative = 0.0f;
  if (controller->has_previous_error)
  {
    derivative = (error - controller->previous_error) / dt_seconds;
  }

  proposed_integral = controller->integral + error * dt_seconds;
  proposed_integral = LimitFloat(proposed_integral,
                                 controller->integral_min,
                                 controller->integral_max);

  unclamped_output = controller->kp * error;
  unclamped_output += controller->ki * proposed_integral;
  unclamped_output += controller->kd * derivative;
  output = LimitFloat(unclamped_output,
                      controller->output_min,
                      controller->output_max);

  /*
   * 条件积分抗饱和：输出已经顶到上限且误差仍要求继续增大，或输出已经
   * 顶到下限且误差仍要求继续减小时，不接纳本周期的新积分。
   */
  saturated_high = (unclamped_output > controller->output_max) &&
                   (error > 0.0f);
  saturated_low = (unclamped_output < controller->output_min) &&
                  (error < 0.0f);
  if (!saturated_high && !saturated_low)
  {
    controller->integral = proposed_integral;
  }

  controller->previous_error = error;
  controller->has_previous_error = true;
  return output;
}
