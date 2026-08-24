#include "yaw_rate_controller.h"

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

void YawRateController_Init(YawRateController *controller,
                            float target_dps,
                            float feedforward_difference,
                            float kp_counts_per_dps,
                            float ki_counts_per_dps_second,
                            float integral_limit_dps_second,
                            float integral_zone_dps,
                            float maximum_difference,
                            float filter_alpha)
{
  controller->target_dps = target_dps;
  controller->feedforward_difference = feedforward_difference;
  controller->kp_counts_per_dps = kp_counts_per_dps;
  controller->ki_counts_per_dps_second = ki_counts_per_dps_second;
  controller->integral_limit_dps_second = integral_limit_dps_second;
  controller->integral_zone_dps = integral_zone_dps;
  controller->maximum_difference = maximum_difference;
  controller->filter_alpha = LimitFloat(filter_alpha, 0.0f, 1.0f);
  controller->filtered_rate_dps = 0.0f;
  controller->integral_dps_second = 0.0f;
  controller->filter_ready = false;
}

void YawRateController_SetTarget(YawRateController *controller,
                                 float target_dps,
                                 float feedforward_difference)
{
  controller->target_dps = target_dps;
  controller->feedforward_difference = feedforward_difference;
  if (target_dps == 0.0f)
  {
    controller->integral_dps_second = 0.0f;
  }
}

float YawRateController_Update(YawRateController *controller,
                               int32_t measured_rate_mdps,
                               float dt_seconds)
{
  float measured_rate_dps = (float)measured_rate_mdps / 1000.0f;
  float error_dps;
  float absolute_error_dps;
  float proposed_integral;
  float unclamped_difference;
  float difference;
  bool saturated_high = false;
  bool saturated_low = false;

  if (!controller->filter_ready)
  {
    controller->filtered_rate_dps = measured_rate_dps;
    controller->filter_ready = true;
  }
  else
  {
    controller->filtered_rate_dps += controller->filter_alpha *
        (measured_rate_dps - controller->filtered_rate_dps);
  }

  error_dps = controller->target_dps - controller->filtered_rate_dps;
  absolute_error_dps = error_dps;
  if (absolute_error_dps < 0.0f)
  {
    absolute_error_dps = -absolute_error_dps;
  }
  proposed_integral = controller->integral_dps_second;
  if ((dt_seconds > 0.0f) &&
      (absolute_error_dps <= controller->integral_zone_dps))
  {
    proposed_integral += error_dps * dt_seconds;
    proposed_integral = LimitFloat(
        proposed_integral,
        -controller->integral_limit_dps_second,
        controller->integral_limit_dps_second);
  }

  unclamped_difference = controller->feedforward_difference;
  unclamped_difference += controller->kp_counts_per_dps * error_dps;
  unclamped_difference += controller->ki_counts_per_dps_second *
      proposed_integral;

  /* 单次动作中不允许噪声把差速符号反转。正值为逆时针。 */
  if (controller->target_dps > 0.0f)
  {
    difference = LimitFloat(unclamped_difference,
                            0.0f,
                            controller->maximum_difference);
    saturated_high =
        (unclamped_difference > controller->maximum_difference) &&
        (error_dps > 0.0f);
    saturated_low = (unclamped_difference < 0.0f) && (error_dps < 0.0f);
  }
  else if (controller->target_dps < 0.0f)
  {
    difference = LimitFloat(unclamped_difference,
                            -controller->maximum_difference,
                            0.0f);
    saturated_high = (unclamped_difference > 0.0f) && (error_dps > 0.0f);
    saturated_low =
        (unclamped_difference < -controller->maximum_difference) &&
        (error_dps < 0.0f);
  }
  else
  {
    difference = 0.0f;
  }

  if (!saturated_high && !saturated_low)
  {
    controller->integral_dps_second = proposed_integral;
  }
  return difference;
}
