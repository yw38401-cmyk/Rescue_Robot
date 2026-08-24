#include "distance_profile_controller.h"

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

void DistanceProfileController_Init(DistanceProfileController *controller,
                                    int32_t target_counts,
                                    int32_t slowdown_counts,
                                    uint32_t acceleration_ms,
                                    float minimum_speed_counts,
                                    float cruise_speed_counts)
{
  controller->target_counts = target_counts;
  controller->slowdown_counts = slowdown_counts;
  controller->acceleration_ms = acceleration_ms;
  controller->minimum_speed_counts = minimum_speed_counts;
  controller->cruise_speed_counts = cruise_speed_counts;
}

float DistanceProfileController_Update(const DistanceProfileController *controller,
                                       int32_t progress_counts,
                                       uint32_t elapsed_ms)
{
  int32_t remaining_counts;
  float target_speed;

  if (progress_counts >= controller->target_counts)
  {
    return 0.0f;
  }

  target_speed = controller->cruise_speed_counts;
  if ((controller->acceleration_ms > 0U) &&
      (elapsed_ms < controller->acceleration_ms))
  {
    float ratio = (float)elapsed_ms / (float)controller->acceleration_ms;
    target_speed = controller->minimum_speed_counts +
        (controller->cruise_speed_counts -
         controller->minimum_speed_counts) * ratio;
  }

  remaining_counts = controller->target_counts - progress_counts;
  if ((controller->slowdown_counts > 0L) &&
      (remaining_counts < controller->slowdown_counts))
  {
    float ratio = (float)remaining_counts /
                  (float)controller->slowdown_counts;
    float slowdown_speed = controller->minimum_speed_counts +
        (controller->cruise_speed_counts -
         controller->minimum_speed_counts) * ratio;
    if (slowdown_speed < target_speed)
    {
      target_speed = slowdown_speed;
    }
  }

  return LimitFloat(target_speed,
                    controller->minimum_speed_counts,
                    controller->cruise_speed_counts);
}

bool DistanceProfileController_IsComplete(const DistanceProfileController *controller,
                                          int32_t progress_counts)
{
  return progress_counts >= controller->target_counts;
}
