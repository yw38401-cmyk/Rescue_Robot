#include "s_curve_velocity_profile.h"

static float ClampFloat(float value, float minimum, float maximum)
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

static float AbsoluteFloat(float value)
{
  if (value < 0.0f)
  {
    return -value;
  }
  return value;
}

void SCurveVelocityProfile_Init(SCurveVelocityProfile *profile,
                                const SCurveVelocityProfileConfig *config,
                                float initial_velocity)
{
  if (profile == 0 || config == 0)
  {
    return;
  }
  profile->config = *config;
  profile->velocity = initial_velocity;
  profile->acceleration = 0.0f;
}

float SCurveVelocityProfile_Update(SCurveVelocityProfile *profile,
                                   float target_velocity,
                                   uint32_t elapsed_ms)
{
  float dt_seconds;
  float velocity_error;
  float desired_acceleration;
  float maximum_acceleration_change;
  float acceleration_change;
  float direction;
  float acceleration_toward_target;
  float braking_velocity_change;
  float previous_error;
  float next_error;

  if (profile == 0 || elapsed_ms == 0U)
  {
    return 0.0f;
  }

  dt_seconds = (float)elapsed_ms / 1000.0f;
  velocity_error = target_velocity - profile->velocity;
  if (velocity_error > 0.0f)
  {
    direction = 1.0f;
  }
  else if (velocity_error < 0.0f)
  {
    direction = -1.0f;
  }
  else
  {
    direction = 0.0f;
  }

  acceleration_toward_target = profile->acceleration * direction;
  if (profile->config.maximum_jerk_per_second_squared > 0.0f)
  {
    braking_velocity_change = acceleration_toward_target *
                              acceleration_toward_target;
    braking_velocity_change /=
        2.0f * profile->config.maximum_jerk_per_second_squared;
  }
  else
  {
    braking_velocity_change = 0.0f;
  }

  /*
   * 当当前加速度继续维持会来不及在目标速度处降为0时，先把期望
   * 加速度切到0，让jerk限幅逐周期平滑卸载加速度，避免到点硬切。
   */
  if (direction == 0.0f)
  {
    desired_acceleration = 0.0f;
  }
  else if (acceleration_toward_target > 0.0f &&
           AbsoluteFloat(velocity_error) <= braking_velocity_change)
  {
    desired_acceleration = 0.0f;
  }
  else
  {
    desired_acceleration =
        direction * profile->config.maximum_acceleration_per_second;
  }

  maximum_acceleration_change =
      profile->config.maximum_jerk_per_second_squared * dt_seconds;
  acceleration_change = desired_acceleration - profile->acceleration;
  acceleration_change = ClampFloat(acceleration_change,
                                   -maximum_acceleration_change,
                                   maximum_acceleration_change);
  profile->acceleration += acceleration_change;
  profile->acceleration = ClampFloat(
      profile->acceleration,
      -profile->config.maximum_acceleration_per_second,
      profile->config.maximum_acceleration_per_second);

  previous_error = target_velocity - profile->velocity;
  profile->velocity += profile->acceleration * dt_seconds;
  next_error = target_velocity - profile->velocity;
  if ((previous_error > 0.0f && next_error < 0.0f) ||
      (previous_error < 0.0f && next_error > 0.0f))
  {
    profile->velocity = target_velocity;
    profile->acceleration = 0.0f;
  }
  return profile->velocity;
}

void SCurveVelocityProfile_Stop(SCurveVelocityProfile *profile)
{
  if (profile == 0)
  {
    return;
  }
  profile->velocity = 0.0f;
  profile->acceleration = 0.0f;
}
