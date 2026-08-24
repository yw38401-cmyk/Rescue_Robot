#include <assert.h>
#include <stdio.h>

#include "s_curve_velocity_profile.h"

int main(void)
{
  SCurveVelocityProfile profile;
  SCurveVelocityProfileConfig config = {20.0f, 100.0f};
  float previous_velocity = 0.0f;
  float previous_acceleration = 0.0f;

  SCurveVelocityProfile_Init(&profile, &config, 0.0f);
  for (int index = 0; index < 100; ++index)
  {
    float velocity = SCurveVelocityProfile_Update(&profile, 10.0f, 20U);
    float acceleration_change = profile.acceleration - previous_acceleration;
    assert(velocity >= previous_velocity);
    assert(profile.acceleration <= 20.0f);
    assert(acceleration_change <= 2.001f);
    assert(acceleration_change >= -2.001f);
    previous_velocity = velocity;
    previous_acceleration = profile.acceleration;
  }
  assert(profile.velocity > 9.99f && profile.velocity < 10.01f);

  for (int index = 0; index < 100; ++index)
  {
    (void)SCurveVelocityProfile_Update(&profile, 0.0f, 20U);
  }
  assert(profile.velocity > -0.01f && profile.velocity < 0.01f);

  SCurveVelocityProfile_Stop(&profile);
  assert(profile.velocity == 0.0f && profile.acceleration == 0.0f);

  puts("S-curve velocity profile tests passed");
  return 0;
}
