#ifndef S_CURVE_VELOCITY_PROFILE_H
#define S_CURVE_VELOCITY_PROFILE_H

#include <stdint.h>

typedef struct
{
  float maximum_acceleration_per_second;
  float maximum_jerk_per_second_squared;
} SCurveVelocityProfileConfig;

typedef struct
{
  SCurveVelocityProfileConfig config;
  float velocity;
  float acceleration;
} SCurveVelocityProfile;

void SCurveVelocityProfile_Init(SCurveVelocityProfile *profile,
                                const SCurveVelocityProfileConfig *config,
                                float initial_velocity);
float SCurveVelocityProfile_Update(SCurveVelocityProfile *profile,
                                   float target_velocity,
                                   uint32_t elapsed_ms);
void SCurveVelocityProfile_Stop(SCurveVelocityProfile *profile);

#endif
