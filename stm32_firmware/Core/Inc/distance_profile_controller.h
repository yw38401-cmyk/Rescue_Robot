#ifndef DISTANCE_PROFILE_CONTROLLER_H
#define DISTANCE_PROFILE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int32_t target_counts;
  int32_t slowdown_counts;
  uint32_t acceleration_ms;
  float minimum_speed_counts;
  float cruise_speed_counts;
} DistanceProfileController;

void DistanceProfileController_Init(DistanceProfileController *controller,
                                    int32_t target_counts,
                                    int32_t slowdown_counts,
                                    uint32_t acceleration_ms,
                                    float minimum_speed_counts,
                                    float cruise_speed_counts);
float DistanceProfileController_Update(const DistanceProfileController *controller,
                                       int32_t progress_counts,
                                       uint32_t elapsed_ms);
bool DistanceProfileController_IsComplete(const DistanceProfileController *controller,
                                          int32_t progress_counts);

#endif
