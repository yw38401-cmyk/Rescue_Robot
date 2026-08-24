#ifndef YAW_RATE_CONTROLLER_H
#define YAW_RATE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float target_dps;
  float feedforward_difference;
  float kp_counts_per_dps;
  float ki_counts_per_dps_second;
  float integral_limit_dps_second;
  float integral_zone_dps;
  float maximum_difference;
  float filter_alpha;
  float filtered_rate_dps;
  float integral_dps_second;
  bool filter_ready;
} YawRateController;

void YawRateController_Init(YawRateController *controller,
                            float target_dps,
                            float feedforward_difference,
                            float kp_counts_per_dps,
                            float ki_counts_per_dps_second,
                            float integral_limit_dps_second,
                            float integral_zone_dps,
                            float maximum_difference,
                            float filter_alpha);

void YawRateController_SetTarget(YawRateController *controller,
                                 float target_dps,
                                 float feedforward_difference);

float YawRateController_Update(YawRateController *controller,
                               int32_t measured_rate_mdps,
                               float dt_seconds);

#endif
