#ifndef IMU_WINDOW_STATS_H
#define IMU_WINDOW_STATS_H

#include <stdint.h>

typedef struct
{
  uint16_t count;
  int32_t acmag_min_mg;
  int32_t acmag_max_mg;
  int32_t acmag_mean_mg;
  int32_t yaw_rate_min_mdps;
  int32_t yaw_rate_max_mdps;
  int32_t yaw_rate_mean_mdps;
  int32_t yaw_rate_filtered_mdps;
} ImuWindowSnapshot;

void ImuWindowStats_Init(void);
void ImuWindowStats_Task(void);
void ImuWindowStats_TakeSnapshot(ImuWindowSnapshot *snapshot);

#endif
