#ifndef PROCESSED_IMU_YAW_H
#define PROCESSED_IMU_YAW_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int32_t rate_history_mdps[3];
  uint8_t history_count;
  uint8_t history_next;
  float filtered_rate_mdps;
  float bias_mdps;
  float relative_yaw_mdeg;
  float confidence;
  bool initialized;
} ProcessedImuYaw;

void ProcessedImuYaw_Init(ProcessedImuYaw *estimator);
void ProcessedImuYaw_ZeroRelativeYaw(ProcessedImuYaw *estimator);
void ProcessedImuYaw_Update(ProcessedImuYaw *estimator,
                            int32_t raw_rate_mdps,
                            uint32_t dt_ms,
                            bool sensor_healthy,
                            bool adaptation_allowed);
int32_t ProcessedImuYaw_GetCorrectedRateMdps(
    const ProcessedImuYaw *estimator);
int32_t ProcessedImuYaw_GetRelativeYawMdeg(
    const ProcessedImuYaw *estimator);
int32_t ProcessedImuYaw_GetBiasMdps(const ProcessedImuYaw *estimator);
uint16_t ProcessedImuYaw_GetConfidenceX1000(
    const ProcessedImuYaw *estimator);

#endif
