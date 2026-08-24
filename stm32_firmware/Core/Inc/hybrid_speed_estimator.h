#ifndef HYBRID_SPEED_ESTIMATOR_H
#define HYBRID_SPEED_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t nominal_sample_ms;
  uint32_t maximum_window_ms;
  uint32_t zero_timeout_ms;
  int32_t low_speed_count_threshold;
  float filter_alpha;
} HybridSpeedEstimatorConfig;

typedef struct
{
  HybridSpeedEstimatorConfig config;
  int32_t accumulated_counts;
  uint32_t accumulated_ms;
  uint32_t no_motion_ms;
  float window_speed_counts_per_sample;
  float filtered_speed_counts_per_sample;
  bool initialized;
} HybridSpeedEstimator;

void HybridSpeedEstimator_Init(HybridSpeedEstimator *estimator,
                               const HybridSpeedEstimatorConfig *config);
float HybridSpeedEstimator_Update(HybridSpeedEstimator *estimator,
                                  int32_t delta_counts,
                                  uint32_t elapsed_ms);

#endif
