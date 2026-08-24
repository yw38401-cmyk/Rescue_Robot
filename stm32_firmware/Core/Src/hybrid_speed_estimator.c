#include "hybrid_speed_estimator.h"

static int32_t AbsoluteInt32(int32_t value)
{
  if (value < 0)
  {
    return -value;
  }
  return value;
}

void HybridSpeedEstimator_Init(HybridSpeedEstimator *estimator,
                               const HybridSpeedEstimatorConfig *config)
{
  if (estimator == 0 || config == 0)
  {
    return;
  }
  estimator->config = *config;
  estimator->accumulated_counts = 0;
  estimator->accumulated_ms = 0U;
  estimator->no_motion_ms = 0U;
  estimator->window_speed_counts_per_sample = 0.0f;
  estimator->filtered_speed_counts_per_sample = 0.0f;
  estimator->initialized = false;
}

float HybridSpeedEstimator_Update(HybridSpeedEstimator *estimator,
                                  int32_t delta_counts,
                                  uint32_t elapsed_ms)
{
  float instant_speed;
  float selected_speed;
  bool enough_counts;
  bool window_expired;

  if (estimator == 0 || elapsed_ms == 0U ||
      estimator->config.nominal_sample_ms == 0U)
  {
    return 0.0f;
  }

  instant_speed = (float)delta_counts;
  instant_speed *= (float)estimator->config.nominal_sample_ms;
  instant_speed /= (float)elapsed_ms;

  estimator->accumulated_counts += delta_counts;
  estimator->accumulated_ms += elapsed_ms;
  if (delta_counts == 0)
  {
    estimator->no_motion_ms += elapsed_ms;
  }
  else
  {
    estimator->no_motion_ms = 0U;
  }

  enough_counts = AbsoluteInt32(estimator->accumulated_counts) >=
                  estimator->config.low_speed_count_threshold;
  window_expired = estimator->accumulated_ms >=
                   estimator->config.maximum_window_ms;
  if ((enough_counts || window_expired) && estimator->accumulated_ms > 0U)
  {
    estimator->window_speed_counts_per_sample =
        (float)estimator->accumulated_counts *
        (float)estimator->config.nominal_sample_ms /
        (float)estimator->accumulated_ms;
    estimator->accumulated_counts = 0;
    estimator->accumulated_ms = 0U;
  }

  if (AbsoluteInt32(delta_counts) >=
      estimator->config.low_speed_count_threshold)
  {
    selected_speed = instant_speed;
  }
  else
  {
    selected_speed = estimator->window_speed_counts_per_sample;
  }

  if (estimator->no_motion_ms >= estimator->config.zero_timeout_ms)
  {
    estimator->window_speed_counts_per_sample = 0.0f;
    estimator->filtered_speed_counts_per_sample = 0.0f;
    estimator->initialized = true;
    return 0.0f;
  }

  if (!estimator->initialized)
  {
    estimator->filtered_speed_counts_per_sample = selected_speed;
    estimator->initialized = true;
  }
  else
  {
    estimator->filtered_speed_counts_per_sample +=
        estimator->config.filter_alpha *
        (selected_speed - estimator->filtered_speed_counts_per_sample);
  }
  return estimator->filtered_speed_counts_per_sample;
}
