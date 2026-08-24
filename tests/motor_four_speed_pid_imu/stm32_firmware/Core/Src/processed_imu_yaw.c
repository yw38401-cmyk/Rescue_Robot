#include "processed_imu_yaw.h"

#define PROCESSED_YAW_FILTER_TIME_CONSTANT_MS 250.0f
#define PROCESSED_YAW_BIAS_TIME_CONSTANT_MS 2500.0f
#define PROCESSED_YAW_BIAS_SLEW_MDPS_PER_S 120.0f
#define PROCESSED_YAW_BIAS_LIMIT_MDPS 750.0f
#define PROCESSED_YAW_CONFIDENCE_RISE_MS 3000.0f
#define PROCESSED_YAW_CONFIDENCE_DECAY_MS 1000.0f
#define PROCESSED_YAW_CONFIDENCE_TARGET 0.70f

static float LimitFloat(float value, float minimum, float maximum)
{
  if (value < minimum) { return minimum; }
  if (value > maximum) { return maximum; }
  return value;
}

static int32_t MedianRate(const ProcessedImuYaw *estimator)
{
  int32_t a = estimator->rate_history_mdps[0];
  int32_t b = estimator->rate_history_mdps[1];
  int32_t c = estimator->rate_history_mdps[2];
  int32_t temporary;

  if (estimator->history_count == 1U) { return a; }
  if (estimator->history_count == 2U) { return (a + b) / 2L; }
  if (a > b) { temporary = a; a = b; b = temporary; }
  if (b > c) { temporary = b; b = c; c = temporary; }
  if (a > b) { temporary = a; a = b; b = temporary; }
  return b;
}

void ProcessedImuYaw_Init(ProcessedImuYaw *estimator)
{
  uint8_t index;
  for (index = 0U; index < 3U; ++index)
  {
    estimator->rate_history_mdps[index] = 0L;
  }
  estimator->history_count = 0U;
  estimator->history_next = 0U;
  estimator->filtered_rate_mdps = 0.0f;
  estimator->bias_mdps = 0.0f;
  estimator->relative_yaw_mdeg = 0.0f;
  estimator->confidence = 0.0f;
  estimator->initialized = false;
}

void ProcessedImuYaw_ZeroRelativeYaw(ProcessedImuYaw *estimator)
{
  /* 保留PB3后静止阶段学到的动态零偏，只为新距离动作建立相对零点。 */
  estimator->relative_yaw_mdeg = 0.0f;
}

void ProcessedImuYaw_Update(ProcessedImuYaw *estimator,
                            int32_t raw_rate_mdps,
                            uint32_t dt_ms,
                            bool sensor_healthy,
                            bool adaptation_allowed)
{
  int32_t median_rate_mdps;
  float filter_alpha;
  float confidence_alpha;
  float dt_seconds;

  if ((dt_ms < 5U) || (dt_ms > 100U) || !sensor_healthy)
  {
    estimator->confidence = 0.0f;
    return;
  }

  estimator->rate_history_mdps[estimator->history_next] = raw_rate_mdps;
  estimator->history_next = (uint8_t)((estimator->history_next + 1U) % 3U);
  if (estimator->history_count < 3U) { ++estimator->history_count; }
  median_rate_mdps = MedianRate(estimator);

  if (!estimator->initialized)
  {
    estimator->filtered_rate_mdps = (float)median_rate_mdps;
    estimator->initialized = true;
  }
  else
  {
    filter_alpha = (float)dt_ms /
        (PROCESSED_YAW_FILTER_TIME_CONSTANT_MS + (float)dt_ms);
    estimator->filtered_rate_mdps += filter_alpha *
        ((float)median_rate_mdps - estimator->filtered_rate_mdps);
  }

  if (adaptation_allowed)
  {
    float requested_step =
        (estimator->filtered_rate_mdps - estimator->bias_mdps) *
        (float)dt_ms / PROCESSED_YAW_BIAS_TIME_CONSTANT_MS;
    float maximum_step = PROCESSED_YAW_BIAS_SLEW_MDPS_PER_S *
        ((float)dt_ms / 1000.0f);
    requested_step = LimitFloat(requested_step, -maximum_step, maximum_step);
    estimator->bias_mdps = LimitFloat(
        estimator->bias_mdps + requested_step,
        -PROCESSED_YAW_BIAS_LIMIT_MDPS,
        PROCESSED_YAW_BIAS_LIMIT_MDPS);
    confidence_alpha = (float)dt_ms /
        (PROCESSED_YAW_CONFIDENCE_RISE_MS + (float)dt_ms);
    estimator->confidence += confidence_alpha *
        (PROCESSED_YAW_CONFIDENCE_TARGET - estimator->confidence);
  }
  else
  {
    confidence_alpha = (float)dt_ms /
        (PROCESSED_YAW_CONFIDENCE_DECAY_MS + (float)dt_ms);
    estimator->confidence += confidence_alpha * (0.0f - estimator->confidence);
  }

  dt_seconds = (float)dt_ms / 1000.0f;
  estimator->relative_yaw_mdeg +=
      (estimator->filtered_rate_mdps - estimator->bias_mdps) * dt_seconds;
  estimator->relative_yaw_mdeg = LimitFloat(
      estimator->relative_yaw_mdeg, -10000.0f, 10000.0f);
}

int32_t ProcessedImuYaw_GetCorrectedRateMdps(
    const ProcessedImuYaw *estimator)
{
  return (int32_t)(estimator->filtered_rate_mdps - estimator->bias_mdps);
}

int32_t ProcessedImuYaw_GetRelativeYawMdeg(
    const ProcessedImuYaw *estimator)
{
  return (int32_t)estimator->relative_yaw_mdeg;
}

int32_t ProcessedImuYaw_GetBiasMdps(const ProcessedImuYaw *estimator)
{
  return (int32_t)estimator->bias_mdps;
}

uint16_t ProcessedImuYaw_GetConfidenceX1000(
    const ProcessedImuYaw *estimator)
{
  float limited = LimitFloat(estimator->confidence, 0.0f, 0.70f);
  return (uint16_t)(limited * 1000.0f + 0.5f);
}
