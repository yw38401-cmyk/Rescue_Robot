#include "imu_window_stats.h"

#include "onboard_imu_test.h"

#include <stdbool.h>
#include <limits.h>

static uint32_t s_last_sample_count;
static uint16_t s_count;
static int32_t s_acmag_min;
static int32_t s_acmag_max;
static int64_t s_acmag_sum;
static int32_t s_yaw_rate_min;
static int32_t s_yaw_rate_max;
static int64_t s_yaw_rate_sum;
static int32_t s_filtered_yaw_rate;
static bool s_filter_ready;

static void ResetWindow(void)
{
  s_count = 0U;
  s_acmag_min = INT32_MAX;
  s_acmag_max = INT32_MIN;
  s_acmag_sum = 0LL;
  s_yaw_rate_min = INT32_MAX;
  s_yaw_rate_max = INT32_MIN;
  s_yaw_rate_sum = 0LL;
}

void ImuWindowStats_Init(void)
{
  s_last_sample_count = g_onboard_imu_test_sample_count;
  s_filtered_yaw_rate = 0L;
  s_filter_ready = false;
  ResetWindow();
}

void ImuWindowStats_Task(void)
{
  int32_t acmag;
  int32_t yaw_rate;
  uint32_t sample_count = g_onboard_imu_test_sample_count;
  if ((sample_count == s_last_sample_count) ||
      !g_onboard_imu_test_sample.valid)
  {
    return;
  }
  s_last_sample_count = sample_count;
  acmag = g_onboard_imu_test_sample.accel_cal_norm_mg;
  yaw_rate = g_onboard_imu_test_yaw_rate_mdps;
  if (acmag < s_acmag_min) { s_acmag_min = acmag; }
  if (acmag > s_acmag_max) { s_acmag_max = acmag; }
  if (yaw_rate < s_yaw_rate_min) { s_yaw_rate_min = yaw_rate; }
  if (yaw_rate > s_yaw_rate_max) { s_yaw_rate_max = yaw_rate; }
  s_acmag_sum += acmag;
  s_yaw_rate_sum += yaw_rate;
  if (!s_filter_ready)
  {
    s_filtered_yaw_rate = yaw_rate;
    s_filter_ready = true;
  }
  else
  {
    /* 104Hz附近采样的一阶IIR，alpha=0.2；只用于观测，暂不参与控制。 */
    s_filtered_yaw_rate += (yaw_rate - s_filtered_yaw_rate) / 5L;
  }
  if (s_count < UINT16_MAX) { ++s_count; }
}

void ImuWindowStats_TakeSnapshot(ImuWindowSnapshot *snapshot)
{
  snapshot->count = s_count;
  snapshot->yaw_rate_filtered_mdps = s_filtered_yaw_rate;
  if (s_count == 0U)
  {
    snapshot->acmag_min_mg = 0L;
    snapshot->acmag_max_mg = 0L;
    snapshot->acmag_mean_mg = 0L;
    snapshot->yaw_rate_min_mdps = 0L;
    snapshot->yaw_rate_max_mdps = 0L;
    snapshot->yaw_rate_mean_mdps = 0L;
  }
  else
  {
    snapshot->acmag_min_mg = s_acmag_min;
    snapshot->acmag_max_mg = s_acmag_max;
    snapshot->acmag_mean_mg = (int32_t)(s_acmag_sum / s_count);
    snapshot->yaw_rate_min_mdps = s_yaw_rate_min;
    snapshot->yaw_rate_max_mdps = s_yaw_rate_max;
    snapshot->yaw_rate_mean_mdps = (int32_t)(s_yaw_rate_sum / s_count);
  }
  ResetWindow();
}
