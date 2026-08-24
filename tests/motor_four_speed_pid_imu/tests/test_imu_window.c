#include <assert.h>
#include <stdio.h>

#include "imu_window_stats.h"
#include "onboard_imu_test.h"

volatile uint32_t g_onboard_imu_test_sample_count = 0U;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

int main(void)
{
  ImuWindowSnapshot snapshot;
  ImuWindowStats_Init();
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.accel_cal_norm_mg = 990;
  g_onboard_imu_test_yaw_rate_mdps = 100;
  ++g_onboard_imu_test_sample_count;
  ImuWindowStats_Task();
  g_onboard_imu_test_sample.accel_cal_norm_mg = 1010;
  g_onboard_imu_test_yaw_rate_mdps = 600;
  ++g_onboard_imu_test_sample_count;
  ImuWindowStats_Task();
  ImuWindowStats_TakeSnapshot(&snapshot);
  assert(snapshot.count == 2U);
  assert(snapshot.acmag_min_mg == 990 && snapshot.acmag_max_mg == 1010);
  assert(snapshot.acmag_mean_mg == 1000);
  assert(snapshot.yaw_rate_mean_mdps == 350);
  assert(snapshot.yaw_rate_filtered_mdps == 200);
  puts("IMU 104Hz window tests passed");
  return 0;
}
