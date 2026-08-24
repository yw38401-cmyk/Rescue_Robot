#include <assert.h>
#include <stdio.h>

#include "imu_sideslip_observer.h"

static ImuSideslipObserverConfig MakeConfig(void)
{
  ImuSideslipObserverConfig config =
      {7.067f, 0.2f, 0.1f, 3.0f, 8.0f, 50.0f, 100.0f,
       12.0f, 500U, 20.0f,
       2000L, 1000L, 4000L, 400.0f, 0.0f, 120.0f, 0.0f};
  return config;
}

int main(void)
{
  ImuSideslipObserver observer;
  ImuSideslipObserverConfig config = MakeConfig();
  int32_t heading;
  unsigned int index;

  ImuSideslipObserver_Init(&observer, &config);
  assert(observer.suggested_heading_mdeg == 2000L);
  heading = ImuSideslipObserver_Update(
      &observer, -30L, 1000L, 0L, 0L, 50.0f, 20U, true, true);
  assert(heading == 2000L);

  ImuSideslipObserver_UpdateStationaryBias(&observer, 12L);
  for (index = 0U; index < 20U; ++index)
  {
    ImuSideslipObserver_UpdateStationaryBias(&observer, 12L);
  }
  ImuSideslipObserver_StartRun(&observer);

  /* 持续向右的加速度残差应生成负beta，并缓慢增加左蟹行目标。 */
  for (index = 0U; index < 20U; ++index)
  {
    heading = ImuSideslipObserver_Update(
        &observer, -18L, 1000L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(heading == 2000L);
  for (index = 0U; index < 80U; ++index)
  {
    heading = ImuSideslipObserver_Update(
        &observer, -18L, 1000L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(observer.lateral_velocity_mm_s < 0.0f);
  assert(observer.sideslip_angle_mdeg < 0L);
  assert(heading > 2000L);
  assert(heading <= 3000L);

  /* 镜像向左残差不能越过1度下限。 */
  for (index = 0U; index < 1000U; ++index)
  {
    heading = ImuSideslipObserver_Update(
        &observer, 80L, 1000L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(heading >= 1000L);
  assert(heading <= 4000L);

  /* 低速和影子阶段都只更新观测，不允许目标继续变化。 */
  heading = ImuSideslipObserver_Update(
      &observer, -100L, 1000L, 0L, 0L, 2.0f, 20U, true, true);
  assert(!observer.observation_active);
  assert(heading == observer.suggested_heading_mdeg);
  heading = ImuSideslipObserver_Update(
      &observer, -100L, 1000L, 0L, 0L, 50.0f, 20U, true, false);
  assert(!observer.observation_active);

  /* 运行后横滚重力投影造成的慢变偏置必须被新基线吸收，不能再用
   * 8秒记忆积到横向速度上限。历史配置alpha=0仍保持旧行为。 */
  config.running_bias_alpha = 0.02f;
  config.velocity_leak_time_s = 0.8f;
  ImuSideslipObserver_Init(&observer, &config);
  ImuSideslipObserver_UpdateStationaryBias(&observer, 0L);
  ImuSideslipObserver_StartRun(&observer);
  for (index = 0U; index < 1000U; ++index)
  {
    (void)ImuSideslipObserver_Update(
        &observer, 12L, 1000L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(observer.lateral_bias_mg > 11.0f);
  assert(observer.lateral_bias_mg < 13.0f);
  assert(observer.lateral_velocity_mm_s > -5.0f);
  assert(observer.lateral_velocity_mm_s < 5.0f);

  /* 三轴修正版应把持续横滚的约100 mg重力投影扣除，同时保留随后
   * 快速向右横向加速度产生的负趋势。 */
  config.running_bias_alpha = 0.0f;
  config.roll_accel_correction_alpha = 0.01f;
  ImuSideslipObserver_Init(&observer, &config);
  ImuSideslipObserver_UpdateStationaryBias(&observer, 100L);
  ImuSideslipObserver_StartRun(&observer);
  assert(observer.roll_ready);
  assert(observer.roll_gravity_lateral_mg > 99.0f);
  assert(observer.roll_gravity_lateral_mg < 101.0f);
  assert(observer.lateral_bias_mg == 0.0f);

  /* 前3秒只冻结侧滑量；滚转姿态仍须由陀螺继续传播。这里Z轴为
   * 正值的测试坐标，正滚转角速度应使横向重力投影增加。 */
  (void)ImuSideslipObserver_Update(
      &observer, 102L, 995L, 1000L, 0L, 50.0f, 20U, true, false);
  assert(!observer.observation_active);
  assert(observer.lateral_velocity_mm_s == 0.0f);
  assert(observer.roll_gravity_lateral_mg > 100.0f);

  for (index = 0U; index < 200U; ++index)
  {
    (void)ImuSideslipObserver_Update(
        &observer, 100L, 995L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(observer.roll_gravity_lateral_mg > 95.0f);
  assert(observer.roll_gravity_lateral_mg < 105.0f);
  assert(observer.lateral_velocity_mm_s > -5.0f);
  assert(observer.lateral_velocity_mm_s < 5.0f);
  for (index = 0U; index < 10U; ++index)
  {
    (void)ImuSideslipObserver_Update(
        &observer, 50L, 995L, 0L, 0L, 50.0f, 20U, true, true);
  }
  assert(observer.lateral_velocity_mm_s < 0.0f);

  puts("IMU sideslip observer tests passed");
  return 0;
}
