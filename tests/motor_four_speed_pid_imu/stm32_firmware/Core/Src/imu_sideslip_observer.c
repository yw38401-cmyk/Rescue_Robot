#include "imu_sideslip_observer.h"

#define IMU_SIDESLIP_GRAVITY_MM_S2 9806.65f
#define IMU_SIDESLIP_RAD_PER_DEG 0.0174532925f
#define IMU_SIDESLIP_MDEG_PER_RAD 57295.7795f

static float AbsoluteFloat(float value)
{
  if (value < 0.0f) { return -value; }
  return value;
}

static float LimitFloat(float value, float minimum, float maximum)
{
  if (value < minimum) { return minimum; }
  if (value > maximum) { return maximum; }
  return value;
}

static int32_t LimitHeading(const ImuSideslipObserver *observer,
                            int32_t heading_mdeg)
{
  if (heading_mdeg < observer->config.minimum_heading_mdeg)
  {
    return observer->config.minimum_heading_mdeg;
  }
  if (heading_mdeg > observer->config.maximum_heading_mdeg)
  {
    return observer->config.maximum_heading_mdeg;
  }
  return heading_mdeg;
}

void ImuSideslipObserver_Init(
    ImuSideslipObserver *observer,
    const ImuSideslipObserverConfig *config)
{
  observer->config = *config;
  observer->lateral_bias_mg = 0.0f;
  observer->filtered_residual_mg = 0.0f;
  observer->lateral_velocity_mm_s = 0.0f;
  observer->sideslip_angle_mdeg = 0L;
  observer->suggested_heading_mdeg = config->base_heading_mdeg;
  observer->suggested_heading_float_mdeg =
      (float)config->base_heading_mdeg;
  observer->slip_direction = 0;
  observer->consistent_slip_ms = 0U;
  observer->bias_ready = false;
  observer->observation_active = false;
  observer->roll_ready = false;
  observer->roll_angle_rad = 0.0f;
  observer->roll_gravity_lateral_mg = 0.0f;
}

void ImuSideslipObserver_UpdateStationaryBias(
    ImuSideslipObserver *observer,
    int32_t lateral_acceleration_mg)
{
  if (!observer->bias_ready)
  {
    observer->lateral_bias_mg = (float)lateral_acceleration_mg;
    observer->bias_ready = true;
    return;
  }
  observer->lateral_bias_mg += observer->config.stationary_bias_alpha *
      ((float)lateral_acceleration_mg - observer->lateral_bias_mg);
}

void ImuSideslipObserver_StartRun(ImuSideslipObserver *observer)
{
  observer->filtered_residual_mg = 0.0f;
  observer->lateral_velocity_mm_s = 0.0f;
  observer->sideslip_angle_mdeg = 0L;
  observer->suggested_heading_mdeg = observer->config.base_heading_mdeg;
  observer->suggested_heading_float_mdeg =
      (float)observer->config.base_heading_mdeg;
  observer->slip_direction = 0;
  observer->consistent_slip_ms = 0U;
  observer->observation_active = false;
  if ((observer->config.roll_accel_correction_alpha > 0.0f) &&
      observer->bias_ready)
  {
    /* 等待启动时车辆静止，X轴低通值主要是安装倾角的重力投影。
     * 直接把它作为滚转初值，避免运行3秒后才用运动中的加速度初始化。 */
    observer->roll_ready = true;
    observer->roll_gravity_lateral_mg = observer->lateral_bias_mg;
    observer->roll_angle_rad =
        observer->roll_gravity_lateral_mg / 1000.0f;
    observer->lateral_bias_mg = 0.0f;
  }
  else
  {
    observer->roll_ready = false;
    observer->roll_angle_rad = 0.0f;
    observer->roll_gravity_lateral_mg = 0.0f;
  }
}

int32_t ImuSideslipObserver_Update(
    ImuSideslipObserver *observer,
    int32_t lateral_acceleration_mg,
    int32_t vertical_acceleration_mg,
    int32_t roll_rate_mdps,
    int32_t yaw_rate_mdps,
    float forward_counts_per_sample,
    uint32_t sample_period_ms,
    bool sample_valid,
    bool adaptation_allowed)
{
  float dt_s;
  float forward_speed_mm_s;
  float yaw_rate_rad_s;
  float centripetal_acceleration_mg;
  float acceleration_without_centripetal_mg;
  float roll_rate_rad_s;
  float predicted_roll_gravity_mg;
  float residual_mg;
  float corrected_residual_mg;
  float leak_fraction;
  float sideslip_ratio;
  int8_t current_slip_direction;
  float slip_excess_mm_s;
  float heading_rate_mdeg_s;
  float heading_step_mdeg;

  if (!sample_valid || !observer->bias_ready ||
      (sample_period_ms == 0U) ||
      (observer->config.counts_per_mm <= 0.0f))
  {
    observer->observation_active = false;
    return observer->suggested_heading_mdeg;
  }

  dt_s = (float)sample_period_ms / 1000.0f;
  forward_speed_mm_s = forward_counts_per_sample * 1000.0f /
      ((float)sample_period_ms * observer->config.counts_per_mm);
  if (observer->config.roll_accel_correction_alpha > 0.0f)
  {
    if (!observer->roll_ready)
    {
      observer->roll_gravity_lateral_mg =
          (float)lateral_acceleration_mg;
      observer->roll_angle_rad =
          observer->roll_gravity_lateral_mg / 1000.0f;
      observer->roll_ready = true;
      observer->lateral_bias_mg = 0.0f;
    }
    else
    {
      roll_rate_rad_s = ((float)roll_rate_mdps / 1000.0f) *
          IMU_SIDESLIP_RAD_PER_DEG;
      predicted_roll_gravity_mg =
          observer->roll_gravity_lateral_mg +
          roll_rate_rad_s * (float)vertical_acceleration_mg * dt_s;
      observer->roll_gravity_lateral_mg =
          predicted_roll_gravity_mg +
          observer->config.roll_accel_correction_alpha *
          ((float)lateral_acceleration_mg -
           predicted_roll_gravity_mg);
      observer->roll_gravity_lateral_mg = LimitFloat(
          observer->roll_gravity_lateral_mg, -500.0f, 500.0f);
      observer->roll_angle_rad =
          observer->roll_gravity_lateral_mg / 1000.0f;
    }
  }

  if (!adaptation_allowed ||
      (AbsoluteFloat(forward_speed_mm_s) <
       observer->config.minimum_forward_speed_mm_s))
  {
    /* 起步和末端门控只冻结侧滑基线、滤波、积分和建议角。
     * 滚转姿态必须继续由陀螺传播，否则开放门控时会产生姿态断层。 */
    observer->observation_active = false;
    return observer->suggested_heading_mdeg;
  }
  yaw_rate_rad_s = ((float)yaw_rate_mdps / 1000.0f) *
      IMU_SIDESLIP_RAD_PER_DEG;

  /* +X指向车辆左侧。左转时v*omega也是向左的正常向心加速度，
   * 必须先扣除，否则起步建立蟹行角会被误判成横向侧滑。 */
  /* v[mm/s] * omega[rad/s]先得到mm/s^2；除以9806.65得到g，
   * 再乘1000才转换为本模块统一使用的mg。这里的1000不能删除。 */
  centripetal_acceleration_mg =
      forward_speed_mm_s * yaw_rate_rad_s * 1000.0f /
      IMU_SIDESLIP_GRAVITY_MM_S2;
  acceleration_without_centripetal_mg =
      (float)lateral_acceleration_mg - centripetal_acceleration_mg;
  if (observer->config.roll_accel_correction_alpha > 0.0f)
  {
    acceleration_without_centripetal_mg -=
        observer->roll_gravity_lateral_mg;
  }

  /* 车辆运行后悬架/轮胎受力会改变板面横滚，几mg重力投影足以让
   * 长时间积分饱和。修正版允许基线在有界范围内慢速跟踪；alpha为0
   * 时保持旧行为，便于历史工程严格复现。该基线只消除慢变分量，
   * 快速横向瞬态仍进入后面的短记忆趋势估计。 */
  if ((observer->config.running_bias_alpha > 0.0f) &&
      (AbsoluteFloat(acceleration_without_centripetal_mg -
                     observer->lateral_bias_mg) <=
       observer->config.running_bias_tracking_limit_mg))
  {
    observer->lateral_bias_mg += observer->config.running_bias_alpha *
        (acceleration_without_centripetal_mg -
         observer->lateral_bias_mg);
  }
  residual_mg = acceleration_without_centripetal_mg -
      observer->lateral_bias_mg;
  observer->filtered_residual_mg +=
      observer->config.acceleration_filter_alpha *
      (residual_mg - observer->filtered_residual_mg);

  corrected_residual_mg = observer->filtered_residual_mg;
  if (AbsoluteFloat(corrected_residual_mg) <=
      observer->config.acceleration_deadzone_mg)
  {
    corrected_residual_mg = 0.0f;
  }
  else if (corrected_residual_mg > 0.0f)
  {
    corrected_residual_mg -= observer->config.acceleration_deadzone_mg;
  }
  else
  {
    corrected_residual_mg += observer->config.acceleration_deadzone_mg;
  }

  leak_fraction = dt_s / observer->config.velocity_leak_time_s;
  leak_fraction = LimitFloat(leak_fraction, 0.0f, 1.0f);
  observer->lateral_velocity_mm_s *= (1.0f - leak_fraction);
  observer->lateral_velocity_mm_s += corrected_residual_mg *
      (IMU_SIDESLIP_GRAVITY_MM_S2 / 1000.0f) * dt_s;
  observer->lateral_velocity_mm_s = LimitFloat(
      observer->lateral_velocity_mm_s,
      -observer->config.maximum_lateral_velocity_mm_s,
      observer->config.maximum_lateral_velocity_mm_s);

  sideslip_ratio = observer->lateral_velocity_mm_s /
      AbsoluteFloat(forward_speed_mm_s);
  sideslip_ratio = LimitFloat(sideslip_ratio, -0.0875f, 0.0875f);
  observer->sideslip_angle_mdeg =
      (int32_t)(sideslip_ratio * IMU_SIDESLIP_MDEG_PER_RAD);
  observer->observation_active = true;

  current_slip_direction = 0;
  if (observer->lateral_velocity_mm_s >
      observer->config.lateral_velocity_deadzone_mm_s)
  {
    current_slip_direction = 1;
  }
  if (observer->lateral_velocity_mm_s <
      -observer->config.lateral_velocity_deadzone_mm_s)
  {
    current_slip_direction = -1;
  }

  if (current_slip_direction == 0)
  {
    observer->slip_direction = 0;
    observer->consistent_slip_ms = 0U;
    return observer->suggested_heading_mdeg;
  }
  if (current_slip_direction != observer->slip_direction)
  {
    observer->slip_direction = current_slip_direction;
    observer->consistent_slip_ms = sample_period_ms;
  }
  else if (observer->consistent_slip_ms <
           observer->config.slip_confirmation_ms)
  {
    observer->consistent_slip_ms += sample_period_ms;
    if (observer->consistent_slip_ms >
        observer->config.slip_confirmation_ms)
    {
      observer->consistent_slip_ms =
          observer->config.slip_confirmation_ms;
    }
  }
  if (observer->consistent_slip_ms <
      observer->config.slip_confirmation_ms)
  {
    return observer->suggested_heading_mdeg;
  }

  slip_excess_mm_s = AbsoluteFloat(observer->lateral_velocity_mm_s) -
      observer->config.lateral_velocity_deadzone_mm_s;
  heading_rate_mdeg_s = slip_excess_mm_s *
      observer->config.heading_adaptation_gain_mdeg_s_per_mm_s;
  heading_rate_mdeg_s = LimitFloat(
      heading_rate_mdeg_s, 0.0f,
      observer->config.maximum_heading_slew_mdeg_s);
  heading_step_mdeg = heading_rate_mdeg_s * dt_s;
  /* 右滑为负，持续右滑时增加左蟹行角；持续左滑时反向减小。 */
  if (current_slip_direction < 0)
  {
    observer->suggested_heading_float_mdeg += heading_step_mdeg;
  }
  else
  {
    observer->suggested_heading_float_mdeg -= heading_step_mdeg;
  }
  observer->suggested_heading_mdeg = (int32_t)
      observer->suggested_heading_float_mdeg;
  observer->suggested_heading_mdeg =
      LimitHeading(observer, observer->suggested_heading_mdeg);
  observer->suggested_heading_float_mdeg =
      (float)observer->suggested_heading_mdeg;
  return observer->suggested_heading_mdeg;
}
