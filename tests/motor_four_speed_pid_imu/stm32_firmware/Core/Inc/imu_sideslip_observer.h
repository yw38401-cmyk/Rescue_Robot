#ifndef IMU_SIDESLIP_OBSERVER_H
#define IMU_SIDESLIP_OBSERVER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float counts_per_mm;
  float acceleration_filter_alpha;
  float stationary_bias_alpha;
  float acceleration_deadzone_mg;
  float velocity_leak_time_s;
  float maximum_lateral_velocity_mm_s;
  float minimum_forward_speed_mm_s;
  float lateral_velocity_deadzone_mm_s;
  uint32_t slip_confirmation_ms;
  float heading_adaptation_gain_mdeg_s_per_mm_s;
  int32_t base_heading_mdeg;
  int32_t minimum_heading_mdeg;
  int32_t maximum_heading_mdeg;
  float maximum_heading_slew_mdeg_s;
  float running_bias_alpha;
  float running_bias_tracking_limit_mg;
  float roll_accel_correction_alpha;
} ImuSideslipObserverConfig;

typedef struct
{
  ImuSideslipObserverConfig config;
  float lateral_bias_mg;
  float filtered_residual_mg;
  float lateral_velocity_mm_s;
  int32_t sideslip_angle_mdeg;
  int32_t suggested_heading_mdeg;
  float suggested_heading_float_mdeg;
  int8_t slip_direction;
  uint32_t consistent_slip_ms;
  bool bias_ready;
  bool observation_active;
  bool roll_ready;
  float roll_angle_rad;
  float roll_gravity_lateral_mg;
} ImuSideslipObserver;

void ImuSideslipObserver_Init(
    ImuSideslipObserver *observer,
    const ImuSideslipObserverConfig *config);

void ImuSideslipObserver_UpdateStationaryBias(
    ImuSideslipObserver *observer,
    int32_t lateral_acceleration_mg);

void ImuSideslipObserver_StartRun(ImuSideslipObserver *observer);

int32_t ImuSideslipObserver_Update(
    ImuSideslipObserver *observer,
    int32_t lateral_acceleration_mg,
    int32_t vertical_acceleration_mg,
    int32_t roll_rate_mdps,
    int32_t yaw_rate_mdps,
    float forward_counts_per_sample,
    uint32_t sample_period_ms,
    bool sample_valid,
    bool adaptation_allowed);

#endif
