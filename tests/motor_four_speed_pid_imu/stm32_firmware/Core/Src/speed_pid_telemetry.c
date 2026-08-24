#include "speed_pid_telemetry.h"

#include "imu_window_stats.h"
#include "motor_four_speed_pid.h"
#include "onboard_imu_test.h"
#include "usart.h"
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
#include "rdk_v1_active_link.h"
#endif
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
#include "battery_low_voltage.h"
#endif

#include <stdbool.h>
#include <stdio.h>

#define SPEED_TELEMETRY_PERIOD_MS 100U
#define SPEED_TELEMETRY_BUFFER_LENGTH 900U

static uint32_t s_last_report_ms;
static volatile bool s_busy;
static uint32_t s_drop_count;
static uint32_t s_error_count;
static uint8_t s_buffer[SPEED_TELEMETRY_BUFFER_LENGTH];

void SpeedPidTelemetry_Init(void)
{
  s_last_report_ms = HAL_GetTick();
  s_busy = false;
  s_drop_count = 0U;
  s_error_count = 0U;
}

void SpeedPidTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  ImuWindowSnapshot imu;
  int length;
  if ((uint32_t)(now - s_last_report_ms) < SPEED_TELEMETRY_PERIOD_MS)
  {
    return;
  }
  s_last_report_ms = now;
  ImuWindowStats_TakeSnapshot(&imu);
  if (s_busy)
  {
    ++s_drop_count;
    return;
  }
  length = snprintf((char *)s_buffer, sizeof(s_buffer),
      "SPD4,tick=%lu,state=%u,elapsed=%lu,mode=%d,phase=%u,act=%u,target=%d,tl=%ld,tr=%ld,kp=%d,ki=%d,kd=0,"
      "atgt=%ld,arel=%ld,akp=%d,yrt=%ld,yrctl=%ld,ykp=%d,yki=%d,yint=%ld,ydiff=%ld,"
      "s1=%ld,s2=%ld,s3=%ld,s4=%ld,sr1=%ld,sr2=%ld,sr3=%ld,sr4=%ld,"
      "p1=%u,p2=%u,p3=%u,p4=%u,"
      "d1=%ld,d2=%ld,d3=%ld,d4=%ld,inv1=%lu,inv3=%lu,"
      "imu=%u,wn=%u,amin=%ld,amax=%ld,amean=%ld,"
      "yrmin=%ld,yrmax=%ld,yrmean=%ld,yrf=%ld,yaw=%ld,"
      "dtgt=%ld,dprog=%ld,drem=%ld,prof=%ld,"
#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) || \
    defined(SPEED_PID_IMU_RAW_LATERAL_TELEMETRY_VARIANT)
      "acx=%ld,acz=%ld,gry=%ld,"
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
      "gxl=%ld,bx=%ld,rx=%ld,vlat=%ld,beta=%ld,asug=%ld,aobs=%u,aen=%u,adir=%d,aconf=%lu,"
#endif
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
      "pyaw=%ld,pyr=%ld,pbias=%ld,pconf=%u,pyen=%u,"
#endif
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      "link=%u,hbage=%lu,cmage=%lu,vreq=%d,wreq=%d,rxok=%lu,rxbad=%lu,lfault=%u,"
#endif
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
      "bat=%u,braw=%u,blow=%u,badcf=%u,"
#endif
      "i2c=%lu,gap=%lu,drop=%lu,uerr=%lu\r\n",
      (unsigned long)now, (unsigned int)g_speed_pid_state,
      (unsigned long)g_speed_pid_elapsed_ms,
      SPEED_PID_MODE_ID,
      (unsigned int)g_speed_pid_pivot_phase,
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      (unsigned int)g_speed_pid_button_action,
#else
      0U,
#endif
      SPEED_PID_TARGET_X100,
      (long)g_speed_pid_left_target_x100,
      (long)g_speed_pid_right_target_x100,
      SPEED_PID_KP_X100,
      SPEED_PID_KI_X100,
      (long)g_speed_pid_angle_target_mdeg,
      (long)g_speed_pid_angle_relative_mdeg,
      SPEED_PID_ANGLE_KP_X100,
      (long)g_speed_pid_yaw_target_mdps,
      (long)g_speed_pid_yaw_filtered_mdps,
      SPEED_PID_YAW_KP_X100,
      SPEED_PID_YAW_KI_X100,
      (long)g_speed_pid_yaw_integral_x100,
      (long)g_speed_pid_yaw_difference_x100,
      (long)g_speed_pid_speed_x100[0], (long)g_speed_pid_speed_x100[1],
      (long)g_speed_pid_speed_x100[2], (long)g_speed_pid_speed_x100[3],
      (long)g_speed_pid_raw_speed_x100[0],
      (long)g_speed_pid_raw_speed_x100[1],
      (long)g_speed_pid_raw_speed_x100[2],
      (long)g_speed_pid_raw_speed_x100[3],
      (unsigned int)g_speed_pid_pwm[0], (unsigned int)g_speed_pid_pwm[1],
      (unsigned int)g_speed_pid_pwm[2], (unsigned int)g_speed_pid_pwm[3],
      (long)g_speed_pid_delta[0], (long)g_speed_pid_delta[1],
      (long)g_speed_pid_delta[2], (long)g_speed_pid_delta[3],
      (unsigned long)g_speed_pid_invalid_m1,
      (unsigned long)g_speed_pid_invalid_m3,
      (unsigned int)g_onboard_imu_test_state, (unsigned int)imu.count,
      (long)imu.acmag_min_mg, (long)imu.acmag_max_mg,
      (long)imu.acmag_mean_mg, (long)imu.yaw_rate_min_mdps,
      (long)imu.yaw_rate_max_mdps, (long)imu.yaw_rate_mean_mdps,
      (long)imu.yaw_rate_filtered_mdps,
      (long)g_onboard_imu_test_yaw_mdeg,
      (long)g_speed_pid_distance_target_counts,
      (long)g_speed_pid_distance_progress_counts,
      (long)g_speed_pid_distance_remaining_counts,
      (long)g_speed_pid_profile_target_x100,
#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) || \
    defined(SPEED_PID_IMU_RAW_LATERAL_TELEMETRY_VARIANT)
      /* 必须输出IMU实时原始校准量；不经旧侧滑观测器。 */
      (long)g_onboard_imu_test_sample.accel_cal_x_mg,
      (long)g_onboard_imu_test_sample.accel_cal_z_mg,
      (long)g_onboard_imu_test_roll_rate_mdps,
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
      (long)g_speed_pid_roll_gravity_lateral_mg,
      (long)g_speed_pid_lateral_bias_mg,
      (long)g_speed_pid_lateral_residual_mg,
      (long)g_speed_pid_lateral_velocity_mm_s,
      (long)g_speed_pid_sideslip_angle_mdeg,
      (long)g_speed_pid_suggested_heading_mdeg,
      (unsigned int)g_speed_pid_sideslip_observation_active,
      (unsigned int)g_speed_pid_sideslip_control_enabled,
      (int)g_speed_pid_sideslip_direction,
      (unsigned long)g_speed_pid_sideslip_consistent_ms,
#endif
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
      (long)g_speed_pid_processed_yaw_mdeg,
      (long)g_speed_pid_processed_yaw_rate_mdps,
      (long)g_speed_pid_processed_yaw_bias_mdps,
      (unsigned int)g_speed_pid_processed_yaw_confidence_x1000,
      (unsigned int)g_speed_pid_processed_yaw_control_enabled,
#endif
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      RdkV1ActiveLink_IsReady() ? 1U : 0U,
      (unsigned long)(now - g_rdk_v1_last_heartbeat_ms),
      (unsigned long)(now - g_rdk_v1_last_motion_ms),
      (int)g_rdk_v1_linear_mm_s,
      (int)g_rdk_v1_angular_ddeg_s,
      (unsigned long)g_rdk_v1_valid_frame_count,
      (unsigned long)g_rdk_v1_invalid_frame_count,
      (unsigned int)g_rdk_v1_fault,
#endif
#ifdef SPEED_PID_LOW_VOLTAGE_VARIANT
      (unsigned int)g_battery_voltage_mv,
      (unsigned int)g_battery_adc_raw,
      (unsigned int)g_battery_low_voltage_latched,
      (unsigned int)g_battery_adc_fault,
#endif
      (unsigned long)g_onboard_imu_test_i2c_error_count,
      (unsigned long)g_onboard_imu_test_integration_gap_count,
      (unsigned long)s_drop_count, (unsigned long)s_error_count);
  if ((length <= 0) || ((size_t)length >= sizeof(s_buffer)))
  {
    ++s_drop_count;
    return;
  }
  s_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, s_buffer, (uint16_t)length) != HAL_OK)
  {
    s_busy = false;
    ++s_drop_count;
  }
}

void SpeedPidTelemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4) { s_busy = false; }
}

void SpeedPidTelemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    s_busy = false;
    ++s_error_count;
  }
}
