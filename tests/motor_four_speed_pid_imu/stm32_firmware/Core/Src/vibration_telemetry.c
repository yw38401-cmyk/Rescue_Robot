#include "vibration_telemetry.h"

#include "motor_four_wheel_test.h"
#include "onboard_imu_test.h"
#include "usart.h"

#include <stdbool.h>
#include <stdio.h>

#define VIBRATION_TELEMETRY_PERIOD_MS 100U
#define VIBRATION_TX_BUFFER_LENGTH 420U

volatile uint32_t g_vibration_uart_error_count = 0U;
volatile uint32_t g_vibration_uart_drop_count = 0U;

static uint32_t s_last_report_ms;
static volatile bool s_uart_busy;
static uint8_t s_tx_buffer[VIBRATION_TX_BUFFER_LENGTH];

void VibrationTelemetry_Init(void)
{
  s_last_report_ms = HAL_GetTick();
  s_uart_busy = false;
  g_vibration_uart_error_count = 0U;
  g_vibration_uart_drop_count = 0U;
}

void VibrationTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  int length;

  if ((uint32_t)(now - s_last_report_ms) < VIBRATION_TELEMETRY_PERIOD_MS)
  {
    return;
  }
  s_last_report_ms = now;

  if (s_uart_busy)
  {
    ++g_vibration_uart_drop_count;
    return;
  }

  length = snprintf((char *)s_tx_buffer, sizeof(s_tx_buffer),
      "VIB10,tick=%lu,state=%u,elapsed=%lu,pwm=%u,"
      "e1=%ld,e2=%ld,e3=%ld,e4=%ld,"
      "d1=%ld,d2=%ld,d3=%ld,d4=%ld,inv1=%lu,inv3=%lu,"
      "imu=%u,who=0x%02X,cal=%u,gx=%ld,gy=%ld,gz=%ld,"
      "acx=%ld,acy=%ld,acz=%ld,acmag=%ld,yrate=%ld,yaw=%ld,"
      "gap=%lu,i2c=%lu,herr=0x%08lX,scl=%u,sda=%u,rec=%lu,"
      "udrop=%lu,uerr=%lu\r\n",
      (unsigned long)now,
      (unsigned int)g_motor_four_state,
      (unsigned long)g_motor_four_elapsed_ms,
      (unsigned int)MOTOR_FOUR_PWM_COUNTS,
      (long)g_motor_four_encoder[0], (long)g_motor_four_encoder[1],
      (long)g_motor_four_encoder[2], (long)g_motor_four_encoder[3],
      (long)g_motor_four_delta[0], (long)g_motor_four_delta[1],
      (long)g_motor_four_delta[2], (long)g_motor_four_delta[3],
      (unsigned long)g_motor_four_invalid_m1,
      (unsigned long)g_motor_four_invalid_m3,
      (unsigned int)g_onboard_imu_test_state,
      (unsigned int)g_onboard_imu_test_who_am_i,
      (unsigned int)g_onboard_imu_test_calibration_count,
      (long)g_onboard_imu_test_sample.gyro_x_mdps,
      (long)g_onboard_imu_test_sample.gyro_y_mdps,
      (long)g_onboard_imu_test_sample.gyro_z_mdps,
      (long)g_onboard_imu_test_sample.accel_cal_x_mg,
      (long)g_onboard_imu_test_sample.accel_cal_y_mg,
      (long)g_onboard_imu_test_sample.accel_cal_z_mg,
      (long)g_onboard_imu_test_sample.accel_cal_norm_mg,
      (long)g_onboard_imu_test_yaw_rate_mdps,
      (long)g_onboard_imu_test_yaw_mdeg,
      (unsigned long)g_onboard_imu_test_integration_gap_count,
      (unsigned long)g_onboard_imu_test_i2c_error_count,
      (unsigned long)g_onboard_imu_test_hal_i2c_error,
      (unsigned int)g_onboard_imu_test_scl_level,
      (unsigned int)g_onboard_imu_test_sda_level,
      (unsigned long)g_onboard_imu_test_bus_recovery_count,
      (unsigned long)g_vibration_uart_drop_count,
      (unsigned long)g_vibration_uart_error_count);

  if ((length <= 0) || ((size_t)length >= sizeof(s_tx_buffer)))
  {
    ++g_vibration_uart_drop_count;
    return;
  }
  s_uart_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, s_tx_buffer, (uint16_t)length) != HAL_OK)
  {
    s_uart_busy = false;
    ++g_vibration_uart_drop_count;
  }
}

void VibrationTelemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    s_uart_busy = false;
  }
}

void VibrationTelemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    s_uart_busy = false;
    ++g_vibration_uart_error_count;
  }
}
