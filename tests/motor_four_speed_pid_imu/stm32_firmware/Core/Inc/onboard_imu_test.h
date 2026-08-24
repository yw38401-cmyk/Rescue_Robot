/**
  ******************************************************************************
  * @file    onboard_imu_test.h
  * @brief   板载 LSM6DS3TR-C 独立安全诊断接口。
  *
  * 本模块只验证 I2C、器件身份和六轴原始数据，不产生任何电机命令，
  * 也不属于正式比赛通信协议。
  ******************************************************************************
  */

#ifndef ONBOARD_IMU_TEST_H
#define ONBOARD_IMU_TEST_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  ONBOARD_IMU_TEST_UNINITIALIZED = 0,
  ONBOARD_IMU_TEST_WAITING_BOOT = 1,
  ONBOARD_IMU_TEST_READY = 2,
  ONBOARD_IMU_TEST_I2C_ERROR = 3,
  ONBOARD_IMU_TEST_WHO_AM_I_ERROR = 4,
  ONBOARD_IMU_TEST_CONFIG_ERROR = 5,
  ONBOARD_IMU_TEST_CALIBRATING = 6,
  /* 传感器已配置，但必须等待操作者按PB3后才采集静止零偏。 */
  ONBOARD_IMU_TEST_WAITING_CALIBRATION = 7
} OnboardImuTestState;

typedef struct
{
  int16_t gyro_x_raw;
  int16_t gyro_y_raw;
  int16_t gyro_z_raw;
  int16_t accel_x_raw;
  int16_t accel_y_raw;
  int16_t accel_z_raw;
  int32_t gyro_x_mdps;
  int32_t gyro_y_mdps;
  int32_t gyro_z_mdps;
  int32_t accel_x_mg;
  int32_t accel_y_mg;
  int32_t accel_z_mg;
  int32_t accel_cal_x_mg;
  int32_t accel_cal_y_mg;
  int32_t accel_cal_z_mg;
  int32_t accel_cal_norm_mg;
  uint32_t sample_tick_ms;
  bool valid;
} OnboardImuTestSample;

extern volatile OnboardImuTestState g_onboard_imu_test_state;
extern volatile uint8_t g_onboard_imu_test_who_am_i;
extern volatile uint32_t g_onboard_imu_test_i2c_error_count;
extern volatile uint32_t g_onboard_imu_test_hal_i2c_error;
extern volatile uint32_t g_onboard_imu_test_bus_recovery_count;
extern volatile uint8_t g_onboard_imu_test_scl_level;
extern volatile uint8_t g_onboard_imu_test_sda_level;
extern volatile uint32_t g_onboard_imu_test_uart_error_count;
extern volatile uint32_t g_onboard_imu_test_uart_drop_count;
extern volatile uint32_t g_onboard_imu_test_sample_count;
extern volatile uint16_t g_onboard_imu_test_calibration_count;
extern volatile uint32_t g_onboard_imu_test_calibration_reset_count;
extern volatile int16_t g_onboard_imu_test_gyro_bias_x_raw;
extern volatile int16_t g_onboard_imu_test_gyro_bias_y_raw;
extern volatile int16_t g_onboard_imu_test_gyro_bias_z_raw;
extern volatile int32_t g_onboard_imu_test_yaw_rate_mdps;
extern volatile int32_t g_onboard_imu_test_roll_rate_mdps;
extern volatile int32_t g_onboard_imu_test_yaw_mdeg;
extern volatile int32_t g_onboard_imu_test_accel_norm_mg;
extern volatile uint32_t g_onboard_imu_test_integration_gap_count;
extern volatile uint8_t g_onboard_imu_test_ctrl1_xl;
extern volatile uint8_t g_onboard_imu_test_ctrl2_g;
extern volatile uint8_t g_onboard_imu_test_ctrl3_c;
extern volatile OnboardImuTestSample g_onboard_imu_test_sample;

HAL_StatusTypeDef OnboardImuTest_Init(void);
void OnboardImuTest_SetManualCalibration(bool enabled);
void OnboardImuTest_RequestCalibration(void);
void OnboardImuTest_Task(void);
void OnboardImuTest_SetTelemetryEnabled(bool enabled);
void OnboardImuTest_OnTxComplete(UART_HandleTypeDef *uart);
void OnboardImuTest_OnUartError(UART_HandleTypeDef *uart);

#endif /* ONBOARD_IMU_TEST_H */
