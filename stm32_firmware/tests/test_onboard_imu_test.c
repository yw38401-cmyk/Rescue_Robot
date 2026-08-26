/* 板载LSM6DS3TR-C诊断模块的电脑端HAL替身测试。 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "i2c.h"
#include "main.h"
#include "onboard_imu_test.h"
#include "usart.h"

#define REG_WHO_AM_I 0x0FU
#define REG_CTRL1_XL 0x10U
#define REG_CTRL2_G  0x11U
#define REG_CTRL3_C  0x12U
#define REG_STATUS   0x1EU
#define REG_OUTX_L_G 0x22U

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
uint32_t mock_i2c1_instance;
uint32_t mock_uart4_instance;
I2C_HandleTypeDef hi2c1 = {I2C1};
UART_HandleTypeDef huart4 = {UART4};

static uint32_t mock_tick;
static uint8_t mock_registers[256];
static HAL_StatusTypeDef mock_i2c_read_status;
static HAL_StatusTypeDef mock_i2c_write_status;
static HAL_StatusTypeDef mock_uart_status;
static unsigned int imu_cs_high_count;
static unsigned int uart_transmit_count;
static char last_uart_text[512];

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  (void)port;
  (void)pin;
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
  if ((port == IMU_CS_GPIO_Port) && (pin == IMU_CS_Pin) &&
      (state == GPIO_PIN_SET))
  {
    ++imu_cs_high_count;
  }
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value)
{
  (void)timer;
  (void)channel;
  (void)value;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *i2c,
                                   uint16_t device_address,
                                   uint16_t memory_address,
                                   uint16_t memory_address_size,
                                   uint8_t *data,
                                   uint16_t length,
                                   uint32_t timeout)
{
  assert(i2c == &hi2c1);
  assert(device_address == (uint16_t)(0x6AU << 1U));
  assert(memory_address_size == I2C_MEMADD_SIZE_8BIT);
  assert(timeout == 10U);
  if (mock_i2c_read_status != HAL_OK)
  {
    return mock_i2c_read_status;
  }
  memcpy(data, &mock_registers[memory_address], length);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *i2c,
                                    uint16_t device_address,
                                    uint16_t memory_address,
                                    uint16_t memory_address_size,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout)
{
  assert(i2c == &hi2c1);
  assert(device_address == (uint16_t)(0x6AU << 1U));
  assert(memory_address_size == I2C_MEMADD_SIZE_8BIT);
  assert(length == 1U);
  assert(timeout == 10U);
  if (mock_i2c_write_status != HAL_OK)
  {
    return mock_i2c_write_status;
  }
  mock_registers[memory_address] = data[0];
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  assert(uart == &huart4);
  assert(length < sizeof(last_uart_text));
  ++uart_transmit_count;
  memcpy(last_uart_text, data, length);
  last_uart_text[length] = '\0';
  return mock_uart_status;
}

static void PutI16(uint8_t register_address, int16_t value)
{
  uint16_t bits = (uint16_t)value;
  mock_registers[register_address] = (uint8_t)(bits & 0xFFU);
  mock_registers[(uint8_t)(register_address + 1U)] =
      (uint8_t)(bits >> 8U);
}

static void ResetMocks(void)
{
  memset(mock_registers, 0, sizeof(mock_registers));
  memset(last_uart_text, 0, sizeof(last_uart_text));
  mock_tick = 0U;
  mock_i2c_read_status = HAL_OK;
  mock_i2c_write_status = HAL_OK;
  mock_uart_status = HAL_OK;
  imu_cs_high_count = 0U;
  uart_transmit_count = 0U;
  mock_registers[REG_WHO_AM_I] = 0x6AU;
}

static void SetImuSample(int16_t gyro_x,
                         int16_t gyro_y,
                         int16_t gyro_z,
                         int16_t accel_x,
                         int16_t accel_y,
                         int16_t accel_z)
{
  mock_registers[REG_STATUS] = 0x03U;
  PutI16(REG_OUTX_L_G + 0U, gyro_x);
  PutI16(REG_OUTX_L_G + 2U, gyro_y);
  PutI16(REG_OUTX_L_G + 4U, gyro_z);
  PutI16(REG_OUTX_L_G + 6U, accel_x);
  PutI16(REG_OUTX_L_G + 8U, accel_y);
  PutI16(REG_OUTX_L_G + 10U, accel_z);
}

static void StartConfiguredSensor(void)
{
  assert(OnboardImuTest_Init() == HAL_OK);
  OnboardImuTest_SetTelemetryEnabled(true);
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_WAITING_BOOT);
  assert(imu_cs_high_count == 1U);

  mock_tick = 49U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_WAITING_BOOT);

  mock_tick = 50U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING);
  assert(g_onboard_imu_test_who_am_i == 0x6AU);
  assert(g_onboard_imu_test_ctrl1_xl == 0x40U);
  assert(g_onboard_imu_test_ctrl2_g == 0x40U);
  assert(g_onboard_imu_test_ctrl3_c == 0x44U);
}

static void FeedStationaryCalibration(int16_t gyro_x,
                                      int16_t gyro_y,
                                      int16_t gyro_z)
{
  unsigned int sample_index;

  SetImuSample(gyro_x, gyro_y, gyro_z, 0, 0, 16384);
  for (sample_index = 0U; sample_index < 200U; ++sample_index)
  {
    mock_tick = 60U + (sample_index * 10U);
    OnboardImuTest_Task();
    OnboardImuTest_OnTxComplete(&huart4);
  }
}

static void TestSuccessfulIdentityConfigurationAndSample(void)
{
  unsigned int sample_index;

  ResetMocks();
  StartConfiguredSensor();
  assert(mock_registers[REG_CTRL1_XL] == 0x40U);
  assert(mock_registers[REG_CTRL2_G] == 0x40U);
  assert(mock_registers[REG_CTRL3_C] == 0x44U);

  FeedStationaryCalibration(100, -200, 300);
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY);
  assert(g_onboard_imu_test_calibration_count == 200U);
  assert(g_onboard_imu_test_gyro_bias_x_raw == 100);
  assert(g_onboard_imu_test_gyro_bias_y_raw == -200);
  assert(g_onboard_imu_test_gyro_bias_z_raw == 300);
  assert(g_onboard_imu_test_yaw_mdeg == 0L);

  SetImuSample(100, -200, -700, 1000, -2000, 16384);
  for (sample_index = 0U; sample_index < 10U; ++sample_index)
  {
    mock_tick = 2060U + (sample_index * 10U);
    OnboardImuTest_Task();
    OnboardImuTest_OnTxComplete(&huart4);
  }

  assert(g_onboard_imu_test_sample.valid);
  assert(g_onboard_imu_test_sample.gyro_x_raw == 100);
  assert(g_onboard_imu_test_sample.gyro_y_raw == -200);
  assert(g_onboard_imu_test_sample.gyro_z_raw == -700);
  assert(g_onboard_imu_test_sample.accel_z_raw == 16384);
  assert(g_onboard_imu_test_sample.gyro_x_mdps == 875);
  assert(g_onboard_imu_test_sample.gyro_y_mdps == -1750);
  assert(g_onboard_imu_test_sample.accel_x_mg == 61);
  assert(g_onboard_imu_test_sample.accel_z_mg == 999);
  assert(g_onboard_imu_test_accel_norm_mg == 1008L);
  assert(g_onboard_imu_test_yaw_rate_mdps == 8750L);
  assert(g_onboard_imu_test_yaw_mdeg == 875L);
  assert(g_onboard_imu_test_integration_gap_count == 0U);

  assert(uart_transmit_count > 0U);
  assert(strstr(last_uart_text, "IMU,READY,who=0x6A") != NULL);
  assert(strstr(last_uart_text, "graw=100/-200/-700") != NULL);
  assert(strstr(last_uart_text, "biasraw=100/-200/300") != NULL);
  assert(strstr(last_uart_text, "yawrate=8750,yaw_mdeg=875") != NULL);
  assert(strstr(last_uart_text, "cfg=40/40/44") != NULL);
}

static void TestCalibrationRejectsMovementAndIntegrationGap(void)
{
  unsigned int sample_index;

  ResetMocks();
  StartConfiguredSensor();
  SetImuSample(100, -200, 300, 0, 0, 16384);
  for (sample_index = 0U; sample_index < 10U; ++sample_index)
  {
    mock_tick = 60U + (sample_index * 10U);
    OnboardImuTest_Task();
    OnboardImuTest_OnTxComplete(&huart4);
  }
  assert(g_onboard_imu_test_calibration_count == 10U);

  SetImuSample(100, -200, 2501, 0, 0, 16384);
  mock_tick = 160U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING);
  assert(g_onboard_imu_test_calibration_count == 0U);
  assert(g_onboard_imu_test_calibration_reset_count == 1U);

  FeedStationaryCalibration(100, -200, 300);
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY);
  SetImuSample(100, -200, -700, 0, 0, 16384);
  mock_tick = 2200U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_integration_gap_count == 1U);
  assert(g_onboard_imu_test_yaw_mdeg == 0L);
}

static void TestSixFaceAccelerationCalibrationEndpoints(void)
{
  ResetMocks();
  StartConfiguredSensor();
  FeedStationaryCalibration(100, -200, 300);
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY);

  SetImuSample(100, -200, 300, 16159, 16054, 20992);
  mock_tick = 2060U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_sample.accel_cal_x_mg == 1000L);
  assert(g_onboard_imu_test_sample.accel_cal_y_mg == 1000L);
  assert(g_onboard_imu_test_sample.accel_cal_z_mg == 1000L);
  assert(g_onboard_imu_test_sample.accel_cal_norm_mg == 1732L);

  SetImuSample(100, -200, 300, -16382, -16446, -11704);
  mock_tick = 2070U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_sample.accel_cal_x_mg == -1000L);
  assert(g_onboard_imu_test_sample.accel_cal_y_mg == -1000L);
  assert(g_onboard_imu_test_sample.accel_cal_z_mg == -1000L);
  assert(g_onboard_imu_test_sample.accel_cal_norm_mg == 1732L);
}

static void TestWrongIdentityEntersFaultAndReports(void)
{
  ResetMocks();
  mock_registers[REG_WHO_AM_I] = 0x69U;
  assert(OnboardImuTest_Init() == HAL_OK);
  OnboardImuTest_SetTelemetryEnabled(true);
  mock_tick = 50U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_WHO_AM_I_ERROR);
  assert(!g_onboard_imu_test_sample.valid);

  mock_tick = 550U;
  OnboardImuTest_Task();
  assert(uart_transmit_count == 1U);
  assert(strstr(last_uart_text, "IMU,FAULT,state=4,who=0x69") != NULL);
  OnboardImuTest_OnTxComplete(&huart4);
}

static void TestI2cErrorEntersFaultAndRetries(void)
{
  ResetMocks();
  mock_i2c_read_status = HAL_ERROR;
  assert(OnboardImuTest_Init() == HAL_OK);
  OnboardImuTest_SetTelemetryEnabled(true);
  mock_tick = 50U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_I2C_ERROR);
  assert(g_onboard_imu_test_i2c_error_count == 1U);

  mock_i2c_read_status = HAL_OK;
  mock_tick = 1050U;
  OnboardImuTest_Task();
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING);
}

int main(void)
{
  TestSuccessfulIdentityConfigurationAndSample();
  TestCalibrationRejectsMovementAndIntegrationGap();
  TestSixFaceAccelerationCalibrationEndpoints();
  TestWrongIdentityEntersFaultAndReports();
  TestI2cErrorEntersFaultAndRetries();
  puts("onboard_imu_test host tests passed");
  return 0;
}
