/**
  ******************************************************************************
  * @file    onboard_imu_test.c
  * @brief   板载 LSM6DS3TR-C 身份、原始六轴和 UART4 遥测诊断。
  *
  * 硬件基线：PB2 为 IMU_CS，I2C 模式必须保持高电平；PB6/PB7 为
 * I2C1 SCL/SDA；7 位地址为 0x6A；板载 LSM6DS3TR-C 实测 WHO_AM_I 为 0x6A。
  *
  * 所有 I2C 访问都在主循环中完成并带有限超时。UART4 使用中断发送，
  * 回调只更新状态，不在中断中延时、访问 I2C 或格式化日志。
  ******************************************************************************
  */

#include "onboard_imu_test.h"

#include "i2c.h"
#include "main.h"
#include "usart.h"

#include <stdio.h>

#define LSM6DS3TRC_I2C_ADDRESS_7BIT       0x6AU
#define LSM6DS3TRC_HAL_I2C_ADDRESS        (LSM6DS3TRC_I2C_ADDRESS_7BIT << 1U)
#define LSM6DS3TRC_REG_WHO_AM_I           0x0FU
#define LSM6DS3TRC_REG_CTRL1_XL           0x10U
#define LSM6DS3TRC_REG_CTRL2_G            0x11U
#define LSM6DS3TRC_REG_CTRL3_C            0x12U
#define LSM6DS3TRC_REG_STATUS             0x1EU
#define LSM6DS3TRC_REG_OUTX_L_G           0x22U
#define LSM6DS3TRC_WHO_AM_I_VALUE         0x6AU

/* 104 Hz、加速度计正负2 g、陀螺仪正负245 dps，仅用于首轮诊断。 */
#define LSM6DS3TRC_CTRL1_XL_TEST_VALUE    0x40U
#define LSM6DS3TRC_CTRL2_G_TEST_VALUE     0x40U
#define LSM6DS3TRC_CTRL3_C_TEST_VALUE     0x44U
#define LSM6DS3TRC_STATUS_XLDA            0x01U
#define LSM6DS3TRC_STATUS_GDA             0x02U

/*
 * 2026-08-18本车六面静止标定端点。保留原始amg字段供复核，校准值单独输出。
 * 这些常量只适用于当前控制板，后续更换控制板或IMU后必须重新标定。
 */
#define ONBOARD_IMU_ACCEL_X_POS_RAW       16159L
#define ONBOARD_IMU_ACCEL_X_NEG_RAW       (-16382L)
#define ONBOARD_IMU_ACCEL_Y_POS_RAW       16054L
#define ONBOARD_IMU_ACCEL_Y_NEG_RAW       (-16446L)
#define ONBOARD_IMU_ACCEL_Z_POS_RAW       20992L
#define ONBOARD_IMU_ACCEL_Z_NEG_RAW       (-11704L)

#define ONBOARD_IMU_BOOT_WAIT_MS          50U
#define ONBOARD_IMU_SAMPLE_PERIOD_MS      10U
#define ONBOARD_IMU_TELEMETRY_PERIOD_MS   100U
#define ONBOARD_IMU_FAULT_REPORT_MS       500U
#define ONBOARD_IMU_RETRY_PERIOD_MS       1000U
#define ONBOARD_IMU_I2C_TIMEOUT_MS        10U
#define ONBOARD_IMU_RAW_BLOCK_LENGTH      12U
#define ONBOARD_IMU_TX_BUFFER_LENGTH      480U
#define ONBOARD_IMU_CALIBRATION_SAMPLES   200U
#define ONBOARD_IMU_CAL_STILL_LIMIT_RAW   2000
#define ONBOARD_IMU_MAX_INTEGRATION_DT_MS 50U
#define ONBOARD_IMU_MAX_YAW_UDEG          2000000000000LL

volatile OnboardImuTestState g_onboard_imu_test_state =
    ONBOARD_IMU_TEST_UNINITIALIZED;
volatile uint8_t g_onboard_imu_test_who_am_i = 0U;
volatile uint32_t g_onboard_imu_test_i2c_error_count = 0U;
volatile uint32_t g_onboard_imu_test_hal_i2c_error = 0U;
volatile uint32_t g_onboard_imu_test_bus_recovery_count = 0U;
volatile uint8_t g_onboard_imu_test_scl_level = 0U;
volatile uint8_t g_onboard_imu_test_sda_level = 0U;
volatile uint32_t g_onboard_imu_test_uart_error_count = 0U;
volatile uint32_t g_onboard_imu_test_uart_drop_count = 0U;
volatile uint32_t g_onboard_imu_test_sample_count = 0U;
volatile uint16_t g_onboard_imu_test_calibration_count = 0U;
volatile uint32_t g_onboard_imu_test_calibration_reset_count = 0U;
volatile int16_t g_onboard_imu_test_gyro_bias_x_raw = 0;
volatile int16_t g_onboard_imu_test_gyro_bias_y_raw = 0;
volatile int16_t g_onboard_imu_test_gyro_bias_z_raw = 0;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_roll_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_yaw_mdeg = 0L;
volatile int32_t g_onboard_imu_test_accel_norm_mg = 0L;
volatile uint32_t g_onboard_imu_test_integration_gap_count = 0U;
volatile uint8_t g_onboard_imu_test_ctrl1_xl = 0U;
volatile uint8_t g_onboard_imu_test_ctrl2_g = 0U;
volatile uint8_t g_onboard_imu_test_ctrl3_c = 0U;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

static uint32_t state_changed_ms;
static uint32_t last_sample_ms;
static uint32_t last_telemetry_ms;
static uint32_t last_fault_report_ms;
static uint32_t last_integration_ms;
static volatile bool uart_tx_busy;
static bool telemetry_enabled = true;
static uint8_t uart_tx_buffer[ONBOARD_IMU_TX_BUFFER_LENGTH];
static int64_t gyro_calibration_sum_x;
static int64_t gyro_calibration_sum_y;
static int64_t gyro_calibration_sum_z;
static int64_t yaw_angle_udeg;
static bool manual_calibration_enabled;
static bool calibration_requested;

static void CaptureI2cDiagnostic(void)
{
  g_onboard_imu_test_hal_i2c_error = HAL_I2C_GetError(&hi2c1);
  g_onboard_imu_test_scl_level =
      (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
  g_onboard_imu_test_sda_level =
      (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
}

static void RecoverI2cBus(void)
{
  GPIO_InitTypeDef gpio = {0};
  unsigned int pulse;

  /* 只在电机已经锁止的I2C故障重试阶段执行，绝不在中断中恢复总线。 */
  (void)HAL_I2C_DeInit(&hi2c1);
  __HAL_RCC_GPIOB_CLK_ENABLE();

  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  /* 最多9个SCL脉冲释放可能停在半字节状态的从机，随后产生STOP。 */
  for (pulse = 0U; pulse < 9U; ++pulse)
  {
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
    {
      break;
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
  }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  MX_I2C1_Init();
  ++g_onboard_imu_test_bus_recovery_count;
  CaptureI2cDiagnostic();
}

static int16_t ReadLittleEndianI16(const uint8_t *bytes)
{
  uint16_t value = (uint16_t)bytes[0];
  value |= (uint16_t)((uint16_t)bytes[1] << 8U);
  return (int16_t)value;
}

static int32_t GyroRawToMdps(int32_t raw)
{
  /* 正负245 dps量程灵敏度为8.75 mdps/LSB。 */
  return ((int32_t)raw * 875L) / 100L;
}

static int32_t IntegerSquareRoot(int64_t value)
{
  uint32_t remainder;
  uint32_t root = 0U;
  uint32_t bit = 1UL << 30U;

  if (value <= 0LL)
  {
    return 0L;
  }
  if (value > 0xFFFFFFFFLL)
  {
    value = 0xFFFFFFFFLL;
  }
  remainder = (uint32_t)value;
  while (bit > remainder)
  {
    bit >>= 2U;
  }
  while (bit != 0U)
  {
    if (remainder >= (root + bit))
    {
      remainder -= root + bit;
      root = (root >> 1U) + bit;
    }
    else
    {
      root >>= 1U;
    }
    bit >>= 2U;
  }
  return (int32_t)root;
}

static int32_t CalculateAccelerationNormMg(int32_t accel_x_mg,
                                           int32_t accel_y_mg,
                                           int32_t accel_z_mg)
{
  int64_t sum_of_squares;

  sum_of_squares = (int64_t)accel_x_mg * accel_x_mg;
  sum_of_squares += (int64_t)accel_y_mg * accel_y_mg;
  sum_of_squares += (int64_t)accel_z_mg * accel_z_mg;
  return IntegerSquareRoot(sum_of_squares);
}

static int32_t AccelRawToMg(int16_t raw)
{
  /* 正负2 g量程灵敏度为0.061 mg/LSB。 */
  return ((int32_t)raw * 61L) / 1000L;
}

static int32_t CalibrateAccelAxisMg(int16_t raw,
                                    int32_t positive_endpoint_raw,
                                    int32_t negative_endpoint_raw)
{
  int32_t endpoint_span = positive_endpoint_raw - negative_endpoint_raw;
  int32_t centered_twice;
  int32_t numerator;

  /*
   * offset=(positive+negative)/2，避免浮点后：
   * calibrated_mg=(2*raw-positive-negative)*1000/(positive-negative)。
   */
  centered_twice = ((int32_t)raw * 2L) - positive_endpoint_raw -
                   negative_endpoint_raw;
  numerator = centered_twice * 1000L;
  if (numerator >= 0L)
  {
    numerator += endpoint_span / 2L;
  }
  else
  {
    numerator -= endpoint_span / 2L;
  }
  return numerator / endpoint_span;
}

static HAL_StatusTypeDef ReadRegisters(uint8_t first_register,
                                       uint8_t *data,
                                       uint16_t length)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1,
                                               LSM6DS3TRC_HAL_I2C_ADDRESS,
                                               first_register,
                                               I2C_MEMADD_SIZE_8BIT,
                                               data,
                                               length,
                                               ONBOARD_IMU_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    ++g_onboard_imu_test_i2c_error_count;
    CaptureI2cDiagnostic();
  }
  return status;
}

static HAL_StatusTypeDef WriteRegister(uint8_t register_address, uint8_t value)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1,
                                                LSM6DS3TRC_HAL_I2C_ADDRESS,
                                                register_address,
                                                I2C_MEMADD_SIZE_8BIT,
                                                &value,
                                                1U,
                                                ONBOARD_IMU_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    ++g_onboard_imu_test_i2c_error_count;
    CaptureI2cDiagnostic();
  }
  return status;
}

static void EnterState(OnboardImuTestState state, uint32_t now)
{
  g_onboard_imu_test_state = state;
  state_changed_ms = now;
  g_onboard_imu_test_sample.valid = false;
}

static void ResetCalibration(void)
{
  g_onboard_imu_test_calibration_count = 0U;
  g_onboard_imu_test_gyro_bias_x_raw = 0;
  g_onboard_imu_test_gyro_bias_y_raw = 0;
  g_onboard_imu_test_gyro_bias_z_raw = 0;
  g_onboard_imu_test_yaw_rate_mdps = 0L;
  g_onboard_imu_test_roll_rate_mdps = 0L;
  g_onboard_imu_test_yaw_mdeg = 0L;
  gyro_calibration_sum_x = 0LL;
  gyro_calibration_sum_y = 0LL;
  gyro_calibration_sum_z = 0LL;
  yaw_angle_udeg = 0LL;
}

static bool GyroIsStillEnoughForCalibration(int16_t gyro_x,
                                             int16_t gyro_y,
                                             int16_t gyro_z)
{
  bool x_is_still = (gyro_x >= -ONBOARD_IMU_CAL_STILL_LIMIT_RAW) &&
                    (gyro_x <= ONBOARD_IMU_CAL_STILL_LIMIT_RAW);
  bool y_is_still = (gyro_y >= -ONBOARD_IMU_CAL_STILL_LIMIT_RAW) &&
                    (gyro_y <= ONBOARD_IMU_CAL_STILL_LIMIT_RAW);
  bool z_is_still = (gyro_z >= -ONBOARD_IMU_CAL_STILL_LIMIT_RAW) &&
                    (gyro_z <= ONBOARD_IMU_CAL_STILL_LIMIT_RAW);
  return x_is_still && y_is_still && z_is_still;
}

static void UpdateCalibrationAndYaw(int16_t gyro_x,
                                    int16_t gyro_y,
                                    int16_t gyro_z,
                                    uint32_t now)
{
  uint32_t integration_dt_ms;
  int32_t corrected_z_raw;
  int32_t corrected_y_raw;

  if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING)
  {
    if (!GyroIsStillEnoughForCalibration(gyro_x, gyro_y, gyro_z))
    {
      ++g_onboard_imu_test_calibration_reset_count;
      ResetCalibration();
      return;
    }

    gyro_calibration_sum_x += gyro_x;
    gyro_calibration_sum_y += gyro_y;
    gyro_calibration_sum_z += gyro_z;
    ++g_onboard_imu_test_calibration_count;

    if (g_onboard_imu_test_calibration_count >=
        ONBOARD_IMU_CALIBRATION_SAMPLES)
    {
      g_onboard_imu_test_gyro_bias_x_raw =
          (int16_t)(gyro_calibration_sum_x / ONBOARD_IMU_CALIBRATION_SAMPLES);
      g_onboard_imu_test_gyro_bias_y_raw =
          (int16_t)(gyro_calibration_sum_y / ONBOARD_IMU_CALIBRATION_SAMPLES);
      g_onboard_imu_test_gyro_bias_z_raw =
          (int16_t)(gyro_calibration_sum_z / ONBOARD_IMU_CALIBRATION_SAMPLES);
      yaw_angle_udeg = 0LL;
      g_onboard_imu_test_yaw_mdeg = 0L;
      g_onboard_imu_test_yaw_rate_mdps = 0L;
      g_onboard_imu_test_roll_rate_mdps = 0L;
      last_integration_ms = now;
      g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
      state_changed_ms = now;
    }
    return;
  }

  if (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY)
  {
    return;
  }

  integration_dt_ms = (uint32_t)(now - last_integration_ms);
  last_integration_ms = now;
  corrected_z_raw = (int32_t)gyro_z - g_onboard_imu_test_gyro_bias_z_raw;
  corrected_y_raw = (int32_t)gyro_y - g_onboard_imu_test_gyro_bias_y_raw;

  /* 板上实测：从车顶看逆时针对应传感器Z负方向。车体逆时针定义为正。 */
  g_onboard_imu_test_yaw_rate_mdps = -GyroRawToMdps(corrected_z_raw);
  /* roll角定义为atan2(accel_x, accel_z)。按右手坐标推导，该角度的
   * 变化率与传感器+Y陀螺方向相反。 */
  g_onboard_imu_test_roll_rate_mdps = -GyroRawToMdps(corrected_y_raw);

  if (integration_dt_ms > ONBOARD_IMU_MAX_INTEGRATION_DT_MS)
  {
    ++g_onboard_imu_test_integration_gap_count;
    return;
  }

  /* mdps乘以ms得到微度，保留整数余量，避免每个样本单独取整。 */
  yaw_angle_udeg +=
      (int64_t)g_onboard_imu_test_yaw_rate_mdps * integration_dt_ms;
  if (yaw_angle_udeg > ONBOARD_IMU_MAX_YAW_UDEG)
  {
    yaw_angle_udeg = ONBOARD_IMU_MAX_YAW_UDEG;
  }
  else if (yaw_angle_udeg < -ONBOARD_IMU_MAX_YAW_UDEG)
  {
    yaw_angle_udeg = -ONBOARD_IMU_MAX_YAW_UDEG;
  }
  g_onboard_imu_test_yaw_mdeg = (int32_t)(yaw_angle_udeg / 1000LL);
}

static void AttemptSensorStart(uint32_t now)
{
  uint8_t who_am_i = 0U;
  uint8_t configuration[3] = {0U, 0U, 0U};

  /* ST器件要求CS为高时才启用I2C；每次重试前都重新保证该安全电平。 */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  if (ReadRegisters(LSM6DS3TRC_REG_WHO_AM_I, &who_am_i, 1U) != HAL_OK)
  {
    EnterState(ONBOARD_IMU_TEST_I2C_ERROR, now);
    return;
  }
  g_onboard_imu_test_who_am_i = who_am_i;
  if (who_am_i != LSM6DS3TRC_WHO_AM_I_VALUE)
  {
    EnterState(ONBOARD_IMU_TEST_WHO_AM_I_ERROR, now);
    return;
  }

  if ((WriteRegister(LSM6DS3TRC_REG_CTRL3_C,
                     LSM6DS3TRC_CTRL3_C_TEST_VALUE) != HAL_OK) ||
      (WriteRegister(LSM6DS3TRC_REG_CTRL1_XL,
                     LSM6DS3TRC_CTRL1_XL_TEST_VALUE) != HAL_OK) ||
      (WriteRegister(LSM6DS3TRC_REG_CTRL2_G,
                     LSM6DS3TRC_CTRL2_G_TEST_VALUE) != HAL_OK))
  {
    EnterState(ONBOARD_IMU_TEST_CONFIG_ERROR, now);
    return;
  }

  if (ReadRegisters(LSM6DS3TRC_REG_CTRL1_XL,
                    configuration,
                    (uint16_t)sizeof(configuration)) != HAL_OK)
  {
    EnterState(ONBOARD_IMU_TEST_CONFIG_ERROR, now);
    return;
  }
  if ((configuration[0] != LSM6DS3TRC_CTRL1_XL_TEST_VALUE) ||
      (configuration[1] != LSM6DS3TRC_CTRL2_G_TEST_VALUE) ||
      (configuration[2] != LSM6DS3TRC_CTRL3_C_TEST_VALUE))
  {
    EnterState(ONBOARD_IMU_TEST_CONFIG_ERROR, now);
    return;
  }

  g_onboard_imu_test_ctrl1_xl = configuration[0];
  g_onboard_imu_test_ctrl2_g = configuration[1];
  g_onboard_imu_test_ctrl3_c = configuration[2];
  ResetCalibration();
  if (manual_calibration_enabled && !calibration_requested)
  {
    g_onboard_imu_test_state = ONBOARD_IMU_TEST_WAITING_CALIBRATION;
  }
  else
  {
    calibration_requested = false;
    g_onboard_imu_test_state = ONBOARD_IMU_TEST_CALIBRATING;
  }
  state_changed_ms = now;
  last_sample_ms = now;
  last_telemetry_ms = now;
  g_onboard_imu_test_sample.valid = false;
}

static void SampleSensor(uint32_t now)
{
  uint8_t status_register = 0U;
  uint8_t raw[ONBOARD_IMU_RAW_BLOCK_LENGTH];
  int16_t gyro_x;
  int16_t gyro_y;
  int16_t gyro_z;
  int16_t accel_x;
  int16_t accel_y;
  int16_t accel_z;

  if (ReadRegisters(LSM6DS3TRC_REG_STATUS, &status_register, 1U) != HAL_OK)
  {
    EnterState(ONBOARD_IMU_TEST_I2C_ERROR, now);
    return;
  }
  if ((status_register & (LSM6DS3TRC_STATUS_XLDA | LSM6DS3TRC_STATUS_GDA)) !=
      (LSM6DS3TRC_STATUS_XLDA | LSM6DS3TRC_STATUS_GDA))
  {
    return;
  }
  if (ReadRegisters(LSM6DS3TRC_REG_OUTX_L_G,
                    raw,
                    ONBOARD_IMU_RAW_BLOCK_LENGTH) != HAL_OK)
  {
    EnterState(ONBOARD_IMU_TEST_I2C_ERROR, now);
    return;
  }

  gyro_x = ReadLittleEndianI16(&raw[0]);
  gyro_y = ReadLittleEndianI16(&raw[2]);
  gyro_z = ReadLittleEndianI16(&raw[4]);
  accel_x = ReadLittleEndianI16(&raw[6]);
  accel_y = ReadLittleEndianI16(&raw[8]);
  accel_z = ReadLittleEndianI16(&raw[10]);

  g_onboard_imu_test_sample.gyro_x_raw = gyro_x;
  g_onboard_imu_test_sample.gyro_y_raw = gyro_y;
  g_onboard_imu_test_sample.gyro_z_raw = gyro_z;
  g_onboard_imu_test_sample.accel_x_raw = accel_x;
  g_onboard_imu_test_sample.accel_y_raw = accel_y;
  g_onboard_imu_test_sample.accel_z_raw = accel_z;
  g_onboard_imu_test_sample.gyro_x_mdps = GyroRawToMdps(gyro_x);
  g_onboard_imu_test_sample.gyro_y_mdps = GyroRawToMdps(gyro_y);
  g_onboard_imu_test_sample.gyro_z_mdps = GyroRawToMdps(gyro_z);
  g_onboard_imu_test_sample.accel_x_mg = AccelRawToMg(accel_x);
  g_onboard_imu_test_sample.accel_y_mg = AccelRawToMg(accel_y);
  g_onboard_imu_test_sample.accel_z_mg = AccelRawToMg(accel_z);
  g_onboard_imu_test_sample.accel_cal_x_mg =
      CalibrateAccelAxisMg(accel_x,
                           ONBOARD_IMU_ACCEL_X_POS_RAW,
                           ONBOARD_IMU_ACCEL_X_NEG_RAW);
  g_onboard_imu_test_sample.accel_cal_y_mg =
      CalibrateAccelAxisMg(accel_y,
                           ONBOARD_IMU_ACCEL_Y_POS_RAW,
                           ONBOARD_IMU_ACCEL_Y_NEG_RAW);
  g_onboard_imu_test_sample.accel_cal_z_mg =
      CalibrateAccelAxisMg(accel_z,
                           ONBOARD_IMU_ACCEL_Z_POS_RAW,
                           ONBOARD_IMU_ACCEL_Z_NEG_RAW);
  g_onboard_imu_test_sample.accel_cal_norm_mg =
      CalculateAccelerationNormMg(g_onboard_imu_test_sample.accel_cal_x_mg,
                                  g_onboard_imu_test_sample.accel_cal_y_mg,
                                  g_onboard_imu_test_sample.accel_cal_z_mg);
  g_onboard_imu_test_accel_norm_mg =
      CalculateAccelerationNormMg(g_onboard_imu_test_sample.accel_x_mg,
                                  g_onboard_imu_test_sample.accel_y_mg,
                                  g_onboard_imu_test_sample.accel_z_mg);
  g_onboard_imu_test_sample.sample_tick_ms = now;
  g_onboard_imu_test_sample.valid = true;
  ++g_onboard_imu_test_sample_count;
  UpdateCalibrationAndYaw(gyro_x, gyro_y, gyro_z, now);
}

static void StartUartTransmission(uint16_t length)
{
  if (uart_tx_busy)
  {
    ++g_onboard_imu_test_uart_drop_count;
    return;
  }

  uart_tx_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, uart_tx_buffer, length) != HAL_OK)
  {
    uart_tx_busy = false;
    ++g_onboard_imu_test_uart_drop_count;
  }
}

static void SendReadyTelemetry(void)
{
  int length;

  if (!g_onboard_imu_test_sample.valid)
  {
    return;
  }

  length = snprintf((char *)uart_tx_buffer,
                    sizeof(uart_tx_buffer),
                    "IMU,READY,who=0x%02X,graw=%d/%d/%d,araw=%d/%d/%d,"
                    "gmdps=%ld/%ld/%ld,amg=%ld/%ld/%ld,amag=%ld,"
                    "acmg=%ld/%ld/%ld,acmag=%ld,"
                    "biasraw=%d/%d/%d,yawrate=%ld,yaw_mdeg=%ld,"
                    "cfg=%02X/%02X/%02X,samples=%lu,gap=%lu,"
                    "i2c_err=%lu,uart_drop=%lu\r\n",
                    (unsigned int)g_onboard_imu_test_who_am_i,
                    (int)g_onboard_imu_test_sample.gyro_x_raw,
                    (int)g_onboard_imu_test_sample.gyro_y_raw,
                    (int)g_onboard_imu_test_sample.gyro_z_raw,
                    (int)g_onboard_imu_test_sample.accel_x_raw,
                    (int)g_onboard_imu_test_sample.accel_y_raw,
                    (int)g_onboard_imu_test_sample.accel_z_raw,
                    (long)g_onboard_imu_test_sample.gyro_x_mdps,
                    (long)g_onboard_imu_test_sample.gyro_y_mdps,
                    (long)g_onboard_imu_test_sample.gyro_z_mdps,
                    (long)g_onboard_imu_test_sample.accel_x_mg,
                    (long)g_onboard_imu_test_sample.accel_y_mg,
                    (long)g_onboard_imu_test_sample.accel_z_mg,
                    (long)g_onboard_imu_test_accel_norm_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_x_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_y_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_z_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_norm_mg,
                    (int)g_onboard_imu_test_gyro_bias_x_raw,
                    (int)g_onboard_imu_test_gyro_bias_y_raw,
                    (int)g_onboard_imu_test_gyro_bias_z_raw,
                    (long)g_onboard_imu_test_yaw_rate_mdps,
                    (long)g_onboard_imu_test_yaw_mdeg,
                    (unsigned int)g_onboard_imu_test_ctrl1_xl,
                    (unsigned int)g_onboard_imu_test_ctrl2_g,
                    (unsigned int)g_onboard_imu_test_ctrl3_c,
                    (unsigned long)g_onboard_imu_test_sample_count,
                    (unsigned long)g_onboard_imu_test_integration_gap_count,
                    (unsigned long)g_onboard_imu_test_i2c_error_count,
                    (unsigned long)g_onboard_imu_test_uart_drop_count);
  if (length <= 0)
  {
    return;
  }
  if ((size_t)length >= sizeof(uart_tx_buffer))
  {
    length = (int)(sizeof(uart_tx_buffer) - 1U);
  }
  StartUartTransmission((uint16_t)length);
}

static void SendCalibrationTelemetry(void)
{
  int length;

  if (!g_onboard_imu_test_sample.valid)
  {
    return;
  }

  length = snprintf((char *)uart_tx_buffer,
                    sizeof(uart_tx_buffer),
                    "IMU,CAL,who=0x%02X,cal=%u/%u,graw=%d/%d/%d,"
                    "araw=%d/%d/%d,amg=%ld/%ld/%ld,amag=%ld,"
                    "acmg=%ld/%ld/%ld,acmag=%ld,"
                    "cfg=%02X/%02X/%02X,cal_reset=%lu,i2c_err=%lu,"
                    "uart_drop=%lu\r\n",
                    (unsigned int)g_onboard_imu_test_who_am_i,
                    (unsigned int)g_onboard_imu_test_calibration_count,
                    (unsigned int)ONBOARD_IMU_CALIBRATION_SAMPLES,
                    (int)g_onboard_imu_test_sample.gyro_x_raw,
                    (int)g_onboard_imu_test_sample.gyro_y_raw,
                    (int)g_onboard_imu_test_sample.gyro_z_raw,
                    (int)g_onboard_imu_test_sample.accel_x_raw,
                    (int)g_onboard_imu_test_sample.accel_y_raw,
                    (int)g_onboard_imu_test_sample.accel_z_raw,
                    (long)g_onboard_imu_test_sample.accel_x_mg,
                    (long)g_onboard_imu_test_sample.accel_y_mg,
                    (long)g_onboard_imu_test_sample.accel_z_mg,
                    (long)g_onboard_imu_test_accel_norm_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_x_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_y_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_z_mg,
                    (long)g_onboard_imu_test_sample.accel_cal_norm_mg,
                    (unsigned int)g_onboard_imu_test_ctrl1_xl,
                    (unsigned int)g_onboard_imu_test_ctrl2_g,
                    (unsigned int)g_onboard_imu_test_ctrl3_c,
                    (unsigned long)g_onboard_imu_test_calibration_reset_count,
                    (unsigned long)g_onboard_imu_test_i2c_error_count,
                    (unsigned long)g_onboard_imu_test_uart_drop_count);
  if (length <= 0)
  {
    return;
  }
  if ((size_t)length >= sizeof(uart_tx_buffer))
  {
    length = (int)(sizeof(uart_tx_buffer) - 1U);
  }
  StartUartTransmission((uint16_t)length);
}

static void SendFaultTelemetry(void)
{
  int length = snprintf((char *)uart_tx_buffer,
                        sizeof(uart_tx_buffer),
                        "IMU,FAULT,state=%u,who=0x%02X,i2c_err=%lu,"
                        "uart_err=%lu,uart_drop=%lu\r\n",
                        (unsigned int)g_onboard_imu_test_state,
                        (unsigned int)g_onboard_imu_test_who_am_i,
                        (unsigned long)g_onboard_imu_test_i2c_error_count,
                        (unsigned long)g_onboard_imu_test_uart_error_count,
                        (unsigned long)g_onboard_imu_test_uart_drop_count);
  if (length <= 0)
  {
    return;
  }
  if ((size_t)length >= sizeof(uart_tx_buffer))
  {
    length = (int)(sizeof(uart_tx_buffer) - 1U);
  }
  StartUartTransmission((uint16_t)length);
}

HAL_StatusTypeDef OnboardImuTest_Init(void)
{
  uint32_t now = HAL_GetTick();

  manual_calibration_enabled = false;
  calibration_requested = false;
  if ((hi2c1.Instance != I2C1) || (huart4.Instance != UART4))
  {
    EnterState(ONBOARD_IMU_TEST_CONFIG_ERROR, now);
    return HAL_ERROR;
  }

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  g_onboard_imu_test_who_am_i = 0U;
  g_onboard_imu_test_i2c_error_count = 0U;
  g_onboard_imu_test_hal_i2c_error = 0U;
  g_onboard_imu_test_bus_recovery_count = 0U;
  CaptureI2cDiagnostic();
  g_onboard_imu_test_uart_error_count = 0U;
  g_onboard_imu_test_uart_drop_count = 0U;
  g_onboard_imu_test_sample_count = 0U;
  g_onboard_imu_test_calibration_reset_count = 0U;
  g_onboard_imu_test_integration_gap_count = 0U;
  g_onboard_imu_test_accel_norm_mg = 0L;
  g_onboard_imu_test_ctrl1_xl = 0U;
  g_onboard_imu_test_ctrl2_g = 0U;
  g_onboard_imu_test_ctrl3_c = 0U;
  ResetCalibration();
  g_onboard_imu_test_sample.valid = false;
  uart_tx_busy = false;
  last_sample_ms = now;
  last_telemetry_ms = now;
  last_fault_report_ms = now;
  EnterState(ONBOARD_IMU_TEST_WAITING_BOOT, now);
  return HAL_OK;
}

void OnboardImuTest_SetManualCalibration(bool enabled)
{
  manual_calibration_enabled = enabled;
  if (!enabled &&
      (g_onboard_imu_test_state == ONBOARD_IMU_TEST_WAITING_CALIBRATION))
  {
    calibration_requested = true;
  }
}

void OnboardImuTest_RequestCalibration(void)
{
  /* 可在50 ms传感器启动等待期内先按PB3；请求会在配置完成后执行。 */
  calibration_requested = true;
  if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY)
  {
    /* 正常动作完成后的下一轮允许重新做静止零偏；故障状态不进入这里。 */
    calibration_requested = false;
    ResetCalibration();
    EnterState(ONBOARD_IMU_TEST_CALIBRATING, HAL_GetTick());
    last_sample_ms = HAL_GetTick();
    last_telemetry_ms = last_sample_ms;
  }
}

void OnboardImuTest_SetTelemetryEnabled(bool enabled)
{
  telemetry_enabled = enabled;
  if (!enabled)
  {
    uart_tx_busy = false;
  }
}

void OnboardImuTest_Task(void)
{
  uint32_t now = HAL_GetTick();

  if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_WAITING_BOOT)
  {
    if ((uint32_t)(now - state_changed_ms) >= ONBOARD_IMU_BOOT_WAIT_MS)
    {
      AttemptSensorStart(now);
    }
    return;
  }

  if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_WAITING_CALIBRATION)
  {
    if (calibration_requested)
    {
      calibration_requested = false;
      ResetCalibration();
      EnterState(ONBOARD_IMU_TEST_CALIBRATING, now);
      last_sample_ms = now;
      last_telemetry_ms = now;
    }
    return;
  }

  if ((g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING) ||
      (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY))
  {
    if ((uint32_t)(now - last_sample_ms) >= ONBOARD_IMU_SAMPLE_PERIOD_MS)
    {
      last_sample_ms = now;
      SampleSensor(now);
    }
    if (telemetry_enabled &&
        ((uint32_t)(now - last_telemetry_ms) >=
        ONBOARD_IMU_TELEMETRY_PERIOD_MS)
       )
    {
      last_telemetry_ms = now;
      if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY)
      {
        SendReadyTelemetry();
      }
      else if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING)
      {
        SendCalibrationTelemetry();
      }
    }
    return;
  }

  if (telemetry_enabled &&
      ((uint32_t)(now - last_fault_report_ms) >=
      ONBOARD_IMU_FAULT_REPORT_MS)
     )
  {
    last_fault_report_ms = now;
    SendFaultTelemetry();
  }
  if ((uint32_t)(now - state_changed_ms) >= ONBOARD_IMU_RETRY_PERIOD_MS)
  {
    if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_I2C_ERROR)
    {
      RecoverI2cBus();
    }
    AttemptSensorStart(now);
  }
}

void OnboardImuTest_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    uart_tx_busy = false;
  }
}

void OnboardImuTest_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    uart_tx_busy = false;
    ++g_onboard_imu_test_uart_error_count;
  }
}
