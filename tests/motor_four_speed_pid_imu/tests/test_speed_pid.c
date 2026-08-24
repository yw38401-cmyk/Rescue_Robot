#include <assert.h>
#include <stdio.h>

#include "motor_four_speed_pid.h"
#include "onboard_imu_test.h"
#include "pid_controller.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 0U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 0U, 0U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 0U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};
volatile OnboardImuTestState g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_roll_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_yaw_mdeg = 0L;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;
static GPIO_PinState red = GPIO_PIN_SET;
static GPIO_PinState blue = GPIO_PIN_SET;

uint32_t HAL_GetTick(void) { return tick; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin)) return start;
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin)) return red;
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin)) return blue;
  return GPIO_PIN_SET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if (state == GPIO_PIN_SET)
  {
    port->IDR |= pin;
  }
  else
  {
    port->IDR &= (uint32_t)(~pin);
  }
}
void MockHal_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
  if (channel == TIM_CHANNEL_1) timer->compare_ch1 = value;
  if (channel == TIM_CHANNEL_4) timer->compare_ch4 = value;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }

static void Step(uint32_t ms, int16_t m1, int16_t m2,
                 int16_t m3, int16_t m4)
{
  tick += ms;
  g_speed_pid_encoder[0] += m1;
  htim8.counter = (uint16_t)(htim8.counter + m2);
  g_speed_pid_encoder[2] += m3;
  htim1.counter = (uint16_t)(htim1.counter + m4);
  MotorFourSpeedPid_Task();
}

/* 参数统一表示沿当前测试行驶方向的正计数，内部再转换为原始编码器符号。 */
#ifndef SPEED_PID_PIVOT_LEFT_VARIANT
static void StepTravel(uint32_t ms, int16_t m1, int16_t m2,
                       int16_t m3, int16_t m4)
{
#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
  Step(ms, m1, -m2, m3, -m4);
#else
  Step(ms, -m1, m2, -m3, m4);
#endif
}
#endif

static void PrepareRunning(void)
{
  tick = 0U;
  start = red = blue = GPIO_PIN_SET;
  mock_gpio_a.IDR = 0U;
  mock_gpio_b.IDR = 0U;
  mock_gpio_c.IDR = 0U;
  htim1.counter = htim8.counter = 0U;
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  g_onboard_imu_test_yaw_rate_mdps = 0L;
  g_onboard_imu_test_roll_rate_mdps = 0L;
  g_onboard_imu_test_yaw_mdeg = 0L;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.sample_tick_ms = 1U;
  g_onboard_imu_test_sample.accel_cal_x_mg = 0L;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  start = GPIO_PIN_RESET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0, 0, 0, 0);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  start = GPIO_PIN_SET;
}

static void AssertStopped(void);
#ifdef SPEED_PID_ARC_RETURN_VARIANT
static void AssertAllDirectionPinsLow(void);
#endif

#if defined(SPEED_PID_REVERSE_DISTANCE_VARIANT) || \
    defined(SPEED_PID_FORWARD_REVERSE_VARIANT) || \
    defined(SPEED_PID_IDENTIFICATION_VARIANT) || \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
    defined(SPEED_PID_L_PATH_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT)
static bool PinIsSet(GPIO_TypeDef *port, uint16_t pin)
{
  return (port->IDR & pin) != 0U;
}

#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
static void TestReverseDirections(void)
{
  PrepareRunning();
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
  MotorFourSpeedPid_EmergencyStop();
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(!PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
}
#endif

#ifdef SPEED_PID_IDENTIFICATION_VARIANT
static void TestIdentificationSequence(void)
{
  unsigned int step;

  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 40U);
  assert(g_speed_pid_pwm[0] == 80U && g_speed_pid_pwm[3] == 80U);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  for (step = 0U; step < 8U; ++step)
  {
    Step(1000U, -30, 30, -30, 30);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
    assert(g_speed_pid_pwm[0] == (uint16_t)(100U + 20U * step));
  }
  Step(1000U, -30, 30, -30, 30);
  assert(g_speed_pid_pivot_phase == 41U);
  AssertStopped();

  Step(799U, 0, 0, 0, 0);
  AssertStopped();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 42U);
  assert(g_speed_pid_pwm[0] == 80U && g_speed_pid_pwm[3] == 80U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  for (step = 0U; step < 8U; ++step)
  {
    Step(1000U, 30, -30, 30, -30);
  }
  Step(1000U, 30, -30, 30, -30);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  AssertStopped();
}
#endif

#if defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) && \
    !defined(SPEED_PID_FEEDFORWARD_PI_VARIANT)
static void RunFeedforwardLevel(bool reverse, int16_t counts_per_sample)
{
  unsigned int sample;
  for (sample = 0U; sample < 75U; ++sample)
  {
    if (reverse)
    {
      Step(20U, counts_per_sample, -counts_per_sample,
           counts_per_sample, -counts_per_sample);
    }
    else
    {
      Step(20U, -counts_per_sample, counts_per_sample,
           -counts_per_sample, counts_per_sample);
    }
  }
}

static void TestFeedforwardValidationSequence(void)
{
  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 50U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  assert(g_speed_pid_pwm[0] == 88U && g_speed_pid_pwm[1] == 89U);
  assert(g_speed_pid_pwm[2] == 88U && g_speed_pid_pwm[3] == 89U);

  RunFeedforwardLevel(false, 15);
  assert(g_speed_pid_left_target_x100 == 3000L);
  assert(g_speed_pid_pwm[0] == 139U && g_speed_pid_pwm[3] == 140U);
  RunFeedforwardLevel(false, 30);
  assert(g_speed_pid_left_target_x100 == 5000L);
  assert(g_speed_pid_pwm[0] == 208U && g_speed_pid_pwm[3] == 207U);
  RunFeedforwardLevel(false, 50);
  assert(g_speed_pid_pivot_phase == 51U);
  AssertStopped();

  Step(799U, 0, 0, 0, 0);
  AssertStopped();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 52U);
  assert(g_speed_pid_pwm[0] == 94U && g_speed_pid_pwm[1] == 92U);
  assert(g_speed_pid_pwm[2] == 93U && g_speed_pid_pwm[3] == 93U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  RunFeedforwardLevel(true, 15);
  assert(g_speed_pid_pwm[0] == 142U && g_speed_pid_pwm[3] == 141U);
  RunFeedforwardLevel(true, 30);
  assert(g_speed_pid_pwm[0] == 205U && g_speed_pid_pwm[1] == 206U);
  assert(g_speed_pid_pwm[2] == 205U && g_speed_pid_pwm[3] == 205U);
  RunFeedforwardLevel(true, 50);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  AssertStopped();
}
#endif

#if defined(SPEED_PID_FEEDFORWARD_PI_VARIANT) && \
    !defined(SPEED_PID_HYBRID_SPEED_VARIANT)
static void RunFeedforwardPiSamples(bool reverse,
                                    int16_t counts_per_sample,
                                    unsigned int sample_count)
{
  unsigned int sample;
  for (sample = 0U; sample < sample_count; ++sample)
  {
    if (reverse)
    {
      Step(20U, counts_per_sample, -counts_per_sample,
           counts_per_sample, -counts_per_sample);
    }
    else
    {
      Step(20U, -counts_per_sample, counts_per_sample,
           -counts_per_sample, counts_per_sample);
    }
  }
}

static void TestFeedforwardPiValidationSequence(void)
{
  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 60U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  assert(g_speed_pid_pwm[0] == 88U && g_speed_pid_pwm[1] == 89U);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  /* 目标15但首样本只有10时，PI必须在逐轮前馈上增加有限修正。 */
  RunFeedforwardPiSamples(false, 10, 1U);
  assert(g_speed_pid_pwm[0] > 88U && g_speed_pid_pwm[0] < 110U);
  RunFeedforwardPiSamples(false, 15, 59U);
  assert(g_speed_pid_left_target_x100 == 3000L);
  assert(g_speed_pid_pwm[0] == 139U && g_speed_pid_pwm[3] == 140U);

  RunFeedforwardPiSamples(false, 30, 60U);
  assert(g_speed_pid_left_target_x100 == 5000L);
  RunFeedforwardPiSamples(false, 50, 60U);
  assert(g_speed_pid_left_target_x100 == 3000L);
  RunFeedforwardPiSamples(false, 30, 60U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  RunFeedforwardPiSamples(false, 15, 60U);
  assert(g_speed_pid_pivot_phase == 61U);
  AssertStopped();

  Step(799U, 0, 0, 0, 0);
  AssertStopped();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 62U);
  assert(g_speed_pid_pwm[0] == 94U && g_speed_pid_pwm[1] == 92U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  RunFeedforwardPiSamples(true, 15, 60U);
  assert(g_speed_pid_left_target_x100 == 3000L);
  RunFeedforwardPiSamples(true, 30, 60U);
  assert(g_speed_pid_left_target_x100 == 5000L);
  RunFeedforwardPiSamples(true, 50, 60U);
  assert(g_speed_pid_left_target_x100 == 3000L);
  RunFeedforwardPiSamples(true, 30, 60U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  RunFeedforwardPiSamples(true, 15, 60U);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  AssertStopped();
}
#endif

#if defined(SPEED_PID_HYBRID_SPEED_VARIANT) && \
    !defined(SPEED_PID_HYBRID_SAFE_VARIANT) && \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
static void RunHybridSamples(bool reverse,
                             int16_t counts_per_sample,
                             unsigned int sample_count)
{
  unsigned int sample;
  for (sample = 0U; sample < sample_count; ++sample)
  {
    if (reverse)
    {
      Step(20U, counts_per_sample, -counts_per_sample,
           counts_per_sample, -counts_per_sample);
    }
    else
    {
      Step(20U, -counts_per_sample, counts_per_sample,
           -counts_per_sample, counts_per_sample);
    }
  }
}

static void TestHybridSpeedValidationSequence(void)
{
  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 70U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));

  RunHybridSamples(false, 15, 75U);
  assert(g_speed_pid_left_target_x100 == 600L);
  RunHybridSamples(false, 6, 75U);
  assert(g_speed_pid_left_target_x100 == 300L);
  RunHybridSamples(false, 3, 75U);
  assert(g_speed_pid_left_target_x100 == 200L);

  RunHybridSamples(false, 2, 1U);
  assert(g_speed_pid_raw_speed_x100[0] == 200L);
  assert(g_speed_pid_speed_x100[0] == 300L);
  RunHybridSamples(false, 2, 1U);
  assert(g_speed_pid_speed_x100[0] == 200L);
  RunHybridSamples(false, 2, 73U);
  assert(g_speed_pid_left_target_x100 == 100L);

  RunHybridSamples(false, 1, 3U);
  assert(g_speed_pid_raw_speed_x100[0] == 100L);
  assert(g_speed_pid_speed_x100[0] == 100L);
  RunHybridSamples(false, 1, 72U);
  assert(g_speed_pid_left_target_x100 == 0L);
  RunHybridSamples(false, 0, 10U);
  assert(g_speed_pid_speed_x100[0] == 0L);
  RunHybridSamples(false, 0, 65U);
  assert(g_speed_pid_pivot_phase == 71U);
  AssertStopped();

  Step(800U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 72U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  RunHybridSamples(true, 15, 75U);
  RunHybridSamples(true, 6, 75U);
  RunHybridSamples(true, 3, 75U);
  RunHybridSamples(true, 2, 75U);
  RunHybridSamples(true, 1, 75U);
  RunHybridSamples(true, 0, 75U);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_speed_x100[0] == 0L);
  AssertStopped();
}
#endif

#if defined(SPEED_PID_HYBRID_SAFE_VARIANT) && \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
static void RunHybridSafeSamples(bool reverse,
                                 int16_t counts_per_sample,
                                 unsigned int sample_count)
{
  unsigned int sample;
  for (sample = 0U; sample < sample_count; ++sample)
  {
    if (reverse)
    {
      Step(20U, counts_per_sample, -counts_per_sample,
           counts_per_sample, -counts_per_sample);
    }
    else
    {
      Step(20U, -counts_per_sample, counts_per_sample,
           -counts_per_sample, counts_per_sample);
    }
  }
}

static void TestHybridSafeValidationSequence(void)
{
  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 80U);
  assert(g_speed_pid_left_target_x100 == 1500L);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  RunHybridSafeSamples(false, 15, 75U);
  assert(g_speed_pid_left_target_x100 == 600L);
  RunHybridSafeSamples(false, 6, 75U);
  assert(g_speed_pid_left_target_x100 == 300L);

  /* 低速原始计数间歇出现时，累计3个计数后输出稳定窗口速度。 */
  RunHybridSafeSamples(false, 1, 3U);
  assert(g_speed_pid_raw_speed_x100[0] == 100L);
  assert(g_speed_pid_speed_x100[0] == 100L);
  RunHybridSafeSamples(false, 3, 72U);
  assert(g_speed_pid_left_target_x100 == 0L);
  RunHybridSafeSamples(false, 0, 10U);
  assert(g_speed_pid_speed_x100[0] == 0L);
  RunHybridSafeSamples(false, 0, 65U);
  assert(g_speed_pid_pivot_phase == 81U);
  AssertStopped();

  Step(800U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 82U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  RunHybridSafeSamples(true, 15, 75U);
  RunHybridSafeSamples(true, 6, 75U);
  RunHybridSafeSamples(true, 3, 75U);
  RunHybridSafeSamples(true, 0, 75U);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_speed_x100[0] == 0L);
  AssertStopped();
}
#endif
#endif

static void AssertStopped(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

#if !defined(SPEED_PID_DIFFERENTIAL_VARIANT) && !defined(SPEED_PID_YAW_RATE_VARIANT)
static void TestPControl(void)
{
  uint16_t expected_low_pwm;
  PrepareRunning();
  Step(20U, -30, 30, -30, 30);
  assert(g_speed_pid_speed_x100[0] == 3000);
  assert(g_speed_pid_pwm[0] == 130U && g_speed_pid_pwm[3] == 130U);
  Step(20U, -40, 40, -40, 40);
  expected_low_pwm = (uint16_t)(130.0f - 20.0f -
                                (0.2f * SPEED_PID_KI) + 0.5f);
  assert(g_speed_pid_pwm[0] == expected_low_pwm);
  assert(g_speed_pid_pwm[3] == expected_low_pwm);
  Step(20U, -20, 20, -20, 20);
  assert(g_speed_pid_pwm[0] == 150U && g_speed_pid_pwm[3] == 150U);
}
#endif

#if defined(SPEED_PID_YAW_ANGLE_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT) && \
    !defined(SPEED_PID_ARC_RETURN_VARIANT)
static void TestYawAngleCompletion(void)
{
  int32_t direction = 1L;
  int32_t target_magnitude = SPEED_PID_ANGLE_TARGET_MDEG;
#if SPEED_PID_ANGLE_TARGET_MDEG < 0
  direction = -1L;
  target_magnitude = -target_magnitude;
#endif

  PrepareRunning();
#ifdef SPEED_PID_B_EFF_CALIBRATION_VARIANT
  assert(g_speed_pid_pivot_phase == SPEED_PID_B_EFF_PHASE);
#endif
  Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
  assert(g_speed_pid_yaw_target_mdps ==
         direction * SPEED_PID_ANGLE_MAX_RATE_MDPS);
  assert(g_speed_pid_angle_relative_mdeg == 0L);

  g_onboard_imu_test_yaw_mdeg = direction * (target_magnitude - 6000L);
  g_onboard_imu_test_yaw_rate_mdps = direction * 8000L;
  Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
  assert(g_speed_pid_yaw_target_mdps == direction * 6000L);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);

  g_onboard_imu_test_yaw_mdeg = direction *
      (target_magnitude - SPEED_PID_ANGLE_TOLERANCE_MDEG);
  Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_elapsed_ms < SPEED_PID_RUN_MS);
  AssertStopped();
}
#endif

#ifdef SPEED_PID_ARC_RETURN_VARIANT
static void TestArcReturnSequence(void)
{
  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 330U);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));

  Step(SPEED_PID_SAMPLE_MS, -21, 39, -21, 39);
  assert(g_speed_pid_yaw_target_mdps == SPEED_PID_ANGLE_MAX_RATE_MDPS);
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);

  g_onboard_imu_test_yaw_mdeg =
      SPEED_PID_ANGLE_TARGET_MDEG - SPEED_PID_ANGLE_TOLERANCE_MDEG;
  g_onboard_imu_test_yaw_rate_mdps = SPEED_PID_ANGLE_MAX_RATE_MDPS;
  Step(SPEED_PID_SAMPLE_MS, -21, 39, -21, 39);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 331U);
  AssertStopped();
  AssertAllDirectionPinsLow();
  assert(g_speed_pid_speed_x100[0] == 0L);
  assert(g_speed_pid_speed_x100[3] == 0L);

  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 331U);
  AssertStopped();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 332U);
  assert(g_speed_pid_angle_target_mdeg == -SPEED_PID_ANGLE_TARGET_MDEG);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));

  Step(SPEED_PID_SAMPLE_MS, 21, -39, 21, -39);
  assert(g_speed_pid_yaw_target_mdps == -SPEED_PID_ANGLE_MAX_RATE_MDPS);
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);

  g_onboard_imu_test_yaw_mdeg = 0L;
  g_onboard_imu_test_yaw_rate_mdps = -SPEED_PID_ANGLE_MAX_RATE_MDPS;
  Step(SPEED_PID_SAMPLE_MS, 21, -39, 21, -39);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_pivot_phase == 332U);
  assert(g_speed_pid_elapsed_ms < SPEED_PID_RUN_MS);
  AssertStopped();
  AssertAllDirectionPinsLow();
}
#endif

#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
static void TestPivotAngleCompletion(void)
{
  PrepareRunning();
  Step(SPEED_PID_SAMPLE_MS, 0, 50, 0, 50);
  assert(g_speed_pid_yaw_target_mdps == SPEED_PID_ANGLE_MAX_RATE_MDPS);
  assert(g_speed_pid_left_target_x100 == 0L);
  assert(g_speed_pid_right_target_x100 == 5000L);
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[2] == 0U);

  g_onboard_imu_test_yaw_mdeg = 350000L;
  g_onboard_imu_test_yaw_rate_mdps = 10000L;
  Step(SPEED_PID_SAMPLE_MS, 20, 20, 20, 20);
  assert(g_speed_pid_yaw_target_mdps == 15000L);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);

  g_onboard_imu_test_yaw_mdeg = 358000L;
  Step(SPEED_PID_SAMPLE_MS, 10, 10, 10, 10);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 2U);
  AssertStopped();

  Step(800U, 0, 0, 0, 0);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 3U);
  assert(g_speed_pid_angle_target_mdeg == -SPEED_PID_ANGLE_TARGET_MDEG);
  assert(g_speed_pid_yaw_target_mdps == -SPEED_PID_ANGLE_MAX_RATE_MDPS);
  assert(g_speed_pid_left_target_x100 == 5000L);
  assert(g_speed_pid_right_target_x100 == 0L);
  assert(g_speed_pid_pwm[1] == 0U && g_speed_pid_pwm[3] == 0U);

  g_onboard_imu_test_yaw_mdeg = 0L;
  g_onboard_imu_test_yaw_rate_mdps = -10000L;
  Step(SPEED_PID_SAMPLE_MS, -10, -10, -10, -10);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_elapsed_ms < SPEED_PID_RUN_MS);
  AssertStopped();
}
#endif

#ifdef SPEED_PID_HEADING_HOLD_VARIANT
static void TestHeadingHoldDirectionChanges(void)
{
  int32_t base_target_x100;
  PrepareRunning();
  StepTravel(SPEED_PID_SAMPLE_MS, 40, 40, 40, 40);
#ifdef SPEED_PID_CRAB_HEADING_VARIANT
  /* 蟹行补偿不是直接叠加固定PWM，而是给航向外环一个小的左偏目标。
   * 初始相对航向为0时，正目标必须产生左转角速度：左侧降速、右侧加速。 */
  assert(g_speed_pid_angle_target_mdeg == SPEED_PID_ANGLE_TARGET_MDEG);
  assert(SPEED_PID_ANGLE_TARGET_MDEG > 0L);
  assert(g_speed_pid_yaw_target_mdps > 0L);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
#else
  base_target_x100 = SPEED_PID_TARGET_X100;
#endif
  assert(g_speed_pid_left_target_x100 < base_target_x100);
  assert(g_speed_pid_right_target_x100 > base_target_x100);

  /* 达到蟹行目标后应回到零角速度，不能继续按时间累加差速。 */
  g_onboard_imu_test_yaw_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
  StepTravel(SPEED_PID_SAMPLE_MS, 40, 40, 40, 40);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
#endif
  assert(g_speed_pid_yaw_target_mdps == 0L);
  assert(g_speed_pid_left_target_x100 == base_target_x100);
  assert(g_speed_pid_right_target_x100 == base_target_x100);

  /* 超过目标2度时必须反向修正，证明补偿受角度误差约束。 */
  g_onboard_imu_test_yaw_mdeg = SPEED_PID_ANGLE_TARGET_MDEG + 2000L;
  StepTravel(SPEED_PID_SAMPLE_MS, 40, 40, 40, 40);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
#endif
  assert(g_speed_pid_yaw_target_mdps == -4000L);
  assert(g_speed_pid_left_target_x100 > base_target_x100);
  assert(g_speed_pid_right_target_x100 < base_target_x100);
#else
  assert(g_speed_pid_yaw_target_mdps == 0L);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
  assert(base_target_x100 >=
         (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f));
  assert(base_target_x100 < SPEED_PID_TARGET_X100);
#else
  base_target_x100 = SPEED_PID_TARGET_X100;
#endif
  assert(g_speed_pid_left_target_x100 == base_target_x100);
  assert(g_speed_pid_right_target_x100 == base_target_x100);

  /* 实际航向偏左为正，外环必须给负角速度并提高左侧目标，向右修正。 */
  g_onboard_imu_test_yaw_mdeg = 2000L;
  StepTravel(SPEED_PID_SAMPLE_MS, 40, 40, 40, 40);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
#endif
  assert(g_speed_pid_yaw_target_mdps == -4000L);
  assert(g_speed_pid_yaw_difference_x100 < 0L);
#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
  assert(g_speed_pid_left_target_x100 < base_target_x100);
  assert(g_speed_pid_right_target_x100 > base_target_x100);
#else
  assert(g_speed_pid_left_target_x100 > base_target_x100);
  assert(g_speed_pid_right_target_x100 < base_target_x100);
#endif

  /* 实际航向偏右为负，外环必须给正角速度并提高右侧目标，向左修正。 */
  g_onboard_imu_test_yaw_mdeg = -2000L;
  StepTravel(SPEED_PID_SAMPLE_MS, 40, 40, 40, 40);
#ifdef SPEED_PID_DISTANCE_VARIANT
  base_target_x100 = g_speed_pid_profile_target_x100;
#endif
  assert(g_speed_pid_yaw_target_mdps == 4000L);
  assert(g_speed_pid_yaw_difference_x100 > 0L);
#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
  assert(g_speed_pid_left_target_x100 > base_target_x100);
  assert(g_speed_pid_right_target_x100 < base_target_x100);
#else
  assert(g_speed_pid_left_target_x100 < base_target_x100);
  assert(g_speed_pid_right_target_x100 > base_target_x100);
#endif
#endif
}
#endif

#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) && \
    defined(SPEED_PID_IMU_SIDESLIP_ACTIVE_VARIANT)
static void TestPersistentSideslipCanTakeOverHeadingTarget(void)
{
  unsigned int sample;

  PrepareRunning();
  assert(g_speed_pid_sideslip_control_enabled == 1U);
  assert(g_speed_pid_angle_target_mdeg == 2000L);

  /* 前3秒必须保持基础2度，避免把起步建立航向的横向瞬态当成侧滑。 */
  for (sample = 0U; sample < 150U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = 0L;
    StepTravel(20U, 50, 50, 50, 50);
    assert(g_speed_pid_angle_target_mdeg == 2000L);
  }

  /* 持续的车辆右向加速度为负；只有速度阈值和500 ms同向确认满足后，
   * 建议角才可接管并缓慢增加，不能一步跳到4度。 */
  for (sample = 0U; sample < 100U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = -50L;
    StepTravel(20U, 50, 50, 50, 50);
  }
  assert(g_speed_pid_sideslip_direction == -1);
  assert(g_speed_pid_sideslip_consistent_ms == 500U);
  assert(g_speed_pid_suggested_heading_mdeg > 2000L);
  assert(g_speed_pid_suggested_heading_mdeg <
         SPEED_PID_SIDESLIP_MAX_HEADING_MDEG);
  assert(g_speed_pid_angle_target_mdeg ==
         g_speed_pid_suggested_heading_mdeg);
  MotorFourSpeedPid_EmergencyStop();
  AssertStopped();
}

#ifdef SPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT
static void TestDistanceFloorRejectsLateFalseReversal(void)
{
  unsigned int sample;
  int32_t heading_before_false_reversal;

  PrepareRunning();

  /* 先运行到距离下限已经明显高于2度。这里故意持续输入“向左滑”的
   * 错误IMU趋势，复现Mode 60后半程的符号翻转。 */
  for (sample = 0U; sample < 250U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = 60L;
    StepTravel(20U, 50, 50, 50, 50);
  }
  heading_before_false_reversal = g_speed_pid_angle_target_mdeg;
  assert(g_speed_pid_distance_progress_counts == 12500L);
  assert(heading_before_false_reversal >= 2650L);

  for (sample = 0U; sample < 190U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = 60L;
    StepTravel(20U, 50, 50, 50, 50);
    assert(g_speed_pid_angle_target_mdeg >=
           heading_before_false_reversal);
    heading_before_false_reversal = g_speed_pid_angle_target_mdeg;
  }
  assert(g_speed_pid_distance_progress_counts == 22000L);
  assert(g_speed_pid_angle_target_mdeg ==
         SPEED_PID_SIDESLIP_MAX_HEADING_MDEG);
  MotorFourSpeedPid_EmergencyStop();
  AssertStopped();
}
#endif
#endif

#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) && \
    defined(SPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT)
static void TestDistanceScheduleHasNoImuLateralAuthority(void)
{
  unsigned int sample;

  PrepareRunning();
  assert(g_speed_pid_sideslip_control_enabled == 0U);

  for (sample = 0U; sample < 150U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = 60L;
    StepTravel(20U, 50, 50, 50, 50);
    assert(g_speed_pid_angle_target_mdeg == 2000L);
  }
  for (sample = 0U; sample < 290U; ++sample)
  {
    g_onboard_imu_test_sample.accel_cal_x_mg = 60L;
    StepTravel(20U, 50, 50, 50, 50);
  }
  assert(g_speed_pid_distance_progress_counts == 22000L);
  assert(g_speed_pid_angle_target_mdeg ==
         SPEED_PID_SIDESLIP_MAX_HEADING_MDEG);
  assert(g_speed_pid_sideslip_observation_active == 0U);
  assert(g_speed_pid_sideslip_control_enabled == 0U);
  MotorFourSpeedPid_EmergencyStop();
  AssertStopped();
}
#endif

#if defined(SPEED_PID_DISTANCE_VARIANT) && \
    !defined(SPEED_PID_FORWARD_REVERSE_VARIANT) && \
    !defined(SPEED_PID_L_PATH_VARIANT)
static void TestDistanceCompletionAndSlowdown(void)
{
  unsigned int sample;
  unsigned int maximum_samples =
      (unsigned int)(SPEED_PID_DISTANCE_TARGET_COUNTS / 30L) + 100U;
  bool slowdown_seen = false;

  PrepareRunning();
#ifdef SPEED_PID_HIGH_SPEED_STOP_VARIANT
  assert(g_speed_pid_pivot_phase == SPEED_PID_HIGH_SPEED_STOP_PHASE);
#endif
  /* 测试步进每周期固定前进30 counts。循环长度必须跟随目标距离，
   * 否则4 m配置只会模拟到9000 counts，根本无法覆盖减速和停车。 */
  for (sample = 0U; sample < maximum_samples; ++sample)
  {
    StepTravel(SPEED_PID_SAMPLE_MS, 30, 30, 30, 30);
    if ((g_speed_pid_distance_remaining_counts <
         SPEED_PID_DISTANCE_SLOWDOWN_COUNTS) &&
        (g_speed_pid_state == SPEED_PID_RUNNING))
    {
      slowdown_seen = true;
      assert(g_speed_pid_profile_target_x100 < SPEED_PID_TARGET_X100);
      assert(g_speed_pid_profile_target_x100 >=
             (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f));
#ifdef SPEED_PID_TERMINAL_HEADING_TAPER_VARIANT
      assert(g_speed_pid_left_target_x100 >=
             (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f));
      assert(g_speed_pid_right_target_x100 >=
             (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f));
#endif
    }
    if (g_speed_pid_state != SPEED_PID_RUNNING)
    {
      break;
    }
  }
  assert(slowdown_seen);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_distance_progress_counts >=
         SPEED_PID_DISTANCE_TARGET_COUNTS);
  assert(g_speed_pid_elapsed_ms < SPEED_PID_RUN_MS);
  AssertStopped();
}

static void TestDistanceTimeoutIsFault(void)
{
  unsigned int sample;
  int32_t travel_counts = 5;

  PrepareRunning();
#ifdef SPEED_PID_CRAB_HEADING_VARIANT
  /* 本用例只验证4 m未到达时的硬超时，不重复制造航向误差。
   * 先模拟车体已经达到2度补偿角；15 counts/周期在25秒内只走
   * 18750 counts，仍远小于28270，但足以避免伪造轮端堵转。 */
  g_onboard_imu_test_yaw_mdeg += SPEED_PID_ANGLE_TARGET_MDEG;
  travel_counts = 15;
#endif
  for (sample = 0U; sample <
       (SPEED_PID_RUN_MS / SPEED_PID_SAMPLE_MS); ++sample)
  {
    StepTravel(SPEED_PID_SAMPLE_MS,
               travel_counts, travel_counts,
               travel_counts, travel_counts);
  }
  /* 按键去抖和首个控制周期会造成一个采样周期的边界差异；
   * 若恰好仍停在RUNNING，再推进一个周期验证硬超时。 */
  if (g_speed_pid_state == SPEED_PID_RUNNING)
  {
    StepTravel(SPEED_PID_SAMPLE_MS,
               travel_counts, travel_counts,
               travel_counts, travel_counts);
  }
  if (g_speed_pid_state != SPEED_PID_TIMEOUT)
  {
    fprintf(stderr,
            "timeout diagnostic: state=%d elapsed=%lu progress=%ld target=%ld\n",
            (int)g_speed_pid_state,
            (unsigned long)g_speed_pid_elapsed_ms,
            (long)g_speed_pid_distance_progress_counts,
            (long)SPEED_PID_DISTANCE_TARGET_COUNTS);
  }
  assert(g_speed_pid_state == SPEED_PID_TIMEOUT);
  assert(g_speed_pid_distance_progress_counts <
         SPEED_PID_DISTANCE_TARGET_COUNTS);
  AssertStopped();
}
#endif

#if defined(SPEED_PID_FORWARD_REVERSE_VARIANT) || \
    defined(SPEED_PID_L_PATH_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT)
static void AssertAllDirectionPinsLow(void)
{
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(!PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
}
#endif

#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
static void TestForwardPauseReverseSequence(void)
{
  unsigned int sample;
  int32_t reverse_base_target_x100;

  PrepareRunning();
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  assert(g_speed_pid_pivot_phase == 90U);
  assert(g_speed_pid_profile_target_x100 == 600);
#else
  assert(g_speed_pid_pivot_phase == 1U);
#endif

  for (sample = 0U; sample < 200U; ++sample)
  {
    StepTravel(SPEED_PID_SAMPLE_MS, 25, 25, 25, 25);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
    if ((sample == 0U) && (g_speed_pid_state == SPEED_PID_RUNNING))
    {
      /* 首周期只能按jerk限幅小幅上升，不能从6直接跳到30。 */
      assert(g_speed_pid_profile_target_x100 > 600);
      assert(g_speed_pid_profile_target_x100 < 700);
    }
#endif
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
    if (g_speed_pid_pivot_phase == 91U)
#else
    if (g_speed_pid_pivot_phase == 2U)
#endif
    {
      break;
    }
  }
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  assert(g_speed_pid_pivot_phase == 91U);
#else
  assert(g_speed_pid_pivot_phase == 2U);
#endif
  AssertStopped();
  AssertAllDirectionPinsLow();

  Step(799U, 0, 0, 0, 0);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  assert(g_speed_pid_pivot_phase == 91U);
#else
  assert(g_speed_pid_pivot_phase == 2U);
#endif
  AssertStopped();
  AssertAllDirectionPinsLow();

  Step(1U, 0, 0, 0, 0);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  assert(g_speed_pid_pivot_phase == 92U);
  assert(g_speed_pid_profile_target_x100 == 600);
#else
  assert(g_speed_pid_pivot_phase == 3U);
#endif
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));

  /* 倒车时航向偏左，左侧幅值必须降低、右侧幅值必须提高。 */
  g_onboard_imu_test_yaw_mdeg += 2000L;
  Step(SPEED_PID_SAMPLE_MS, 25, -25, 25, -25);
  reverse_base_target_x100 = g_speed_pid_profile_target_x100;
  assert(g_speed_pid_yaw_target_mdps == -4000L);
  assert(g_speed_pid_left_target_x100 < reverse_base_target_x100);
  assert(g_speed_pid_right_target_x100 > reverse_base_target_x100);
  g_onboard_imu_test_yaw_mdeg -= 2000L;

  for (sample = 0U; sample < 200U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, 25, -25, 25, -25);
    if (g_speed_pid_state != SPEED_PID_RUNNING)
    {
      break;
    }
  }
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  assert(g_speed_pid_pivot_phase == 92U);
#else
  assert(g_speed_pid_pivot_phase == 3U);
#endif
  assert(g_speed_pid_distance_progress_counts >=
         SPEED_PID_DISTANCE_TARGET_COUNTS);
  assert(g_speed_pid_delta[0] > 0L && g_speed_pid_delta[1] < 0L);
  assert(g_speed_pid_delta[2] > 0L && g_speed_pid_delta[3] < 0L);
  AssertStopped();
  AssertAllDirectionPinsLow();
}
#endif

#ifdef SPEED_PID_L_PATH_VARIANT
static void TestLPathSequence(void)
{
  unsigned int sample;

  PrepareRunning();
  assert(g_speed_pid_pivot_phase == 1U);

  for (sample = 0U; sample < 150U; ++sample)
  {
    StepTravel(SPEED_PID_SAMPLE_MS, 25, 25, 25, 25);
    if (g_speed_pid_pivot_phase == 2U)
    {
      break;
    }
  }
  assert(g_speed_pid_pivot_phase == 2U);
  AssertStopped();
  AssertAllDirectionPinsLow();

  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 2U);
  AssertAllDirectionPinsLow();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 3U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[2] == 0U);
  assert(g_speed_pid_pwm[1] > 0U && g_speed_pid_pwm[3] > 0U);

  g_onboard_imu_test_yaw_mdeg = 87000L;
  g_onboard_imu_test_yaw_rate_mdps = 45000L;
  Step(SPEED_PID_SAMPLE_MS, 0, 25, 0, 25);
  assert(g_speed_pid_pivot_phase == 4U);
  AssertStopped();
  AssertAllDirectionPinsLow();

  g_onboard_imu_test_yaw_rate_mdps = 0L;
  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 4U);
  AssertAllDirectionPinsLow();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 5U);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));

  for (sample = 0U; sample < 150U; ++sample)
  {
    StepTravel(SPEED_PID_SAMPLE_MS, 25, 25, 25, 25);
    if (g_speed_pid_pivot_phase == 6U)
    {
      break;
    }
  }
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 6U);
  AssertStopped();
  AssertAllDirectionPinsLow();

  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 6U);
  AssertAllDirectionPinsLow();
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 7U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));

  for (sample = 0U; sample < 150U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, 25, -25, 25, -25);
    if (g_speed_pid_pivot_phase == 8U)
    {
      break;
    }
  }
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 8U);
  AssertStopped();
  AssertAllDirectionPinsLow();

  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 8U);
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 9U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[2] == 0U);
  assert(g_speed_pid_pwm[1] > 0U && g_speed_pid_pwm[3] > 0U);

  g_onboard_imu_test_yaw_mdeg = 0L;
  g_onboard_imu_test_yaw_rate_mdps = -45000L;
  Step(SPEED_PID_SAMPLE_MS, 0, -25, 0, -25);
  assert(g_speed_pid_pivot_phase == 10U);
  AssertStopped();
  AssertAllDirectionPinsLow();

  g_onboard_imu_test_yaw_rate_mdps = 0L;
  Step(799U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 10U);
  Step(1U, 0, 0, 0, 0);
  assert(g_speed_pid_pivot_phase == 11U);

  for (sample = 0U; sample < 150U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, 25, -25, 25, -25);
    if (g_speed_pid_state != SPEED_PID_RUNNING)
    {
      break;
    }
  }
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_pivot_phase == 11U);
  assert(g_speed_pid_distance_progress_counts >=
         SPEED_PID_DISTANCE_TARGET_COUNTS);
  assert(g_speed_pid_delta[0] > 0L && g_speed_pid_delta[1] < 0L);
  assert(g_speed_pid_delta[2] > 0L && g_speed_pid_delta[3] < 0L);
  AssertStopped();
  AssertAllDirectionPinsLow();
}
#endif

static void TestM3Stall(void)
{
  PrepareRunning();
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
  Step(SPEED_PID_STALL_MS, 0, 0, 0, 300);
#else
  StepTravel(SPEED_PID_STALL_MS, 300, 300, 0, 300);
#endif
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
  assert(g_speed_pid_state == SPEED_PID_M2_STALL);
#else
  assert(g_speed_pid_state == SPEED_PID_M3_STALL);
#endif
  AssertStopped();
}

static void TestImuFault(void)
{
  PrepareRunning();
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_I2C_ERROR;
  Step(20U, 0, 0, 0, 0);
  assert(g_speed_pid_state == SPEED_PID_IMU_FAULT);
  AssertStopped();
}

#ifndef SPEED_PID_DISTANCE_VARIANT
static void TestCompleteAndPwmLimit(void)
{
  unsigned int sample;
  PrepareRunning();
  for (sample = 0U; sample < (SPEED_PID_RUN_MS / SPEED_PID_SAMPLE_MS); ++sample)
  {
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
    Step(SPEED_PID_SAMPLE_MS, 30, 30, 30, 30);
#else
    Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
#endif
    assert(g_speed_pid_pwm[0] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[1] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[2] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[3] <= SPEED_PID_MAX_PWM_COUNTS);
  }
#if defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT)
  assert(g_speed_pid_state == SPEED_PID_TIMEOUT);
#else
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
#endif
  assert(g_speed_pid_elapsed_ms == SPEED_PID_RUN_MS);
  AssertStopped();
}
#endif

#ifndef SPEED_PID_REVERSE_DISTANCE_VARIANT
static void TestIntegralLimit(void)
{
  PidController controller;
  float correction = 0.0f;
  unsigned int sample;
  PidController_Init(&controller, 2.0f, 0.5f, 0.0f,
                     -100.0f, 100.0f, -80.0f, 80.0f);
  for (sample = 0U; sample < 1000U; ++sample)
  {
    correction = PidController_Update(&controller, 30.0f, 20.0f, 0.02f);
  }
  assert(controller.integral <= 100.0f);
  assert(correction >= 69.9f && correction <= 70.1f);
}
#endif

#ifdef SPEED_PID_VARIANT_PI
#if !defined(SPEED_PID_DIFFERENTIAL_VARIANT) && !defined(SPEED_PID_YAW_RATE_VARIANT)
static void TestConservativeIntegralAction(void)
{
  unsigned int sample;
  float expected_pwm;
  PrepareRunning();
  Step(SPEED_PID_SAMPLE_MS, -29, 29, -29, 29);
  assert(g_speed_pid_pwm[0] == 132U);
  for (sample = 1U; sample < 250U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, -29, 29, -29, 29);
  }
  expected_pwm = 132.0f + SPEED_PID_KI * 5.0f;
  assert(g_speed_pid_pwm[0] >= (uint16_t)(expected_pwm - 1.0f));
  assert(g_speed_pid_pwm[0] <= (uint16_t)(expected_pwm + 1.0f));
}
#endif
#endif

#ifdef SPEED_PID_DIFFERENTIAL_VARIANT
static void TestDifferentialTargets(void)
{
  int32_t left_counts = (int32_t)SPEED_PID_LEFT_TARGET_COUNTS;
  int32_t right_counts = (int32_t)SPEED_PID_RIGHT_TARGET_COUNTS;

  PrepareRunning();
  Step(SPEED_PID_SAMPLE_MS,
       -left_counts, right_counts, -left_counts, right_counts);
  assert(g_speed_pid_speed_x100[0] == SPEED_PID_LEFT_TARGET_X100);
  assert(g_speed_pid_speed_x100[1] == SPEED_PID_RIGHT_TARGET_X100);
  assert(g_speed_pid_speed_x100[2] == SPEED_PID_LEFT_TARGET_X100);
  assert(g_speed_pid_speed_x100[3] == SPEED_PID_RIGHT_TARGET_X100);
  assert(g_speed_pid_pwm[0] == 130U && g_speed_pid_pwm[1] == 130U);
  assert(g_speed_pid_pwm[2] == 130U && g_speed_pid_pwm[3] == 130U);
}
#endif

#if defined(SPEED_PID_YAW_RATE_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT)
static void TestYawRateTargets(void)
{
  unsigned int sample;
  int32_t target_rate_mdps = SPEED_PID_YAW_TARGET_MDPS;
  int32_t expected_difference_x100;
  int32_t expected_left_x100;
  int32_t expected_right_x100;

  PrepareRunning();
  Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
  expected_difference_x100 = (int32_t)(
      (SPEED_PID_YAW_FEEDFORWARD_DIFF +
       SPEED_PID_YAW_KP_COUNTS_PER_DPS *
       ((float)target_rate_mdps / 1000.0f)) * 100.0f);
  if (expected_difference_x100 >
      (int32_t)(SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f))
  {
    expected_difference_x100 = (int32_t)(
        SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f);
  }
  if (expected_difference_x100 <
      (int32_t)(-SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f))
  {
    expected_difference_x100 = (int32_t)(
        -SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f);
  }
  assert(g_speed_pid_yaw_difference_x100 == expected_difference_x100);

  g_onboard_imu_test_yaw_rate_mdps = target_rate_mdps;
  for (sample = 0U; sample < 30U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
  }
  expected_difference_x100 = (int32_t)(
      SPEED_PID_YAW_FEEDFORWARD_DIFF * 100.0f);
  expected_left_x100 = SPEED_PID_TARGET_X100 - expected_difference_x100;
  expected_right_x100 = SPEED_PID_TARGET_X100 + expected_difference_x100;
  if (SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND == 0.0f)
  {
    assert(g_speed_pid_left_target_x100 >= expected_left_x100 - 2L);
    assert(g_speed_pid_left_target_x100 <= expected_left_x100 + 2L);
    assert(g_speed_pid_right_target_x100 >= expected_right_x100 - 2L);
    assert(g_speed_pid_right_target_x100 <= expected_right_x100 + 2L);
  }
  else
  {
    int32_t minimum_left_x100 = SPEED_PID_TARGET_X100 - (int32_t)(
        SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f);
    int32_t maximum_right_x100 = SPEED_PID_TARGET_X100 + (int32_t)(
        SPEED_PID_YAW_MAX_DIFF_COUNTS * 100.0f);
    assert(g_speed_pid_left_target_x100 >= minimum_left_x100);
    assert(g_speed_pid_right_target_x100 <= maximum_right_x100);
  }
  assert(g_speed_pid_yaw_filtered_mdps >= target_rate_mdps - 10L);
  assert(g_speed_pid_yaw_filtered_mdps <= target_rate_mdps + 10L);

  if (SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND > 0.0f)
  {
    int32_t direction = (target_rate_mdps >= 0L) ? 1L : -1L;
    int32_t overspeed_mdps = (int32_t)(
        SPEED_PID_YAW_INTEGRAL_ZONE_DPS * 1000.0f);
    /* 在积分分离边界内沿目标方向超速，使差速卸载并检查积分符号。 */
    g_onboard_imu_test_yaw_rate_mdps =
        target_rate_mdps + direction * overspeed_mdps;
    for (sample = 0U; sample < 100U; ++sample)
    {
      Step(SPEED_PID_SAMPLE_MS, -30, 30, -30, 30);
    }
    assert(g_speed_pid_yaw_integral_x100 * direction < 0L);
    assert(g_speed_pid_yaw_integral_x100 <= 400L);
    assert(g_speed_pid_yaw_integral_x100 >= -400L);
    if (direction > 0L)
    {
      assert(g_speed_pid_yaw_difference_x100 < expected_difference_x100);
    }
    else
    {
      assert(g_speed_pid_yaw_difference_x100 > expected_difference_x100);
    }
  }
}
#endif

#if defined(SPEED_PID_HIGH_AUTHORITY_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT) && \
    !defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT)
static void TestHighAuthorityPwmLimit(void)
{
  unsigned int sample;

  PrepareRunning();
  for (sample = 0U; sample < 100U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, -15, 5, -15, 5);
    assert(g_speed_pid_pwm[0] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[1] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[2] <= SPEED_PID_MAX_PWM_COUNTS);
    assert(g_speed_pid_pwm[3] <= SPEED_PID_MAX_PWM_COUNTS);
  }
#if SPEED_PID_YAW_TARGET_MDPS >= 0
  assert(g_speed_pid_pwm[1] == SPEED_PID_MAX_PWM_COUNTS);
  assert(g_speed_pid_pwm[3] == SPEED_PID_MAX_PWM_COUNTS);
#else
  assert(g_speed_pid_pwm[0] == SPEED_PID_MAX_PWM_COUNTS);
  assert(g_speed_pid_pwm[2] == SPEED_PID_MAX_PWM_COUNTS);
#endif
}
#endif

int main(void)
{
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
  TestIdentificationSequence();
  puts("feedforward identification sequence tests passed");
  return 0;
#endif
#if defined(SPEED_PID_HYBRID_SAFE_VARIANT) && \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
  TestHybridSafeValidationSequence();
  puts("hybrid safe-minimum validation sequence tests passed");
  return 0;
#elif defined(SPEED_PID_HYBRID_SPEED_VARIANT) && \
      defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
  TestHybridSpeedValidationSequence();
  puts("hybrid low-speed validation sequence tests passed");
  return 0;
#elif defined(SPEED_PID_FEEDFORWARD_PI_VARIANT)
  TestFeedforwardPiValidationSequence();
  puts("feedforward plus PI validation sequence tests passed");
  return 0;
#elif defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
  TestFeedforwardValidationSequence();
  puts("feedforward validation sequence tests passed");
  return 0;
#endif
#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
  TestReverseDirections();
#endif
#if !defined(SPEED_PID_DIFFERENTIAL_VARIANT) && !defined(SPEED_PID_YAW_RATE_VARIANT)
  TestPControl();
#endif
  TestM3Stall();
  TestImuFault();
#ifndef SPEED_PID_DISTANCE_VARIANT
  TestCompleteAndPwmLimit();
#endif
#ifndef SPEED_PID_REVERSE_DISTANCE_VARIANT
  TestIntegralLimit();
#endif
#ifdef SPEED_PID_VARIANT_PI
#if !defined(SPEED_PID_DIFFERENTIAL_VARIANT) && !defined(SPEED_PID_YAW_RATE_VARIANT)
  TestConservativeIntegralAction();
#endif
#endif
#ifdef SPEED_PID_DIFFERENTIAL_VARIANT
  TestDifferentialTargets();
#endif
#if defined(SPEED_PID_YAW_RATE_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT)
  TestYawRateTargets();
#endif
#if defined(SPEED_PID_YAW_ANGLE_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT) && \
    !defined(SPEED_PID_ARC_RETURN_VARIANT)
  TestYawAngleCompletion();
#endif
#ifdef SPEED_PID_ARC_RETURN_VARIANT
  TestArcReturnSequence();
#endif
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
  TestPivotAngleCompletion();
#endif
#ifdef SPEED_PID_HEADING_HOLD_VARIANT
  TestHeadingHoldDirectionChanges();
#endif
#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) && \
    defined(SPEED_PID_IMU_SIDESLIP_ACTIVE_VARIANT)
  TestPersistentSideslipCanTakeOverHeadingTarget();
#ifdef SPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT
  TestDistanceFloorRejectsLateFalseReversal();
#endif
#endif
#if defined(SPEED_PID_IMU_SIDESLIP_VARIANT) && \
    defined(SPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT)
  TestDistanceScheduleHasNoImuLateralAuthority();
#endif
#if defined(SPEED_PID_DISTANCE_VARIANT) && \
    !defined(SPEED_PID_FORWARD_REVERSE_VARIANT) && \
    !defined(SPEED_PID_L_PATH_VARIANT)
  TestDistanceCompletionAndSlowdown();
  TestDistanceTimeoutIsFault();
#endif
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
  TestForwardPauseReverseSequence();
#endif
#ifdef SPEED_PID_L_PATH_VARIANT
  TestLPathSequence();
#endif
#if defined(SPEED_PID_HIGH_AUTHORITY_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT) && \
    !defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT)
  TestHighAuthorityPwmLimit();
#endif
  puts("four-wheel speed PID safety tests passed");
  return 0;
}
