#include <assert.h>
#include <stdio.h>

#include "motor_four_speed_pid.h"
#include "onboard_imu_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 0U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 0U, 0U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 0U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};
volatile OnboardImuTestState g_onboard_imu_test_state =
    ONBOARD_IMU_TEST_WAITING_CALIBRATION;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_roll_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_yaw_mdeg = 0L;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;
static unsigned int calibration_requests;

uint32_t HAL_GetTick(void) { return tick; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin)) { return start; }
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if (state == GPIO_PIN_SET) { port->IDR |= pin; }
  else { port->IDR &= (uint32_t)(~pin); }
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel,
                        uint32_t value)
{
  if (channel == TIM_CHANNEL_1) { timer->compare_ch1 = value; }
  if (channel == TIM_CHANNEL_4) { timer->compare_ch4 = value; }
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                       uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }

void OnboardImuTest_RequestCalibration(void)
{
  ++calibration_requests;
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_CALIBRATING;
}

static bool PinIsSet(GPIO_TypeDef *port, uint16_t pin)
{
  return (port->IDR & pin) != 0U;
}

static void Step(uint32_t ms, uint16_t right_counts)
{
  htim8.counter = (uint16_t)(htim8.counter + right_counts);
  htim1.counter = (uint16_t)(htim1.counter + right_counts);
  tick += ms;
  MotorFourSpeedPid_Task();
}

static void ReleaseButton(void)
{
  start = GPIO_PIN_SET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U);
}

static void PressButton(void)
{
  start = GPIO_PIN_RESET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U);
}

static void AssertStopped(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

int main(void)
{
  tick = 0U;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.accel_cal_norm_mg = 1000L;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_SetRdkLinkReady(true);

  /* 第一次PB3只申请校准。 */
  PressButton();
  assert(calibration_requests == 1U);
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertStopped();

  ReleaseButton();
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);

  /* 第二次PB3启动；左侧方向脚全低，右侧只允许前进。 */
  PressButton();
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 350U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(!PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));

  ReleaseButton();
  Step(SPEED_PID_SAMPLE_MS, 8U);
  assert(g_speed_pid_left_target_x100 == 0L);
  assert(g_speed_pid_right_target_x100 > 0L);
  assert(g_speed_pid_right_target_x100 <= 1500L);
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[2] == 0U);

  /* 进入29～31°容差后必须正常停车。 */
  g_onboard_imu_test_yaw_mdeg = 29500L;
  Step(SPEED_PID_SAMPLE_MS, 8U);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  AssertStopped();

  /* 正常完成后无需上电：下一次PB3重新校准；故障状态没有此通道。 */
  PressButton();
  assert(calibration_requests == 2U);
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertStopped();

  puts("Mode74 repeatable single-side left-turn tests passed");
  return 0;
}
