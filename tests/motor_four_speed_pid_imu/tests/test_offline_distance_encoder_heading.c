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
volatile OnboardImuTestState g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_roll_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_yaw_mdeg = 0L;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;
static unsigned int calibration_request_count;

static void AssertStopped(void);

void OnboardImuTest_RequestCalibration(void)
{
  ++calibration_request_count;
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_CALIBRATING;
}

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

static void Step(uint32_t ms, uint16_t left_counts, uint16_t right_counts)
{
  g_speed_pid_encoder[0] -= (int32_t)left_counts;
  htim8.counter = (uint16_t)(htim8.counter + right_counts);
  g_speed_pid_encoder[2] -= (int32_t)left_counts;
  htim1.counter = (uint16_t)(htim1.counter + right_counts);
  tick += ms;
  MotorFourSpeedPid_Task();
}

static void StartRun(void)
{
  start = GPIO_PIN_SET;
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_WAITING_CALIBRATION;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);

  /* 第一次PB3只能申请校准，不能启动电机。 */
  start = GPIO_PIN_RESET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U, 0U);
  assert(calibration_request_count > 0U);
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertStopped();

  /* 松开PB3，模拟校准完成；必须出现新的第二次下降沿才能启动。 */
  start = GPIO_PIN_SET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U, 0U);
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  AssertStopped();
  start = GPIO_PIN_RESET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U, 0U);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 342U);
}

static void AssertStopped(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

int main(void)
{
  unsigned int sample;
  tick = 0U;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.accel_cal_norm_mg = 1000L;

  StartRun();
  for (sample = 0U; sample < 10U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS, 20U, 10U);
  }
  assert(g_speed_pid_angle_relative_mdeg < -150L);
  assert(g_speed_pid_yaw_target_mdps > 0L);
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);
  assert(g_speed_pid_processed_yaw_control_enabled == 1U);
  MotorFourSpeedPid_EmergencyStop();
  AssertStopped();

  StartRun();
  while (g_speed_pid_state == SPEED_PID_RUNNING)
  {
    Step(SPEED_PID_SAMPLE_MS, 1000U, 1000U);
  }
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_distance_progress_counts >= 28268L);
  AssertStopped();
  puts("offline 4 m encoder-heading tests passed");
  return 0;
}
