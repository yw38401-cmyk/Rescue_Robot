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
static GPIO_PinState start_button = GPIO_PIN_SET;
static GPIO_PinState red_button = GPIO_PIN_SET;
static GPIO_PinState blue_button = GPIO_PIN_SET;
static unsigned int calibration_requests;

uint32_t HAL_GetTick(void) { return tick; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin))
  {
    return start_button;
  }
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin))
  {
    return red_button;
  }
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin))
  {
    return blue_button;
  }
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

static void Step(uint32_t ms)
{
  tick += ms;
  MotorFourSpeedPid_Task();
}

static void StepWheels(uint32_t ms,
                       int32_t m1_counts,
                       int32_t m2_counts,
                       int32_t m3_counts,
                       int32_t m4_counts)
{
  g_speed_pid_encoder[0] += m1_counts;
  htim8.counter = (uint16_t)(htim8.counter + m2_counts);
  g_speed_pid_encoder[2] += m3_counts;
  htim1.counter = (uint16_t)(htim1.counter + m4_counts);
  tick += ms;
  MotorFourSpeedPid_Task();
}

static void SetButton(GPIO_PinState *button, GPIO_PinState state)
{
  *button = state;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS);
}

static void PressAndRelease(GPIO_PinState *button)
{
  SetButton(button, GPIO_PIN_RESET);
  SetButton(button, GPIO_PIN_SET);
}

static void PrepareCalibratedWaitingStart(void)
{
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_WAITING_CALIBRATION;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.accel_cal_norm_mg = 1000L;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_SetRdkLinkReady(true);
  PressAndRelease(&start_button);
  assert(g_onboard_imu_test_state == ONBOARD_IMU_TEST_CALIBRATING);
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
}

static void AssertAllStopped(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

static void TestPb4ReverseLeft90(void)
{
  PrepareCalibratedWaitingStart();

  /* Mode76中第二次PB3不得误启动4 m；只有PB4选择隔离转向。 */
  PressAndRelease(&start_button);
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);

  SetButton(&red_button, GPIO_PIN_RESET);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_button_action ==
         SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN);
  assert(g_speed_pid_pivot_phase == 370U);
  assert(g_speed_pid_angle_target_mdeg == 94000L);
  assert(g_speed_pid_left_target_x100 == 5000L);
  assert(g_speed_pid_right_target_x100 == 600L);
  assert(g_speed_pid_yaw_target_mdps == 40000L);

  /* 四轮必须全部是倒车电平；左外侧快、右内侧慢。 */
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(PinIsSet(M4_IN1_GPIO_Port, M4_IN1_Pin));
  assert(!PinIsSet(M4_IN2_GPIO_Port, M4_IN2_Pin));
  MotorFourSpeedPid_SetRdkCommand(0, 0);
  StepWheels(SPEED_PID_SAMPLE_MS, 20L, -5L, 20L, -5L);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pwm[0] <= 300U && g_speed_pid_pwm[1] <= 300U);
  SetButton(&red_button, GPIO_PIN_SET);

  /* +93.8度进入±0.25度完成容差并立即统一停车。 */
  g_onboard_imu_test_yaw_mdeg = 93800L;
  StepWheels(SPEED_PID_SAMPLE_MS, 20L, -5L, 20L, -5L);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_pivot_phase == 370U);
  assert(g_speed_pid_stage_completed_count == 1U);
  AssertAllStopped();
}

static void TestPb5EmergencyStop(void)
{
  PrepareCalibratedWaitingStart();
  PressAndRelease(&red_button);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  SetButton(&blue_button, GPIO_PIN_RESET);
  assert(g_speed_pid_state == SPEED_PID_ABORTED);
  AssertAllStopped();
  SetButton(&blue_button, GPIO_PIN_SET);
}

int main(void)
{
  tick = 0U;
  TestPb4ReverseLeft90();
  TestPb5EmergencyStop();
  assert(calibration_requests == 2U);
  puts("Mode76 PB4 isolated reverse-left 90-degree tests passed");
  return 0;
}
