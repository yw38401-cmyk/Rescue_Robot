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

static void Step(uint32_t ms, uint16_t right_counts)
{
  htim8.counter = (uint16_t)(htim8.counter + right_counts);
  htim1.counter = (uint16_t)(htim1.counter + right_counts);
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

static void CompleteRouteDistance(bool reverse)
{
  if (reverse)
  {
    StepWheels(SPEED_PID_SAMPLE_MS, 14134L, -14134L, 14134L, -14134L);
  }
  else
  {
    StepWheels(SPEED_PID_SAMPLE_MS, -14134L, 14134L, -14134L, 14134L);
  }
}

static void SetButton(GPIO_PinState *button, GPIO_PinState state)
{
  *button = state;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS, 0U);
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
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
}

static void AssertAllStopped(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

static void TestPb3StraightDistance(void)
{
  PrepareCalibratedWaitingStart();
  SetButton(&start_button, GPIO_PIN_RESET);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_button_action == SPEED_PID_BUTTON_ACTION_STRAIGHT_4M);
  assert(g_speed_pid_pivot_phase == 340U);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(!PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(g_speed_pid_left_target_x100 == 0L);
  assert(g_speed_pid_right_target_x100 == 0L);
  SetButton(&start_button, GPIO_PIN_SET);

  assert(MotorFourSpeedPid_SetRdkDistanceCommand(101U, 4000U, 300U));
  assert(g_speed_pid_pivot_phase == 341U);
  assert(g_speed_pid_distance_target_counts == 28268L);
  Step(SPEED_PID_SAMPLE_MS, 20U);
  /* 距离模式必须保留编码器航向(right-left)，不能被原始IMU角覆盖。 */
  assert(g_speed_pid_angle_relative_mdeg == 540L);
  /* PB3必须保持Mode73的2.0倍角度外环和2 deg/s上限。 */
  assert(g_speed_pid_yaw_target_mdps == -1080L);
  for (unsigned int index = 0U; index < 20U; ++index)
  {
    Step(SPEED_PID_SAMPLE_MS, 0U);
  }
  assert(g_speed_pid_left_target_x100 > 0L);
  assert(g_speed_pid_right_target_x100 > 0L);
}

static void TestPb4RouteOutAndBack(void)
{
  PrepareCalibratedWaitingStart();
  SetButton(&red_button, GPIO_PIN_RESET);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_button_action ==
         SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN);
  assert(g_speed_pid_angle_target_mdeg == 0L);
  assert(g_speed_pid_pivot_phase == 350U);
  assert(g_speed_pid_distance_target_counts == 14134L);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M3_IN1_GPIO_Port, M3_IN1_Pin));
  assert(!PinIsSet(M3_IN2_GPIO_Port, M3_IN2_Pin));
  assert(!PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  assert(!MotorFourSpeedPid_SetRdkDistanceCommand(102U, 4000U, 300U));

  /* RDK常驻服务会持续发送零速度保活帧。它们必须刷新看门狗，不能
   * 取消PB4刚建立的本地2 m距离闭环。该回归覆盖实车“phase=350，
   * 但dtgt/PWM立即归零”的故障。 */
  for (unsigned int index = 0U; index < 5U; ++index)
  {
    MotorFourSpeedPid_SetRdkCommand(0, 0);
    Step(SPEED_PID_SAMPLE_MS, 0U);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
    assert(g_speed_pid_pivot_phase == 350U);
    assert(g_speed_pid_distance_target_counts == 14134L);
  }

  /* Mode75中PB4只负责选择路线，保持或再次按下都不得变成急停。 */
  Step(1U, 0U);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  SetButton(&red_button, GPIO_PIN_SET);
  PressAndRelease(&start_button);
  PressAndRelease(&red_button);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);

  /* 第一段前进2 m完成后必须停车800 ms，再开始已验证的紧凑左转。 */
  CompleteRouteDistance(false);
  assert(g_speed_pid_pivot_phase == 351U);
  assert(g_speed_pid_stage_completed_count == 1U);
  AssertAllStopped();
  Step(799U, 0U);
  assert(g_speed_pid_pivot_phase == 351U);
  Step(1U, 0U);
  assert(g_speed_pid_pivot_phase == 352U);
  assert(g_speed_pid_angle_target_mdeg == 94000L);
  assert(PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(!PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  StepWheels(SPEED_PID_SAMPLE_MS, -8L, 8L, -8L, 8L);
  assert(g_speed_pid_left_target_x100 == 600L);
  assert(g_speed_pid_right_target_x100 > 4000L);
  assert(g_speed_pid_right_target_x100 <= 5000L);
  assert(g_speed_pid_yaw_target_mdps == 40000L);
  assert(g_speed_pid_pwm[0] > 0U && g_speed_pid_pwm[2] > 0U);
  assert(g_speed_pid_pwm[1] <= 300U && g_speed_pid_pwm[3] <= 300U);

  /* 94.0度内部目标保持不写入全局IMU比例；93.8度进入完成容差。 */
  g_onboard_imu_test_yaw_mdeg = 93800L;
  StepWheels(SPEED_PID_SAMPLE_MS, -8L, 8L, -8L, 8L);
  assert(g_speed_pid_pivot_phase == 353U);
  assert(g_speed_pid_stage_completed_count == 2U);
  AssertAllStopped();

  /* 第二段前进2 m。 */
  Step(800U, 0U);
  assert(g_speed_pid_pivot_phase == 354U);
  assert(g_speed_pid_distance_target_counts == 14134L);
  CompleteRouteDistance(false);
  assert(g_speed_pid_pivot_phase == 355U);
  assert(g_speed_pid_stage_completed_count == 3U);
  AssertAllStopped();

  /* 原路返回第二段：先倒车2 m，倒车右轮多走应记录为负航向。 */
  Step(800U, 0U);
  assert(g_speed_pid_pivot_phase == 356U);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  assert(PinIsSet(M2_IN1_GPIO_Port, M2_IN1_Pin));
  assert(!PinIsSet(M2_IN2_GPIO_Port, M2_IN2_Pin));
  StepWheels(SPEED_PID_SAMPLE_MS, 10L, -20L, 10L, -20L);
  assert(g_speed_pid_angle_relative_mdeg == -270L);
  CompleteRouteDistance(true);
  assert(g_speed_pid_pivot_phase == 357U);
  assert(g_speed_pid_stage_completed_count == 4U);
  AssertAllStopped();

  /* 倒车右转是第一次前进左转的严格逆动作，仍保持左6/右高速滚动。 */
  Step(800U, 0U);
  assert(g_speed_pid_pivot_phase == 358U);
  assert(g_speed_pid_angle_target_mdeg == -94000L);
  assert(!PinIsSet(M1_IN1_GPIO_Port, M1_IN1_Pin));
  assert(PinIsSet(M1_IN2_GPIO_Port, M1_IN2_Pin));
  StepWheels(SPEED_PID_SAMPLE_MS, 8L, -8L, 8L, -8L);
  assert(g_speed_pid_left_target_x100 == 600L);
  assert(g_speed_pid_right_target_x100 > 4000L);
  assert(g_speed_pid_pwm[0] <= 300U && g_speed_pid_pwm[1] <= 300U);
  g_onboard_imu_test_yaw_mdeg = 0L;
  StepWheels(SPEED_PID_SAMPLE_MS, 8L, -8L, 8L, -8L);
  assert(g_speed_pid_pivot_phase == 359U);
  assert(g_speed_pid_stage_completed_count == 5U);
  AssertAllStopped();

  /* 最后一段倒车2 m回起点，正常完成并保持原始朝向。 */
  Step(800U, 0U);
  assert(g_speed_pid_pivot_phase == 360U);
  CompleteRouteDistance(true);
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_stage_completed_count == 6U);
  AssertAllStopped();
}

static void TestPb5IsOnlyButtonEmergencyStop(void)
{
  PrepareCalibratedWaitingStart();
  PressAndRelease(&start_button);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  SetButton(&blue_button, GPIO_PIN_RESET);
  assert(g_speed_pid_state == SPEED_PID_ABORTED);
  AssertAllStopped();
  SetButton(&blue_button, GPIO_PIN_SET);
}

int main(void)
{
  tick = 0U;
  TestPb3StraightDistance();
  TestPb4RouteOutAndBack();
  TestPb5IsOnlyButtonEmergencyStop();
  assert(calibration_requests == 3U);
  puts("Mode75 PB3 straight / PB4 2 m L-route return tests passed");
  return 0;
}
