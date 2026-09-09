#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "chassis_controller.h"
#include "main.h"
#include "onboard_imu_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
uint32_t mock_tim1_instance;
uint32_t mock_tim2_instance;
uint32_t mock_tim3_instance;
uint32_t mock_tim5_instance;
uint32_t mock_tim8_instance;
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 0U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 0U, 0U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 0U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};
volatile OnboardImuTestState g_onboard_imu_test_state;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps;
volatile int32_t g_onboard_imu_test_yaw_mdeg;
volatile OnboardImuTestSample g_onboard_imu_test_sample;
uint32_t mock_primask;
static uint32_t mock_tick;

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  return ((port->IDR & pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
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

void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value)
{
  if (channel == TIM_CHANNEL_1)
  {
    timer->compare_ch1 = value;
  }
  else if (channel == TIM_CHANNEL_4)
  {
    timer->compare_ch4 = value;
  }
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,
                                    uint32_t channel)
{
  (void)timer;
  (void)channel;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel)
{
  (void)timer;
  (void)channel;
  return HAL_OK;
}

static ChassisStatus ReadStatus(void)
{
  ChassisStatus status;
  ChassisController_GetStatus(&status);
  return status;
}

static void ResetController(void)
{
  mock_tick = 0U;
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
  g_onboard_imu_test_yaw_rate_mdps = 0L;
  g_onboard_imu_test_yaw_mdeg = 0L;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.sample_tick_ms = 0U;
  mock_primask = 0U;
  assert(ChassisController_Init() == HAL_OK);
}

int main(void)
{
  ChassisStatus status;

  ResetController();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_IDLE);
  assert(status.pwm[0] == 0U && status.pwm[1] == 0U);
  assert(!ChassisController_StartTimedHeadingHold(40.0f, 5000U));

  /* 正式遥控直行可进入约3000 mm/s的PWM1049区，越界仍拒绝。 */
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(3000, 0));
  assert(!ChassisController_SetVelocityCommand(3001, 0));
  ChassisController_EmergencyStop();

  /* 80档原地左转：左侧倒车、右侧前进，500ms线性升至约79.65 counts。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetPivotCommand(1, 800U));
  assert((mock_gpio_a.IDR & M1_IN2_Pin) != 0U);
  assert((mock_gpio_a.IDR & M2_IN2_Pin) != 0U);
  mock_tick = 500U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.mode == CHASSIS_MODE_PIVOT);
  assert(status.motion_direction == 0);
  assert(status.pivot_direction == 1);
  assert(status.left_target_x100 >= 7900L && status.left_target_x100 <= 8000L);
  assert(status.right_target_x100 == status.left_target_x100);
  assert(status.pwm[0] > 0U && status.pwm[1] > 0U &&
         status.pwm[2] > 0U && status.pwm[3] > 0U);
  assert(ChassisController_SetVelocityCommand(0, 0));
  assert(!ChassisController_SetVelocityCommand(300, 0));
  mock_tick = 1300U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  assert(ChassisController_SetVelocityCommand(300, 0));
  ChassisController_EmergencyStop();

  /* 右转方向完全镜像，越过900 mm/s上限必须拒绝。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetPivotCommand(-1, 800U));
  status = ReadStatus();
  assert(status.motion_direction == 0);
  assert(status.pivot_direction == -1);
  assert((mock_gpio_a.IDR & M1_IN1_Pin) != 0U);
  assert((mock_gpio_a.IDR & M2_IN1_Pin) != 0U);
  assert(!ChassisController_SetPivotCommand(-1, 901U));
  ChassisController_EmergencyStop();

  /* 倒车独立滑条最高800 mm/s，绝对速度超过300时开放高PWM包络。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(-800, 0));
  assert(!ChassisController_SetVelocityCommand(-801, 0));
  ChassisController_EmergencyStop();

  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartTimedHeadingHold(40.0f, 5000U));
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_RUNNING);
  assert(status.pwm[0] == 180U && status.pwm[3] == 181U);
  ChassisController_SetSafetyPermit(false);
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_ABORTED);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  /* 65 mm正式比例：2 m必须换算为9956 counts，并使用逐轮前馈起步。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartDistance(2000L, 300U, 30000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.mode == CHASSIS_MODE_DISTANCE);
  assert(status.distance_target_counts == 9956L);
  assert(status.distance_remaining_counts == 9956L);
  assert(status.motion_direction == 1);
  assert(status.left_target_x100 > 0L);
  assert(status.pwm[0] > 0U && status.pwm[3] > 0U);
  ChassisController_EmergencyStop();

  /* 比赛定距离动作允许900 mm/s；901仍拒绝，并启用高速PWM包络。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartDistance(1000L, 900U, 30000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.mode == CHASSIS_MODE_DISTANCE);
  assert(status.left_target_x100 > 0L);
  ChassisController_EmergencyStop();
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(!ChassisController_StartDistance(1000L, 901U, 30000U));

  /* 倒车使用独立方向和+2.5度起始航向，不允许复用前进方向脚。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartDistance(-2000L, 300U, 30000U));
  status = ReadStatus();
  assert(status.motion_direction == -1);
  assert(status.target_yaw_mdeg == 2500L);
  assert((mock_gpio_a.IDR & M1_IN2_Pin) != 0U);
  assert((mock_gpio_a.IDR & M2_IN1_Pin) != 0U);
  ChassisController_EmergencyStop();

  /* 遥控S直行的IMU航向修正必须按倒车运动学反号，不能放大左偏。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(-100, 0));
  g_onboard_imu_test_yaw_mdeg = 1000L;
  g_onboard_imu_test_sample.sample_tick_ms = 20U;
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.target_yaw_rate_mdps > 0L);
  ChassisController_EmergencyStop();

  /* 遥控A/D必须复用Mode116/117实测60度/秒映射：前进左转=左6、右66。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(300, 600));
  mock_tick = 20U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.target_yaw_rate_mdps == 60000L);
  assert(status.left_target_x100 == 600L);
  assert(status.right_target_x100 == 6600L);
  ChassisController_EmergencyStop();

  /* 降低角速度后必须按v/omega推导更大半径，内轮不再固定为6。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(300, 200));
  mock_tick = 20U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.target_yaw_rate_mdps == 20000L);
  assert(status.left_target_x100 > 600L);
  assert(status.left_target_x100 < status.right_target_x100);
  ChassisController_EmergencyStop();

  /* Mode120倒车左转使用同一实测参数并镜像左右轮：左66、右6。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(-300, 600));
  mock_tick = 20U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.target_yaw_rate_mdps == -60000L);
  assert(status.left_target_x100 == 6600L);
  assert(status.right_target_x100 == 600L);
  ChassisController_EmergencyStop();

  /* 逆时针滚动转向：四轮同向，左内轮保持至少6，右外轮更快。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartRelativeArcTurn(36.0f, 90000L, 5000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.left_target_x100 >= 600L);
  assert(status.right_target_x100 > status.left_target_x100);
  assert(status.pwm[0] > 0U && status.pwm[2] > 0U);
  assert(status.pwm[1] > status.pwm[0] && status.pwm[3] > status.pwm[2]);
  g_onboard_imu_test_yaw_mdeg = 89100L;
  mock_tick = 40U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_COMPLETE);
  assert(status.pwm[1] == 0U && status.pwm[3] == 0U);

  /* 顺时针时左右快慢交换，但四轮仍保持同向滚动。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartRelativeArcTurn(36.0f, -90000L, 5000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.left_target_x100 > status.right_target_x100);
  assert(status.right_target_x100 >= 600L);
  assert(status.pwm[0] > 0U && status.pwm[2] > 0U);
  assert(status.pwm[1] > 0U && status.pwm[3] > 0U);

  /* 运行中板载IMU退出READY必须立即停车并记录故障。 */
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_I2C_ERROR;
  mock_tick = 40U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_IMU_FAULT);
  assert(status.pwm[0] == 0U && status.pwm[2] == 0U);

  /* 无编码器进展不能靠延长时间绕过，600ms窗口触发M1堵转。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartTimedHeadingHold(30.0f, 5000U));
  mock_tick = 600U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_M1_STALL);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  /* 遥控使用1200ms/2%/6计数宽松包络；自动档600ms门槛不得误停遥控。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(150, 0));
  mock_tick = 600U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_RUNNING);
  mock_tick = 1200U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_M1_STALL);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  /* WASD松开送达零速后必须当周期PWM0，不走S曲线慢停。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_SetVelocityCommand(300, 0));
  mock_tick = 20U;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.pwm[0] > 0U && status.pwm[3] > 0U);
  assert(ChassisController_SetVelocityCommand(0, 0));
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_COMPLETE);
  assert(status.pwm[0] == 0U && status.pwm[1] == 0U &&
         status.pwm[2] == 0U && status.pwm[3] == 0U);

  /* READY但样本超过60ms也必须停车，禁止角速度环积分陈旧数据。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartTimedHeadingHold(30.0f, 5000U));
  mock_tick = 61U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_IMU_FAULT);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  puts("chassis_controller host tests passed");
  return 0;
}
