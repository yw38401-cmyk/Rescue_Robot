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

  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartTimedHeadingHold(40.0f, 5000U));
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_RUNNING);
  assert(status.pwm[0] == 130U && status.pwm[3] == 130U);
  ChassisController_SetSafetyPermit(false);
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_ABORTED);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  /* 逆时针单侧驱动：左侧内轮必须保持0，右侧外轮才允许驱动。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartRelativeSidePivot(360000L, 60000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.left_target_x100 == 0L);
  assert(status.right_target_x100 > 0L);
  assert(status.pwm[0] == 0U && status.pwm[2] == 0U);
  assert(status.pwm[1] > 0U && status.pwm[3] > 0U);
  g_onboard_imu_test_yaw_mdeg = 358100L;
  mock_tick = 40U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_COMPLETE);
  assert(status.pwm[1] == 0U && status.pwm[3] == 0U);

  /* 顺时针时左右交换：左侧驱动，右侧保持停车。 */
  ResetController();
  ChassisController_SetSafetyPermit(true);
  assert(ChassisController_StartRelativeSidePivot(-360000L, 60000U));
  mock_tick = 20U;
  ChassisController_Task();
  status = ReadStatus();
  assert(status.left_target_x100 > 0L);
  assert(status.right_target_x100 == 0L);
  assert(status.pwm[0] > 0U && status.pwm[2] > 0U);
  assert(status.pwm[1] == 0U && status.pwm[3] == 0U);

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
  ChassisController_Task();
  status = ReadStatus();
  assert(status.state == CHASSIS_STATE_M1_STALL);
  assert(status.pwm[0] == 0U && status.pwm[3] == 0U);

  puts("chassis_controller host tests passed");
  return 0;
}
