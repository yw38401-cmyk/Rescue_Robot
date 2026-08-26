#include <assert.h>
#include <stdio.h>

#include "motor_four_wheel_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 999U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 999U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};
static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;
static GPIO_PinState red = GPIO_PIN_SET;
static GPIO_PinState blue = GPIO_PIN_SET;
static unsigned int pwm_starts;
static unsigned int encoder_starts;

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
  (void)port; (void)pin; (void)state;
}
void MockHal_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
  if (channel == TIM_CHANNEL_1) timer->compare_ch1 = value;
  else if (channel == TIM_CHANNEL_4) timer->compare_ch4 = value;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer; (void)channel; pwm_starts++; return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer; assert(channel == TIM_CHANNEL_ALL); encoder_starts++; return HAL_OK;
}
static void Step(uint32_t ms, int16_t d1, int16_t d2, int16_t d3, int16_t d4)
{
  tick += ms;
  g_motor_four_encoder[0] += d1;
  htim8.counter = (uint16_t)(htim8.counter + d2);
  g_motor_four_encoder[2] += d3;
  htim1.counter = (uint16_t)(htim1.counter + d4);
  MotorFour_Task();
}
static void Press(void)
{
  start = GPIO_PIN_RESET;
  MotorFour_Task();
  Step(MOTOR_FOUR_DEBOUNCE_MS, 0, 0, 0, 0);
}
static void AssertStopped(void)
{
  assert(htim5.compare_ch1 == 0U && htim2.compare_ch1 == 0U);
  assert(htim3.compare_ch1 == 0U && htim3.compare_ch4 == 0U);
}
static void Reset(void)
{
  tick = 0U; start = red = blue = GPIO_PIN_SET;
  htim1.counter = htim8.counter = 0U;
  htim5.compare_ch1 = htim2.compare_ch1 = 999U;
  htim3.compare_ch1 = htim3.compare_ch4 = 999U;
  pwm_starts = encoder_starts = 0U;
}
static void TestComplete(void)
{
  Reset(); assert(MotorFour_Init()); AssertStopped();
  assert(pwm_starts == 4U && encoder_starts == 2U);
  Press();
  AssertStopped();
  Step(250U, -100, 100, -100, 100);
  assert(htim5.compare_ch1 == 524U && htim2.compare_ch1 == 524U);
  assert(htim3.compare_ch1 == 524U && htim3.compare_ch4 == 524U);
  Step(250U, -200, 200, -200, 200);
  assert(htim5.compare_ch1 == 1049U && htim2.compare_ch1 == 1049U);
  assert(htim3.compare_ch1 == 1049U && htim3.compare_ch4 == 1049U);
  Step(4999U, -20000, 20000, -20000, 20000);
  assert(g_motor_four_state == MOTOR_FOUR_RUNNING);
  assert(g_motor_four_command_pwm == 1049U);
  Step(5000U, -20000, 20000, -20000, 20000);
  assert(g_motor_four_state == MOTOR_FOUR_RUNNING);
  assert(g_motor_four_command_pwm == 1049U);
  Step(1U, -10, 10, -10, 10);
  assert(g_motor_four_state == MOTOR_FOUR_COMPLETE); AssertStopped();
  assert(g_motor_four_elapsed_ms == 10500U);
}
static void TestM3StallStopsAll(void)
{
  Reset(); assert(MotorFour_Init()); Press();
  Step(MOTOR_FOUR_STALL_TIME_MS, -100, 100, 0, 100);
  assert(g_motor_four_state == MOTOR_FOUR_M3_STALL); AssertStopped();
}

static void TestLowVoltageStopsAll(void)
{
  Reset(); assert(MotorFour_Init()); Press();
  Step(500U, -100, 100, -100, 100);
  MotorFour_LowVoltageStop();
  assert(g_motor_four_state == MOTOR_FOUR_LOW_VOLTAGE); AssertStopped();
  /* 电压恢复或再次按键都不能从欠压锁止中重启。 */
  start = GPIO_PIN_SET;
  Step(MOTOR_FOUR_DEBOUNCE_MS, 0, 0, 0, 0);
  Press();
  assert(g_motor_four_state == MOTOR_FOUR_LOW_VOLTAGE); AssertStopped();
}
int main(void)
{
  TestComplete(); TestM3StallStopsAll(); TestLowVoltageStopsAll();
  puts("motor_four_full_speed_10s host tests passed"); return 0;
}
