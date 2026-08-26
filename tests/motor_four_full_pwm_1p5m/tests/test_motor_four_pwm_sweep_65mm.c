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
  (void)timer; (void)channel; return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer; assert(channel == TIM_CHANNEL_ALL); return HAL_OK;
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

static void Release(void)
{
  start = GPIO_PIN_SET;
  MotorFour_Task();
  Step(MOTOR_FOUR_DEBOUNCE_MS, 0, 0, 0, 0);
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

int main(void)
{
  static const uint16_t expected_pwm[MOTOR_FOUR_SWEEP_LEVEL_COUNT] =
  {
    80U, 120U, 160U, 240U, 320U, 480U, 640U, 800U, 1049U
  };
  static const uint32_t expected_distance[MOTOR_FOUR_SWEEP_LEVEL_COUNT] =
  {
    4000U, 4500U, 5000U, 6000U, 7000U, 8000U, 8500U, 9000U, 9000U
  };
  unsigned int level;

  tick = 0U;
  assert(MotorFour_Init());
  AssertStopped();
  assert(g_motor_four_sweep_level == 0U);
  assert(g_motor_four_selected_pwm == 80U);
  assert(g_motor_four_selected_distance_counts == 4000U);

  Press();
  Step(500U, -100, 100, -100, 100);
  assert(g_motor_four_command_pwm == 80U);
  Step(10U, -3900, 3900, -3900, 3900);
  assert(g_motor_four_state == MOTOR_FOUR_WAITING_NEXT);
  AssertStopped();
  assert(g_motor_four_sweep_level == 1U);
  assert(g_motor_four_selected_pwm == 120U);
  assert(g_motor_four_selected_distance_counts == 4500U);

  Release();
  Press();
  Step(500U, -2000, 2000, -2000, 2000);
  assert(g_motor_four_command_pwm == 120U);
  Step(10U, -2000, 2000, -2000, 2000);
  assert(g_motor_four_command_pwm == MOTOR_FOUR_SWEEP_MIN_PWM);

  red = GPIO_PIN_RESET;
  Step(1U, 0, 0, 0, 0);
  assert(g_motor_four_state == MOTOR_FOUR_ABORTED);
  AssertStopped();

  /* 重新初始化后逐档模拟到点，确认不会跳档或越过真正满PWM。 */
  start = red = blue = GPIO_PIN_SET;
  htim1.counter = htim8.counter = 0U;
  assert(MotorFour_Init());
  for (level = 0U; level < MOTOR_FOUR_SWEEP_LEVEL_COUNT; level++)
  {
    int16_t progress = (int16_t)expected_distance[level];
    assert(g_motor_four_sweep_level == level);
    assert(g_motor_four_selected_pwm == expected_pwm[level]);
    assert(g_motor_four_selected_distance_counts == expected_distance[level]);
    Press();
    Step(10U, (int16_t)-progress, progress, (int16_t)-progress, progress);
    AssertStopped();
    if (level + 1U < MOTOR_FOUR_SWEEP_LEVEL_COUNT)
    {
      assert(g_motor_four_state == MOTOR_FOUR_WAITING_NEXT);
      Release();
    }
    else
    {
      assert(g_motor_four_state == MOTOR_FOUR_COMPLETE);
    }
  }

  puts("motor_four_pwm_sweep_65mm host tests passed");
  return 0;
}
