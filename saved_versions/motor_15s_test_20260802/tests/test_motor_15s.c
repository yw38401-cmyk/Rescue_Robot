#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "motor_15s_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U};
GPIO_TypeDef mock_gpio_b = {2U};
GPIO_TypeDef mock_gpio_c = {3U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U};

static uint32_t mock_tick;
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static GPIO_PinState m3_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m3_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in2_state = GPIO_PIN_RESET;
static unsigned int pwm_start_calls;

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin))
  {
    return start_state;
  }
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin))
  {
    return red_state;
  }
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin))
  {
    return blue_state;
  }
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
  if ((port == M3_IN1_GPIO_Port) && (pin == M3_IN1_Pin))
  {
    m3_in1_state = state;
  }
  else if ((port == M3_IN2_GPIO_Port) && (pin == M3_IN2_Pin))
  {
    m3_in2_state = state;
  }
  else if ((port == M4_IN1_GPIO_Port) && (pin == M4_IN1_Pin))
  {
    m4_in1_state = state;
  }
  else if ((port == M4_IN2_GPIO_Port) && (pin == M4_IN2_Pin))
  {
    m4_in2_state = state;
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
  pwm_start_calls++;
  return HAL_OK;
}

static void TaskAfter(uint32_t milliseconds)
{
  mock_tick += milliseconds;
  Motor15sTest_Task();
}

static void PressStart(void)
{
  start_state = GPIO_PIN_RESET;
  Motor15sTest_Task();
  TaskAfter(31U);
}

static void AssertStopped(void)
{
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(m3_in1_state == GPIO_PIN_RESET);
  assert(m3_in2_state == GPIO_PIN_RESET);
  assert(m4_in1_state == GPIO_PIN_RESET);
  assert(m4_in2_state == GPIO_PIN_RESET);
}

int main(void)
{
  assert(Motor15sTest_Init());
  assert(pwm_start_calls == 2U);
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_WAITING);
  AssertStopped();

  PressStart();
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_RUNNING);
  assert(htim3.compare_ch1 == MOTOR_15S_TEST_PWM_COUNTS);
  assert(htim3.compare_ch4 == 0U);
  assert(m3_in1_state == GPIO_PIN_SET);
  assert(m3_in2_state == GPIO_PIN_RESET);

  TaskAfter(14999U);
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_RUNNING);
  assert(htim3.compare_ch1 == MOTOR_15S_TEST_PWM_COUNTS);

  TaskAfter(1U);
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_COMPLETE);
  assert(g_motor_15s_test_elapsed_ms == MOTOR_15S_TEST_RUN_TIME_MS);
  AssertStopped();

  start_state = GPIO_PIN_SET;
  TaskAfter(31U);
  PressStart();
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_COMPLETE);
  AssertStopped();

  /* 复位测试状态后，PB4 原始低电平必须立即锁止。 */
  mock_tick = 0U;
  start_state = GPIO_PIN_SET;
  assert(Motor15sTest_Init());
  red_state = GPIO_PIN_RESET;
  Motor15sTest_Task();
  assert(g_motor_15s_test_state == MOTOR_15S_TEST_ABORTED);
  AssertStopped();

  puts("motor_15s host tests passed");
  return 0;
}


