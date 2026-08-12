#include <assert.h>
#include <stdio.h>

#include "motor_m1_m2_independent_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 999U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 999U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};

static uint32_t mock_tick;
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static GPIO_PinState m1_in1;
static GPIO_PinState m1_in2;
static GPIO_PinState m2_in1;
static GPIO_PinState m2_in2;
static unsigned int pwm_start_calls;
static unsigned int encoder_start_calls;

uint32_t HAL_GetTick(void) { return mock_tick; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin)) return start_state;
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin)) return red_state;
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin)) return blue_state;
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if ((port == M1_IN1_GPIO_Port) && (pin == M1_IN1_Pin)) m1_in1 = state;
  else if ((port == M1_IN2_GPIO_Port) && (pin == M1_IN2_Pin)) m1_in2 = state;
  else if ((port == M2_IN1_GPIO_Port) && (pin == M2_IN1_Pin)) m2_in1 = state;
  else if ((port == M2_IN2_GPIO_Port) && (pin == M2_IN2_Pin)) m2_in2 = state;
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
  if (channel == TIM_CHANNEL_1) timer->compare_ch1 = value;
  else if (channel == TIM_CHANNEL_4) timer->compare_ch4 = value;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  assert(channel == TIM_CHANNEL_1);
  assert((timer == &htim5) || (timer == &htim2));
  pwm_start_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  assert(timer == &htim8);
  assert(channel == TIM_CHANNEL_ALL);
  encoder_start_calls++;
  return HAL_OK;
}

static void TaskAfter(uint32_t ms, int16_t m1_delta, int16_t m2_delta)
{
  mock_tick += ms;
  g_motor_pair_m1_encoder += m1_delta;
  htim8.counter = (uint16_t)(htim8.counter + m2_delta);
  MotorPair_Task();
}

static void PressStart(void)
{
  start_state = GPIO_PIN_RESET;
  MotorPair_Task();
  TaskAfter(MOTOR_PAIR_DEBOUNCE_MS, 0, 0);
}

static void AssertStopped(void)
{
  assert(htim5.compare_ch1 == 0U);
  assert(htim2.compare_ch1 == 0U);
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(m1_in1 == GPIO_PIN_RESET && m1_in2 == GPIO_PIN_RESET);
  assert(m2_in1 == GPIO_PIN_RESET && m2_in2 == GPIO_PIN_RESET);
}

static void Reset(void)
{
  mock_tick = 0U;
  start_state = GPIO_PIN_SET;
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  m1_in1 = m1_in2 = m2_in1 = m2_in2 = GPIO_PIN_RESET;
  htim5.compare_ch1 = htim2.compare_ch1 = 999U;
  htim3.compare_ch1 = htim3.compare_ch4 = 999U;
  htim8.counter = 0U;
  pwm_start_calls = encoder_start_calls = 0U;
}

static void TestIndependentPwmAndComplete(void)
{
  Reset();
  assert(MotorPair_Init());
  assert(pwm_start_calls == 2U && encoder_start_calls == 1U);
  AssertStopped();
  PressStart();
  assert(g_motor_pair_state == MOTOR_PAIR_RUNNING);
  assert(htim5.compare_ch1 == MOTOR_PAIR_M1_PWM_COUNTS);
  assert(htim2.compare_ch1 == MOTOR_PAIR_M2_PWM_COUNTS);
  assert(m1_in1 == GPIO_PIN_SET && m1_in2 == GPIO_PIN_RESET);
  assert(m2_in1 == GPIO_PIN_RESET && m2_in2 == GPIO_PIN_SET);
  TaskAfter(100U, -100, 120);
  TaskAfter(MOTOR_PAIR_RUN_TIME_MS - 100U, -2000, 2400);
  assert(g_motor_pair_state == MOTOR_PAIR_COMPLETE);
  assert(g_motor_pair_m1_delta == -2100);
  assert(g_motor_pair_m2_delta == 2520);
  AssertStopped();
}

static void TestEitherEncoderStallStopsBoth(void)
{
  Reset();
  assert(MotorPair_Init());
  PressStart();
  TaskAfter(MOTOR_PAIR_STALL_TIME_MS, 0, 100);
  assert(g_motor_pair_state == MOTOR_PAIR_M1_STALL_FAULT);
  AssertStopped();

  Reset();
  assert(MotorPair_Init());
  PressStart();
  TaskAfter(MOTOR_PAIR_STALL_TIME_MS, -100, 0);
  assert(g_motor_pair_state == MOTOR_PAIR_M2_STALL_FAULT);
  AssertStopped();
}

int main(void)
{
  TestIndependentPwmAndComplete();
  TestEitherEncoderStallStopsBoth();
  puts("motor_m1_m2_independent_pwm_3s host tests passed");
  return 0;
}
