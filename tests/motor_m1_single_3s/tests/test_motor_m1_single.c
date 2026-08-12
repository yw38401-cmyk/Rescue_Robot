#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "motor_m1_single_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 999U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

static uint32_t mock_tick;
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static GPIO_PinState m1_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m1_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m3_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m3_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m2_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m2_in2_state = GPIO_PIN_RESET;
static unsigned int pwm_start_calls;
static uint32_t last_pwm_start_channel;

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
  if ((port == M1_IN1_GPIO_Port) && (pin == M1_IN1_Pin))
  {
    m1_in1_state = state;
  }
  else if ((port == M1_IN2_GPIO_Port) && (pin == M1_IN2_Pin))
  {
    m1_in2_state = state;
  }
  else if ((port == M3_IN1_GPIO_Port) && (pin == M3_IN1_Pin))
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
  else if ((port == M2_IN1_GPIO_Port) && (pin == M2_IN1_Pin))
  {
    m2_in1_state = state;
  }
  else if ((port == M2_IN2_GPIO_Port) && (pin == M2_IN2_Pin))
  {
    m2_in2_state = state;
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
  pwm_start_calls++;
  last_pwm_start_channel = channel;
  return HAL_OK;
}

static void AssertAllStopped(void)
{
  assert(htim2.compare_ch1 == 0U);
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(m1_in1_state == GPIO_PIN_RESET);
  assert(m1_in2_state == GPIO_PIN_RESET);
  assert(m3_in1_state == GPIO_PIN_RESET);
  assert(m3_in2_state == GPIO_PIN_RESET);
  assert(m4_in1_state == GPIO_PIN_RESET);
  assert(m4_in2_state == GPIO_PIN_RESET);
  assert(m2_in1_state == GPIO_PIN_RESET);
  assert(m2_in2_state == GPIO_PIN_RESET);
}

static void ResetMocks(void)
{
  mock_tick = 0U;
  start_state = GPIO_PIN_SET;
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  m1_in1_state = GPIO_PIN_RESET;
  m1_in2_state = GPIO_PIN_RESET;
  m2_in1_state = GPIO_PIN_RESET;
  m2_in2_state = GPIO_PIN_RESET;
  m3_in1_state = GPIO_PIN_RESET;
  m3_in2_state = GPIO_PIN_RESET;
  m4_in1_state = GPIO_PIN_RESET;
  m4_in2_state = GPIO_PIN_RESET;
  htim1.counter = 0U;
  htim8.counter = 0U;
  mock_gpio_b.IDR = 0U;
  htim2.compare_ch1 = 999U;
  htim3.compare_ch1 = 999U;
  htim3.compare_ch4 = 999U;
  pwm_start_calls = 0U;
  last_pwm_start_channel = 0U;
}

static void TaskAfter(uint32_t milliseconds, int16_t encoder_delta)
{
  mock_tick += milliseconds;
  g_motor_m1_single_encoder_total += encoder_delta;
  MotorM1Single_Task();
}

static void PressStart(void)
{
  start_state = GPIO_PIN_RESET;
  MotorM1Single_Task();
  TaskAfter(MOTOR_M1_SINGLE_DEBOUNCE_MS, 0);
}

static void ReleaseStart(void)
{
  start_state = GPIO_PIN_SET;
  MotorM1Single_Task();
  TaskAfter(MOTOR_M1_SINGLE_DEBOUNCE_MS, 0);
}

static void TestM1RunsOnceAfterPb3(void)
{
  unsigned int i;

  ResetMocks();
  assert(MotorM1Single_Init());
  assert(pwm_start_calls == 1U);
  assert(last_pwm_start_channel == TIM_CHANNEL_1);
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_WAITING_START);
  AssertAllStopped();

  TaskAfter(5000U, 0);
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_WAITING_START);
  AssertAllStopped();

  PressStart();
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_RUNNING);
  assert(htim3.compare_ch1 == 0U);
  assert(htim2.compare_ch1 == MOTOR_M1_SINGLE_PWM_COUNTS);
  assert(htim3.compare_ch4 == 0U);
  assert(m1_in1_state == GPIO_PIN_SET);
  assert(m1_in2_state == GPIO_PIN_RESET);
  assert(m2_in1_state == GPIO_PIN_RESET);
  assert(m2_in2_state == GPIO_PIN_RESET);
  ReleaseStart();

  TaskAfter(100U, 10);
  assert(g_motor_m1_single_run_delta == 10);

  for (i = 0U; i < 28U; i++)
  {
    TaskAfter(100U, 10);
  }
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_RUNNING);

  TaskAfter(100U, 10);
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_COMPLETE);
  assert(g_motor_m1_single_run_delta != 0);
  AssertAllStopped();

  TaskAfter(1000U, 10);
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_COMPLETE);
  AssertAllStopped();
}

static void TestEncoderStallStops(void)
{
  ResetMocks();
  assert(MotorM1Single_Init());
  PressStart();
  TaskAfter(MOTOR_M1_SINGLE_STALL_TIME_MS, 0);
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_STALL_FAULT);
  AssertAllStopped();
}

static void TestPb14Pb15QuadratureDecode(void)
{
  ResetMocks();
  assert(MotorM1Single_Init());

  mock_gpio_b.IDR = ENC1_B_Pin;
  HAL_GPIO_EXTI_Callback(ENC1_B_Pin);
  mock_gpio_b.IDR = ENC1_A_Pin | ENC1_B_Pin;
  HAL_GPIO_EXTI_Callback(ENC1_A_Pin);
  mock_gpio_b.IDR = ENC1_A_Pin;
  HAL_GPIO_EXTI_Callback(ENC1_B_Pin);
  mock_gpio_b.IDR = 0U;
  HAL_GPIO_EXTI_Callback(ENC1_A_Pin);

  assert(g_motor_m1_single_encoder_total == -4);
  assert(g_motor_m1_single_invalid_transitions == 0U);

  mock_gpio_b.IDR = ENC1_A_Pin | ENC1_B_Pin;
  HAL_GPIO_EXTI_Callback(ENC1_A_Pin);
  assert(g_motor_m1_single_invalid_transitions == 1U);
}

static void TestSecondPb3Stops(void)
{
  ResetMocks();
  assert(MotorM1Single_Init());
  PressStart();
  ReleaseStart();
  TaskAfter(100U, 10);
  PressStart();
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_ABORTED);
  AssertAllStopped();
}

static void TestRedButtonStopsImmediately(void)
{
  ResetMocks();
  assert(MotorM1Single_Init());
  PressStart();
  red_state = GPIO_PIN_RESET;
  MotorM1Single_Task();
  assert(g_motor_m1_single_state == MOTOR_M1_SINGLE_ABORTED);
  AssertAllStopped();
}

int main(void)
{
  TestM1RunsOnceAfterPb3();
  TestPb14Pb15QuadratureDecode();
  TestEncoderStallStops();
  TestSecondPb3Stops();
  TestRedButtonStopsImmediately();
  puts("motor_m1_single_3s host tests passed");
  return 0;
}
