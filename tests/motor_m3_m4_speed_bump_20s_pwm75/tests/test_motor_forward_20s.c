#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "motor_forward_20s_test.h"
#include "pb3_buzzer.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 999U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};

static uint32_t mock_tick;
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static GPIO_PinState m3_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m3_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in2_state = GPIO_PIN_RESET;
static GPIO_PinState buzzer_state = GPIO_PIN_RESET;
static unsigned int pwm_start_calls;
static unsigned int encoder_start_calls;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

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
  else if ((port == BUZZER_GPIO_Port) && (pin == BUZZER_Pin))
  {
    buzzer_state = state;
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

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel)
{
  (void)timer;
  (void)channel;
  encoder_start_calls++;
  return HAL_OK;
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

static void SetM3AbState(uint8_t state)
{
  mock_gpio_c.IDR &= ~(uint32_t)(ENC3_A_Pin | ENC3_B_Pin);
  if ((state & 2U) != 0U)
  {
    mock_gpio_c.IDR |= ENC3_A_Pin;
  }
  if ((state & 1U) != 0U)
  {
    mock_gpio_c.IDR |= ENC3_B_Pin;
  }
  HAL_GPIO_EXTI_Callback(((state & 2U) != 0U) ? ENC3_A_Pin : ENC3_B_Pin);
}

static void SimulateExpectedMotion(void)
{
  /* 0->2->3->1->0 对应 M3 方向B的正计数。 */
  SetM3AbState(2U);
  SetM3AbState(3U);
  SetM3AbState(1U);
  SetM3AbState(0U);
  /* M4方向A已实测为负计数。 */
  htim1.counter = (uint16_t)(htim1.counter - 4U);
}

static void TaskAfter(uint32_t milliseconds, int with_motion)
{
  mock_tick += milliseconds;
  if (with_motion != 0)
  {
    SimulateExpectedMotion();
  }
  Pb3Buzzer_Task();
  MotorForward20s_Task();
}

static void SetStartReleased(void)
{
  start_state = GPIO_PIN_SET;
  Pb3Buzzer_Task();
  MotorForward20s_Task();
  TaskAfter(31U, 0);
}

static void PressStart(void)
{
  start_state = GPIO_PIN_RESET;
  Pb3Buzzer_Task();
  MotorForward20s_Task();
  TaskAfter(31U, 0);
}

static void ResetMocks(void)
{
  mock_tick = 0U;
  start_state = GPIO_PIN_SET;
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  m3_in1_state = GPIO_PIN_RESET;
  m3_in2_state = GPIO_PIN_RESET;
  m4_in1_state = GPIO_PIN_RESET;
  m4_in2_state = GPIO_PIN_RESET;
  buzzer_state = GPIO_PIN_RESET;
  mock_gpio_c.IDR = 0U;
  htim1.counter = 0U;
  htim3.compare_ch1 = 999U;
  htim3.compare_ch4 = 999U;
  pwm_start_calls = 0U;
  encoder_start_calls = 0U;
}

static void InitModules(void)
{
  Pb3Buzzer_Init();
  assert(!g_pb3_buzzer_active);
  assert(buzzer_state == GPIO_PIN_RESET);
  assert(MotorForward20s_Init());
}

static void TestM3M4SpeedBumpTwentySecondsAt75Percent(void)
{
  unsigned int i;

  ResetMocks();
  InitModules();
  assert(pwm_start_calls == 2U);
  assert(encoder_start_calls == 1U);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CHECK);
  AssertStopped();

  TaskAfter(MOTOR_FORWARD_20S_AUTO_DELAY_MS - 1U, 0);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CHECK);
  AssertStopped();

  TaskAfter(1U, 0);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CHECK);
  AssertStopped();

  PressStart();
  assert(g_pb3_buzzer_active);
  assert(buzzer_state == GPIO_PIN_SET);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING);
  assert(htim3.compare_ch1 == MOTOR_FORWARD_20S_PWM_START_COUNTS);
  assert(htim3.compare_ch4 == MOTOR_FORWARD_20S_PWM_START_COUNTS);
  assert(m3_in1_state == GPIO_PIN_RESET);
  assert(m3_in2_state == GPIO_PIN_SET);
  assert(m4_in1_state == GPIO_PIN_SET);
  assert(m4_in2_state == GPIO_PIN_RESET);

  TaskAfter(500U, 1);
  assert(htim3.compare_ch1 == 553U);
  assert(htim3.compare_ch4 == 553U);

  TaskAfter(500U, 1);
  assert(htim3.compare_ch1 == MOTOR_FORWARD_20S_PWM_COUNTS);
  assert(htim3.compare_ch4 == MOTOR_FORWARD_20S_PWM_COUNTS);

  for (i = 0U; i < 189U; i++)
  {
    TaskAfter(100U, 1);
  }
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING);
  assert(g_motor_forward_20s_elapsed_ms == 19900U);

  TaskAfter(100U, 1);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_COMPLETE);
  assert(g_motor_forward_20s_elapsed_ms == 20000U);
  assert(g_motor_forward_20s_last_m3_delta > 0);
  assert(g_motor_forward_20s_last_m4_delta < 0);
  AssertStopped();

  SetStartReleased();
  PressStart();
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_COMPLETE);
  AssertStopped();
}

static void TestEncoderStallStops(void)
{
  ResetMocks();
  InitModules();
  TaskAfter(MOTOR_FORWARD_20S_AUTO_DELAY_MS, 0);
  PressStart();
  TaskAfter(MOTOR_FORWARD_20S_STALL_TIMEOUT_MS, 0);
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_STALL_FAULT);
  AssertStopped();
}

static void TestSafetyButtonStopsImmediately(void)
{
  ResetMocks();
  InitModules();
  TaskAfter(MOTOR_FORWARD_20S_AUTO_DELAY_MS, 0);
  PressStart();
  red_state = GPIO_PIN_RESET;
  Pb3Buzzer_Task();
  MotorForward20s_Task();
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_ABORTED);
  AssertStopped();
}

static void TestSecondStartPressStopsImmediately(void)
{
  ResetMocks();
  InitModules();
  TaskAfter(MOTOR_FORWARD_20S_AUTO_DELAY_MS, 0);
  PressStart();
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING);
  assert(g_pb3_buzzer_active);
  assert(buzzer_state == GPIO_PIN_SET);
  TaskAfter(PB3_BUZZER_ON_TIME_MS - 1U, 1);
  assert(g_pb3_buzzer_active);
  TaskAfter(1U, 1);
  assert(!g_pb3_buzzer_active);
  assert(buzzer_state == GPIO_PIN_RESET);
  SetStartReleased();
  PressStart();
  assert(g_motor_forward_20s_state == MOTOR_FORWARD_20S_ABORTED);
  assert(g_pb3_buzzer_active);
  assert(buzzer_state == GPIO_PIN_SET);
  AssertStopped();
}

int main(void)
{
  TestM3M4SpeedBumpTwentySecondsAt75Percent();
  TestEncoderStallStops();
  TestSafetyButtonStopsImmediately();
  TestSecondStartPressStopsImmediately();
  puts("motor_m3_m4_speed_bump_20s_pwm75 host tests passed");
  return 0;
}
